"""腕部相机后台取流，支持 WSL2 的 DirectShow 管道和 Linux 原生 V4L2。"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from pathlib import Path
import shutil
import subprocess
from threading import Condition, Thread
import time

import cv2
import numpy as np


def _read_exact(stream, size: int) -> bytes:
    """拼接管道短读，只有 EOF 才返回不足一帧的数据。"""
    buf = stream.read(size)
    if not buf or len(buf) == size:
        return buf
    buf = bytearray(buf)
    while len(buf) < size:
        chunk = stream.read(size - len(buf))
        if not chunk:
            break
        buf.extend(chunk)
    return bytes(buf)


@dataclass(frozen=True)
class WristFrame:
    """BGR 帧、接收时刻（单调时钟 s）、帧序号及近期帧率（帧/s）。"""

    bgr: np.ndarray
    timestamp_s: float
    seq: int
    fps: float


class WristCameraStream:
    """持续读取相机并仅发布最新帧，降低控制循环消费积压帧的延迟。"""

    def __init__(self, device: str | int, image_size: tuple[int, int], fourcc: str = "YUYV",
                 *, drop_duplicate_frames: bool = True):
        self.device = device
        self.width, self.height = image_size
        self.fourcc = fourcc
        self.drop_duplicate_frames = bool(drop_duplicate_frames)
        self._condition = Condition()
        self._proc = self._cap = self._worker = None
        self._stderr_worker = None
        self._stderr_tail: deque[str] = deque(maxlen=20)
        self._closed = True
        self._latest = self._error = None
        self._last_read_seq = 0
        self._duplicate_frames = 0

    @property
    def duplicate_frames(self) -> int:
        """本次取流期间拦截的逐像素完全重复帧计数。"""
        with self._condition:
            return self._duplicate_frames

    def _directshow_command(self, name: str) -> list[str]:
        """构造 Windows ffmpeg.exe 低延迟取流命令，管道输出原始 BGR 帧。"""
        ffmpeg = shutil.which("ffmpeg.exe")
        if ffmpeg is None:
            candidates = sorted(Path("/mnt/c/Users").glob(
                "*/AppData/Local/Microsoft/WinGet/Packages/Gyan.FFmpeg*/ffmpeg*/bin/ffmpeg.exe"
            ))
            if not candidates:
                raise RuntimeError("Windows ffmpeg.exe is required for DirectShow")
            ffmpeg = str(candidates[-1])
        return [
            ffmpeg, "-hide_banner", "-loglevel", "error", "-nostdin",
            "-fflags", "nobuffer", "-flags", "low_delay", "-rtbufsize", "32M",
            "-f", "dshow", "-video_size", f"{self.width}x{self.height}", "-framerate", "30",
            "-vcodec", "mjpeg", "-i", f"video={name}", "-an", "-c:v", "rawvideo",
            "-threads", "1", "-pix_fmt", "bgr24", "-f", "rawvideo", "pipe:1",
        ]

    def start(self) -> None:
        """按标定分辨率（px）开启图像源，启动后台取流线程，失败时释放资源。"""
        if not self._closed:
            raise RuntimeError("Wrist stream already started")
        try:
            if isinstance(self.device, str) and self.device.startswith("dshow:"):
                command = self._directshow_command(self.device[6:])
                self._stderr_tail.clear()
                self._proc = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
                self._stderr_worker = Thread(target=self._drain_stderr, args=(self._proc.stderr,),
                                             name="wrist-ffmpeg-stderr", daemon=True)
                self._stderr_worker.start()
            else:
                device = int(self.device) if str(self.device).isdigit() else self.device
                self._cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
                if not self._cap.isOpened():
                    self._cap.release()
                    self._cap = cv2.VideoCapture(device)
                if not self._cap.isOpened():
                    raise RuntimeError(f"Cannot open wrist camera {device!r}")
                self._cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc))
                self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
                self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
                self._cap.set(cv2.CAP_PROP_FPS, 30)
                self._cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self._latest = self._error = None
            self._last_read_seq = 0
            self._duplicate_frames = 0
            self._closed = False
            self._worker = Thread(target=self._drain, name="wrist-camera", daemon=True)
            self._worker.start()
        except BaseException:
            self.close()
            raise

    def _drain_stderr(self, stream) -> None:
        try:
            while chunk := stream.readline(1024):
                line = chunk.decode("utf-8", errors="replace").strip()
                if line:
                    with self._condition:
                        self._stderr_tail.append(line)
        except (OSError, ValueError):
            # 进程退出或关闭管道时结束诊断线程。
            return

    def _diagnostics(self, timeout_s: float) -> str:
        dup = self._duplicate_frames
        if self._proc is None:
            return f" (timeout={timeout_s:.2f}s, dup={dup})"
        tail = " | ".join(list(self._stderr_tail)[-3:])[-300:]
        return f" (timeout={timeout_s:.2f}s, dup={dup}, ffmpeg_exit={self._proc.poll()}, stderr={tail})"

    def _drain(self) -> None:
        """持续更新单槽帧缓存，让控制线程用接收时刻估计曝光时刻。"""
        times = deque(maxlen=30)
        seq = 0
        prev_frame: np.ndarray | None = None
        try:
            while not self._closed:
                if self._proc is not None:
                    size = self.width * self.height * 3
                    raw = _read_exact(self._proc.stdout, size)
                    if len(raw) != size:
                        raise RuntimeError("DirectShow pipe stopped mid-frame")
                    frame = np.frombuffer(raw, np.uint8).reshape(self.height, self.width, 3)
                else:
                    ok, frame = self._cap.read()
                    if not ok:
                        raise RuntimeError("Wrist camera stopped producing frames")
                stamp = time.monotonic()
                # 取流后的软件时间戳与关节读数共享时钟，管线延迟由入口脚本补偿。
                if frame.shape != (self.height, self.width, 3):
                    raise RuntimeError("Wrist frame size disagrees with calibration")
                # 驱动或 ffmpeg 冻结补帧会逐像素重复上一帧，禁止为其刷新时间戳。
                if (self.drop_duplicate_frames and prev_frame is not None
                        and np.array_equal(frame[::16, ::16], prev_frame[::16, ::16])
                        and np.array_equal(frame, prev_frame)):
                    with self._condition:
                        self._duplicate_frames += 1
                    continue
                prev_frame = frame
                times.append(stamp)
                duration = times[-1] - times[0]
                fps = (len(times) - 1) / duration if duration > 0 else 0.0
                seq += 1
                with self._condition:
                    self._latest = WristFrame(frame, stamp, seq, fps)
                    self._condition.notify_all()
        except Exception as error:
            with self._condition:
                if not self._closed:
                    self._error = error
                self._condition.notify_all()

    def read_latest(self, timeout_s: float = 1.0) -> WristFrame:
        """在 timeout_s 秒内返回最新未读帧，超时抛异常以免旧帧被当作新观测。"""
        with self._condition:
            ready = self._condition.wait_for(
                lambda: self._closed or self._error is not None
                or (self._latest is not None and self._latest.seq > self._last_read_seq),
                timeout_s,
            )
            if self._error is not None:
                raise RuntimeError("Wrist camera capture failed" + self._diagnostics(timeout_s)) from self._error
            if self._closed:
                raise RuntimeError("Wrist stream is closed")
            if not ready:
                raise TimeoutError("No new wrist frame before deadline" + self._diagnostics(timeout_s))
            frame = self._latest
            self._last_read_seq = frame.seq
            return frame

    def close(self) -> None:
        """唤醒等待者，停止取流线程并释放 DirectShow 管道或相机句柄。"""
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        if self._proc is not None and self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait(timeout=1.0)
        for worker in (self._worker, self._stderr_worker):
            if worker is not None and worker.ident is not None:
                worker.join(1.0)
        if self._cap is not None:
            self._cap.release()
        if self._worker is not None and self._worker.is_alive():
            self._worker.join(1.0)
        if self._proc is not None:
            for pipe in (self._proc.stdout, self._proc.stderr):
                if pipe is not None and not pipe.closed:
                    pipe.close()
        self._proc = self._cap = self._worker = self._stderr_worker = None
