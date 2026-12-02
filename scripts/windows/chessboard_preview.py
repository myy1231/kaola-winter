"""Preview the wrist USB camera and save raw frames for intrinsics calibration."""

import ctypes
from ctypes import wintypes
from datetime import datetime
from pathlib import Path
import shutil
import subprocess
import sys
from threading import Condition, Thread

import cv2
import numpy as np

WINDOW = "KAOLA | Chessboard 8x5 calibration preview"
PATTERN = (8, 5)  # 9 × 6 printed squares give 8 × 5 inner corners.
WIDTH, HEIGHT = 1280, 720
OUTPUT = Path(__file__).resolve().parents[2] / "outputs" / "intrinsics-chessboard-8x5"


class LatestFrame:
    """Drain FFmpeg's pipe independently of the preview and retain one complete frame."""

    def __init__(self):
        self.changed = Condition()
        self.frame = None
        self.error = None

    def receive(self, stream, frame_bytes):
        try:
            while True:
                frame = stream.read(frame_bytes)
                if len(frame) != frame_bytes:
                    raise RuntimeError("The USB HD Camera stopped sending frames. Check its USB connection.")
                with self.changed:
                    self.frame = frame  # The preview can skip any frames it missed while processing.
                    self.changed.notify()
        except (OSError, RuntimeError) as error:
            with self.changed:
                self.error = error
                self.changed.notify()

    def newer_than(self, previous):
        with self.changed:
            ready = self.changed.wait_for(lambda: self.frame is not previous or self.error is not None, 5)
            if self.error is not None:
                raise self.error
            if not ready:
                raise RuntimeError("No new frame from the USB HD Camera for five seconds.")
            return self.frame


def preview():
    ffmpeg = shutil.which("ffmpeg.exe")
    if ffmpeg is None:
        raise RuntimeError("FFmpeg was not found on the Windows PATH.")

    # Select the external camera by name so the laptop camera cannot be opened by index.
    command = [
        ffmpeg, "-hide_banner", "-loglevel", "error", "-nostdin", "-rtbufsize", "32M",
        "-f", "dshow", "-video_size", "1280x720", "-framerate", "30",
        "-vcodec", "mjpeg", "-i", "video=USB HD Camera", "-an",
        "-vf", "fps=15", "-c:v", "rawvideo", "-threads", "1",
        "-pix_fmt", "bgr24", "-f", "rawvideo", "pipe:1",
    ]
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    frame_bytes = WIDTH * HEIGHT * 3
    saved = 0
    window_open = False
    process = subprocess.Popen(command, stdout=subprocess.PIPE, creationflags=subprocess.CREATE_NO_WINDOW)
    latest = LatestFrame()
    reader = Thread(target=latest.receive, args=(process.stdout, frame_bytes), daemon=True)
    reader.start()
    try:
        data = None
        while True:
            data = latest.newer_than(data)
            frame = np.frombuffer(data, np.uint8).reshape(HEIGHT, WIDTH, 3)
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found, corners = cv2.findChessboardCorners(gray, PATTERN, flags)
            count = len(corners) if found else 0
            annotated = frame.copy()
            if found:
                cv2.drawChessboardCorners(annotated, PATTERN, corners, found)
            label = f"{WIDTH}x{HEIGHT} | Corners {count}/40 | Saved {saved} | SPACE: save full board | ESC: close"
            cv2.rectangle(annotated, (0, 0), (WIDTH - 1, 39), (0, 0, 0), -1)
            cv2.putText(annotated, label, (14, 26), cv2.FONT_HERSHEY_SIMPLEX,
                        .62, (255, 255, 255), 1, cv2.LINE_AA)
            if not window_open:
                cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
                cv2.resizeWindow(WINDOW, 1024, 576)
            cv2.imshow(WINDOW, annotated)
            key = cv2.waitKey(1) & 0xFF
            if not window_open:
                print(f"Preview ready. Saving to {OUTPUT}", flush=True)
                window_open = True
            if key == 27 or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                return
            if key == 32 and found:
                # Save the camera frame before drawing status text or corner overlays.
                ok, png = cv2.imencode(".png", frame)
                if not ok:
                    raise RuntimeError("Could not encode calibration frame.")
                OUTPUT.mkdir(parents=True, exist_ok=True)
                stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
                file = OUTPUT / f"frame-{stamp}.png"
                with file.open("xb") as output:
                    output.write(png.tobytes())
                saved += 1
                print(f"Saved {file.name}", flush=True)
    finally:
        process.terminate()
        process.wait()
        reader.join()
        process.stdout.close()
        cv2.destroyAllWindows()


def main():
    # Guard access to the camera when the desktop launcher is clicked again.
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel.CreateMutexW.argtypes = (wintypes.LPVOID, wintypes.BOOL, wintypes.LPCWSTR)
    kernel.CreateMutexW.restype = wintypes.HANDLE
    kernel.CloseHandle.argtypes = (wintypes.HANDLE,)
    mutex = kernel.CreateMutexW(None, False, r"Local\KAOLA-ChessboardPreview")
    if not mutex:
        raise ctypes.WinError(ctypes.get_last_error())
    in_use = ctypes.get_last_error() == 183  # ERROR_ALREADY_EXISTS
    try:
        user = ctypes.WinDLL("user32")
        user.FindWindowW.argtypes = (wintypes.LPCWSTR, wintypes.LPCWSTR)
        user.FindWindowW.restype = wintypes.HWND
        window = user.FindWindowW(None, WINDOW)
        if window:
            user.ShowWindow.argtypes = (wintypes.HWND, ctypes.c_int)
            user.SetForegroundWindow.argtypes = (wintypes.HWND,)
            user.ShowWindow(window, 9)  # SW_RESTORE
            user.SetForegroundWindow(window)
        elif not in_use:
            preview()
    finally:
        kernel.CloseHandle(mutex)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, cv2.error) as error:
        sys.exit(f"KAOLA preview: {error}")
