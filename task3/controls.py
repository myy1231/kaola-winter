"""WSL 终端单键输入，可选 Tk 双路缩略预览。窗口或终端都能操作。"""

import os
import select
import sys
import termios
import time
import tty
from collections import deque
from contextlib import contextmanager

import numpy as np


class Controls:
    def __init__(self, window):
        self.window = window
        self.keys = deque()
        self.terminal = sys.stdin.isatty()
        self.last_display = 0
        if window:
            import tkinter as tk

            window.title("Task 3 | Gemini RGB + Wrist RGB")
            window.protocol("WM_DELETE_WINDOW", lambda: self.keys.append("q"))
            window.bind("<KeyPress>", lambda event: self.keys.append(event.char.lower()))
            self.label = tk.Label(window, compound="top")
            self.label.pack()

    def poll(self):
        if self.window:
            self.window.update()
        if self.terminal:
            while select.select([sys.stdin], [], [], 0)[0]:
                data = os.read(sys.stdin.fileno(), 64)
                if not data:
                    return "q"
                self.keys.extend(data.decode(errors="ignore").lower())
        events = list(self.keys)
        self.keys.clear()
        if "q" in events or "\x1b" in events:
            return "q"
        if "r" in events:
            return "r"
        if "\r" in events or "\n" in events:
            return "save"
        if "c" in events:
            return "connect"
        if "p" in events:
            return "practice"
        if " " in events:
            return "start"

    def show(self, pair, text):
        now = time.monotonic()
        if now - self.last_display < (0.1 if self.window else 0.5):
            return
        self.last_display = now
        if self.window:
            from PIL import Image, ImageTk

            self.image = ImageTk.PhotoImage(Image.fromarray(np.hstack(pair[:2])))
            self.label.configure(image=self.image, text=text)
        else:
            print("\r" + text.ljust(95), end="", flush=True)


@contextmanager
def controls(no_preview):
    window = None
    if not no_preview:
        try:
            import tkinter as tk

            # 某些桌面启动的 WSL2 终端没有继承 DISPLAY，优先尝试本机 WSLg。
            display = os.getenv("DISPLAY")
            if not display and os.path.exists("/mnt/wslg") and os.path.exists("/tmp/.X11-unix/X0"):
                display = ":0"
            window = tk.Tk(screenName=display)
        except (ImportError, RuntimeError) as e:
            print(f"窗口不可用，切换终端 {e}")
        except tk.TclError as e:
            print(f"无图形显示，切换终端 {e}")
    ui = Controls(window)
    old = None
    try:
        if ui.terminal:
            old = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin)
        yield ui
    finally:
        if old:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        if window:
            window.destroy()
        print()
