#!/usr/bin/env python3
"""
Windows launcher for the ESP32-S31 hardware monitor: small window + system-tray icon.

    pythonw hwmon_gui.py             # normal start
    pythonw hwmon_gui.py --minimized # start hidden in the tray (used by "start with Windows")

Closing the window hides it in the tray; data keeps flowing. Quit from the tray menu.
"""
import ctypes
import json
import os
import queue
import sys
import threading
import tkinter as tk
from tkinter import messagebox, ttk

import hwmon

try:
    import pystray
    from PIL import Image, ImageDraw
except ImportError:
    pystray = None

APP = "ESP32S31HwMon"
SETTINGS = os.path.join(hwmon.DATA_DIR, "settings.json")
RUN_KEY = r"Software\Microsoft\Windows\CurrentVersion\Run"


def load_settings():
    try:
        with open(SETTINGS, encoding="utf-8") as f:
            return dict(json.load(f))
    except (OSError, ValueError, TypeError):
        return {}


def save_settings(d):
    os.makedirs(hwmon.DATA_DIR, exist_ok=True)
    with open(SETTINGS, "w", encoding="utf-8") as f:
        json.dump(d, f, indent=1)


def autostart_enabled():
    try:
        import winreg
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER, RUN_KEY) as k:
            winreg.QueryValueEx(k, APP)
            return True
    except OSError:
        return False


def set_autostart(on):
    import winreg
    exe = sys.executable
    pyw = os.path.join(os.path.dirname(exe), "pythonw.exe")
    if os.path.exists(pyw):
        exe = pyw
    cmd = f'"{exe}" "{os.path.abspath(__file__)}" --minimized'
    with winreg.OpenKey(winreg.HKEY_CURRENT_USER, RUN_KEY, 0, winreg.KEY_SET_VALUE) as k:
        if on:
            winreg.SetValueEx(k, APP, 0, winreg.REG_SZ, cmd)
        else:
            try:
                winreg.DeleteValue(k, APP)
            except OSError:
                pass


def tray_image():
    im = Image.new("RGBA", (64, 64), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((2, 6, 62, 58), 8, fill=(18, 24, 36), outline=(120, 140, 170), width=3)
    for x, h, col in ((12, 18, (60, 220, 120)), (27, 34, (70, 150, 250)), (42, 26, (250, 180, 50))):
        d.rectangle((x, 50 - h, x + 10, 50), fill=col)
    return im


class App:
    def __init__(self, root, minimized):
        self.root = root
        self.q = queue.Queue()
        self.stop = None
        self.thread = None
        self.icon = None
        st = load_settings()
        root.title("ESP32-S31 Hardware Monitor")
        root.geometry("520x420")
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        f = ttk.Frame(root, padding=12)
        f.pack(fill="both", expand=True)
        self.status = tk.StringVar(value="Stopped")
        self.statsv = tk.StringVar(value="")
        ttk.Label(f, textvariable=self.status, font=("Segoe UI", 14, "bold")).pack(anchor="w")
        ttk.Label(f, textvariable=self.statsv, foreground="#555").pack(anchor="w", pady=(0, 8))
        self.btn = ttk.Button(f, text="Start", command=self.toggle)
        self.btn.pack(fill="x", pady=(0, 10))

        row = ttk.Frame(f)
        row.pack(fill="x")
        ttk.Label(row, text="Board IP (blank = auto)").pack(side="left", padx=(0, 10))
        self.host = tk.StringVar(value=st.get("host", ""))
        ttk.Entry(row, textvariable=self.host).pack(side="left", fill="x", expand=True)
        ttk.Button(row, text="Apply", command=self.apply).pack(side="left", padx=(8, 0))

        self.winstart = tk.BooleanVar(value=autostart_enabled())
        ttk.Checkbutton(f, text="Start with Windows (minimized to tray)", variable=self.winstart,
                        command=lambda: set_autostart(self.winstart.get())).pack(anchor="w", pady=8)
        ttk.Label(f, text="CPU temperature and power come from the reader in the 'cputemp' folder.",
                  foreground="#777", wraplength=480).pack(anchor="w")

        self.log = tk.Text(f, height=8, state="disabled", font=("Consolas", 9), bg="#111", fg="#ccc")
        self.log.pack(fill="both", expand=True, pady=(10, 0))

        self.start_tray()
        root.after(100, self.pump)
        if minimized and self.icon:
            root.withdraw()
        self.start()

    def apply(self):
        save_settings(dict(host=self.host.get().strip()))
        self.halt()
        self.start()

    def start(self):
        if self.thread and self.thread.is_alive():
            return
        self.stop = threading.Event()
        args = (self.host.get().strip() or None, self.stop, lambda m: self.q.put(("log", m)),
                lambda s: self.q.put(("state", s)), lambda s: self.q.put(("stats", s)))
        self.thread = threading.Thread(target=hwmon.run, daemon=True, args=args)
        self.thread.start()
        self.btn.config(text="Stop")

    def halt(self):
        if self.stop:
            self.stop.set()
        if self.thread:
            self.thread.join(10)
        self.btn.config(text="Start")

    def toggle(self):
        if self.thread and self.thread.is_alive():
            self.halt()
        else:
            self.start()

    def pump(self):
        try:
            while True:
                kind, val = self.q.get_nowait()
                if kind == "log":
                    self.log.config(state="normal")
                    self.log.insert("end", val + "\n")
                    self.log.delete("1.0", "end-300l")
                    self.log.see("end")
                    self.log.config(state="disabled")
                elif kind == "state":
                    self.status.set({"connected": "Sending to the board", "searching": "Searching for the board...",
                                     "stopped": "Stopped"}.get(val, val))
                    if val != "connected":
                        self.statsv.set("")
                elif kind == "stats":
                    self.statsv.set(f"{val['ip']}   {val['rate']:.0f} updates/s   {val['kbps']:.0f} KB/s")
                elif kind == "show":
                    self.root.deiconify()
                    self.root.lift()
                elif kind == "toggle":
                    self.toggle()
                elif kind == "quit":
                    self.quit()
                    return
        except queue.Empty:
            pass
        self.root.after(100, self.pump)

    def start_tray(self):
        if not pystray:
            return
        menu = pystray.Menu(
            pystray.MenuItem("Show window", lambda: self.q.put(("show", None)), default=True),
            pystray.MenuItem("Start / stop", lambda: self.q.put(("toggle", None))),
            pystray.MenuItem("Quit", lambda: self.q.put(("quit", None))))
        self.icon = pystray.Icon(APP, tray_image(), "ESP32-S31 Hardware Monitor", menu)
        self.icon.run_detached()

    def on_close(self):
        if self.icon:
            self.root.withdraw()
        else:
            self.quit()

    def quit(self):
        self.halt()
        if self.icon:
            self.icon.stop()
        self.root.destroy()


def already_running():
    """a second copy would fight the first one for the board's single connection"""
    ctypes.windll.kernel32.CreateMutexW(None, False, APP)     # held until this process ends
    return ctypes.windll.kernel32.GetLastError() == 183       # ERROR_ALREADY_EXISTS


def main():
    root = tk.Tk()
    if already_running():
        root.withdraw()
        if "--minimized" not in sys.argv:
            messagebox.showinfo("ESP32-S31 Hardware Monitor", "Already running - look for the icon in the system tray.")
        return
    App(root, "--minimized" in sys.argv)
    root.mainloop()


if __name__ == "__main__":
    main()
