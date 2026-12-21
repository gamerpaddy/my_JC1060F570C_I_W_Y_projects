#!/usr/bin/env python3
"""
Windows launcher for the ESP32-S31 screen streamer: settings window + system-tray icon.

    pythonw screen_stream_gui.py             # normal start
    pythonw screen_stream_gui.py --minimized # start hidden in the tray (used by "start with Windows")

Closing the window hides it in the tray; the stream keeps running. Quit from the tray menu.
Settings are saved in %APPDATA%\\ESP32S31Stream\\settings.json.
"""
import json
import os
import queue
import sys
import threading
import tkinter as tk
from tkinter import ttk

import screen_stream as ss

try:
    import pystray
    from PIL import Image, ImageDraw
except ImportError:
    pystray = None

APP = "ESP32S31Stream"
SETTINGS = os.path.join(os.environ.get("APPDATA", os.path.expanduser("~")), APP, "settings.json")
DEFAULTS = dict(host="", monitor=None, mode="fit", quality=80, subsampling="444", fps=60, cursor=True, touch=True,
                right_click=True, scroll=True, natural_scroll=True, long_press_ms=550, auto_start=True)


def load_settings():
    d = dict(DEFAULTS)
    try:
        with open(SETTINGS, encoding="utf-8") as f:
            d.update(json.load(f))
    except (OSError, ValueError):
        pass
    return d


def save_settings(d):
    os.makedirs(os.path.dirname(SETTINGS), exist_ok=True)
    with open(SETTINGS, "w", encoding="utf-8") as f:
        json.dump(d, f, indent=1)


# ---- start with Windows (HKCU Run key) ----
def autostart_enabled():
    try:
        import winreg
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER, r"Software\Microsoft\Windows\CurrentVersion\Run") as k:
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
    with winreg.OpenKey(winreg.HKEY_CURRENT_USER, r"Software\Microsoft\Windows\CurrentVersion\Run", 0, winreg.KEY_SET_VALUE) as k:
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
    d.rounded_rectangle((4, 10, 60, 46), 5, fill=(0, 110, 200), outline=(255, 255, 255), width=3)
    d.rectangle((26, 46, 38, 54), fill=(255, 255, 255))
    d.rectangle((16, 54, 48, 58), fill=(255, 255, 255))
    d.polygon([(22, 18), (22, 36), (28, 31), (33, 40), (37, 38), (32, 29), (40, 29)], fill=(255, 255, 255))
    return im


class App:
    def __init__(self, root, minimized):
        self.root = root
        self.q = queue.Queue()
        self.stop = None
        self.thread = None
        self.icon = None
        self.restart_job = None
        self.st = load_settings()
        root.title("ESP32-S31 Screen Stream")
        root.geometry("560x640")
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        with ss.new_grabber() as sct:
            self.mons = []
            for i in range(1, len(sct.monitors)):
                m = sct.monitors[i]
                kind = "primary" if m.get("is_primary") or (m["left"], m["top"]) == (0, 0) else "secondary"
                self.mons.append((i, f"{i}: {m['width']}x{m['height']} ({kind})"))
            self.default_mon = ss.default_monitor(sct)

        f = ttk.Frame(root, padding=12)
        f.pack(fill="both", expand=True)
        self.status = tk.StringVar(value="stopped")
        self.statsv = tk.StringVar(value="")
        ttk.Label(f, textvariable=self.status, font=("Segoe UI", 14, "bold")).pack(anchor="w")
        ttk.Label(f, textvariable=self.statsv, foreground="#555").pack(anchor="w", pady=(0, 8))
        self.btn = ttk.Button(f, text="Start", command=self.toggle)
        self.btn.pack(fill="x", pady=(0, 10))

        grid = ttk.Frame(f)
        grid.pack(fill="x")
        grid.columnconfigure(1, weight=1)
        self.vars = {}

        def row(r, label, widget):
            ttk.Label(grid, text=label).grid(row=r, column=0, sticky="w", pady=3, padx=(0, 10))
            widget.grid(row=r, column=1, sticky="ew", pady=3)

        mon_id = self.st["monitor"] if self.st["monitor"] is not None else self.default_mon
        label = next((t for i, t in self.mons if i == mon_id), self.mons[0][1] if self.mons else "")
        self.vars["monitor"] = tk.StringVar(value=label)
        row(0, "Monitor", ttk.Combobox(grid, textvariable=self.vars["monitor"], values=[t for _, t in self.mons], state="readonly"))
        self.vars["mode"] = tk.StringVar(value=self.st["mode"])
        row(1, "Scaling", ttk.Combobox(grid, textvariable=self.vars["mode"], values=["fit", "fill", "stretch"], state="readonly"))
        self.vars["subsampling"] = tk.StringVar(value=self.st["subsampling"])
        row(2, "Chroma", ttk.Combobox(grid, textvariable=self.vars["subsampling"], values=["444", "420"], state="readonly"))
        self.vars["quality"] = tk.IntVar(value=self.st["quality"])
        row(3, "JPEG quality", ttk.Scale(grid, from_=40, to=95, variable=self.vars["quality"], command=lambda v: self.vars["quality"].set(int(float(v)))))
        self.qlabel = ttk.Label(grid, textvariable=self.vars["quality"])
        self.qlabel.grid(row=3, column=2, padx=6)
        self.vars["fps"] = tk.IntVar(value=int(self.st["fps"]))
        row(4, "Max updates/s", ttk.Spinbox(grid, from_=5, to=90, textvariable=self.vars["fps"], width=6))
        self.vars["host"] = tk.StringVar(value=self.st["host"])
        row(5, "Board IP (blank = auto)", ttk.Entry(grid, textvariable=self.vars["host"]))

        checks = ttk.LabelFrame(f, text="Input", padding=8)
        checks.pack(fill="x", pady=10)
        for key, text in (("cursor", "Draw mouse cursor"), ("touch", "Touch controls the mouse"),
                          ("right_click", "Hold = right-click"), ("scroll", "Two-finger scroll"),
                          ("natural_scroll", "Natural scroll direction")):
            self.vars[key] = tk.BooleanVar(value=self.st[key])
            ttk.Checkbutton(checks, text=text, variable=self.vars[key]).pack(anchor="w")

        opts = ttk.LabelFrame(f, text="Launcher", padding=8)
        opts.pack(fill="x")
        self.vars["auto_start"] = tk.BooleanVar(value=self.st["auto_start"])
        ttk.Checkbutton(opts, text="Start streaming when this app opens", variable=self.vars["auto_start"]).pack(anchor="w")
        self.vars["winstart"] = tk.BooleanVar(value=autostart_enabled())
        ttk.Checkbutton(opts, text="Start with Windows (minimized to tray)", variable=self.vars["winstart"],
                        command=lambda: set_autostart(self.vars["winstart"].get())).pack(anchor="w")

        self.log = tk.Text(f, height=8, state="disabled", font=("Consolas", 9), bg="#111", fg="#ccc")
        self.log.pack(fill="both", expand=True, pady=(10, 0))

        for k, v in self.vars.items():
            if k != "winstart":
                v.trace_add("write", lambda *a: self.changed())
        self.start_tray()
        root.after(100, self.pump)
        if minimized and self.icon:
            root.withdraw()
        if self.st["auto_start"] or minimized:
            self.start()

    # ---- settings <-> config ----
    def collect(self):
        d = {k: v.get() for k, v in self.vars.items() if k != "winstart"}
        mon = next((i for i, t in self.mons if t == d["monitor"]), None)
        d["monitor"] = mon
        d["fps"] = max(5, int(d["fps"] or 60))
        return d

    def config(self):
        d = self.collect()
        cfg = ss.default_config(host=d["host"].strip() or None, monitor=d["monitor"], fps=d["fps"], quality=int(d["quality"]),
                                subsampling=d["subsampling"], mode=d["mode"], cursor=d["cursor"], touch=d["touch"],
                                right_click=d["right_click"], scroll=d["scroll"], natural_scroll=d["natural_scroll"],
                                long_press_ms=self.st.get("long_press_ms", 550))
        return cfg

    def changed(self):
        try:
            save_settings(dict(self.st, **self.collect()))
        except (tk.TclError, ValueError):
            return
        if self.thread and self.thread.is_alive():             # apply by restarting the stream shortly after the last change
            if self.restart_job:
                self.root.after_cancel(self.restart_job)
            self.restart_job = self.root.after(700, self.restart)

    # ---- stream control ----
    def start(self):
        if self.thread and self.thread.is_alive():
            return
        self.stop = threading.Event()
        cfg = self.config()
        self.thread = threading.Thread(target=ss.run, daemon=True,
                                       args=(cfg, self.stop, lambda m: self.q.put(("log", m)),
                                             lambda s: self.q.put(("stats", s)), lambda s: self.q.put(("state", s))))
        self.thread.start()
        self.btn.config(text="Stop")

    def halt(self):
        if self.stop:
            self.stop.set()
        if self.thread:
            self.thread.join(4)
        self.btn.config(text="Start")

    def restart(self):
        self.restart_job = None
        self.halt()
        self.start()

    def toggle(self):
        if self.thread and self.thread.is_alive():
            self.halt()
        else:
            self.start()

    # ---- UI plumbing ----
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
                    self.status.set({"streaming": "Streaming", "searching": "Searching for the board...",
                                     "connecting": "Connecting...", "reconnecting": "Reconnecting...",
                                     "stopped": "Stopped"}.get(val, val))
                    if val != "streaming":
                        self.statsv.set("")
                elif kind == "stats":
                    self.statsv.set(f"{val['fps']:.0f} updates/s   {val['kbps']:.0f} KB/s   {val['avg_kb']:.1f} KB per JPEG")
                elif kind == "show":
                    self.root.deiconify(); self.root.lift()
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
            pystray.MenuItem("Start / stop streaming", lambda: self.q.put(("toggle", None))),
            pystray.MenuItem("Quit", lambda: self.q.put(("quit", None))))
        self.icon = pystray.Icon(APP, tray_image(), "ESP32-S31 Screen Stream", menu)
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


def main():
    root = tk.Tk()
    App(root, "--minimized" in sys.argv)
    root.mainloop()


if __name__ == "__main__":
    main()
