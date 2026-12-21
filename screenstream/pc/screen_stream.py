#!/usr/bin/env python3
"""
Stream a monitor to the ESP32-S31 (JC1060F570C) 1024x600 screen over the network.

Captures the chosen monitor, downscales it to the panel resolution, JPEG-encodes it and pushes it over TCP to the
firmware in ../ (hardware JPEG decode on the board).  Only the rows that changed are sent, so a moving cursor or a
blinking caret costs almost nothing while full-screen video still gets whole frames.

Touch on the board controls the PC: tap = click, drag = drag, hold = right-click, two fingers = scroll.

    python screen_stream.py                 # auto-discover the board, stream the first non-primary monitor
    python screen_stream.py --list          # show monitors
    python screen_stream.py --host 192.168.178.50 --monitor 2 --fps 30 --quality 85

Protocol: see the header of ../main/main.c.
"""
import argparse
import re
import ctypes
import ctypes.wintypes
import select
import socket
import struct
import sys
import threading
import time
from types import SimpleNamespace

import cv2
import numpy as np

try:
    import mss
except ImportError:
    sys.exit("missing dependency: pip install mss opencv-python numpy")

try:
    import dxcam
except ImportError:
    dxcam = None



def _quiet_unraisable(u, _orig=sys.unraisablehook):
    # comtypes releasing a DXGI COM pointer during teardown raises a harmless access violation; don't spam the console
    if u.exc_type is OSError and "access violation" in str(u.exc_value):
        return
    _orig(u)


sys.unraisablehook = _quiet_unraisable

PANEL_W, PANEL_H = 1024, 600
CANVAS_H = 608                      # panel rows rounded up to the JPEG engine's 16-row MCU grid; rows 600+ stay black
DISC_PORT = 5001
MAGIC = b"SCRN"
ESP_MAX_FRAME = 384 * 1024          # firmware input buffer size


# ----------------------------------------------------------------------------- monitors
def new_grabber():
    cls = getattr(mss, "MSS", None) or mss.mss      # mss.mss is deprecated in newer releases
    return cls()


def list_monitors(sct):
    for i, m in enumerate(sct.monitors):
        if i == 0:
            kind = "all monitors combined"
        else:
            kind = "primary" if m.get("is_primary") or (m["left"] == 0 and m["top"] == 0) else "secondary"
        print(f"  {i}: {m['width']}x{m['height']} at ({m['left']},{m['top']})  {kind}")


def default_monitor(sct):
    mons = sct.monitors
    for i in range(1, len(mons)):
        m = mons[i]
        if m.get("is_primary") is False or (m.get("is_primary") is None and (m["left"], m["top"]) != (0, 0)):
            return i
    return 1 if len(mons) > 1 else 0


class MssCap:
    name = "mss (GDI)"

    def __init__(self, sct, mon):
        self.sct, self.mon = sct, mon

    def grab(self):
        shot = self.sct.grab(self.mon)
        return np.frombuffer(shot.bgra, np.uint8).reshape(shot.height, shot.width, 4), True

    def close(self):
        pass


class DxCap:
    """DXGI desktop duplication: GPU-side capture, returns None while the screen is unchanged."""
    name = "dxcam (DXGI)"

    def __init__(self, cam):
        self.cam, self.last = cam, None

    def grab(self):
        f = self.cam.grab()
        if f is not None:
            self.last = f
        return self.last, f is not None

    def close(self):
        try:
            self.cam.release()
        except Exception:
            pass
        self.cam = None


def _dxgi_outputs():
    """[(device_idx, output_idx, width, height)] from dxcam's own enumeration"""
    try:
        txt = dxcam.output_info()
    except Exception:
        return []
    return [(int(d), int(o), int(w), int(h))
            for d, o, w, h in re.findall(r"Device\[(\d+)\]\s+Output\[(\d+)\].*?Res:\((\d+),\s*(\d+)\)", txt)]


def make_capturer(sct, mon, want_dx):
    if want_dx and dxcam is not None:
        for dev, out, w, h in _dxgi_outputs():
            if (w, h) != (mon["width"], mon["height"]):
                continue
            try:
                cam = dxcam.create(device_idx=dev, output_idx=out, output_color="BGRA")
            except Exception:
                continue
            f = None
            for _ in range(20):
                f = cam.grab()
                if f is not None:
                    break
                time.sleep(0.05)
            if f is not None and f.shape[:2] == (mon["height"], mon["width"]):
                cap = DxCap(cam)
                cap.last = f
                return cap
            try:
                cam.release()
            except Exception:
                pass
    return MssCap(sct, mon)


# ----------------------------------------------------------------------------- geometry / drawing
class Scaler:
    """Maps a monitor frame onto the 1024x600 panel canvas (fit = letterbox, fill = crop, stretch)."""

    def __init__(self, mw, mh, mode):
        self.mw, self.mh, self.mode = mw, mh, mode
        self.canvas = np.zeros((CANVAS_H, PANEL_W, 3), np.uint8)
        if mode == "stretch":
            self.dw, self.dh, self.ox, self.oy = PANEL_W, PANEL_H, 0, 0
            self.crop = None
        elif mode == "fill":
            s = max(PANEL_W / mw, PANEL_H / mh)
            cw, ch = round(PANEL_W / s), round(PANEL_H / s)          # region of the monitor that is shown
            self.crop = ((mw - cw) // 2, (mh - ch) // 2, cw, ch)
            self.dw, self.dh, self.ox, self.oy = PANEL_W, PANEL_H, 0, 0
        else:  # fit
            s = min(PANEL_W / mw, PANEL_H / mh)
            self.dw, self.dh = round(mw * s), round(mh * s)
            self.ox, self.oy = (PANEL_W - self.dw) // 2, (PANEL_H - self.dh) // 2
            self.crop = None

    def render(self, bgra):
        """bgra: HxWx4 uint8 monitor image -> 608x1024x3 BGR canvas (rows 600.. stay black)"""
        if self.crop:
            x, y, w, h = self.crop
            bgra = bgra[y:y + h, x:x + w]
        small = cv2.resize(bgra, (self.dw, self.dh), interpolation=cv2.INTER_AREA)   # resize 4ch, convert the small one
        self.canvas[self.oy:self.oy + self.dh, self.ox:self.ox + self.dw] = cv2.cvtColor(small, cv2.COLOR_BGRA2BGR)
        return self.canvas

    def unmap(self, px, py):
        """panel pixel -> monitor-relative pixel (clamped to the shown area)"""
        if self.crop:
            cx, cy, cw, ch = self.crop
            return cx + px * cw // PANEL_W, cy + py * ch // PANEL_H
        if self.mode == "stretch":
            return px * self.mw // PANEL_W, py * self.mh // PANEL_H
        x = min(max(px - self.ox, 0), self.dw - 1) * self.mw // self.dw
        y = min(max(py - self.oy, 0), self.dh - 1) * self.mh // self.dh
        return min(x, self.mw - 1), min(y, self.mh - 1)

    def map_point(self, x, y):
        """monitor-relative pixel -> canvas pixel (or None when outside the shown area)"""
        if self.crop:
            cx, cy, cw, ch = self.crop
            x, y = x - cx, y - cy
            if not (0 <= x < cw and 0 <= y < ch):
                return None
            return int(x * PANEL_W / cw), int(y * PANEL_H / ch)
        if not (0 <= x < self.mw and 0 <= y < self.mh):
            return None
        return self.ox + int(x * self.dw / self.mw), self.oy + int(y * self.dh / self.mh)


_ARROW = np.array([(0, 0), (0, 17), (4, 13), (7, 20), (10, 19), (7, 12), (12, 12)], np.int32)


_user32 = ctypes.windll.user32 if sys.platform == "win32" else None


_MOUSE = dict(MOVE=0x0001, LDOWN=0x0002, LUP=0x0004, RDOWN=0x0008, RUP=0x0010, WHEEL=0x0800, HWHEEL=0x1000)
if _user32:
    _user32.mouse_event.argtypes = [ctypes.c_ulong] * 5


def _mouse(flag, data=0):
    _user32.mouse_event(flag, 0, 0, data & 0xFFFFFFFF, 0)


class Touch:
    """Turns the board's touch state ('U' messages: finger count + positions) into mouse input.

    one finger:  tap = left click, move = drag (button held), hold still = right click
    two fingers: scroll (natural direction, both axes)
    """
    IDLE, PENDING, DRAG, LONG, SCROLL = range(5)
    SLOP = 14                      # panel pixels a finger may wander before a tap becomes a drag

    def __init__(self, scaler, mon, cfg):
        self.sc, self.mon, self.cfg = scaler, mon, cfg
        self.state = self.IDLE
        self.t0 = 0.0
        self.start = (0, 0)
        self.last_c = (0.0, 0.0)
        self.acc = [0.0, 0.0]
        self.gain = cfg.scroll_gain * mon["width"] / PANEL_W        # wheel units per panel pixel

    def _move(self, p):
        x, y = self.sc.unmap(*p)
        _user32.SetCursorPos(self.mon["left"] + x, self.mon["top"] + y)

    def update(self, n, p1, p2):
        st = self.state
        if n == 0:
            if st == self.PENDING:                         # quick tap
                self._move(self.start)
                _mouse(_MOUSE["LDOWN"]); _mouse(_MOUSE["LUP"])
            elif st == self.DRAG:
                _mouse(_MOUSE["LUP"])
            self.state = self.IDLE
        elif n == 1:
            if st == self.IDLE:
                self.state, self.t0, self.start = self.PENDING, time.time(), p1
                self._move(p1)                             # cursor follows the finger-down point at once
            elif st == self.PENDING:
                if abs(p1[0] - self.start[0]) > self.SLOP or abs(p1[1] - self.start[1]) > self.SLOP:
                    self._move(self.start)
                    _mouse(_MOUSE["LDOWN"])
                    self.state = self.DRAG
                    self._move(p1)
            elif st == self.DRAG:
                self._move(p1)
        else:                                              # two fingers: scroll
            c = ((p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2)
            if st != self.SCROLL:
                if st == self.DRAG:
                    _mouse(_MOUSE["LUP"])
                if st != self.LONG and self.cfg.scroll:
                    self._move((int(c[0]), int(c[1])))     # wheel goes to the window under the fingers
                    self.state, self.last_c, self.acc = self.SCROLL, c, [0.0, 0.0]
                else:
                    self.state = self.LONG if st == self.LONG else self.IDLE
                return
            sign = 1.0 if self.cfg.natural_scroll else -1.0
            self.acc[1] += sign * (c[1] - self.last_c[1]) * self.gain
            self.acc[0] += -sign * (c[0] - self.last_c[0]) * self.gain
            self.last_c = c
            for i, flag in ((1, _MOUSE["WHEEL"]), (0, _MOUSE["HWHEEL"])):
                if abs(self.acc[i]) >= 12:
                    d = int(self.acc[i]); self.acc[i] -= d
                    _mouse(flag, d)

    def tick(self):
        """call regularly: long-press detection needs a timer"""
        if self.state == self.PENDING and self.cfg.right_click and time.time() - self.t0 > self.cfg.long_press_ms / 1000:
            self._move(self.start)
            _mouse(_MOUSE["RDOWN"]); _mouse(_MOUSE["RUP"])
            self.state = self.LONG

    def release_all(self):
        if self.state == self.DRAG:
            _mouse(_MOUSE["LUP"])
        self.state = self.IDLE


def cursor_pos():
    pt = ctypes.wintypes.POINT()
    if not _user32.GetCursorPos(ctypes.byref(pt)):
        return None
    return pt.x, pt.y


def draw_cursor(canvas, scaler, mon, pos):
    if pos is None:
        return
    p = scaler.map_point(pos[0] - mon["left"], pos[1] - mon["top"])
    if p:
        poly = _ARROW + np.array(p, np.int32)
        cv2.fillPoly(canvas, [poly], (255, 255, 255), cv2.LINE_AA)
        cv2.polylines(canvas, [poly], True, (0, 0, 0), 1, cv2.LINE_AA)


# ----------------------------------------------------------------------------- networking
def local_ipv4s():
    ips = set()
    try:
        ips.update(socket.gethostbyname_ex(socket.gethostname())[2])
    except OSError:
        pass
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    return [ip for ip in ips if not ip.startswith("127.")]


def discover(timeout=2.0):
    """UDP broadcast; returns (ip, tcp_port) of the first board that answers, else None."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.settimeout(0.2)
    targets = {"255.255.255.255"}
    for ip in local_ipv4s():
        a = ip.split(".")
        targets.add(".".join(a[:3] + ["255"]))
    end = time.time() + timeout
    next_tx = 0.0
    while time.time() < end:
        if time.time() >= next_tx:
            for t in targets:
                try:
                    s.sendto(b"SCREENSTREAM?", (t, DISC_PORT))
                except OSError:
                    pass
            next_tx = time.time() + 0.5
        try:
            data, addr = s.recvfrom(128)
        except socket.timeout:
            continue
        except OSError:
            continue
        parts = data.decode(errors="ignore").split()
        if parts and parts[0] == "SCREENSTREAM":
            port = int(parts[3]) if len(parts) > 3 else 5000
            s.close()
            return addr[0], port
    s.close()
    return None


def connect(host, port):
    s = socket.create_connection((host, port), timeout=5)
    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 512 * 1024)
    return s


# ----------------------------------------------------------------------------- streaming
def default_config(**kw):
    cfg = SimpleNamespace(
        host=None, port=5000, monitor=None, fps=60.0, quality=80, subsampling="444", mode="fit", max_kb=300, depth=3,
        dxgi=True, touch=True, cursor=True, right_click=True, long_press_ms=550, scroll=True, natural_scroll=True,
        scroll_gain=2.2,
    )
    cfg.__dict__.update(kw)
    cfg.depth = max(1, min(3, cfg.depth))           # the board has 3 input buffers
    return cfg


def encode(img, quality, sampling, max_bytes):
    while True:
        params = [cv2.IMWRITE_JPEG_QUALITY, quality]
        if sampling is not None:
            params += [cv2.IMWRITE_JPEG_SAMPLING_FACTOR, sampling]
        ok, buf = cv2.imencode(".jpg", img, params)
        if not ok:
            raise RuntimeError("JPEG encode failed")
        if len(buf) <= max_bytes or quality <= 30:
            return buf.tobytes(), quality
        quality = max(30, quality - 10)


GRID = 16                                            # rows per band cell = JPEG MCU height the board needs
NCELLS = CANVAS_H // GRID


def changed_bands(canvas, prev):
    """Row ranges (y0, h), multiples of 16, that differ between canvas and prev. Nearby ranges are merged; when most of
    the screen changed it is a single band. Returns [] when nothing changed."""
    a = canvas[:PANEL_H].reshape(PANEL_H, -1).view(np.uint64)
    b = prev[:PANEL_H].reshape(PANEL_H, -1).view(np.uint64)
    rows = np.zeros(CANVAS_H, bool)
    rows[:PANEL_H] = (a != b).any(axis=1)
    cells = rows.reshape(NCELLS, GRID).any(axis=1)
    idx = np.flatnonzero(cells)
    if idx.size == 0:
        return []
    runs = []                                        # [first_cell, last_cell]
    for c in idx:
        if runs and c - runs[-1][1] <= 3:            # gap of <= 3 unchanged cells: not worth a second JPEG
            runs[-1][1] = c
        else:
            runs.append([c, c])
    while len(runs) > 3:                             # at most 3 JPEGs per update: merge across the smallest gap
        g = min(range(len(runs) - 1), key=lambda i: runs[i + 1][0] - runs[i][1])
        runs[g][1] = runs[g + 1][1]
        del runs[g + 1]
    if sum(r[1] - r[0] + 1 for r in runs) >= 0.7 * NCELLS:
        runs = [[runs[0][0], runs[-1][1]]]
    return [(r[0] * GRID, (r[1] - r[0] + 1) * GRID) for r in runs]


def stream(sock, cfg, cap, mon, log, stop, on_stats):
    scaler = Scaler(mon["width"], mon["height"], cfg.mode)
    touch = Touch(scaler, mon, cfg) if cfg.touch else None
    samp_444 = getattr(cv2, "IMWRITE_JPEG_SAMPLING_FACTOR_444", None)
    samp_420 = getattr(cv2, "IMWRITE_JPEG_SAMPLING_FACTOR_420", None)
    sampling = samp_444 if cfg.subsampling == "444" else samp_420
    max_bytes = min(cfg.max_kb * 1024, ESP_MAX_FRAME - 1024)
    period = 1.0 / cfg.fps
    inflight = 0
    bad_acks = 0
    rx = bytearray()
    prev = np.zeros_like(scaler.canvas)          # the board starts every session with black buffers
    last_cur = object()
    t_next = time.time()
    st = dict(t=time.time(), frames=0, bands=0, bytes=0, cap=0.0, enc=0.0, loops=0)

    def read_acks(timeout):
        nonlocal inflight, bad_acks, sampling
        r, _, _ = select.select([sock], [], [], timeout)
        if not r:
            return False
        data = sock.recv(512)
        if not data:
            raise ConnectionError("board closed the connection")
        rx.extend(data)
        while rx:
            b = rx[0]
            if b == ord("U"):                      # touch state: 'U' n x1 y1 x2 y2 (u16 LE)
                if len(rx) < 10:
                    break
                n = rx[1]
                p1 = (rx[2] | rx[3] << 8, rx[4] | rx[5] << 8)
                p2 = (rx[6] | rx[7] << 8, rx[8] | rx[9] << 8)
                del rx[:10]
                if touch:
                    touch.update(n, p1, p2)
                continue
            del rx[0]
            if b not in (ord("A"), ord("E")):
                continue
            inflight = max(0, inflight - 1)
            if b == ord("E"):
                bad_acks += 1
                if bad_acks == 3 and sampling == samp_444 and samp_420 is not None:
                    log("board rejected 4:4:4 JPEGs, falling back to 4:2:0")
                    sampling = samp_420
            else:
                bad_acks = 0
        return True

    def wait_slot():
        while inflight >= cfg.depth:
            if stop.is_set():
                raise InterruptedError
            if not read_acks(0.05):
                if time.time() - last_ack_wait[0] > 5.0:
                    raise TimeoutError("no acknowledgement from the board for 5 s")
            else:
                last_ack_wait[0] = time.time()
            if touch:
                touch.tick()

    last_ack_wait = [time.time()]
    try:
        while not stop.is_set():
            if inflight < cfg.depth:
                last_ack_wait[0] = time.time()
            while inflight and read_acks(0):         # also delivers touch events
                pass
            if touch:
                touch.tick()
            now = time.time()
            if now < t_next:
                time.sleep(min(t_next - now, 0.004))
                continue
            t_next = max(t_next + period, now - period)

            t0 = time.perf_counter()
            frame, changed = cap.grab()
            cur = cursor_pos() if cfg.cursor else None
            if not changed and cur == last_cur:
                time.sleep(0.002)                    # nothing happened on screen: stay idle
                continue
            last_cur = cur
            canvas = scaler.render(frame)
            if cfg.cursor:
                draw_cursor(canvas, scaler, mon, cur)
            bands = changed_bands(canvas, prev)
            t1 = time.perf_counter()
            st["loops"] += 1
            st["cap"] += t1 - t0
            if not bands:
                continue
            for y0, h in bands:
                wait_slot()
                t2 = time.perf_counter()
                jpg, _q = encode(canvas[y0:y0 + h], cfg.quality, sampling, max_bytes)
                st["enc"] += time.perf_counter() - t2
                sock.settimeout(5)
                sock.sendall(MAGIC + struct.pack("<IH", len(jpg), y0) + jpg)
                inflight += 1
                st["bands"] += 1
                st["bytes"] += len(jpg)
            np.copyto(prev, canvas)
            st["frames"] += 1
            dt = time.time() - st["t"]
            if dt >= 2.0:
                n = max(1, st["bands"])
                stats = dict(fps=st["frames"] / dt, kbps=st["bytes"] / 1024 / dt, avg_kb=st["bytes"] / 1024 / n,
                             cap_ms=st["cap"] / max(1, st["loops"]) * 1000, enc_ms=st["enc"] / n * 1000,
                             bands=st["bands"] / max(1, st["frames"]))
                log(f"{stats['fps']:5.1f} fps  {stats['kbps']:7.0f} KB/s  avg JPEG {stats['avg_kb']:5.1f} KB  "
                    f"{stats['bands']:.1f} band/frame  capture+scale {stats['cap_ms']:4.1f} ms  encode {stats['enc_ms']:4.1f} ms")
                if on_stats:
                    on_stats(stats)
                st.update(t=time.time(), frames=0, bands=0, bytes=0, cap=0.0, enc=0.0, loops=0)
    finally:
        if touch:
            touch.release_all()


def run(cfg, stop, log=print, on_stats=None, on_state=None):
    """Capture + stream until `stop` (a threading.Event) is set; reconnects by itself. Safe to call from a thread."""
    state = on_state or (lambda s: None)
    try:
        _user32.SetProcessDPIAware()                 # physical pixel coordinates (cursor overlay, touch -> mouse)
    except Exception:
        cfg.cursor = False
    with new_grabber() as sct:
        mon_idx = cfg.monitor if cfg.monitor is not None else default_monitor(sct)
        if not 0 <= mon_idx < len(sct.monitors):
            log(f"no monitor {mon_idx}")
            return
        m = sct.monitors[mon_idx]
        log(f"capturing monitor {mon_idx}: {m['width']}x{m['height']} at ({m['left']},{m['top']}) -> {PANEL_W}x{PANEL_H} ({cfg.mode})")
        cap = make_capturer(sct, m, cfg.dxgi)
        log(f"capture backend: {cap.name}")
        while not stop.is_set():
            host, port = cfg.host, cfg.port
            if not host:
                state("searching")
                log("searching for the board (UDP broadcast) ...")
                found = discover()
                if not found:
                    log("  no answer - is the board on this network? retrying (or pass --host <ip>)")
                    stop.wait(1)
                    continue
                host, port = found
            try:
                state("connecting")
                log(f"connecting to {host}:{port} ...")
                sock = connect(host, port)
                state("streaming")
                log("connected - streaming")
                stream(sock, cfg, cap, m, log, stop, on_stats)
            except InterruptedError:
                pass
            except (OSError, ConnectionError, TimeoutError) as e:
                state("reconnecting")
                log(f"connection lost: {e}; reconnecting in 2 s")
                stop.wait(2)
            finally:
                try:
                    sock.close()
                except Exception:
                    pass
                sock = None
        cap.close()
        state("stopped")
        log("stopped")


def main():
    ap = argparse.ArgumentParser(description="Stream a monitor to the ESP32-S31 HMI screen")
    ap.add_argument("--host", help="board IP (default: auto-discover on the LAN)")
    ap.add_argument("--port", type=int, default=5000)
    ap.add_argument("--monitor", type=int, help="monitor index from --list (default: first secondary monitor)")
    ap.add_argument("--list", action="store_true", help="list monitors and exit")
    ap.add_argument("--fps", type=float, default=60, help="max updates per second (default 60)")
    ap.add_argument("--quality", type=int, default=80, help="JPEG quality 30-95 (default 80)")
    ap.add_argument("--subsampling", choices=["444", "420"], default="444", help="chroma subsampling; 444 keeps text sharp")
    ap.add_argument("--mode", choices=["fit", "fill", "stretch"], default="fit",
                    help="fit = keep aspect ratio with black bars, fill = crop to cover, stretch = distort to fill")
    ap.add_argument("--max-kb", type=int, default=300, help="quality is lowered automatically above this JPEG size")
    ap.add_argument("--depth", type=int, default=3, help="JPEGs in flight, 1-3 (default 3)")
    ap.add_argument("--no-dxgi", dest="dxgi", action="store_false", help="use the slower GDI capture (mss) instead of DXGI")
    ap.add_argument("--no-touch", dest="touch", action="store_false", help="ignore touch input from the board")
    ap.add_argument("--no-right-click", dest="right_click", action="store_false", help="disable long-press = right click")
    ap.add_argument("--no-scroll", dest="scroll", action="store_false", help="disable two-finger scroll")
    ap.add_argument("--reverse-scroll", dest="natural_scroll", action="store_false", help="scroll direction like a mouse wheel")
    ap.add_argument("--scroll-gain", type=float, default=2.2, help="scroll speed (default 2.2)")
    ap.add_argument("--long-press-ms", type=int, default=550)
    ap.add_argument("--no-cursor", dest="cursor", action="store_false", help="do not draw the mouse cursor")
    args = ap.parse_args()
    sys.stdout.reconfigure(line_buffering=True)
    if args.list:
        with new_grabber() as sct:
            print("monitors:")
            list_monitors(sct)
        return
    cfg = default_config(**{k: v for k, v in vars(args).items() if k != "list"})
    stop = threading.Event()
    t = threading.Thread(target=run, args=(cfg, stop), daemon=True)
    t.start()
    try:
        while t.is_alive():
            t.join(0.2)
    except KeyboardInterrupt:
        stop.set()
        t.join(3)


if __name__ == "__main__":
    main()
