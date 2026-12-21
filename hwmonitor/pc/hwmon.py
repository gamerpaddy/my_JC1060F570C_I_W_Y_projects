#!/usr/bin/env python3
"""
PC side of the ESP32-S31 hardware monitor: collects CPU / GPU / RAM / disk / network / USB data and sends it to the
board over Ethernet or Wi-Fi.

    python hwmon.py                        # auto-discover the board
    python hwmon.py --host 192.168.178.50
    python hwmon.py --dump                 # print one message and exit (no board needed)

Protocol: see the header of ../main/net.c (framing) and ../main/data.c (records).

CPU temperature / power: install the reader in ../cputemp (PawnIO), or run HWiNFO64 with "Shared Memory
Support" enabled.
"""
import argparse
import collections
import ctypes
import json
import math
import os
import select
import platform
import socket
import struct
import subprocess
import sys
import threading
import time
from ctypes import wintypes

import psutil

try:
    import win32api
    import win32pdh
    import winreg
except ImportError:
    sys.exit("missing dependency: pip install pywin32 psutil")

DISC_PORT = 5006
DEFAULT_TCP_PORT = 5005
MAGIC = b"HWM1"
NO_WINDOW = 0x08000000 if os.name == "nt" else 0
DATA_DIR = os.path.join(os.environ.get("APPDATA", os.path.expanduser("~")), "ESP32S31HwMon")
USB_LOG = os.path.join(DATA_DIR, "usb_events.json")
RATE = 40               # updates per second (the panel refreshes at just under 40 Hz)
SMOOTH_S = 0.2          # time constant of the smoothing of loads and rates


def clean(s, limit=60):
    """one protocol field: no separators / control characters, bounded length"""
    s = " ".join(str(s).replace("\t", " ").split())
    return s[:limit]


def reg_value(path, name, default=""):
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, path) as k:
            return winreg.QueryValueEx(k, name)[0]
    except OSError:
        return default


# ----------------------------------------------------------------------------- performance counters
class Pdh:
    """Windows performance counters, by their English names so localised Windows works too."""

    def __init__(self):
        self.q = win32pdh.OpenQuery()
        self.c = {}
        for key, path in (("util", r"\Processor Information(*)\% Processor Utility"),
                          ("perf", r"\Processor Information(_Total)\% Processor Performance"),
                          ("idle", r"\PhysicalDisk(*)\% Idle Time"),
                          ("rd", r"\PhysicalDisk(*)\Disk Read Bytes/sec"),
                          ("wr", r"\PhysicalDisk(*)\Disk Write Bytes/sec")):
            try:
                self.c[key] = win32pdh.AddEnglishCounter(self.q, path)
            except Exception:
                pass
        self.collect()

    def collect(self):
        try:
            win32pdh.CollectQueryData(self.q)
        except Exception:
            pass

    def array(self, key):
        try:
            return win32pdh.GetFormattedCounterArray(self.c[key], win32pdh.PDH_FMT_DOUBLE)
        except Exception:
            return {}

    def value(self, key):
        try:
            return win32pdh.GetFormattedCounterValue(self.c[key], win32pdh.PDH_FMT_DOUBLE | 0x8000)[1]  # NOCAP100
        except Exception:
            return None


# ----------------------------------------------------------------------------- GPU
class _Util(ctypes.Structure):
    _fields_ = [("gpu", ctypes.c_uint), ("mem", ctypes.c_uint)]


class _Mem(ctypes.Structure):
    _fields_ = [("total", ctypes.c_ulonglong), ("free", ctypes.c_ulonglong), ("used", ctypes.c_ulonglong)]


class Gpu:
    """first NVIDIA GPU, read straight from the driver's nvml.dll"""

    def __init__(self):
        self.n = None
        self.name = self.driver = ""
        try:
            n = ctypes.WinDLL("nvml.dll")
            if n.nvmlInit_v2():
                return
            self.h = ctypes.c_void_p()
            if n.nvmlDeviceGetHandleByIndex_v2(0, ctypes.byref(self.h)):
                return
        except OSError:
            return                                              # no NVIDIA driver on this PC
        self.n = n
        buf = ctypes.create_string_buffer(96)
        if not n.nvmlDeviceGetName(self.h, buf, 96):
            self.name = buf.value.decode("utf-8", "replace")
        if not n.nvmlSystemGetDriverVersion(buf, 80):
            self.driver = buf.value.decode("ascii", "replace")

    def _uint(self, fn, *args):
        v = ctypes.c_uint()
        return v.value if not getattr(self.n, fn)(self.h, *args, ctypes.byref(v)) else -1

    def get(self):
        if not self.n:
            return None
        u, m, v, period = _Util(), _Mem(), ctypes.c_uint(), ctypes.c_uint()
        if self.n.nvmlDeviceGetUtilizationRates(self.h, ctypes.byref(u)):
            return None
        self.n.nvmlDeviceGetMemoryInfo(self.h, ctypes.byref(m))
        power, limit = self._uint("nvmlDeviceGetPowerUsage"), self._uint("nvmlDeviceGetEnforcedPowerLimit")
        enc = v.value if not self.n.nvmlDeviceGetEncoderUtilization(self.h, ctypes.byref(v), ctypes.byref(period)) else 0
        dec = v.value if not self.n.nvmlDeviceGetDecoderUtilization(self.h, ctypes.byref(v), ctypes.byref(period)) else 0
        return dict(load=u.gpu, temp=self._uint("nvmlDeviceGetTemperature", 0), power=power / 1000, plimit=limit / 1000,
                    mem=m.used / (1 << 20), memtot=m.total / (1 << 20), clk=self._uint("nvmlDeviceGetClockInfo", 0),
                    mclk=self._uint("nvmlDeviceGetClockInfo", 2), fan=self._uint("nvmlDeviceGetFanSpeed"),
                    enc=enc, dec=dec)


# ----------------------------------------------------------------------------- cheap Windows calls
class _MemStatus(ctypes.Structure):
    _fields_ = [("length", wintypes.DWORD), ("load", wintypes.DWORD)] + [
        (n, ctypes.c_ulonglong) for n in ("total", "avail", "total_page", "avail_page", "total_virt", "avail_virt", "ext")]


def ram_bytes():
    m = _MemStatus()
    m.length = ctypes.sizeof(m)
    ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(m))
    return m.total - m.avail, m.total


class _PerfInfo(ctypes.Structure):
    _fields_ = [("cb", wintypes.DWORD)] + [(n, ctypes.c_size_t) for n in (
        "commit", "commit_limit", "commit_peak", "phys", "phys_avail", "cache", "kernel", "kpaged", "knonpaged",
        "page")] + [("handles", wintypes.DWORD), ("processes", wintypes.DWORD), ("threads", wintypes.DWORD)]


def process_thread_count():
    p = _PerfInfo()
    p.cb = ctypes.sizeof(p)
    ctypes.windll.psapi.GetPerformanceInfo(ctypes.byref(p), p.cb)
    return p.processes, p.threads


_iphlp = ctypes.WinDLL("iphlpapi")
_iphlp.FreeMibTable.argtypes = [ctypes.c_void_p]
_IFROW = 1352                                                    # sizeof(MIB_IF_ROW2)


def interface_indexes():
    """{friendly adapter name: interface index}"""
    table = ctypes.c_void_p()
    out = {}
    if _iphlp.GetIfTable2(ctypes.byref(table)):
        return out
    for i in range(ctypes.c_ulong.from_address(table.value).value):
        row = ctypes.string_at(table.value + 8 + i * _IFROW, 542)
        out[row[28:].decode("utf-16le", "replace").split("\0")[0]] = struct.unpack_from("<I", row, 8)[0]
    _iphlp.FreeMibTable(table)
    return out


def interface_bytes(index):
    """(received, sent) of one adapter; psutil.net_io_counters() takes 8 ms here, this takes 0.04"""
    row = ctypes.create_string_buffer(_IFROW)
    struct.pack_into("<I", row, 8, index)
    if _iphlp.GetIfEntry2(row):
        return 0, 0
    return struct.unpack_from("<Q", row, 1208)[0], struct.unpack_from("<Q", row, 1280)[0]


# ----------------------------------------------------------------------------- CPU temperature: our reader (../cputemp)
def reader_sensors():
    """(package temperature in C, package power in W) from the hwmoncpu task, -1 where it has nothing fresh."""
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    k32.OpenFileMappingW.restype = wintypes.HANDLE
    k32.OpenFileMappingW.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.LPCWSTR]
    k32.MapViewOfFile.restype = ctypes.c_void_p
    k32.MapViewOfFile.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.DWORD, wintypes.DWORD, ctypes.c_size_t]
    k32.UnmapViewOfFile.argtypes = [ctypes.c_void_p]
    k32.CloseHandle.argtypes = [wintypes.HANDLE]
    k32.GetTickCount64.restype = ctypes.c_uint64
    h = k32.OpenFileMappingW(4, False, "Global\\HwmonCpu")                  # FILE_MAP_READ
    if not h:
        return -1.0, -1.0
    view = k32.MapViewOfFile(h, 4, 0, 0, 24)
    data = ctypes.string_at(view, 24) if view else b""
    if view:
        k32.UnmapViewOfFile(view)
    k32.CloseHandle(h)
    if not data:
        return -1.0, -1.0
    magic, version, temp, power, tick = struct.unpack("<IIffQ", data)
    if magic != 0x544D5748 or version != 1 or k32.GetTickCount64() - tick > 5000:
        return -1.0, -1.0
    return (temp if 0 < temp < 150 else -1.0), (power if 0 < power < 2000 else -1.0)


def cpu_temp_power():
    """(temperature, package power) from our reader, else from HWiNFO; -1 if neither is running."""
    temp, power = reader_sensors()
    if temp < 0 or power < 0:
        hw_temp, hw_power = hwinfo_sensors()
        temp, power = temp if temp >= 0 else hw_temp, power if power >= 0 else hw_power
    return temp, power


# ----------------------------------------------------------------------------- HWiNFO shared memory (optional)
def hwinfo_sensors():
    """(cpu_temp_C, cpu_package_power_W), -1 where HWiNFO does not provide it (not running / sharing disabled)."""
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    k32.OpenFileMappingW.restype = wintypes.HANDLE
    k32.OpenFileMappingW.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.LPCWSTR]
    k32.MapViewOfFile.restype = ctypes.c_void_p
    k32.MapViewOfFile.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.DWORD, wintypes.DWORD, ctypes.c_size_t]
    k32.UnmapViewOfFile.argtypes = [ctypes.c_void_p]
    k32.CloseHandle.argtypes = [wintypes.HANDLE]
    temp, power = -1.0, -1.0
    h = k32.OpenFileMappingW(4, False, "Global\\HWiNFO_SENS_SM2")          # FILE_MAP_READ
    if not h:
        return temp, power
    view = k32.MapViewOfFile(h, 4, 0, 0, 0)
    try:
        if view:
            sig, _ver, _rev = struct.unpack("<III", ctypes.string_at(view, 12))
            poll, _so, _ss, _sn, off, size, count = struct.unpack("<qIIIIII", ctypes.string_at(view + 12, 32))
            if sig == 0x53695748 and time.time() - poll < 30 and size >= 316 and count < 5000:
                for i in range(count):
                    e = ctypes.string_at(view + off + i * size, 316)
                    kind = struct.unpack_from("<I", e)[0]
                    label = e[12:140].split(b"\0")[0].decode("latin-1", "replace")
                    value = struct.unpack_from("<d", e, 284)[0]
                    if kind == 1 and label in ("CPU Package", "CPU (Tctl/Tdie)") and temp < 0:
                        temp = value
                    elif kind == 5 and label in ("CPU Package Power", "CPU PPT") and power < 0:
                        power = value
    finally:
        if view:
            k32.UnmapViewOfFile(view)
        k32.CloseHandle(h)
    return temp, power


# ----------------------------------------------------------------------------- USB (SetupAPI)
class GUID(ctypes.Structure):
    _fields_ = [("d1", wintypes.DWORD), ("d2", wintypes.WORD), ("d3", wintypes.WORD), ("d4", ctypes.c_ubyte * 8)]

    @classmethod
    def parse(cls, s):
        import uuid
        return cls.from_buffer_copy(uuid.UUID(s).bytes_le)


class SP_DEVINFO_DATA(ctypes.Structure):
    _fields_ = [("cbSize", wintypes.DWORD), ("ClassGuid", GUID), ("DevInst", wintypes.DWORD), ("Reserved", ctypes.c_void_p)]


class DEVPROPKEY(ctypes.Structure):
    _fields_ = [("fmtid", GUID), ("pid", wintypes.ULONG)]


def _key(guid, pid):
    return DEVPROPKEY(GUID.parse(guid), pid)


_DEV = "a45c254e-df1c-4efd-8020-67d146a850e0"
K_DESC = _key(_DEV, 2)
K_CLASS = _key(_DEV, 9)
K_FRIENDLY = _key(_DEV, 14)
K_BUSDESC = _key("540b947e-8b40-45bc-a8a2-6a0b894cbda2", 4)
K_ARRIVAL = _key("83da6326-97a6-4088-9453-a1923f573b29", 102)
K_REMOVAL = _key("83da6326-97a6-4088-9453-a1923f573b29", 103)

_setup = ctypes.WinDLL("setupapi", use_last_error=True)
_setup.SetupDiGetClassDevsW.restype = ctypes.c_void_p
_setup.SetupDiGetClassDevsW.argtypes = [ctypes.c_void_p, wintypes.LPCWSTR, wintypes.HWND, wintypes.DWORD]
_setup.SetupDiEnumDeviceInfo.argtypes = [ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(SP_DEVINFO_DATA)]
_setup.SetupDiGetDeviceInstanceIdW.argtypes = [ctypes.c_void_p, ctypes.POINTER(SP_DEVINFO_DATA), wintypes.LPWSTR,
                                               wintypes.DWORD, ctypes.c_void_p]
_setup.SetupDiGetDevicePropertyW.argtypes = [ctypes.c_void_p, ctypes.POINTER(SP_DEVINFO_DATA), ctypes.POINTER(DEVPROPKEY),
                                             ctypes.POINTER(wintypes.ULONG), ctypes.c_void_p, wintypes.DWORD,
                                             ctypes.c_void_p, wintypes.DWORD]
_setup.SetupDiDestroyDeviceInfoList.argtypes = [ctypes.c_void_p]


def _prop(h, info, key):
    buf = ctypes.create_string_buffer(1024)
    typ = wintypes.ULONG()
    if not _setup.SetupDiGetDevicePropertyW(h, ctypes.byref(info), ctypes.byref(key), ctypes.byref(typ), buf,
                                            len(buf), None, 0):
        return None
    if typ.value == 0x12:                                       # DEVPROP_TYPE_STRING
        return ctypes.wstring_at(buf)
    if typ.value == 0x10:                                       # DEVPROP_TYPE_FILETIME
        ft = struct.unpack_from("<Q", buf.raw)[0]
        return ft / 1e7 - 11644473600
    return None


def usb_devices(present_only):
    """{instance_id: {name, cls, ids, arrival, removal}} for USB devices (no root hubs / composite interfaces)."""
    h = _setup.SetupDiGetClassDevsW(None, "USB", None, 0x4 | (0x2 if present_only else 0))
    out = {}
    if h is None or h == ctypes.c_void_p(-1).value:
        return out
    info = SP_DEVINFO_DATA()
    info.cbSize = ctypes.sizeof(info)
    i = 0
    iid_buf = ctypes.create_unicode_buffer(512)
    while _setup.SetupDiEnumDeviceInfo(h, i, ctypes.byref(info)):
        i += 1
        if not _setup.SetupDiGetDeviceInstanceIdW(h, ctypes.byref(info), iid_buf, 512, None):
            continue
        iid = iid_buf.value
        up = iid.upper()
        if "ROOT_HUB" in up or "&MI_" in up:
            continue
        parts = up.split("\\")
        ids = ""
        if len(parts) > 1 and parts[1].startswith("VID_"):
            seg = dict(x.split("_", 1) for x in parts[1].split("&") if "_" in x)
            ids = f"{seg.get('VID', '????')}:{seg.get('PID', '????')}"
        desc = _prop(h, info, K_DESC) or ""
        name = _prop(h, info, K_BUSDESC) or _prop(h, info, K_FRIENDLY) or desc or "USB device"
        cls = _prop(h, info, K_CLASS) or ""
        out[iid] = dict(name=name.strip() or desc, cls=cls, ids=ids, desc=desc,
                        arrival=None if present_only else _prop(h, info, K_ARRIVAL),
                        removal=None if present_only else _prop(h, info, K_REMOVAL))
    _setup.SetupDiDestroyDeviceInfoList(h)
    return out


USB_KIND = {"HIDClass": "Input", "DiskDrive": "Storage", "USB": "USB", "Ports": "Serial", "MEDIA": "Audio",
            "Image": "Camera", "Camera": "Camera", "Bluetooth": "Bluetooth", "Net": "Network", "WPD": "Portable",
            "libusbK devices": "libusb", "Universal Serial Bus devices": "WinUSB", "USBDevice": "WinUSB"}


def usb_kind(d):
    if "hub" in d["desc"].lower() or "hub" in d["name"].lower():
        return "Hub"
    if "mass storage" in d["desc"].lower() or "massenspeicher" in d["desc"].lower() or "attached scsi" in d["desc"].lower():
        return "Storage"
    if "composite" in d["desc"].lower() or "verbund" in d["desc"].lower():
        return "Composite"
    cls = d["cls"]
    if "audio" in cls.lower() or "ssl" in cls.lower():          # vendor audio drivers use their own class names
        return "Audio"
    return USB_KIND.get(cls, cls if 0 < len(cls) <= 12 else "Device")


class UsbWatch:
    """Keeps the list of connected USB devices and a history of plug / unplug events."""

    def __init__(self):
        self.lock = threading.Lock()
        self.events = []                # dicts: id, t, kind 'c'|'d', iid, name, ids, live
        self.next_id = 1
        self._load()
        now = usb_devices(present_only=True)
        self.present = now
        self._seed_from_windows()

    def _load(self):
        try:
            with open(USB_LOG, encoding="utf-8") as f:
                for e in json.load(f):
                    self._add(e["t"], e["kind"], e["iid"], e["name"], e["ids"], live=False)
        except (OSError, ValueError, KeyError, TypeError):
            pass

    def _seed_from_windows(self):
        """Windows remembers each device's last arrival / removal, so there is history even on the first run."""
        boot = psutil.boot_time()
        for iid, d in usb_devices(present_only=False).items():
            if iid in self.present:
                t = d["arrival"]
                if t and t > boot + 180:                        # not just "was plugged in at boot"
                    self._add(t, "c", iid, d["name"], d["ids"], live=False)
            elif d["removal"]:
                self._add(d["removal"], "d", iid, d["name"], d["ids"], live=False)
        self.events.sort(key=lambda e: e["t"])
        for i, e in enumerate(self.events):
            e["id"] = i + 1
        self.next_id = len(self.events) + 1

    def _add(self, t, kind, iid, name, ids, live):
        for e in self.events:
            if e["iid"] == iid and e["kind"] == kind and abs(e["t"] - t) < 10:
                return
        self.events.append(dict(id=self.next_id, t=t, kind=kind, iid=iid, name=name, ids=ids, live=live))
        self.next_id += 1

    def poll(self):
        """True when something was plugged or unplugged since the last call"""
        now = usb_devices(present_only=True)
        added = [i for i in now if i not in self.present]
        gone = [i for i in self.present if i not in now]
        if not added and not gone:
            return False
        with self.lock:
            t = time.time()
            for iid in gone:
                d = self.present[iid]
                self._add(t, "d", iid, d["name"], d["ids"], live=True)
            for iid in added:
                d = now[iid]
                self._add(t, "c", iid, d["name"], d["ids"], live=True)
            self.events.sort(key=lambda e: e["t"])
            del self.events[:-200]
            self.present = now
            self._save()
        return True

    def _save(self):
        try:
            os.makedirs(DATA_DIR, exist_ok=True)
            with open(USB_LOG, "w", encoding="utf-8") as f:
                json.dump([{k: e[k] for k in ("t", "kind", "iid", "name", "ids")} for e in self.events], f)
        except OSError:
            pass


# ----------------------------------------------------------------------------- collector
def fmt_when(t):
    lt, now = time.localtime(t), time.localtime()
    if lt[:3] == now[:3]:
        return time.strftime("%H:%M:%S", lt)
    return time.strftime("%d.%m. %H:%M", lt)


def line(*f):
    return "\t".join(clean(x, 200) for x in f) + "\n"


class Collector:
    """
    fast(): the live values, sampled for every frame (about a millisecond).
    slow_block: names, lists and other things that rarely change, rebuilt once a second by a background thread.
    """

    def __init__(self):
        self.pdh = Pdh()
        self.gpu = Gpu()
        self.usb = UsbWatch()
        self.boot = psutil.boot_time()
        cv = r"SOFTWARE\Microsoft\Windows NT\CurrentVersion"
        build = int(reg_value(cv, "CurrentBuildNumber", "0") or 0)
        product = reg_value(cv, "ProductName", platform.system())
        if build >= 22000:
            product = product.replace("Windows 10", "Windows 11")
        self.os_name = f"{product} {reg_value(cv, 'DisplayVersion')} (build {build})"
        cpu = r"HARDWARE\DESCRIPTION\System\CentralProcessor\0"
        self.cpu_name = reg_value(cpu, "ProcessorNameString", platform.processor()).strip()
        self.base_mhz = reg_value(cpu, "~MHz", 0)
        bios = r"HARDWARE\DESCRIPTION\System\BIOS"
        self.board = f"{reg_value(bios, 'BaseBoardManufacturer')} {reg_value(bios, 'BaseBoardProduct')}".strip()
        self.bios = f"{reg_value(bios, 'BIOSVersion')} {reg_value(bios, 'BIOSReleaseDate')}".strip()
        self.cores = psutil.cpu_count(logical=False) or 0
        self.threads = psutil.cpu_count() or 0
        self.disks = {}                 # disk number -> (model, media type, bus, health, size bytes)
        self.disk_letters = {}          # disk number -> "C: D:"
        self.procs_top = []
        self.local_ip = ""              # address of the interface that reaches the board
        self.nics = []                  # [(name, interface index)] in the order of the N records
        self.net_prev = {}
        self.smooth = {}
        self.cpu_sensors = (-1.0, -1.0)
        self.swap = (0, 0)
        self.t_prev = time.perf_counter()
        self.slow_block = ""
        self.slow_seq = 0
        self.stop = threading.Event()
        psutil.cpu_percent(percpu=True)
        self._build_slow()
        threading.Thread(target=self._slow, daemon=True).start()
        threading.Thread(target=self._procs, daemon=True).start()

    def close(self):
        self.stop.set()

    # ---- background ----
    def _slow(self):
        next_build = 0.0
        last_disks = 0.0
        while not self.stop.is_set():
            try:
                if time.time() - last_disks > 60:
                    last_disks = time.time()
                    threading.Thread(target=self._query_disks, daemon=True).start()
                if self.usb.poll() or time.time() >= next_build:
                    next_build = time.time() + 1.0
                    self._build_slow()
            except Exception as e:                              # one bad reading must not end the updates
                print("collector:", e, file=sys.stderr)
            self.stop.wait(0.25)

    def _procs(self):
        while not self.stop.is_set():
            try:
                self._query_procs()
            except Exception:
                pass
            self.stop.wait(2.5)

    def _query_disks(self):
        cmd = ("Get-PhysicalDisk | ForEach-Object { '{0}|{1}|{2}|{3}|{4}|{5}' -f $_.DeviceId,$_.FriendlyName,"
               "$_.MediaType,$_.BusType,$_.HealthStatus,$_.Size }")
        try:
            out = subprocess.run(["powershell", "-NoProfile", "-NonInteractive", "-Command", cmd], capture_output=True,
                                 text=True, timeout=30, creationflags=NO_WINDOW).stdout
        except (OSError, subprocess.TimeoutExpired):
            return
        d = {}
        for row in out.splitlines():
            p = row.strip().split("|")
            if len(p) == 6 and p[0].isdigit() and "Virtual" not in p[1]:
                d[int(p[0])] = (p[1], p[2], p[3], p[4], int(p[5] or 0))
        if d:
            self.disks = d

    def _query_procs(self):
        agg = collections.defaultdict(lambda: [0.0, 0, 0])      # name -> cpu %, rss, instances
        for p in psutil.process_iter(["pid", "name", "cpu_percent", "memory_info"]):
            i = p.info
            if i["pid"] == 0:
                continue
            name = i["name"] or "?"
            if name.lower().endswith(".exe"):
                name = name[:-4]
            a = agg[name]
            a[0] += (i["cpu_percent"] or 0.0) / max(self.threads, 1)
            a[1] += i["memory_info"].rss if i["memory_info"] else 0
            a[2] += 1
        by_cpu = sorted(agg.items(), key=lambda kv: -kv[1][0])[:8]
        by_mem = sorted(agg.items(), key=lambda kv: -kv[1][1])[:8]
        self.procs_top = [("c", n, v) for n, v in by_cpu] + [("m", n, v) for n, v in by_mem]

    def _build_slow(self):
        out = [line("F")]
        add = lambda *f: out.append(line(*f))
        battery = psutil.sensors_battery()
        nproc, nthread = process_thread_count()
        add("H", clean(socket.gethostname(), 32), self.os_name, int(time.time() - self.boot), nproc, nthread,
            time.strftime("%H:%M"), time.strftime("%d.%m.%Y"), battery.percent if battery else -1)
        add("S", self.cpu_name, self.board, self.gpu.name, self.gpu.driver, self.bios)
        self.cpu_sensors = cpu_temp_power()
        sw = psutil.swap_memory()
        self.swap = (sw.used >> 20, sw.total >> 20)

        for part in psutil.disk_partitions(all=False):
            if "cdrom" in part.opts or not part.fstype:
                continue
            try:
                u = psutil.disk_usage(part.mountpoint)
                label = win32api.GetVolumeInformation(part.mountpoint)[0]
            except Exception:
                continue
            add("D", part.device[:2], label, f"{u.used / 1e9:.1f}", f"{u.total / 1e9:.1f}",
                1 if "removable" in part.opts else 0)

        for num, (model, media, bus, health, size) in sorted(self.disks.items()):
            add("P", num, model, f"{bus} {media}".replace("Unspecified", "").strip(), health, f"{size / 1e9:.0f}",
                self.disk_letters.get(num, ""))

        index = interface_indexes()
        stats, addrs = psutil.net_if_stats(), psutil.net_if_addrs()
        nics = []
        for name, st in stats.items():
            if not st.isup or name not in index or name.startswith("vEthernet"):    # Hyper-V / WSL virtual switches
                continue
            ips = [a.address for a in addrs.get(name, []) if a.family == socket.AF_INET]
            ip = self.local_ip if self.local_ip in ips else ips[0] if ips else ""
            if not ip or ip.startswith("127.") or ip.startswith("169.254."):
                continue
            nics.append((ip == self.local_ip, sum(interface_bytes(index[name])), name, ip, st.speed, index[name]))
        nics.sort(reverse=True)
        for _, _, name, ip, speed, _ in nics[:5]:
            add("N", name, ip, speed)
        self.nics = [(n[2], n[5]) for n in nics[:5]]

        for i, dev in enumerate(self._monitors()):
            add("V", i + 1, *dev)
        for kind, name, v in list(self.procs_top):
            add("T", kind, clean(name, 32), f"{v[0]:.1f}", v[1] >> 20, v[2])

        with self.usb.lock:
            devs = sorted(self.usb.present.values(), key=lambda d: (usb_kind(d) == "Hub", d["name"].lower()))
            events = self.usb.events[-60:]
        for d in devs[:40]:
            add("U", clean(d["name"], 46), usb_kind(d), d["ids"])
        for e in reversed(events):
            add("E", e["kind"], e["id"], fmt_when(e["t"]), clean(e["name"], 46), e["ids"], 1 if e["live"] else 0)
        self.slow_block = "".join(out)
        self.slow_seq += 1

    def _monitors(self):
        out = []
        try:
            for mon, _, _ in win32api.EnumDisplayMonitors():
                dev = win32api.GetMonitorInfo(mon)["Device"]
                mode = win32api.EnumDisplaySettings(dev, -1)        # ENUM_CURRENT_SETTINGS
                out.append((f"{mode.PelsWidth}x{mode.PelsHeight}", mode.DisplayFrequency))
        except Exception:
            pass
        return out

    # ---- every frame ----
    def fast(self):
        out = []
        add = lambda *f: out.append("\t".join(map(str, f)) + "\n")
        self.pdh.collect()
        now = time.perf_counter()
        dt = max(now - self.t_prev, 0.001)
        self.t_prev = now
        alpha = 1 - math.exp(-dt / SMOOTH_S)

        def ema(key, value):
            """light smoothing: 30 ms samples of Windows' counters are very jumpy"""
            old = self.smooth.get(key)
            self.smooth[key] = value = value if old is None else old + alpha * (value - old)
            return value

        util = self.pdh.array("util")
        cores = []
        for k, v in util.items():
            grp, _, n = k.partition(",")
            if n.isdigit():
                cores.append((int(grp), int(n), ema(k, min(max(v, 0.0), 100.0))))
        per = [v for _, _, v in sorted(cores)] or psutil.cpu_percent(percpu=True)
        total = sum(per) / max(len(per), 1)
        perf = self.pdh.value("perf")
        mhz = self.base_mhz * perf / 100 if perf else self.base_mhz
        temp, power = self.cpu_sensors
        add("C", f"{min(total, 100):.1f}", f"{ema('mhz', mhz):.0f}", self.base_mhz, self.cores, self.threads,
            f"{temp:.0f}", f"{power:.0f}")
        add("K", ",".join(f"{v:.0f}" for v in per[:64]))

        g = self.gpu.get()
        if g:
            add("G", f"{ema('gpu', g['load']):.1f}", *(f"{g[k]:.0f}" for k in (
                "temp", "power", "plimit", "mem", "memtot", "clk", "mclk", "fan", "enc", "dec")))

        used, total_ram = ram_bytes()
        add("M", used >> 20, total_ram >> 20, *self.swap)

        idle, rd, wr = self.pdh.array("idle"), self.pdh.array("rd"), self.pdh.array("wr")
        for inst in idle:
            num, _, letters = inst.partition(" ")
            if not num.isdigit():
                continue
            self.disk_letters[int(num)] = letters.strip()
            add("r", num, f"{ema('r' + num, rd.get(inst, 0)):.0f}", f"{ema('w' + num, wr.get(inst, 0)):.0f}",
                f"{ema('a' + num, min(max(100 - idle[inst], 0), 100)):.0f}")

        for i, (name, idx) in enumerate(self.nics):
            recv, sent = interface_bytes(idx)
            prev = self.net_prev.get(idx, (recv, sent))
            self.net_prev[idx] = (recv, sent)
            add("n", i, f"{ema('u%d' % idx, max(sent - prev[1], 0) / dt):.0f}",
                f"{ema('d%d' % idx, max(recv - prev[0], 0) / dt):.0f}")
        return "".join(out)


# ----------------------------------------------------------------------------- network
def broadcast_addresses():
    out = {"255.255.255.255"}
    for name, lst in psutil.net_if_addrs().items():
        for a in lst:
            if a.family == socket.AF_INET and a.netmask and not a.address.startswith("127."):
                ip = struct.unpack(">I", socket.inet_aton(a.address))[0]
                mask = struct.unpack(">I", socket.inet_aton(a.netmask))[0]
                out.add((a.address, socket.inet_ntoa(struct.pack(">I", ip | (~mask & 0xFFFFFFFF)))))
    return out


def discover(timeout=1.5):
    """[(ip, port)] candidates, the board's Ethernet address first"""
    socks = []
    for entry in broadcast_addresses():
        local, bcast = entry if isinstance(entry, tuple) else ("", entry)
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            s.bind((local, 0))
            s.sendto(b"HWMON?", (bcast, DISC_PORT))
            s.setblocking(False)
            socks.append(s)
        except OSError:
            pass
    found = []
    end = time.time() + timeout
    while socks and time.time() < end:
        for s in socks:
            try:
                data, addr = s.recvfrom(128)
            except OSError:
                continue
            p = data.decode("ascii", "replace").split()
            if len(p) >= 4 and p[0] == "HWMON":
                port = int(p[1])
                for ip in (p[2], p[3]):                         # Ethernet, Wi-Fi
                    if ip != "-" and (ip, port) not in found:
                        found.append((ip, port))
                if (addr[0], port) not in found:
                    found.append((addr[0], port))
                end = min(end, time.time() + 0.3)
        time.sleep(0.02)
    for s in socks:
        s.close()
    return found


def connect(host):
    if host:
        ip, _, port = host.partition(":")
        candidates = [(ip, int(port or DEFAULT_TCP_PORT))]
    else:
        candidates = discover()
    for ip, port in candidates:
        try:
            s = socket.create_connection((ip, port), timeout=3)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.settimeout(6)
            return s, ip
        except OSError:
            pass
    return None, None


def run(host=None, stop=None, log=print, state=lambda s: None, stats=lambda s: None, rate=RATE):
    """send snapshots `rate` times a second until stop is set, reconnecting as needed"""
    stop = stop or threading.Event()
    log("collecting system information...")
    col = Collector()
    sock = None
    last_search_log = 0.0
    interval = 1.0 / rate
    winmm = ctypes.WinDLL("winmm")
    winmm.timeBeginPeriod(1)                                    # so the frame pacing is not rounded to 15.6 ms
    try:
        while not stop.is_set():
            if sock is None:
                state("searching")
                sock, ip = connect(host)
                if sock is None:
                    if time.time() - last_search_log > 30:
                        log("board not found, still searching (is it on the same network?)")
                        last_search_log = time.time()
                    stop.wait(2)
                    continue
                col.local_ip = sock.getsockname()[0]
                col._build_slow()
                log(f"connected to the board at {ip}")
                state("connected")
                sent_seq, pending = -1, 0
                frames, octets, t_stats = 0, 0, time.perf_counter()
                due = time.perf_counter()
            try:
                body = col.fast()
                if col.slow_seq != sent_seq:                    # first frame and then about once a second
                    sent_seq = col.slow_seq
                    body = col.slow_block + body
                body = body.encode("utf-8")
                sock.sendall(MAGIC + struct.pack("<I", len(body)) + body)
                pending += 1
                # one 'A' per frame; keep at most 2 unanswered so latency stays low on a slow link
                while pending and (pending >= 3 or select.select([sock], [], [], 0)[0]):
                    got = sock.recv(pending)
                    if not got:
                        raise ConnectionError("board closed the connection")
                    pending -= len(got)
                frames += 1
                octets += len(body)
            except OSError as e:
                log(f"connection lost: {e}")
                sock.close()
                sock = None
                stop.wait(1)
                continue
            now = time.perf_counter()
            if now - t_stats >= 1.0:
                stats(dict(ip=ip, rate=frames / (now - t_stats), kbps=octets / 1024 / (now - t_stats)))
                frames, octets, t_stats = 0, 0, now
            due = max(due + interval, now - interval)
            if due > now:
                time.sleep(due - now)
    finally:
        winmm.timeEndPeriod(1)
        if sock:
            sock.close()
        col.close()
        state("stopped")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", help="board IP address (default: auto-discover)")
    ap.add_argument("--rate", type=float, default=RATE, help="updates per second (default %(default)s)")
    ap.add_argument("--verbose", action="store_true", help="print the achieved update rate every second")
    ap.add_argument("--dump", action="store_true", help="print one message and exit")
    a = ap.parse_args()
    if a.dump:
        col = Collector()
        time.sleep(4)
        sys.stdout.reconfigure(encoding="utf-8")
        print(col.slow_block + col.fast())
        col.close()
        return
    try:
        show = (lambda s: print(f"{s['rate']:.1f} updates/s  {s['kbps']:.0f} KB/s")) if a.verbose else (lambda s: None)
        run(a.host, stats=show, rate=a.rate)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
