"""Heavy-traffic soak: python stress.py MHZ:SECONDS ... [--reset]  -> screen underruns, fps and login state per panel clock."""
import re
import sys
import time

import serial

s = serial.Serial()
s.port, s.baudrate, s.timeout = "COM59", 115200, 0.2
s.dtr = False
s.rts = False
s.open()


def read(sec):
    end, buf = time.time() + sec, b""
    while time.time() < end:
        buf += s.read(4096)
    return buf.decode("utf-8", "replace")


def underruns():
    s.write(b"lcd\n")
    m = re.findall(r"underruns (\d+)", read(0.6))
    return int(m[-1]) if m else -1


if "--reset" in sys.argv:
    s.rts = True
    s.dtr = s.dtr
    time.sleep(0.2)
    s.rts = False
    s.dtr = s.dtr
    boot = read(30)
    for line in boot.splitlines():
        if re.search(r"fritz|underrun|panic|Guru|abort|wdt|assert|Backtrace", line):
            print(line)
    print("underruns after boot:", underruns())

for arg in [a for a in sys.argv[1:] if ":" in a]:
    mhz, sec = map(int, arg.split(":"))
    s.write(f"pclk {mhz}\ndemo 2\n".encode())
    read(2)
    a = underruns()
    log = read(sec)
    b = underruns()
    fps = re.findall(r"fps ([\d.]+), ([\d.]+) ms drawing, (\d+) packets", log)
    bad = [l for l in log.splitlines() if re.search(r"panic|Guru|abort|wdt|Backtrace|rst:", l)]
    print(f"{mhz} MHz heavy demo {sec}s: underruns {b - a}; (fps, ms, packets) {fps[-4:]}")
    for line in bad[:6]:
        print("  ", line)
s.write(b"demo 0\n")
s.write(b"stats\n")
print([l for l in read(2).splitlines() if l.startswith("eth")])
