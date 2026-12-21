"""USB serial helper: python log.py [--reset] [send "cmd"] [wait SECONDS] ...  prints what the board says."""
import sys
import time

import serial

s = serial.Serial()
s.port, s.baudrate, s.timeout = "COM59", 115200, 0.2
s.dtr = False
s.rts = False
s.open()
args = sys.argv[1:]


def read(sec):
    end = time.time() + sec
    while time.time() < end:
        d = s.read(4096)
        if d:
            sys.stdout.write(d.decode("utf-8", "replace"))
            sys.stdout.flush()


while args:
    a = args.pop(0)
    if a == "--reset":
        s.rts = True
        time.sleep(0.2)
        s.rts = False
    elif a == "send":
        s.write((args.pop(0) + "\n").encode())
        read(0.6)
    elif a == "wait":
        read(float(args.pop(0)))
