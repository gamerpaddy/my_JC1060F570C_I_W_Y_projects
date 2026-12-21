"""Print the board's serial log for N seconds without resetting it: python log.py [seconds] [port] [--reset]"""
import sys
import time

import serial

dur = float(sys.argv[1]) if len(sys.argv) > 1 else 12
port = sys.argv[2] if len(sys.argv) > 2 and not sys.argv[2].startswith("-") else "COM59"
s = serial.Serial()
s.port, s.baudrate, s.timeout = port, 115200, 0.2
s.dtr = False
s.rts = False
s.open()
if "--reset" in sys.argv:
    s.rts = True
    s.dtr = s.dtr                   # Windows only sends the RTS change together with a DTR update
    time.sleep(0.2)
    s.rts = False
    s.dtr = s.dtr
t = time.time()
while time.time() - t < dur:
    d = s.read(512)
    if d:
        sys.stdout.write(d.decode("utf-8", "replace"))
        sys.stdout.flush()
