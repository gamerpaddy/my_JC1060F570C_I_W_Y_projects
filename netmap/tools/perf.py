"""Frame timing under load: python perf.py LEVEL SECONDS (0 live, 1 light demo, 2 heavy demo)."""
import sys, time, serial
s = serial.Serial()
s.port, s.baudrate, s.timeout = "COM59", 115200, 0.2
s.dtr = False
s.rts = False
s.open()
s.write(f"demo {sys.argv[1]}\n".encode())
end, buf = time.time() + float(sys.argv[2]), b""
while time.time() < end:
    buf += s.read(4096)
s.write(b"lcd\n")
time.sleep(0.5)
buf += s.read(4096)
s.write(b"demo 0\n")
for l in buf.decode("utf-8", "replace").splitlines():
    if l.startswith(("fps", "prof", "underruns", "Guru", "rst:")):
        print(l)
