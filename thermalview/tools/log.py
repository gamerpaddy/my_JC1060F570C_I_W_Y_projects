import serial, sys, time
dur = float(sys.argv[1]) if len(sys.argv) > 1 else 12
s = serial.Serial('COM59', 115200, timeout=0.2); s.dtr = False; s.rts = False
t = time.time()
while time.time() - t < dur:
    d = s.read(512)
    if d: sys.stdout.write(d.decode('utf-8', 'replace')); sys.stdout.flush()
