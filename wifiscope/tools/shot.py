"""
Debug helper over USB serial: python shot.py [tap X Y | send CMD | wait SECONDS | shot FILE.png] ...
e.g.  python shot.py send "view 0" wait 3 shot spectrum.png
"""
import sys
import time

import numpy as np
import serial
from PIL import Image

PORT = "COM59"
W, H = 1024, 600


def shot(s, path):
    """read in big chunks: small reads are too slow and lose data on Windows"""
    s.reset_input_buffer()
    s.write(b"shot\n")
    buf, pos, px = bytearray(), -1, bytearray()
    end = time.time() + 30
    while True:
        buf += s.read(65536) if s.in_waiting > 4096 else s.read(max(s.in_waiting, 1))
        if time.time() > end:
            raise TimeoutError(f"incomplete screenshot ({len(px) // 2} pixels)")
        if pos < 0:
            i = buf.find(b"SHOT\n")
            if i < 0:
                continue
            pos = i + 5
        done = False
        while pos + 2 <= len(buf):
            n = buf[pos] | buf[pos + 1] << 8
            if not n:
                done = True
                break
            if pos + 4 > len(buf):
                break
            px += buf[pos + 2:pos + 4] * n
            pos += 4
        if done:
            break
    if len(px) != W * H * 2:
        raise ValueError(f"screenshot has {len(px) // 2} pixels, expected {W * H}")
    v = np.frombuffer(bytes(px), "<u2", W * H).reshape(H, W)
    r, g, b = v >> 11, (v >> 5) & 63, v & 31
    rgb = np.dstack((r << 3 | r >> 2, g << 2 | g >> 4, b << 3 | b >> 2)).astype(np.uint8)
    Image.fromarray(rgb).save(path)
    print("saved", path)


def main():
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = PORT, 115200, 0.2
    s.dtr = False
    s.rts = False
    s.open()
    a = sys.argv[1:]
    while a:
        cmd = a.pop(0)
        if cmd == "tap":
            s.write(f"tap {a.pop(0)} {a.pop(0)}\n".encode())
            time.sleep(0.4)
        elif cmd == "send":
            s.write((a.pop(0) + "\n").encode())
            time.sleep(0.6)
        elif cmd == "wait":
            time.sleep(float(a.pop(0)))
        elif cmd == "shot":
            shot(s, a.pop(0))


if __name__ == "__main__":
    main()
