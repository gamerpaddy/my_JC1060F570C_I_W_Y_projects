"""PC side of the board LAN speed test.  python lanspeed.py [board_ip] [secs]
Finds the board via its UDP beacon (port 5000) if no IP is given. Needs the board
and PC on the same subnet; PC's own NIC must be 100M+ to be meaningful."""
import socket, sys, time, re

PORT = 5001

def discover(timeout=6):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("", 5000)); s.settimeout(timeout)
    try:
        d, _ = s.recvfrom(200)
    except socket.timeout:
        sys.exit("no beacon from board (cable? same subnet? firewall blocking UDP 5000?) - pass the IP")
    m = re.match(r"LANSPEED (\S+) (\S+)", d.decode())
    return m.group(1), m.group(2)

def cmd(ip, line, sock_opts=None):
    s = socket.create_connection((ip, PORT), timeout=40)
    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    s.sendall((line + "\n").encode())
    return s

def query(ip, line):
    s = cmd(ip, line); out = b""
    while True:
        d = s.recv(512)
        if not d: break
        out += d
    return out.decode().strip()

def mbit(b, us): return b * 8 / us

def pc_to_board(ip, secs):          # board = SINK
    s = cmd(ip, "SINK"); buf = b"\x5a" * 65536
    t0 = time.time(); n = 0
    while time.time() - t0 < secs:
        n += s.send(buf)
    dt = time.time() - t0
    s.shutdown(socket.SHUT_WR)
    r = s.recv(200).decode().split()          # OK bytes us cpu0 cpu1
    pc = n * 8 / dt / 1e6
    b = mbit(int(r[1]), int(r[2]))
    print(f"PC -> board : PC sent {pc:6.2f} Mbit/s | board received {b:6.2f} Mbit/s | board cpu0={r[3]}% cpu1={r[4]}%")
    return b

def board_to_pc(ip, secs):          # board = SRC
    s = cmd(ip, f"SRC {secs}"); n = 0; t0 = None
    while True:
        d = s.recv(65536)
        if not d: break
        if t0 is None: t0 = time.time()
        n += len(d)
    dt = time.time() - t0 - 0
    pc = n * 8 / dt / 1e6
    last = query(ip, "LAST").split()          # SRC bytes us cpu0 cpu1
    print(f"board -> PC : PC received {pc:6.2f} Mbit/s | board cpu0={last[3]}% cpu1={last[4]}%")
    return pc

def raw(ip, mac, secs):
    r = query(ip, f"RAW {secs} {mac}").split()  # OK bytes us cpu0 cpu1 fails
    if r[0] != "OK": print("raw:", r); return
    print(f"raw MAC TX  : {mbit(int(r[1]), int(r[2])):6.2f} Mbit/s (no lwIP/TCP, 1514 B frames) fails={r[5]} cpu0={r[3]}% cpu1={r[4]}%")

if __name__ == "__main__":
    ip = sys.argv[1] if len(sys.argv) > 1 and "." in sys.argv[1] else None
    secs = int(sys.argv[2]) if len(sys.argv) > 2 else 8
    pcmac = None
    if ip is None: ip, _ = discover()
    print("board:", ip); print(query(ip, "INFO"))
    pc_to_board(ip, secs); time.sleep(1)
    board_to_pc(ip, secs); time.sleep(1)
    # raw test needs a destination MAC: the board's own (loops nowhere) is fine for a TX-capability test
    raw(ip, "02:00:00:00:00:01", secs)
