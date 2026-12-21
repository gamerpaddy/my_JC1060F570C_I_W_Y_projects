"""Builds main/oui.bin (MAC prefix -> short vendor name) from Nmap's nmap-mac-prefixes.
Layout: u32 n, u32 names_bytes, n x {u24 prefix big endian, u24 name offset little endian}, names (NUL ended)."""
import re
import struct
import sys
from pathlib import Path

SRC = sys.argv[1] if len(sys.argv) > 1 else r"C:\Program Files (x86)\Nmap\nmap-mac-prefixes"
OUT = Path(__file__).resolve().parent.parent / "main" / "oui.bin"
DROP = re.compile(r"\b(inc|incorporated|corp|corporation|incorporation|co|company|ltd|limited|llc|gmbh|ag|sa|srl|bv|oy|ab|as|kg|plc|"
                  r"technologies|technology|tech|electronics|electronic|communications|communication|systems|system|"
                  r"international|intl|industrial|industries|shenzhen|group|holdings|device|devices|trading)\b\.?", re.I)


def short(name):
    s = DROP.sub(" ", name)
    s = re.sub(r"[,().]+", " ", s)
    s = " ".join(s.split()) or name
    s = s.encode("ascii", "replace").decode()
    return s[:17].strip()


rows, names, blob = {}, {}, bytearray()
for line in open(SRC, encoding="utf-8", errors="replace"):
    p = line.rstrip("\n").split(" ", 1)
    if len(p) != 2 or len(p[0]) != 6 or line.startswith("#"):
        continue
    n = short(p[1])
    if n not in names:
        names[n] = len(blob)
        blob += n.encode() + b"\0"
    rows[int(p[0], 16)] = names[n]

out = bytearray(struct.pack("<II", len(rows), len(blob)))
for k in sorted(rows):
    out += k.to_bytes(3, "big") + rows[k].to_bytes(3, "little")
out += blob
OUT.write_bytes(out)
print(f"{len(rows)} prefixes, {len(names)} vendors, {len(out)} bytes -> {OUT}")
