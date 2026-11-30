"""Identify which signed N6 image is in an external-flash dump.
python -I n6_identify.py <dump.bin> <candidate.bin> [...]"""
import hashlib
import re
import struct
import sys

dump = open(sys.argv[1], "rb").read()
print(f"dump {len(dump)} bytes, magic {dump[:4]!r}")
if dump[:4] == b"STM2" or dump[:3] == b"STM":
    hv = struct.unpack_from("<I", dump, 0x68)[0]
    ln = struct.unpack_from("<I", dump, 0x6C)[0]
    ep = struct.unpack_from("<I", dump, 0x70)[0]
    print(f"header version 0x{hv:08x}, payload length {ln} (0x{ln:x}), entry 0x{ep:08x}, image total ~{ln + 0x400} bytes")
    total = ln + 0x400
else:
    total = None
    print("no STM32 signed header at 0x70000000 (empty or unsigned)")

used = len(dump.rstrip(b"\xff"))
print(f"non-0xFF data ends at {used} (0x{used:x})")
if total:
    print(f"sha256 of header+payload ({total} B): {hashlib.sha256(dump[:total]).hexdigest().upper()}")

print("\n== candidates ==")
seen = {}
for p in sys.argv[2:]:
    c = open(p, "rb").read()
    h = hashlib.sha256(c).hexdigest().upper()
    same = dump[:len(c)] == c
    tag = seen.setdefault(h, p)
    dup = "" if tag == p else "  (same file as above)"
    if same:
        print(f"  MATCH  {len(c):7d} B  {h[:16]}  {p}{dup}")
    else:
        # how many leading bytes agree (header differs whenever the signature or payload differs)
        n = next((i for i in range(min(len(c), len(dump))) if c[i] != dump[i]), min(len(c), len(dump)))
        print(f"  differ {len(c):7d} B  {h[:16]}  first diff at 0x{n:x}  {p}{dup}")

print("\n== strings of interest in the image ==")
region = dump[:total] if total else dump[:used]
strs = [s.decode() for s in re.findall(rb"[\x20-\x7e]{6,}", region)]
key = re.compile(r"(?i)drone|tag|bridge|ble|uwb|anchor|fly|flight|ver|build|20\d\d|nov|dec|sd|log|fcl|mav|id[=:]|N6")
for s in strs:
    if key.search(s):
        print("  " + s[:120])
