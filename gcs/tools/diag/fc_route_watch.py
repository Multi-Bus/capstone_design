"""Listen (only) on the FC's USB port and report which MAVLink systems the FC forwards to it.
ArduPilot forwards broadcast messages (e.g. the laptop's GCS HEARTBEAT, sysid 250) from SERIAL4 to USB,
so seeing sysid 250 here means laptop -> BLE -> XIAO -> NUCLEO -> FC works. Sends nothing.

python -I fc_route_watch.py <COMx> [seconds]"""
import sys
import time
from collections import Counter

from pymavlink import mavutil

m = mavutil.mavlink_connection(sys.argv[1], baud=115200, source_system=254)
dur = float(sys.argv[2]) if len(sys.argv) > 2 else 20
end = time.time() + dur
seen = Counter()
first = {}
while time.time() < end:
    r = m.recv_match(blocking=True, timeout=0.5)
    if r is None or r.get_type() == "BAD_DATA":
        continue
    key = (r.get_srcSystem(), r.get_srcComponent(), r.get_type())
    seen[key] += 1
    first.setdefault(key, time.strftime("%H:%M:%S"))
print(f"listened {dur:.0f} s on {sys.argv[1]}")
for (s, c, t), n in sorted(seen.items()):
    if s != 1 or t in ("HEARTBEAT", "COMMAND_ACK"):
        print(f"  sys {s:3d} comp {c:3d}  {t:22s} x{n}  (first {first[(s, c, t)]})")
gcs = sum(n for (s, c, t), n in seen.items() if s == 250)
print("=> 노트북(sysid 250) 메시지가 FC 에 도착함: 노트북→FC 방향 정상" if gcs else
      "=> 노트북(sysid 250) 메시지 없음: 노트북→FC 방향이 끊겼거나 n6_fly 가 안 돌고 있음")
