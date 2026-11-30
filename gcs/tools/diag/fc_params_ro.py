"""Read-only: print named parameters from a live FC.
python -I fc_params_ro.py <COMx> NAME [NAME ...]"""
import sys
import time

from pymavlink import mavutil

m = mavutil.mavlink_connection(sys.argv[1], baud=115200)
if m.wait_heartbeat(timeout=10) is None:
    sys.exit("heartbeat 없음")
for name in sys.argv[2:]:
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    val, end = None, time.time() + 2.0
    while time.time() < end:
        p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if p and p.param_id.rstrip("\x00") == name:
            val = p.param_value
            break
    print(f"{name:18s} {val}")
