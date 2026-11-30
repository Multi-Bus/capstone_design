"""Watch battery voltage/current for a few seconds (read-only).
python -I fc_current.py <COMx> [seconds]"""
import statistics as st
import sys
import time

from pymavlink import mavutil

m = mavutil.mavlink_connection(sys.argv[1], baud=115200)
if m.wait_heartbeat(timeout=10) is None:
    sys.exit("heartbeat 없음")
ML = mavutil.mavlink
m.mav.command_long_send(m.target_system, m.target_component, ML.MAV_CMD_SET_MESSAGE_INTERVAL, 0, 1, 100000, 0, 0, 0, 0, 0)
v, a = [], []
end = time.time() + (float(sys.argv[2]) if len(sys.argv) > 2 else 15)
while time.time() < end:
    r = m.recv_match(type="SYS_STATUS", blocking=True, timeout=0.5)
    if r:
        v.append(r.voltage_battery / 1000)
        a.append(r.current_battery / 100)
print(f"samples {len(v)}")
print(f"voltage mean {st.fmean(v):.3f} V, min {min(v):.3f}, max {max(v):.3f}")
print(f"current mean {st.fmean(a):.2f} A, min {min(a):.2f}, max {max(a):.2f}, std {st.pstdev(a):.3f}")
