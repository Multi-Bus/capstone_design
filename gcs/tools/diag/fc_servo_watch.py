"""Read-only: watch what the FC is sending to the motor outputs (SERVO_OUTPUT_RAW) and arm state.
python -I fc_servo_watch.py <COMx> [seconds]"""
import sys
import time
from collections import Counter

from pymavlink import mavutil

m = mavutil.mavlink_connection(sys.argv[1], baud=115200)
hb = m.wait_heartbeat(timeout=10)
if hb is None:
    sys.exit("heartbeat 없음")
ML = mavutil.mavlink
print(f"armed {bool(hb.base_mode & ML.MAV_MODE_FLAG_SAFETY_ARMED)}, custom_mode {hb.custom_mode}, system_status {hb.system_status}")
m.mav.command_long_send(m.target_system, m.target_component, ML.MAV_CMD_SET_MESSAGE_INTERVAL, 0, 36, 50000, 0, 0, 0, 0, 0)
dur = float(sys.argv[2]) if len(sys.argv) > 2 else 10
end = time.time() + dur
vals = Counter()
texts = []
n = 0
while time.time() < end:
    r = m.recv_match(type=["SERVO_OUTPUT_RAW", "STATUSTEXT", "HEARTBEAT"], blocking=True, timeout=0.5)
    if r is None:
        continue
    if r.get_type() == "SERVO_OUTPUT_RAW":
        n += 1
        vals[(r.servo1_raw, r.servo2_raw, r.servo3_raw, r.servo4_raw)] += 1
    elif r.get_type() == "STATUSTEXT":
        texts.append(r.text)
    elif r.get_srcSystem() == m.target_system and r.base_mode & ML.MAV_MODE_FLAG_SAFETY_ARMED:
        print("!! ARMED heartbeat seen")
print(f"SERVO_OUTPUT_RAW samples {n}; distinct motor outputs (C1..C4):")
for k, c in vals.most_common(10):
    print(f"   {k}  x{c}")
for t in dict.fromkeys(texts):
    print("  FC: " + t)
