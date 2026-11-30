"""Ask the FC to run its pre-arm checks and print the reasons (MAV_CMD_RUN_PREARM_CHECKS, read-only).
python -I fc_prearm.py <COMx>"""
import sys
import time

from pymavlink import mavutil

m = mavutil.mavlink_connection(sys.argv[1], baud=115200)
if m.wait_heartbeat(timeout=10) is None:
    sys.exit("heartbeat 없음")
ML = mavutil.mavlink
m.mav.command_long_send(m.target_system, m.target_component, ML.MAV_CMD_RUN_PREARM_CHECKS, 0, 0, 0, 0, 0, 0, 0, 0)
texts = []
end = time.time() + 6
while time.time() < end:
    r = m.recv_match(type=["STATUSTEXT", "COMMAND_ACK"], blocking=True, timeout=0.5)
    if r is None:
        continue
    if r.get_type() == "STATUSTEXT":
        texts.append(r.text)
    elif r.command == ML.MAV_CMD_RUN_PREARM_CHECKS:
        print(f"ack result {r.result}")
for t in dict.fromkeys(texts):
    print("  " + t)
if not texts:
    print("  (no messages)")
