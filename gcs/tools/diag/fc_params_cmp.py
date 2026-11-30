"""Read-only: read named parameters from a live FC and from a reference dataflash log, side by side.
python -I fc_params_cmp.py <COMx> <reference_log.bin>"""
import sys
import time

from pymavlink import mavutil

NAMES = ["AHRS_ORIENTATION", "FRAME_CLASS", "FRAME_TYPE", "SERVO_BLH_RVMASK", "MOT_PWM_TYPE",
         "SERVO1_FUNCTION", "SERVO2_FUNCTION", "SERVO3_FUNCTION", "SERVO4_FUNCTION",
         "FLOW_TYPE", "FLOW_ORIENT_YAW", "FLOW_FXSCALER", "FLOW_FYSCALER", "FLOW_POS_X", "FLOW_POS_Y",
         "RNGFND1_TYPE", "RNGFND1_ORIENT", "RNGFND1_MIN", "RNGFND1_MAX", "RNGFND1_MIN_CM", "RNGFND1_MAX_CM",
         "EK3_SRC1_POSXY", "EK3_SRC1_VELXY", "EK3_SRC1_POSZ", "EK3_SRC1_VELZ", "EK3_SRC1_YAW",
         "COMPASS_ENABLE", "INS_ACC_BODYFIX", "MOT_THST_HOVER", "PSC_ACCZ_P", "ATC_RAT_RLL_P", "ATC_RAT_PIT_P",
         "WPNAV_SPEED_UP", "PILOT_SPEED_UP", "FS_GCS_ENABLE", "FS_GCS_TIMEOUT"]

m = mavutil.mavlink_connection(sys.argv[1], baud=115200)
if m.wait_heartbeat(timeout=10) is None:
    sys.exit("heartbeat 없음")


def read_param(name, timeout=2.0):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    end = time.time() + timeout
    while time.time() < end:
        p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if p and p.param_id.rstrip("\x00") == name:
            return p.param_value
    return None


live = {n: read_param(n) for n in NAMES}
m.close()

ref = {}
lg = mavutil.mavlink_connection(sys.argv[2], dialect="ardupilotmega")
other = 0
while True:
    r = lg.recv_msg()
    if r is None:
        break
    if r.get_type() == "PARM":
        ref[r.Name] = r.Value
    elif ref:
        other += 1
        if other > 3000:
            break

print(f"{'parameter':18s} {'live FC':>12s} | reference log")
for n in NAMES:
    a, b = live.get(n), ref.get(n)
    if a is None and b is None:
        continue
    fa = "-" if a is None else f"{a:.4g}"
    fb = "-" if b is None else f"{b:.4g}"
    flag = "" if (a is None or b is None or abs(a - b) < 1e-4 * max(1, abs(a), abs(b))) else "   <-- 다름"
    print(f"{n:18s} {fa:>12s} | {fb}{flag}")
