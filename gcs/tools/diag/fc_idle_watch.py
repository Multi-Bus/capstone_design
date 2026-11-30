"""Read-only: battery calibration params, then voltage/current/board temperatures every 5 s.
python -I fc_idle_watch.py <COMx> [seconds]"""
import statistics as st
import sys
import time

from pymavlink import mavutil

m = mavutil.mavlink_connection(sys.argv[1], baud=115200)
if m.wait_heartbeat(timeout=10) is None:
    sys.exit("heartbeat 없음")
ML = mavutil.mavlink


def read_param(name, timeout=3.0):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    end = time.time() + timeout
    while time.time() < end:
        p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if p and p.param_id.rstrip("\x00") == name:
            return p.param_value
    return None


for n in ("BATT_MONITOR", "BATT_VOLT_PIN", "BATT_CURR_PIN", "BATT_VOLT_MULT", "BATT_AMP_PERVLT", "BATT_AMP_OFFSET"):
    print(f"{n:16s} {read_param(n)}")

for mid in (1, 27, 29):  # SYS_STATUS, RAW_IMU, SCALED_PRESSURE
    m.mav.command_long_send(m.target_system, m.target_component, ML.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, 200000, 0, 0, 0, 0, 0)
dur = float(sys.argv[2]) if len(sys.argv) > 2 else 60
t0 = time.time()
nxt = t0 + 5
buf = {"v": [], "a": [], "ti": [], "tb": []}
print("\n  t(s)  volt(V)  curr(A)  IMU(C)  baro(C)")
while time.time() < t0 + dur:
    r = m.recv_match(type=["SYS_STATUS", "RAW_IMU", "SCALED_PRESSURE"], blocking=True, timeout=0.5)
    if r is not None:
        t = r.get_type()
        if t == "SYS_STATUS":
            buf["v"].append(r.voltage_battery / 1000)
            buf["a"].append(r.current_battery / 100)
        elif t == "RAW_IMU" and hasattr(r, "temperature"):
            buf["ti"].append(r.temperature / 100)
        elif t == "SCALED_PRESSURE":
            buf["tb"].append(r.temperature / 100)
    if time.time() >= nxt:
        f = lambda k: st.fmean(buf[k]) if buf[k] else float("nan")
        print(f"  {time.time() - t0:4.0f}  {f('v'):7.3f}  {f('a'):7.2f}  {f('ti'):6.1f}  {f('tb'):7.1f}")
        buf = {k: [] for k in buf}
        nxt += 5
