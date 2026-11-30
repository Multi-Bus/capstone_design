"""Read-only: what happened around LAND, and how the two IMUs compare, in one ArduCopter log.
python -I land_imu_check.py <log.bin> <t_from> <t_to> [step]
Prints every event/message, then a timeline: mode, height, climb (actual/desired), throttle, motors,
both IMUs' acceleration and rotation, their difference, vibration and clipping."""
import math
import statistics as st
import sys
from collections import defaultdict

from pymavlink import mavutil

path, a, b = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
step = float(sys.argv[4]) if len(sys.argv) > 4 else 0.5
m = mavutil.mavlink_connection(path, dialect="ardupilotmega")
D = defaultdict(list)
events = []
while True:
    x = m.recv_match(type=["MODE", "EV", "ERR", "ARM", "MSG", "CTUN", "RFND", "RCOU", "IMU", "VIBE", "XKF4", "LAND", "MOTB"], blocking=False)
    if x is None:
        break
    d = x.to_dict()
    t = getattr(x, "TimeUS", 0) / 1e6
    d["_t"] = t
    k = x.get_type()
    if k in ("MODE", "EV", "ERR", "ARM", "MSG"):
        events.append((t, k, {q: d[q] for q in d if q not in ("mavpackettype", "TimeUS", "_t")}))
        continue
    if k in ("IMU", "VIBE", "XKF4"):
        k += str(d.get("I", d.get("C", "")))
    D[k].append(d)

print("== events")
for t, k, body in sorted(events, key=lambda e: e[0]):
    if k == "MSG" and any(s in body.get("Message", "") for s in ("ArduCopter", "ChibiOS", "DAKEFPV", "Param space", "RC Protocol", "RCOut", "New ", "Frame", "IMU0:", "IMU1:", "fmuv", "Board", "GPS", "Barometer", "AHRS")):
        continue
    if a - 30 <= t <= b + 30:
        print(f"  {t:8.2f} {k:4s} {body}")

mode_list = sorted([(t, body.get("Mode")) for t, k, body in events if k == "MODE"])


def mode_at(t):
    md = "-"
    for tt, mm in mode_list:
        if tt <= t:
            md = mm
    return md


def av(k, t, f, h=None):
    h = step / 2 if h is None else h
    v = [d[f] for d in D[k] if t - h <= d["_t"] < t + h and f in d]
    return st.fmean(v) if v else float("nan")


def mx(k, t, f, h=None):
    h = step / 2 if h is None else h
    v = [d[f] for d in D[k] if t - h <= d["_t"] < t + h and f in d]
    return max(v) if v else float("nan")


print("\n== timeline (IMU acc in m/s2, gyro in deg/s; dAcc = |IMU0-IMU1| acceleration difference)")
print("     t  mode  Alt  DAlt   CRt  DCRt  ThO  Rfnd |  C1   C2   C3   C4 | IMU0 ax  ay   az   gz | IMU1 ax  ay   az   gz | dAcc | Vibe0 Vibe1 Clip0 Clip1 | T0  T1")
t = a
while t <= b:
    i0 = [av("IMU0", t, f) for f in ("AccX", "AccY", "AccZ", "GyrZ")]
    i1 = [av("IMU1", t, f) for f in ("AccX", "AccY", "AccZ", "GyrZ")]
    dacc = math.sqrt(sum((i0[j] - i1[j]) ** 2 for j in range(3))) if not any(math.isnan(v) for v in i0[:3] + i1[:3]) else float("nan")
    v0 = max(av("VIBE0", t, f) for f in ("VibeX", "VibeY", "VibeZ")) if D["VIBE0"] else float("nan")
    v1 = max(av("VIBE1", t, f) for f in ("VibeX", "VibeY", "VibeZ")) if D["VIBE1"] else float("nan")
    print(f"{t:6.1f} {str(mode_at(t)):>4s} {av('CTUN', t, 'Alt'):5.2f} {av('CTUN', t, 'DAlt'):5.2f} {av('CTUN', t, 'CRt'):+5.0f} {av('CTUN', t, 'DCRt'):+5.0f} {av('CTUN', t, 'ThO'):.2f} {av('RFND', t, 'Dist'):5.2f} | "
          + " ".join(f"{av('RCOU', t, 'C' + str(i)):4.0f}" for i in (1, 2, 3, 4))
          + f" | {i0[0]:+5.1f} {i0[1]:+5.1f} {i0[2]:+6.1f} {i0[3] * 57.3:+5.0f} | {i1[0]:+5.1f} {i1[1]:+5.1f} {i1[2]:+6.1f} {i1[3] * 57.3:+5.0f} | {dacc:4.2f} |"
          f" {v0:5.1f} {v1:5.1f} {mx('VIBE0', t, 'Clip'):5.0f} {mx('VIBE1', t, 'Clip'):5.0f} | {av('IMU0', t, 'T'):3.0f} {av('IMU1', t, 'T'):3.0f}")
    t += step
