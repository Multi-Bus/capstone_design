"""Horizontal-drift timeline for one flight window: commanded vs actual tilt, EKF velocity in the
drone's own frame (forward/right), velocity implied by the optical flow, flow quality, EKF flow innovations.
python -I fclog_horiz.py <log.bin> <t0> <t1> [step_s]

Sign conventions: pitch + = nose up (so nose-down < 0 accelerates forward); roll + = right side down.
Flow-implied velocity: v_fwd = +(flowY - bodyY) * h, v_right = -(flowX - bodyX) * h  (h = height above ground).
Sign checked against EKF velocity in 5호기's steady hover (log4, 37-52 s): corr +0.27 fwd, +0.38 right."""
import math
import statistics as st
import sys
from collections import defaultdict

from pymavlink import mavutil

path, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
step = float(sys.argv[4]) if len(sys.argv) > 4 else 0.25
m = mavutil.mavlink_connection(path, dialect="ardupilotmega")
D = defaultdict(list)
while True:
    r = m.recv_match(type=["ATT", "XKF1", "OF", "RFND", "XKF5", "XKF4", "PSCN", "PSCE", "CTUN", "RATE"], blocking=False)
    if r is None:
        break
    t = r.TimeUS / 1e6
    if t0 - 1 <= t <= t1 + 1:
        d = r.to_dict()
        d["_t"] = t
        typ = r.get_type()
        if typ in ("XKF1", "XKF4", "XKF5") and d.get("C", 0) != 0:
            continue
        D[typ].append(d)


def avg(k, t, key):
    v = [d[key] for d in D[k] if t - step / 2 <= d["_t"] < t + step / 2 and key in d]
    return st.fmean(v) if v else float("nan")


print("keys:", {k: [x for x in v[0] if x not in ('mavpackettype', 'TimeUS', '_t')][:12] for k, v in D.items() if v})
print("\n  t   | yaw  | pitch des/act | roll des/act | EKF fwd  right (m/s) | flow fwd right | OFq | h(m) | flowInnov X Y | EKF PN  PE")
t = t0
while t <= t1:
    yaw = avg("ATT", t, "Yaw")
    vn, ve = avg("XKF1", t, "VN"), avg("XKF1", t, "VE")
    yr = math.radians(yaw) if not math.isnan(yaw) else 0.0
    fwd = vn * math.cos(yr) + ve * math.sin(yr)
    right = -vn * math.sin(yr) + ve * math.cos(yr)
    h = avg("RFND", t, "Dist")
    fx, fy, bx, by = avg("OF", t, "flowX"), avg("OF", t, "flowY"), avg("OF", t, "bodyX"), avg("OF", t, "bodyY")
    ffwd = (fy - by) * h if not math.isnan(h) else float("nan")
    fright = -(fx - bx) * h if not math.isnan(h) else float("nan")
    print(f"{t - t0:5.2f} | {yaw:5.0f} | {avg('ATT', t, 'DesPitch'):+5.1f} {avg('ATT', t, 'Pitch'):+5.1f} | "
          f"{avg('ATT', t, 'DesRoll'):+5.1f} {avg('ATT', t, 'Roll'):+5.1f} | {fwd:+6.2f} {right:+6.2f}        | "
          f"{ffwd:+6.2f} {fright:+6.2f} | {avg('OF', t, 'Qual'):3.0f} | {h:4.2f} | "
          f"{avg('XKF5', t, 'FIX'):+5.2f} {avg('XKF5', t, 'FIY'):+5.2f} | {avg('XKF1', t, 'PN'):+5.2f} {avg('XKF1', t, 'PE'):+5.2f}")
    t += step

x4 = [d for d in D["XKF4"] if t0 <= d["_t"] <= t1]
if x4:
    for n in ("SV", "SP", "SH", "SVT"):
        if n in x4[0]:
            print(f"XKF4 {n}: max {max(d[n] for d in x4):.2f} mean {st.fmean(d[n] for d in x4):.2f}")
    if "FS" in x4[0]:
        print("XKF4 FS (fault flags):", sorted(set(d["FS"] for d in x4)), " TS (timeout flags):", sorted(set(d.get("TS", 0) for d in x4)))
of = [d for d in D["OF"] if t0 <= d["_t"] <= t1]
if len(of) > 10:
    for ax in ("X", "Y"):
        fl, bd = [d["flow" + ax] for d in of], [d["body" + ax] for d in of]
        if st.pstdev(bd) > 1e-4:
            print(f"OF flow{ax} vs body{ax}: correlation {st.correlation(fl, bd):+.2f} (should be clearly +, near +1 when rotating in place)")
