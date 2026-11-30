"""Motor output balance over time within one flight window, in fixed bins.
python -I fclog_motor_trend.py <log.bin> <t0> <t1> [bin_s]
BF_X outputs: C1 rear right CW, C2 front right CCW, C3 rear left CCW, C4 front left CW."""
import statistics as st
import sys

from pymavlink import mavutil

path, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
bs = float(sys.argv[4]) if len(sys.argv) > 4 else 5.0
m = mavutil.mavlink_connection(path, dialect="ardupilotmega")
rc, bat, rt, vb = [], [], [], []
while True:
    r = m.recv_match(type=["RCOU", "BAT", "RATE", "VIBE"], blocking=False)
    if r is None:
        break
    t = r.TimeUS / 1e6
    if not (t0 <= t <= t1):
        continue
    k = r.get_type()
    if k == "RCOU":
        rc.append((t, r.C1, r.C2, r.C3, r.C4))
    elif k == "BAT":
        bat.append((t, r.Volt, r.Curr))
    elif k == "RATE":
        rt.append((t, r.YOut))
    elif k == "VIBE" and getattr(r, "IMU", 0) == 0:
        vb.append((t, r.VibeX, r.VibeY, r.VibeZ))
print("  t(s)    C1(RR,CW) C2(FR,CCW) C3(RL,CCW) C4(FL,CW) | CCW-CW | C3-C2 | YOut  | curr A | vibe X/Y/Z")
t = t0
while t < t1:
    w = [x for x in rc if t <= x[0] < t + bs]
    if w:
        c = [st.fmean(x[i] for x in w) for i in (1, 2, 3, 4)]
        a = [x[2] for x in bat if t <= x[0] < t + bs]
        y = [x[1] for x in rt if t <= x[0] < t + bs]
        v = [x for x in vb if t <= x[0] < t + bs]
        vs = f"{st.fmean(x[1] for x in v):.1f}/{st.fmean(x[2] for x in v):.1f}/{st.fmean(x[3] for x in v):.1f}" if v else "-"
        print(f"{t - t0:6.0f}  " + "  ".join(f"{x:8.0f}" for x in c)
              + f"  | {(c[1] + c[2]) / 2 - (c[0] + c[3]) / 2:+6.0f} | {c[2] - c[1]:+5.0f} | {st.fmean(y) if y else float('nan'):+.2f} | "
              f"{st.fmean(a) if a else float('nan'):6.1f} | {vs}")
    t += bs
