"""Compare optical-flow behaviour of two flights inside the same rangefinder height band.
python -I flow_band_cmp.py <logA> <t0> <t1> <labelA> <logB> <t0> <t1> <labelB> [hmin hmax]"""
import statistics as st
import sys

from pymavlink import mavutil

args = sys.argv[1:]
hmin, hmax = (float(args[8]), float(args[9])) if len(args) >= 10 else (0.10, 0.45)


def load(path, t0, t1):
    m = mavutil.mavlink_connection(path, dialect="ardupilotmega")
    of, x5, rf, ct, rate = [], [], [], [], []
    while True:
        r = m.recv_match(type=["OF", "XKF5", "RFND", "CTUN", "RATE"], blocking=False)
        if r is None:
            break
        t = r.TimeUS / 1e6
        if not (t0 <= t <= t1):
            continue
        k = r.get_type()
        if k == "OF":
            of.append((t, r))
        elif k == "XKF5" and r.C == 0:
            x5.append((t, r))
        elif k == "RFND":
            rf.append((t, r.Dist))
        elif k == "CTUN":
            ct.append((t, r.Alt))
        elif k == "RATE":
            rate.append((t, r))
    return of, x5, rf, ct, rate


def near(lst, t):
    best = None
    for tt, v in lst:
        if abs(tt - t) < 0.06:
            best = v
        elif tt > t + 0.06:
            break
    return best


def report(label, of, x5, rf, ct, rate):
    sel = []
    for t, o in of:
        h = near(rf, t)
        if h is not None and hmin <= h <= hmax:
            sel.append((t, o, h))
    print(f"\n== {label}: {len(sel)} flow samples with rangefinder {hmin:.2f}-{hmax:.2f} m ({len(sel) / 10:.1f} s at ~10 Hz)")
    if len(sel) < 5:
        return
    fl = [max(abs(o.flowX), abs(o.flowY)) for _, o, _ in sel]
    bd = [max(abs(o.bodyX), abs(o.bodyY)) for _, o, _ in sel]
    comp = [max(abs(o.flowX - o.bodyX), abs(o.flowY - o.bodyY)) for _, o, _ in sel]
    print(f"   flow rate |max axis| mean {st.fmean(fl):.2f} rad/s, >2.5 rad/s {100 * sum(f > 2.5 for f in fl) / len(fl):.0f}%")
    print(f"   body (roll/pitch) rate mean {st.fmean(bd):.2f} rad/s   <- how much the airframe wobbles")
    print(f"   flow minus body (= translation seen) mean {st.fmean(comp):.2f} rad/s")
    print(f"   quality mean {st.fmean(o.Qual for _, o, _ in sel):.0f}, min {min(o.Qual for _, o, _ in sel)}")
    for ax in ("X", "Y"):
        a = [getattr(o, "flow" + ax) for _, o, _ in sel]
        b = [getattr(o, "body" + ax) for _, o, _ in sel]
        if st.pstdev(b) > 1e-4 and st.pstdev(a) > 1e-4:
            slope = sum(x * y for x, y in zip(a, b)) / sum(y * y for y in b)
            print(f"   corr(flow{ax}, body{ax}) {st.correlation(a, b):+.2f}, flow/body slope {slope:.2f} (1.0 = scale right)")
    ni = [x.NI for t, x in x5 if any(abs(t - s[0]) < 0.06 for s in sel)]
    if ni:
        print(f"   EKF flow test ratio NI mean {st.fmean(ni):.0f} (>100 = rejected), rejected {100 * sum(n > 100 for n in ni) / len(ni):.0f}%")
    # rangefinder spikes vs EKF altitude
    diffs = []
    for t, h in rf:
        a = near(ct, t)
        if a is not None and a > 0.08:
            diffs.append(h - a)
    if diffs:
        print(f"   rangefinder minus EKF alt: |diff|>0.3 m in {100 * sum(abs(d) > 0.3 for d in diffs) / len(diffs):.0f}% of samples, max {max(diffs):+.2f} m")
    rr = [r for t, r in rate if any(abs(t - s[0]) < 0.06 for s in sel)]
    if rr:
        perr = st.fmean(abs(r.PDes - r.P) for r in rr)
        rerr = st.fmean(abs(r.RDes - r.R) for r in rr)
        print(f"   rate tracking error mean: roll {rerr:.1f} deg/s, pitch {perr:.1f} deg/s")


A = load(args[0], float(args[1]), float(args[2]))
B = load(args[4], float(args[5]), float(args[6]))
report(args[3], *A)
report(args[7], *B)
