"""UWB range bias during steady hover only, against reference (laser) ranges measured at the hover point.
python -I sd_hover_bias.py <tagN_runM.raw.log> <ref_A1_m> <ref_A2_m> <ref_A3_m> [hmin hmax]
Steady hover = armed, GUIDED (mode 4), EKF height in [hmin, hmax], |vz| < 0.15 m/s."""
import statistics as st
import sys

path = sys.argv[1]
ref = {1: float(sys.argv[2]), 2: float(sys.argv[3]), 3: float(sys.argv[4])}
hmin = float(sys.argv[5]) if len(sys.argv) > 5 else 1.15
hmax = float(sys.argv[6]) if len(sys.argv) > 6 else 1.30
C, R = {}, []
for line in open(path, encoding="utf-8", errors="replace"):
    p = line.strip().split(",")
    try:
        if p[0] == "C" and len(p) >= 15:
            C[int(p[1])] = dict(x=int(p[2]) / 1000, y=int(p[3]) / 1000, h=-int(p[4]) / 1000, vz=int(p[7]) / 1000,
                                mode=int(p[13]), armed=int(p[14]))
        elif p[0] == "R" and len(p) >= 5 and p[4] == "1":
            R.append((int(p[1]), int(p[2]), int(p[3]) / 1000))
    except ValueError:
        pass
frames = sorted(C)


def state(fr):
    """nearest FC line at or before this frame (FC lines come about every frame)."""
    lo, hi = 0, len(frames) - 1
    if fr < frames[0]:
        return None
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if frames[mid] <= fr:
            lo = mid
        else:
            hi = mid - 1
    f = frames[lo]
    return C[f] if fr - f <= 5 else None


ok = [(fr, a, d) for fr, a, d in R
      if (s := state(fr)) and s["armed"] and s["mode"] == 4 and hmin <= s["h"] <= hmax and abs(s["vz"]) < 0.15]
if not ok:
    sys.exit("no steady-hover samples")
f0, f1 = min(o[0] for o in ok), max(o[0] for o in ok)
print(f"steady hover samples from frame {f0} to {f1} ({(f1 - f0) * 0.02:.1f} s span), EKF h {hmin}-{hmax} m, GUIDED, |vz|<0.15")
xs = [state(fr)["x"] for fr, _, _ in ok]
ys = [state(fr)["y"] for fr, _, _ in ok]
print(f"EKF horizontal during these samples: x std {100 * st.pstdev(xs):.1f} cm, y std {100 * st.pstdev(ys):.1f} cm")


def trimmed(v, frac=0.1):
    v = sorted(v)
    k = int(len(v) * frac)
    return st.fmean(v[k:len(v) - k]) if len(v) > 2 * k else st.fmean(v)


print(f"\n{'':4s} {'n':>4s} {'mean':>7s} {'median':>7s} {'trim10%':>7s} {'std mm':>7s} | ref   | bias(median) bias(trim)")
for a in (1, 2, 3):
    v = [d for fr, an, d in ok if an == a]
    med, tm = st.median(v), trimmed(v)
    print(f"A{a}: {len(v):4d} {st.fmean(v):7.3f} {med:7.3f} {tm:7.3f} {1000 * st.pstdev(v):7.1f} | {ref[a]:.3f} | "
          f"{100 * (med - ref[a]):+6.1f} cm   {100 * (tm - ref[a]):+6.1f} cm")
print("\nbias (median - ref) per 10 s block:")
blk = 500
b = f0
while b <= f1:
    row = []
    for a in (1, 2, 3):
        v = [d for fr, an, d in ok if an == a and b <= fr < b + blk]
        row.append(f"A{a} {100 * (st.median(v) - ref[a]):+5.1f}" if len(v) >= 5 else f"A{a}   -  ")
    print(f"  {(b - f0) * 0.02:5.0f}-{(b - f0 + blk) * 0.02:3.0f} s  " + "   ".join(row) + " cm")
    b += blk
