"""Split an N6 SD run into on-ground-before-takeoff / hover / on-ground-after-landing using the FC (C) lines,
and report per-anchor UWB range statistics in each phase, plus EKF horizontal drift during hover.
python -I sd_hover_ranges.py <tagN_runM.raw.log> [hover_min_h]"""
import statistics as st
import sys

path = sys.argv[1]
hmin = float(sys.argv[2]) if len(sys.argv) > 2 else 1.10
C, R = [], []
for line in open(path, encoding="utf-8", errors="replace"):
    p = line.strip().split(",")
    try:
        if p[0] == "C" and len(p) >= 15:
            C.append((int(p[1]), int(p[2]) / 1000, int(p[3]) / 1000, -int(p[4]) / 1000, int(p[14])))
        elif p[0] == "R" and len(p) >= 5 and p[4] == "1":
            R.append((int(p[1]), int(p[2]), int(p[3]) / 1000))
    except ValueError:
        pass
armed = [c for c in C if c[4]]
if not armed:
    sys.exit("no armed segment")
fa0, fa1 = armed[0][0], armed[-1][0]
hover = [c for c in armed if c[3] >= hmin]
fh0, fh1 = hover[0][0], hover[-1][0]
phases = {
    "ground before takeoff (10 s)": (fa0 - 500, fa0 - 1),
    f"hover (EKF h >= {hmin} m)": (fh0, fh1),
    "ground after landing (10 s)": (fa1 + 1, fa1 + 500),
}
print(f"armed frames {fa0}-{fa1}, hover frames {fh0}-{fh1} ({(fh1 - fh0) * 0.02:.1f} s)")
hx = [c[1] for c in hover]
hy = [c[2] for c in hover]
hh = [c[3] for c in hover]
print(f"hover: EKF height mean {st.fmean(hh):.2f} m (std {100 * st.pstdev(hh):.1f} cm), "
      f"x {min(hx):+.2f}..{max(hx):+.2f}, y {min(hy):+.2f}..{max(hy):+.2f} m (std {100 * st.pstdev(hx):.1f} / {100 * st.pstdev(hy):.1f} cm)")
for name, (a, b) in phases.items():
    print(f"\n== {name}: frames {a}-{b}")
    for an in (1, 2, 3):
        v = [r[2] for r in R if r[1] == an and a <= r[0] <= b]
        if v:
            print(f"   A{an}: n {len(v):3d}  mean {st.fmean(v):.3f} m  median {st.median(v):.3f}  std {1000 * st.pstdev(v):5.1f} mm  "
                  f"range {min(v):.3f}..{max(v):.3f}")
        else:
            print(f"   A{an}: no data")
