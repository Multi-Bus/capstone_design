"""Fit anchor (x, y) from tape ranges (tape_ranges.csv). Standard library only.

python fit_anchors.py        -> anchors from all points (set d) and residuals
python fit_anchors.py c      -> only the points of sets b and c
Anchor heights are measured and kept fixed. Output frame = user frame (x, y);
the program file (anchors_*.csv) stores (y, x): x forward = user +y, y right = user +x.
"""
import csv, math, sys

Z = {"A1": 2.48, "A2": 2.40, "A3": 2.50}
H = 1.0  # tape was held 1.0 m above each point
upto = sys.argv[1] if len(sys.argv) > 1 else "d"
rows = [r for r in csv.DictReader(l for l in open("tape_ranges.csv", encoding="utf-8") if not l.startswith("#"))
        if r["set"] <= upto]
pts = [(r["point"], float(r["x_m"]), float(r["y_m"]), {a: float(r[a + "_m"]) for a in Z}) for r in rows]

def fit(a):
    """Gauss-Newton on (x, y) for one anchor."""
    x, y = 0.0, 0.0
    for _ in range(50):
        jtj = [[0.0, 0.0], [0.0, 0.0]]; jtr = [0.0, 0.0]
        for _, px, py, r in pts:
            d = math.sqrt((x - px) ** 2 + (y - py) ** 2 + (Z[a] - H) ** 2)
            e = d - r[a]; g = ((x - px) / d, (y - py) / d)
            for i in range(2):
                jtr[i] += g[i] * e
                for j in range(2):
                    jtj[i][j] += g[i] * g[j]
        det = jtj[0][0] * jtj[1][1] - jtj[0][1] * jtj[1][0]
        dx = (jtj[1][1] * jtr[0] - jtj[0][1] * jtr[1]) / det
        dy = (jtj[0][0] * jtr[1] - jtj[1][0] * jtr[0]) / det
        x, y = x - dx, y - dy
        if abs(dx) + abs(dy) < 1e-9:
            break
    res = [(n, math.sqrt((x - px) ** 2 + (y - py) ** 2 + (Z[a] - H) ** 2) - r[a]) for n, px, py, r in pts]
    return x, y, res

print(f"points: {', '.join(p[0] for p in pts)} ({len(pts) * 3} ranges)")
print("anchor  user x   user y   z     program (fwd, right)  rms     max")
for a in Z:
    x, y, res = fit(a)
    rms = math.sqrt(sum(e * e for _, e in res) / len(res))
    worst = max(res, key=lambda t: abs(t[1]))
    print(f"{a}    {x:+.3f}  {y:+.3f}  {Z[a]:.2f}  ({y:+.3f}, {x:+.3f})      {rms*100:.1f} cm  {worst[1]*100:+.1f} cm at {worst[0]}")
