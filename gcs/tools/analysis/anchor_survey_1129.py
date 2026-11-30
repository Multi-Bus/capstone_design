"""New site 2026-11-29 evening. Frame = map frame: A = (0,0), x = forward (drone heading), y = right.
B = 2 m left of A, C = 2 m right, D = 2 m behind. Laser at 1.0 m height to each anchor."""
import math
import sys

LASER_H = 1.0
Z = {"A1": 2.45, "A2": 2.48, "A3": 2.50}
P = {"A": (0.0, 0.0), "B": (0.0, -2.0), "C": (0.0, 2.0), "D": (-2.0, 0.0)}
L = {"A": {"A1": 5.47, "A2": 5.24, "A3": 4.40},
     "B": {"A1": 3.82, "A2": 7.20, "A3": 4.55},
     "C": {"A1": 7.24, "A2": 3.36, "A3": 5.04},
     "D": {"A1": 6.52, "A2": 5.37, "A3": 2.68}}


def solve(a, x, y, z, free_z=False, pts=None, w=None):
    pts = pts or list(P)
    for _ in range(500):
        n = 3 if free_z else 2
        A = [[0.0] * n for _ in range(n)]
        g = [0.0] * n
        for k in pts:
            px, py = P[k]
            d = math.sqrt((x - px) ** 2 + (y - py) ** 2 + (z - LASER_H) ** 2)
            r = L[k][a] - d
            j = [(x - px) / d, (y - py) / d, (z - LASER_H) / d][:n]
            for i in range(n):
                g[i] += j[i] * r
                for m in range(n):
                    A[i][m] += j[i] * j[m]
        for i in range(n):
            A[i][i] += 1e-9
        s = gauss(A, g)
        x, y = x + 0.7 * s[0], y + 0.7 * s[1]
        if free_z:
            z += 0.7 * s[2]
        if max(abs(v) for v in s) < 1e-11:
            break
    res = {k: L[k][a] - math.sqrt((x - P[k][0]) ** 2 + (y - P[k][1]) ** 2 + (z - LASER_H) ** 2) for k in pts}
    return (x, y, z), res


def gauss(A, b):
    n = len(b)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for c in range(n):
        piv = max(range(c, n), key=lambda i: abs(M[i][c]))
        M[c], M[piv] = M[piv], M[c]
        for i in range(n):
            if i != c:
                f = M[i][c] / M[c][c]
                M[i] = [M[i][j] - f * M[c][j] for j in range(n + 1)]
    return [M[i][n] / M[i][i] for i in range(n)]


def rms(res):
    return math.sqrt(sum(v * v for v in res.values()) / len(res))


def best(a, free_z=False, pts=None):
    c = [solve(a, sx, sy, Z[a], free_z, pts) for sx in (-6, -3, 0, 3, 6) for sy in (-6, -3, 0, 3, 6)]
    c.sort(key=lambda t: rms(t[1]))
    return c


sol = {}
print("4 points, measured height:")
for a in Z:
    c = best(a)
    (x, y, z), res = c[0]
    other = next((t for t in c if math.dist(t[0][:2], (x, y)) > 0.5), None)
    sol[a] = (x, y, z)
    print(f"  {a}: x {x:+.3f} y {y:+.3f} z {z:.2f} | res cm " + " ".join(f"{k}{100 * v:+.1f}" for k, v in res.items())
          + f" | rms {100 * rms(res):.1f}" + (f" | next-best rms {100 * rms(other[1]):.1f} at ({other[0][0]:+.2f},{other[0][1]:+.2f})" if other else ""))
print("\n4 points, height free (check):")
for a in Z:
    (x, y, z), res = solve(a, *sol[a], free_z=True)
    print(f"  {a}: x {x:+.3f} y {y:+.3f} z {z:.2f} (measured {Z[a]:.2f}) | res cm "
          + " ".join(f"{k}{100 * v:+.1f}" for k, v in res.items()) + f" | rms {100 * rms(res):.1f}")
print("\nleave-one-out (measured height): drop point -> anchor xy, rms of remaining, error predicted at dropped point")
for a in Z:
    for drop in P:
        pts = [k for k in P if k != drop]
        (x, y, z), res = best(a, pts=pts)[0]
        dd = math.sqrt((x - P[drop][0]) ** 2 + (y - P[drop][1]) ** 2 + (z - LASER_H) ** 2)
        print(f"  {a} w/o {drop}: ({x:+.2f},{y:+.2f}) rms {100 * rms(res):.1f} cm, {drop} predicted {dd:.3f} vs laser {L[drop][a]:.2f} ({100 * (L[drop][a] - dd):+.1f} cm)")
print("\nanchor horizontal spacing:", {f"{p}-{q}": round(math.dist(sol[p][:2], sol[q][:2]), 2)
                                  for p, q in (("A1", "A2"), ("A2", "A3"), ("A1", "A3"))})
if "--out" in sys.argv:
    out = sys.argv[sys.argv.index("--out") + 1]
    with open(out, "w", encoding="utf-8-sig") as f:
        f.write("# 2026-11-29 new room. Frame: A=(0,0), x forward (drone heading), y right, z up from floor (m). "
                "(x,y) least squares of 12 laser ranges at 1.0 m (A, B=2 m left, C=2 m right, D=2 m behind), z measured\n")
        f.write("name,x_m,y_m,z_m\n")
        for a in Z:
            f.write(f"{a},{sol[a][0]:.3f},{sol[a][1]:.3f},{sol[a][2]:.2f}\n")
    print("saved", out)
