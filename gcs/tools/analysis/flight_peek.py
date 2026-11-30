"""Quick look at armed segments in an N6 SD log: EKF height, drift, attitude, mode, and UWB ranges.
python -I flight_peek.py <tag0_runN.raw.log>"""
import statistics as st
import sys

MODES = {0: "STABILIZE", 2: "ALT_HOLD", 4: "GUIDED", 5: "LOITER", 9: "LAND", 20: "GUIDED_NOGPS"}
C, R = [], []
for line in open(sys.argv[1], encoding="utf-8", errors="replace"):
    p = line.strip().split(",")
    if p[0] == "C" and len(p) >= 15:
        try:
            C.append(dict(f=int(p[1]), x=int(p[2]) / 1000, y=int(p[3]) / 1000, z=int(p[4]) / 1000,
                          vx=int(p[5]) / 1000, vy=int(p[6]) / 1000, vz=int(p[7]) / 1000,
                          roll=int(p[8]) / 100, pitch=int(p[9]) / 100, yaw=int(p[10]) / 100,
                          mode=int(p[13]), armed=int(p[14])))
        except ValueError:
            pass
    elif p[0] == "R" and len(p) >= 6:
        try:
            R.append(dict(f=int(p[1]), a=int(p[2]), mm=int(p[3]), ok=p[4] == "1"))
        except ValueError:
            pass

segs, cur = [], None
for c in C:
    if c["armed"] and cur is None:
        cur = [c]
    elif c["armed"]:
        cur.append(c)
    elif cur:
        segs.append(cur)
        cur = None
if cur:
    segs.append(cur)
print(f"C lines {len(C)}, R lines {len(R)}, armed segments {len(segs)}")
for i, s in enumerate(segs, 1):
    f0, f1 = s[0]["f"], s[-1]["f"]
    h = [-c["z"] for c in s]
    modes = []
    for c in s:
        name = MODES.get(c["mode"], str(c["mode"]))
        if not modes or modes[-1] != name:
            modes.append(name)
    print(f"\n== armed segment {i}: frames {f0}-{f1} ({(f1 - f0) * 0.02:.1f} s), modes {' > '.join(modes)}")
    print(f"   EKF height (-z): start {h[0]:+.2f} m, max {max(h):+.2f}, min {min(h):+.2f}, end {h[-1]:+.2f}")
    top = [c for c in s if -c["z"] > max(h) - 0.15]
    if len(top) > 5:
        print(f"   near top ({len(top)} samples): height {st.fmean(-c['z'] for c in top):+.2f} m, "
              f"x span {max(c['x'] for c in top) - min(c['x'] for c in top):.2f} m, "
              f"y span {max(c['y'] for c in top) - min(c['y'] for c in top):.2f} m")
    print(f"   EKF horizontal: x {s[0]['x']:+.2f} -> {s[-1]['x']:+.2f}, y {s[0]['y']:+.2f} -> {s[-1]['y']:+.2f}, "
          f"max |v| {max((c['vx'] ** 2 + c['vy'] ** 2) ** 0.5 for c in s):.2f} m/s")
    print(f"   attitude: roll {min(c['roll'] for c in s):+.1f}..{max(c['roll'] for c in s):+.1f} deg, "
          f"pitch {min(c['pitch'] for c in s):+.1f}..{max(c['pitch'] for c in s):+.1f} deg, "
          f"yaw {s[0]['yaw']:+.1f} -> {s[-1]['yaw']:+.1f}")
    rr = [r for r in R if f0 <= r["f"] <= f1]
    for a in (1, 2, 3):
        v = [r["mm"] / 1000 for r in rr if r["a"] == a and r["ok"]]
        n = len([r for r in rr if r["a"] == a])
        if v:
            print(f"   UWB A{a}: {len(v)}/{n} valid, {v[0]:.2f} -> {v[-1]:.2f} m, range {min(v):.2f}..{max(v):.2f} m")
        else:
            print(f"   UWB A{a}: 0/{n} valid")
    # 1 s summary of height and ranges
    print("   per second: t  EKFh  A1  A2  A3")
    step = 50
    for k in range(0, len(s), step):
        c = s[k]
        fr = c["f"]
        near = {a: [r["mm"] / 1000 for r in rr if r["a"] == a and r["ok"] and abs(r["f"] - fr) <= 25] for a in (1, 2, 3)}
        row = " ".join(f"{st.fmean(near[a]):5.2f}" if near[a] else "  -  " for a in (1, 2, 3))
        print(f"   {(fr - f0) * 0.02:5.1f} {-c['z']:+5.2f}  {row}  roll {c['roll']:+5.1f} pitch {c['pitch']:+5.1f} {MODES.get(c['mode'], c['mode'])}")
