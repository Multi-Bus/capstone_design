"""Per-anchor range statistics from an N6 SD run (R lines: R,frame,anchor,mm,ok,...).
python -I sd_range_stats.py <tagN_runM.raw.log> [frame_from frame_to]"""
import statistics as st
import sys

path = sys.argv[1]
f0 = int(sys.argv[2]) if len(sys.argv) > 2 else None
f1 = int(sys.argv[3]) if len(sys.argv) > 3 else None
frames, rng, cnt = set(), {1: [], 2: [], 3: []}, {1: 0, 2: 0, 3: 0}
for line in open(path, encoding="utf-8", errors="replace"):
    p = line.strip().split(",")
    if p[0] == "F" and len(p) > 1 and p[1].isdigit():
        frames.add(int(p[1]))
    if p[0] != "R" or len(p) < 5:
        continue
    try:
        fr, a, mm, ok = int(p[1]), int(p[2]), int(p[3]), p[4] == "1"
    except ValueError:
        continue
    if (f0 is not None and fr < f0) or (f1 is not None and fr > f1) or a not in rng:
        continue
    cnt[a] += 1
    if ok:
        rng[a].append(mm / 1000)
nf = len([x for x in frames if (f0 is None or x >= f0) and (f1 is None or x <= f1)])
print(f"frames seen {nf} ({nf * 0.02:.1f} s), own slots expected about {nf / 6:.0f} (6-tag round robin)")
for a in (1, 2, 3):
    v = rng[a]
    if v:
        print(f"  A{a}: {len(v)}/{cnt[a]} valid, mean {st.fmean(v):.3f} m, std {1000 * st.pstdev(v):.1f} mm, "
              f"min {min(v):.3f}, max {max(v):.3f}")
    else:
        print(f"  A{a}: 0/{cnt[a]} valid")
