"""Find motor-test steps in ArduCopter logs (one output above idle, others idle) and report
which output, its command, and the battery current/voltage while it ran.
python -I fclog_motortest.py <log.bin> [...]"""
import statistics as st
import sys
from collections import defaultdict

from pymavlink import mavutil

NAMES = {1: "C1 rear right (B, CW)", 2: "C2 front right (A, CCW)", 3: "C3 rear left (C, CCW)", 4: "C4 front left (D, CW)"}

for path in sys.argv[1:]:
    m = mavutil.mavlink_connection(path, dialect="ardupilotmega")
    rc, bat = [], []
    while True:
        r = m.recv_match(type=["RCOU", "BAT"], blocking=False)
        if r is None:
            break
        t = r.TimeUS / 1e6
        if r.get_type() == "RCOU":
            rc.append((t, [r.C1, r.C2, r.C3, r.C4]))
        else:
            bat.append((t, r.Volt, r.Curr))
    idle = min(min(v) for _, v in rc) if rc else 1000
    steps, cur = [], None
    for t, v in rc:
        active = [i + 1 for i, x in enumerate(v) if x > idle + 30]
        key = (active[0], v[active[0] - 1]) if len(active) == 1 else None
        if key and cur and cur["ch"] == key[0] and abs(cur["pwm"] - key[1]) <= 5:
            cur["t1"] = t
        else:
            if cur:
                steps.append(cur)
            cur = {"ch": key[0], "pwm": key[1], "t0": t, "t1": t} if key else None
    if cur:
        steps.append(cur)
    steps = [s for s in steps if s["t1"] - s["t0"] >= 0.8]
    print(f"\n######## {path}: idle output {idle}, {len(steps)} single-motor steps")
    base = [c for t, v, c in bat if not any(s["t0"] - 3 <= t <= s["t1"] + 3 for s in steps)]
    if base:
        print(f"   current with no motor running: {st.fmean(base):.2f} A")
    by = defaultdict(list)
    for s in steps:
        b = [(v, c) for t, v, c in bat if s["t0"] + 0.4 <= t <= s["t1"]]
        ca = st.fmean(c for _, c in b) if b else float("nan")
        va = st.fmean(v for v, _ in b) if b else float("nan")
        by[(s["ch"], s["pwm"])].append(ca)
        print(f"   {s['t0']:8.1f}  {NAMES[s['ch']]:24s} pwm {s['pwm']}  {s['t1'] - s['t0']:4.1f} s  current {ca:5.2f} A  volt {va:.2f}")
    if by:
        print("   -- mean current per motor and command --")
        for (ch, pwm), cs in sorted(by.items(), key=lambda x: (x[0][1], x[0][0])):
            print(f"   pwm {pwm}  {NAMES[ch]:24s} {st.fmean(cs):5.2f} A  (n={len(cs)})")
