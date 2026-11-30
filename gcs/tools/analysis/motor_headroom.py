"""Read-only: how close the motors run to their ceiling in steady hover (takeoff/landing trimmed).
python -I motor_headroom.py <log.bin> [log2.bin ...]
Ceiling = MOT_PWM_MIN + MOT_SPIN_MAX*(MOT_PWM_MAX-MOT_PWM_MIN); floor uses MOT_SPIN_MIN."""
import statistics as st
import sys
from collections import defaultdict

from pymavlink import mavutil

TYPES = ["RCOU", "CTUN", "BAT", "MOTB", "PARM", "MODE"]


def load(path):
    m = mavutil.mavlink_connection(path, dialect="ardupilotmega")
    data, parm = defaultdict(list), {}
    while True:
        msg = m.recv_match(type=TYPES, blocking=False)
        if msg is None:
            break
        if msg.get_type() == "PARM":
            parm[msg.Name] = msg.Value
            continue
        d = msg.to_dict()
        d["_t"] = getattr(msg, "TimeUS", 0) / 1e6
        data[msg.get_type()].append(d)
    return data, parm


def spells(data):
    out, cur = [], None
    for d in data["CTUN"]:
        on = d.get("ThO", 0) > 0.15
        if on and cur is None:
            cur = [d["_t"], d["_t"]]
        elif on:
            cur[1] = d["_t"]
        elif cur:
            out.append(cur)
            cur = None
    if cur:
        out.append(cur)
    return [w for w in out if w[1] - w[0] > 4.0]


def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, int(q * len(v)))]


for path in sys.argv[1:]:
    data, p = load(path)
    lo, hi = p.get("MOT_PWM_MIN", 1000), p.get("MOT_PWM_MAX", 2000)
    ceil = lo + p.get("MOT_SPIN_MAX", 0.95) * (hi - lo)
    floor = lo + p.get("MOT_SPIN_MIN", 0.15) * (hi - lo)
    print(f"\n######## {path}\n  floor {floor:.0f}, ceiling {ceil:.0f}, MOT_THST_HOVER {p.get('MOT_THST_HOVER', 0):.3f}")
    for i, (t0, t1) in enumerate(spells(data), 1):
        a, b = t0 + 2.0, t1 - 1.0          # trim takeoff spike and touchdown
        rc = [d for d in data["RCOU"] if a <= d["_t"] <= b]
        ct = [d for d in data["CTUN"] if a <= d["_t"] <= b]
        bt = [d for d in data["BAT"] if a <= d["_t"] <= b]
        mb = [d for d in data["MOTB"] if a <= d["_t"] <= b]
        if not rc:
            continue
        print(f"  == flight {i}: steady part {a:.1f} .. {b:.1f} s ({b - a:.1f} s)")
        names = {1: "C1 RR CW ", 2: "C2 FR CCW", 3: "C3 RL CCW", 4: "C4 FL CW "}
        for k in (1, 2, 3, 4):
            v = [d[f"C{k}"] for d in rc]
            print(f"   {names[k]}: mean {st.fmean(v):5.0f}  p95 {pct(v, 0.95):5.0f}  max {max(v):5.0f}  "
                  f"headroom at p95 {ceil - pct(v, 0.95):4.0f}  time >= ceiling-50: {100 * sum(x >= ceil - 50 for x in v) / len(v):4.1f}%")
        allm = [st.fmean(d[f"C{k}"] for k in (1, 2, 3, 4)) for d in rc]
        top = [max(d[f"C{k}"] for k in (1, 2, 3, 4)) for d in rc]
        print(f"   average of 4 motors: mean {st.fmean(allm):.0f} ({100 * (st.fmean(allm) - floor) / (ceil - floor):.0f}% of floor..ceiling)")
        print(f"   highest motor at each instant: mean {st.fmean(top):.0f}, p95 {pct(top, 0.95):.0f}; any motor >= ceiling-50: {100 * sum(x >= ceil - 50 for x in top) / len(top):.1f}% of time")
        if ct:
            print(f"   ThO mean {st.fmean(d['ThO'] for d in ct):.3f}, ThH {st.fmean(d.get('ThH', 0) for d in ct):.3f}")
        if bt:
            print(f"   battery {max(d['Volt'] for d in bt):.2f} -> {min(d['Volt'] for d in bt):.2f} V, current mean {st.fmean(d.get('Curr', 0) for d in bt):.1f} A")
        if mb:
            keys = [k for k in ("LiftMax", "ThLimit", "ThrAvMx", "ThrOut") if k in mb[0]]
            print("   MOTB " + ", ".join(f"{k} mean {st.fmean(d[k] for d in mb):.3f} min {min(d[k] for d in mb):.3f}" for k in keys))
