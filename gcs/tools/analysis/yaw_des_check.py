"""Read-only: per flight, does the FC *want* to turn (DesYaw moves first) or is it being turned (Yaw moves
first, DesYaw dragged behind, yaw output saturated)?
python -I yaw_des_check.py [--timeline] <log.bin> [log2.bin ...]

ArduCopter 4.x drags the yaw target along when the yaw error exceeds about 45 deg, so DesYaw can also move
in a mechanical spin. Tell them apart by who leads:
  command:    DesYaw leads, Yaw follows; error small; yaw output not saturated.
  mechanical: Yaw leads, error stays large with sign against the turn; |YOut| near 1 (saturated)."""
import statistics as st
import sys
from collections import defaultdict

from pymavlink import mavutil

TYPES = ["ATT", "RATE", "RCOU", "CTUN", "MODE", "ARM", "MSG", "ERR", "GUIP"]


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def load(path):
    m = mavutil.mavlink_connection(path, dialect="ardupilotmega")
    data = defaultdict(list)
    while True:
        msg = m.recv_match(type=TYPES, blocking=False)
        if msg is None:
            break
        d = msg.to_dict()
        d["_t"] = getattr(msg, "TimeUS", 0) / 1e6
        data[msg.get_type()].append(d)
    return data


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
    return [w for w in out if w[1] - w[0] > 1.0]


def unwrap_total(vals):
    tot, prev = 0.0, vals[0]
    for v in vals[1:]:
        tot += wrap(v - prev)
        prev = v
    return tot


def mode_at(data, t):
    name = "?"
    for d in data["MODE"]:
        if d["_t"] <= t:
            name = d.get("Mode", d.get("ModeNum", "?"))
    return name


def avg(lst, t, key, half=0.25):
    v = [d[key] for d in lst if t - half <= d["_t"] < t + half and key in d]
    if not v:
        return float("nan")
    if key in ("Yaw", "DesYaw"):  # circular mean, so 359 and 1 average to 0, not 180
        import math
        s = sum(math.sin(math.radians(x)) for x in v)
        c = sum(math.cos(math.radians(x)) for x in v)
        return math.degrees(math.atan2(s, c)) % 360.0
    return st.fmean(v)


timeline = "--timeline" in sys.argv
for path in [a for a in sys.argv[1:] if not a.startswith("--")]:
    data = load(path)
    print(f"\n######## {path}")
    for d in data["MSG"]:
        s = d.get("Message", "")
        if any(k in s for k in ("Thrust", "yaw", "Yaw", "EKF", "Crash", "Land", "Disarm", "Arm", "failsafe", "Failsafe")):
            print(f"  {d['_t']:8.2f} MSG {s}")
    ws = spells(data)
    if not ws:
        print("  (no spell with throttle > 0.15)")
    for i, (t0, t1) in enumerate(ws, 1):
        w = lambda k: [d for d in data[k] if t0 <= d["_t"] <= t1]
        at, rt, rc, gp = w("ATT"), w("RATE"), w("RCOU"), w("GUIP")
        if len(at) < 3:
            continue
        yaw_tot = unwrap_total([d["Yaw"] for d in at])
        des_tot = unwrap_total([d["DesYaw"] for d in at])
        err = [wrap(d["DesYaw"] - d["Yaw"]) for d in at]
        dur = t1 - t0
        print(f"\n  == flight {i}: {t0:.1f} .. {t1:.1f} s ({dur:.1f} s), mode {mode_at(data, t0 + 0.5)}")
        print(f"   Yaw turned {yaw_tot:+7.0f} deg   DesYaw turned {des_tot:+7.0f} deg   (+ = clockwise from above)")
        print(f"   DesYaw-Yaw: mean {st.fmean(err):+5.1f}, max |{max(abs(e) for e in err):.0f}| deg;"
              f" share of time |err|>20: {100 * sum(abs(e) > 20 for e in err) / len(err):.0f}%")
        if rt:
            yo = [d["YOut"] for d in rt]
            print(f"   RATE: YDes mean {st.fmean(d['YDes'] for d in rt):+5.1f} deg/s, Y mean {st.fmean(d['Y'] for d in rt):+5.1f} deg/s,"
                  f" max |Y| {max(abs(d['Y']) for d in rt):.0f}; YOut mean {st.fmean(yo):+.2f}, |YOut|>0.9 {100 * sum(abs(v) > 0.9 for v in yo) / len(yo):.0f}%")
        if rc:
            ccw = st.fmean((d["C2"] + d["C3"]) / 2 for d in rc)
            cw = st.fmean((d["C1"] + d["C4"]) / 2 for d in rc)
            print(f"   motors: CCW pair (C2,C3) - CW pair (C1,C4) = {ccw - cw:+.0f}  (+ = FC pushing clockwise);"
                  f" max C2 {max(d['C2'] for d in rc)}, C3 {max(d['C3'] for d in rc)}, min C1 {min(d['C1'] for d in rc)}, C4 {min(d['C4'] for d in rc)}")
        if gp:
            print(f"   GUIP (guided targets) received: {len(gp)}; vx range {min(d.get('vX', 0) for d in gp):+.2f}..{max(d.get('vX', 0) for d in gp):+.2f}")
        # who leads: compare yaw-rate sign of DesYaw vs Yaw in 1 s steps, and whether error opposes the turn
        lead_cmd = lead_mech = 0
        t = t0 + 0.5
        while t + 1.0 <= t1:
            a0 = [d for d in at if t <= d["_t"] < t + 1.0]
            if len(a0) >= 3:
                dy = unwrap_total([d["Yaw"] for d in a0])
                dd = unwrap_total([d["DesYaw"] for d in a0])
                e = st.fmean(wrap(d["DesYaw"] - d["Yaw"]) for d in a0)
                if abs(dy) > 15:          # turning more than 15 deg/s
                    if e * dy > 0:        # target is ahead of the turn: FC asked for it
                        lead_cmd += 1
                    else:                 # target behind the turn: FC is resisting
                        lead_mech += 1
            t += 1.0
        print(f"   seconds turning >15 deg/s: FC-asked {lead_cmd}, FC-resisting {lead_mech}")
        # did the target itself move while it was NOT being dragged (|err| well under the 45 deg cap)?
        own = []
        t = t0 + 0.5
        while t + 1.0 <= t1:
            a0 = [d for d in at if t <= d["_t"] < t + 1.0]
            if len(a0) >= 3:
                dd = unwrap_total([d["DesYaw"] for d in a0])
                emax = max(abs(wrap(d["DesYaw"] - d["Yaw"])) for d in a0)
                if abs(dd) > 5 and emax < 40:
                    own.append(f"{t - t0:.1f}s:{dd:+.0f}")
            t += 1.0
        print(f"   target moved by itself (>5 deg in 1 s, not dragged): {len(own)} {' '.join(own)}")
        if timeline:
            print("     t   mode   DesYaw    Yaw    err | YDes      Y   YOut |   C1   C2   C3   C4")
            t = t0
            while t <= t1:
                print(f"   {t - t0:5.1f} {str(mode_at(data, t)):>5s} {avg(at, t, 'DesYaw'):7.0f} {avg(at, t, 'Yaw'):6.0f} "
                      f"{wrap(avg(at, t, 'DesYaw') - avg(at, t, 'Yaw')):+6.0f} | {avg(rt, t, 'YDes'):+5.0f} {avg(rt, t, 'Y'):+6.0f} {avg(rt, t, 'YOut'):+5.2f} | "
                      + " ".join(f"{avg(rc, t, 'C' + str(k)):4.0f}" for k in (1, 2, 3, 4)))
                t += 0.5
