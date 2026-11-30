"""Per-flight summary for one or more ArduCopter logs: events, and for each spell with throttle up,
motor outputs, yaw rotation, how often the rate controllers saturate, height reached.
python -I fclog_flights.py <log.bin> [log2.bin ...]

Motor outputs on these drones (FRAME_TYPE 12 = BF_X): C1 rear right CW, C2 front right CCW,
C3 rear left CCW, C4 front left CW. C2+C3 high together = controller wants clockwise yaw."""
import statistics as st
import sys
from collections import defaultdict

from pymavlink import mavutil

TYPES = ["MSG", "EV", "ARM", "MODE", "ERR", "RCOU", "RATE", "ATT", "CTUN", "RFND", "VIBE", "BAT"]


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


def windows(data):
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


for path in sys.argv[1:]:
    data = load(path)
    print(f"\n######## {path}")
    for k in ("MSG", "ERR", "ARM", "MODE"):
        for d in data[k]:
            body = {x: d[x] for x in d if x not in ("mavpackettype", "TimeUS", "_t")}
            if k == "MSG" and any(s in body.get("Message", "") for s in ("ArduCopter", "ChibiOS", "DAKEFPV", "Param space", "RC Protocol", "RCOut", "New ", "Frame")):
                continue
            print(f"  {d['_t']:8.2f} {k:4s} {body}")
    ws = windows(data)
    if not ws:
        print("  (no spell with throttle > 0.15)")
    for t0, t1 in ws:
        w = lambda k: [d for d in data[k] if t0 <= d["_t"] <= t1]
        rc, ct, rt, at, rf, vb, bt = w("RCOU"), w("CTUN"), w("RATE"), w("ATT"), w("RFND"), w("VIBE"), w("BAT")
        print(f"\n  == throttle-up spell {t0:.1f} .. {t1:.1f} s ({t1 - t0:.1f} s)")
        if rc:
            print("   RCOU mean/max  C1(RR,CW) {:.0f}/{}  C2(FR,CCW) {:.0f}/{}  C3(RL,CCW) {:.0f}/{}  C4(FL,CW) {:.0f}/{}".format(
                *[x for i in (1, 2, 3, 4) for x in (st.fmean(d[f"C{i}"] for d in rc), max(d[f"C{i}"] for d in rc))]))
            ccw = st.fmean((d["C2"] + d["C3"]) / 2 for d in rc)
            cw = st.fmean((d["C1"] + d["C4"]) / 2 for d in rc)
            print(f"   CCW pair - CW pair = {ccw - cw:+.0f}  (+ = pushing clockwise yaw; 5호기 good hover about +200)")
        if ct:
            print(f"   ThO mean {st.fmean(d['ThO'] for d in ct):.2f} max {max(d['ThO'] for d in ct):.2f}; "
                  f"EKF alt max {max(d['Alt'] for d in ct):.2f} m")
        if rf:
            k = "Dist" if "Dist" in rf[0] else None
            if k:
                print(f"   rangefinder max {max(d[k] for d in rf):.2f} m")
        if rt:
            for ax, out in (("roll", "ROut"), ("pitch", "POut"), ("yaw", "YOut")):
                print(f"   {ax:5s} out mean {st.fmean(d[out] for d in rt):+.2f}, |out|>0.9 {100 * sum(abs(d[out]) > 0.9 for d in rt) / len(rt):3.0f}%")
            print(f"   yaw rate mean {st.fmean(d['Y'] for d in rt):+.0f} deg/s, max |{max(abs(d['Y']) for d in rt):.0f}| (+ = clockwise from above)")
        if len(at) > 2:
            tot, prev = 0.0, at[0]["Yaw"]
            for d in at[1:]:
                tot += (d["Yaw"] - prev + 180) % 360 - 180
                prev = d["Yaw"]
            print(f"   yaw turned {tot:+.0f} deg; roll {min(d['Roll'] for d in at):+.0f}..{max(d['Roll'] for d in at):+.0f}, "
                  f"pitch {min(d['Pitch'] for d in at):+.0f}..{max(d['Pitch'] for d in at):+.0f} deg")
        if vb:
            print(f"   vibration mean X {st.fmean(d['VibeX'] for d in vb):.1f} Y {st.fmean(d['VibeY'] for d in vb):.1f} "
                  f"Z {st.fmean(d['VibeZ'] for d in vb):.1f} m/s2")
        if bt:
            print(f"   battery {max(d['Volt'] for d in bt):.2f} -> {min(d['Volt'] for d in bt):.2f} V, current max {max(d.get('Curr', 0) for d in bt):.1f} A")
