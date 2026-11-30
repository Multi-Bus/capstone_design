"""Summarise an ArduCopter dataflash log for a short hover attempt.
python -I fclog_peek.py <log.bin>"""
import math
import statistics as st
import sys
from collections import defaultdict

from pymavlink import mavutil

TYPES = ["MSG", "MODE", "ERR", "EV", "ARM", "CTUN", "RFND", "OF", "XKF1", "XKF4", "XKF5", "VIBE", "ATT", "RCOU",
         "BAT", "PSCN", "PSCE", "PSCD", "RATE"]
m = mavutil.mavlink_connection(sys.argv[1], dialect="ardupilotmega")
data = defaultdict(list)
while True:
    msg = m.recv_match(type=TYPES, blocking=False)
    if msg is None:
        break
    d = msg.to_dict()
    d["_t"] = getattr(msg, "TimeUS", 0) / 1e6
    data[msg.get_type()].append(d)

print("counts:", {k: len(v) for k, v in sorted(data.items())})
print("\n== messages / modes / events / errors ==")
for k in ("MSG", "MODE", "ERR", "EV", "ARM"):
    for d in data[k]:
        body = {x: d[x] for x in d if x not in ("mavpackettype", "TimeUS", "_t")}
        print(f"  {d['_t']:8.2f} {k:4s} {body}")


def first(dl, *names):
    for n in names:
        if dl and n in dl[0]:
            return n
    return None


arm_t = [d["_t"] for d in data["ARM"]]
t0 = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
t1 = float(sys.argv[3]) if len(sys.argv) > 3 else 1e9
print(f"\nanalysis window {t0:.2f} .. {t1:.2f} s")


def win(k):
    return [d for d in data[k] if t0 <= d["_t"] <= t1]


v = win("VIBE")
if v:
    print(f"\nVIBE: max X {max(d['VibeX'] for d in v):.1f} Y {max(d['VibeY'] for d in v):.1f} Z {max(d['VibeZ'] for d in v):.1f} m/s2, "
          f"mean Z {st.fmean(d['VibeZ'] for d in v):.1f}, clip {max(d.get('Clip', 0) for d in v)}")
of = win("OF")
if of:
    q = [d["Qual"] for d in of]
    print(f"OF: quality mean {st.fmean(q):.0f}, min {min(q)}, samples {len(of)}")
    for ax in ("X", "Y"):
        fx, bx = [d["flow" + ax] for d in of], [d["body" + ax] for d in of]
        if len(fx) > 10 and st.pstdev(bx) > 1e-4:
            corr = st.correlation(fx, bx)
            slope = sum(a * b for a, b in zip(fx, bx)) / sum(b * b for b in bx)
            print(f"   flow{ax} vs body{ax}: correlation {corr:+.2f}, flow/body ratio {slope:.2f}, body rate std {st.pstdev(bx):.3f} rad/s")
x4 = win("XKF4")
if x4:
    for n in ("SV", "SP", "SH", "SM", "SVT"):
        if n in x4[0]:
            vals = [d[n] for d in x4]
            print(f"XKF4 {n}: max {max(vals):.2f}, mean {st.fmean(vals):.2f}  (>1 = measurement rejected)")
    for n in ("FS", "TS", "SS", "GPS", "PI"):
        if n in x4[0]:
            print(f"XKF4 {n}: values {sorted(set(d[n] for d in x4))}")
x5 = win("XKF5")
if x5:
    keys = [k for k in ("FIX", "FIY", "AFI", "HAGL", "offset", "RI", "meaRng", "errHAGL") if k in x5[0]]
    print("XKF5 ranges: " + ", ".join(f"{k} {min(d[k] for d in x5):.2f}..{max(d[k] for d in x5):.2f}" for k in keys))
b = win("BAT")
if b:
    print(f"BAT: volt {max(d['Volt'] for d in b):.2f} -> min {min(d['Volt'] for d in b):.2f} V, current max {max(d.get('Curr', 0) for d in b):.1f} A")
rc = win("RCOU")
if rc:
    for i in (1, 2, 3, 4):
        k = f"C{i}"
        print(f"RCOU {k}: mean {st.fmean(d[k] for d in rc):.0f}, max {max(d[k] for d in rc)}", end="  ")
    print()
    print("RCOU per 0.5 s (C1 C2 C3 C4):")
    tt = t0
    while tt <= t1:
        r = [d for d in rc if abs(d["_t"] - tt) <= 0.25]
        if r:
            print(f"   {tt - t0:5.1f}  " + "  ".join(str(r[-1]["C" + str(i)]) for i in (1, 2, 3, 4)))
        tt += 0.5
    print()

print("\n== per 0.5 s: t  RFND  EKFalt  DAlt  ThO  OFq  Yaw  DesYaw  Roll Pitch  VN  VE  PN  PE  VibeZ ==")
ct, rf, at, x1 = win("CTUN"), win("RFND"), win("ATT"), win("XKF1")
rfk = first(rf, "Dist", "Dist1")


def near(lst, t, key):
    best = None
    for d in lst:
        if d["_t"] > t + 0.25:
            break
        if abs(d["_t"] - t) <= 0.25:
            best = d
    return best[key] if best and key in best else float("nan")


t = t0
while t <= t1 + 0.01:
    x1d = [d for d in x1 if abs(d["_t"] - t) <= 0.25 and d.get("C", 0) == 0]
    xa = x1d[-1] if x1d else None
    print(f"{t - t0:5.1f} {near(rf, t, rfk) if rfk else float('nan'):5.2f} {near(ct, t, 'Alt'):5.2f} {near(ct, t, 'DAlt'):5.2f} "
          f"{near(ct, t, 'ThO'):4.2f} {near(of, t, 'Qual'):4.0f} {near(at, t, 'Yaw'):6.1f} {near(at, t, 'DesYaw'):6.1f} "
          f"{near(at, t, 'Roll'):5.1f} {near(at, t, 'Pitch'):5.1f} "
          + (f"{xa['VN']:5.2f} {xa['VE']:5.2f} {xa['PN']:5.2f} {xa['PE']:5.2f}" if xa else "  -     -     -     -  ")
          + f" {near(v, t, 'VibeZ'):5.1f}")
    t += 0.5
