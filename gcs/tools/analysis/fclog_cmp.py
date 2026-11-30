"""Compare two ArduCopter dataflash logs: parameter differences, per-motor output and
whether each axis responds in the direction the controller commands.

python -I fclog_cmp.py <logA.bin> <logB.bin>

Axis check: for a healthy copter the rate controller output (RATE.ROut/POut/YOut) and the
measured angular acceleration have the same sign (positive correlation). A clearly negative
correlation on yaw means the yaw torque is the opposite of what the mixer expects
(motor spin directions or props mirrored)."""
import math
import statistics as st
import sys
from collections import defaultdict

from pymavlink import mavutil

TYPES = ["PARM", "MSG", "EV", "ARM", "MODE", "ERR", "RCOU", "RATE", "ATT", "ESC", "CTUN", "MOTB"]


def load(path):
    m = mavutil.mavlink_connection(path, dialect="ardupilotmega")
    data = defaultdict(list)
    params = {}
    while True:
        msg = m.recv_match(type=TYPES, blocking=False)
        if msg is None:
            break
        t = msg.get_type()
        if t == "PARM":
            params[msg.Name] = msg.Value
            continue
        d = msg.to_dict()
        d["_t"] = getattr(msg, "TimeUS", 0) / 1e6
        data[t].append(d)
    return params, data


def flying_windows(data):
    """Spans where throttle out is above 0.15 while armed (from CTUN.ThO)."""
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
    return [w for w in out if w[1] - w[0] > 2.0]


def corr(a, b):
    if len(a) < 20 or st.pstdev(a) < 1e-9 or st.pstdev(b) < 1e-9:
        return float("nan")
    return st.correlation(a, b)


def axis_check(rate, t0, t1, out_key, meas_key, lag_s=0.02):
    r = [d for d in rate if t0 <= d["_t"] <= t1]
    if len(r) < 30:
        return float("nan"), 0
    # angular acceleration from a 5-sample centred difference, compared with output a little earlier
    acc, cmd = [], []
    for i in range(2, len(r) - 2):
        dt = r[i + 2]["_t"] - r[i - 2]["_t"]
        if dt <= 0:
            continue
        a = (r[i + 2][meas_key] - r[i - 2][meas_key]) / dt
        tl = r[i]["_t"] - lag_s
        j = i
        while j > 0 and r[j]["_t"] > tl:
            j -= 1
        acc.append(a)
        cmd.append(r[j][out_key])
    return corr(cmd, acc), len(acc)


def summarise(label, params, data):
    print(f"\n######## {label}")
    for k in ("MSG", "EV", "ARM", "MODE", "ERR"):
        for d in data[k]:
            body = {x: d[x] for x in d if x not in ("mavpackettype", "TimeUS", "_t")}
            print(f"  {d['_t']:8.2f} {k:4s} {body}")
    wins = flying_windows(data)
    print(f"  flying windows (ThO > 0.15): {[(round(a, 1), round(b, 1)) for a, b in wins]}")
    for t0, t1 in wins:
        print(f"\n  == window {t0:.1f} .. {t1:.1f} s ({t1 - t0:.1f} s)")
        rc = [d for d in data["RCOU"] if t0 <= d["_t"] <= t1]
        if rc:
            print("   RCOU mean/max: " + "  ".join(
                f"C{i} {st.fmean(d['C' + str(i)] for d in rc):.0f}/{max(d['C' + str(i)] for d in rc)}" for i in (1, 2, 3, 4)))
        ct = [d for d in data["CTUN"] if t0 <= d["_t"] <= t1]
        if ct:
            print(f"   ThO mean {st.fmean(d['ThO'] for d in ct):.2f}, max {max(d['ThO'] for d in ct):.2f}; "
                  f"ThH (hover est) {st.fmean(d.get('ThH', float('nan')) for d in ct):.2f}")
        rate = data["RATE"]
        r = [d for d in rate if t0 <= d["_t"] <= t1]
        if r:
            for ax, des, meas, out in (("roll", "RDes", "R", "ROut"), ("pitch", "PDes", "P", "POut"), ("yaw", "YDes", "Y", "YOut")):
                c, n = axis_check(rate, t0, t1, out, meas)
                print(f"   {ax:5s}: rate mean {st.fmean(d[meas] for d in r):+7.1f} deg/s (des {st.fmean(d[des] for d in r):+6.1f}), "
                      f"out mean {st.fmean(d[out] for d in r):+.3f}, |out|>0.9 {100 * sum(abs(d[out]) > 0.9 for d in r) / len(r):3.0f}%, "
                      f"corr(out, ang.accel) {c:+.2f} (n={n})")
        at = [d for d in data["ATT"] if t0 <= d["_t"] <= t1]
        if len(at) > 2:
            tot, prev = 0.0, at[0]["Yaw"]
            for d in at[1:]:
                dy = (d["Yaw"] - prev + 180) % 360 - 180
                tot += dy
                prev = d["Yaw"]
            print(f"   yaw turned {tot:+.0f} deg in {at[-1]['_t'] - at[0]['_t']:.1f} s (+ = clockwise seen from above)")
        esc = [d for d in data["ESC"] if t0 <= d["_t"] <= t1]
        if esc:
            by = defaultdict(list)
            for d in esc:
                by[d["Instance"]].append(d)
            print("   ESC rpm mean: " + "  ".join(
                f"#{k} {st.fmean(x['RPM'] for x in v):.0f}" for k, v in sorted(by.items())))
            if "Curr" in esc[0]:
                print("   ESC curr mean: " + "  ".join(
                    f"#{k} {st.fmean(x['Curr'] for x in v):.1f}A" for k, v in sorted(by.items())))
        mb = [d for d in data["MOTB"] if t0 <= d["_t"] <= t1]
        if mb:
            keys = [k for k in ("LiftMax", "BatVolt", "ThLimit", "ThrAvMx", "FailFlags") if k in mb[0]]
            print("   MOTB: " + ", ".join(f"{k} {min(d[k] for d in mb):.2f}..{max(d[k] for d in mb):.2f}" for k in keys))


pa, da = load(sys.argv[1])
pb, db = load(sys.argv[2])
summarise(sys.argv[1], pa, da)
summarise(sys.argv[2], pb, db)

print("\n######## key parameters (A | B)")
for k in ("FRAME_CLASS", "FRAME_TYPE", "AHRS_ORIENTATION", "MOT_PWM_TYPE", "SERVO_BLH_RVMASK", "SERVO_BLH_BDMASK",
          "SERVO_DSHOT_ESC", "SERVO1_FUNCTION", "SERVO2_FUNCTION", "SERVO3_FUNCTION", "SERVO4_FUNCTION",
          "SERVO1_REVERSED", "SERVO2_REVERSED", "SERVO3_REVERSED", "SERVO4_REVERSED", "MOT_YAW_HEADROOM",
          "MOT_THST_HOVER", "MOT_SPIN_ARM", "MOT_SPIN_MIN", "MOT_SPIN_MAX", "ATC_RAT_YAW_P", "ATC_RAT_YAW_I",
          "INS_GYRO_FILTER", "INS_HNTCH_ENABLE"):
    print(f"  {k:20s} {pa.get(k, '-')!s:>10} | {pb.get(k, '-')!s:<10}")

print("\n######## all parameter differences (A | B)")
skip = ("STAT_", "INS_ACC", "INS_GYR", "COMPASS_DEV_ID", "COMPASS_OFS", "BARO", "RC", "STATS", "FORMAT_VERSION",
        "SYSID_", "INS_TCAL", "EK3_MAG", "AHRS_TRIM")
diff = []
for k in sorted(set(pa) | set(pb)):
    va, vb = pa.get(k), pb.get(k)
    if va is None or vb is None or abs(va - vb) > 1e-6 * max(1.0, abs(va), abs(vb)):
        diff.append((k, va, vb))
for k, va, vb in diff:
    tag = "   (calibration/ID)" if k.startswith(skip) else ""
    print(f"  {k:22s} {va!s:>14} | {vb!s:<14}{tag}")
print(f"  {len(diff)} differences")
