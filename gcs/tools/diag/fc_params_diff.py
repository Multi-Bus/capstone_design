"""Read-only: fetch ALL parameters from a live FC and diff them against one or more reference logs.
python -I fc_params_diff.py <COMx> <ref1.bin> [ref2.bin ...]
Also saves the live parameter list next to this script as params_<serial-ish>.parm."""
import os
import sys
import time

from pymavlink import mavutil

CAL = ("STAT_", "INS_ACC", "INS_GYR", "INS_TCAL", "COMPASS_DEV_ID", "COMPASS_OFS", "BARO", "AHRS_TRIM",
       "FORMAT_VERSION", "SYSID_SW", "RC", "STATS")

m = mavutil.mavlink_connection(sys.argv[1], baud=115200)
if m.wait_heartbeat(timeout=10) is None:
    sys.exit("heartbeat 없음")
m.mav.param_request_list_send(m.target_system, m.target_component)
live, total, last = {}, None, time.time()
while time.time() - last < 3.0:
    p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
    if p is None:
        continue
    live[p.param_id.rstrip("\x00")] = p.param_value
    total = p.param_count
    last = time.time()
    if total and len(live) >= total:
        break
# retry missing indices one by one
if total and len(live) < total:
    for idx in range(total):
        m.mav.param_request_read_send(m.target_system, m.target_component, b"", idx)
        p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if p:
            live[p.param_id.rstrip("\x00")] = p.param_value
print(f"live FC: {len(live)} / {total} parameters")
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), f"params_live_{sys.argv[1]}.parm")
with open(out, "w", encoding="utf-8") as f:
    for k in sorted(live):
        f.write(f"{k},{live[k]:.7g}\n")
print(f"saved {out}")


def log_params(path):
    lg = mavutil.mavlink_connection(path, dialect="ardupilotmega")
    ref, other = {}, 0
    while True:
        r = lg.recv_msg()
        if r is None:
            break
        if r.get_type() == "PARM":
            ref[r.Name] = r.Value
        elif ref:
            other += 1
            if other > 3000:
                break
    return ref


refs = [(p, log_params(p)) for p in sys.argv[2:]]
names = sorted(set(live).union(*[set(r) for _, r in refs]))


def differs(a, b):
    if a is None or b is None:
        return a is not b
    return abs(a - b) > 1e-5 * max(1.0, abs(a), abs(b))


hdr = " | ".join(os.path.basename(os.path.dirname(os.path.dirname(p))) for p, _ in refs)
print(f"\n{'parameter':22s} {'live':>12s} | {hdr}")
nreal = 0
for cal_pass in (False, True):
    if cal_pass:
        print("\n-- calibration / counters (expected to differ) --")
    for k in names:
        is_cal = k.startswith(CAL)
        if is_cal != cal_pass:
            continue
        a = live.get(k)
        vals = [r.get(k) for _, r in refs]
        if any(differs(a, v) for v in vals):
            fmt = lambda x: "-" if x is None else f"{x:.6g}"
            print(f"{k:22s} {fmt(a):>12s} | " + " | ".join(fmt(v) for v in vals))
            if not cal_pass:
                nreal += 1
print(f"\n{nreal} non-calibration differences")
