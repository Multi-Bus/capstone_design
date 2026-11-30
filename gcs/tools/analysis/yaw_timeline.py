"""Yaw timeline for one flight window: both IMUs' yaw rate, controller yaw output, motor outputs.
python -I yaw_timeline.py <log.bin> <t0> <t1>"""
import statistics as st
import sys
from collections import defaultdict

from pymavlink import mavutil

t0, t1 = float(sys.argv[2]), float(sys.argv[3])
m = mavutil.mavlink_connection(sys.argv[1], dialect="ardupilotmega")
data = defaultdict(list)
while True:
    msg = m.recv_match(type=["IMU", "RATE", "RCOU", "CTUN"], blocking=False)
    if msg is None:
        break
    t = msg.TimeUS / 1e6
    if t0 - 1 <= t <= t1 + 1:
        d = msg.to_dict()
        d["_t"] = t
        key = msg.get_type() + (str(d.get("I", "")) if msg.get_type() == "IMU" else "")
        data[key].append(d)

print("IMU instances:", sorted(k for k in data if k.startswith("IMU")))
for k in sorted(k for k in data if k.startswith("IMU")):
    w = [d for d in data[k] if t0 <= d["_t"] <= t1]
    if w:
        print(f"  {k}: GyrZ mean {st.fmean(d['GyrZ'] for d in w) * 57.2958:+.1f} deg/s over {len(w)} samples")

print("\n t     IMU0 IMU1 (deg/s, +=CW from above)  YDes  YOut | C1(RR,CW) C2(FR,CCW) C3(RL,CCW) C4(FL,CW) | ThO")


def avg(lst, t, key, scale=1.0):
    v = [d[key] for d in lst if t - 0.25 <= d["_t"] < t + 0.25]
    return st.fmean(v) * scale if v else float("nan")


t = t0
while t <= t1:
    i0 = avg(data["IMU0"], t, "GyrZ", 57.2958)
    i1 = avg(data["IMU1"], t, "GyrZ", 57.2958)
    print(f"{t - t0:5.1f}  {i0:+6.0f} {i1:+6.0f}                     {avg(data['RATE'], t, 'YDes'):+6.0f} {avg(data['RATE'], t, 'YOut'):+5.2f} | "
          + "  ".join(f"{avg(data['RCOU'], t, 'C' + str(i)):8.0f}" for i in (1, 2, 3, 4))
          + f"  | {avg(data['CTUN'], t, 'ThO'):.2f}")
    t += 0.5
