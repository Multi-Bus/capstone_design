"""Read-only FC health check over USB: heartbeat, sensor health bits, board voltage, IMUs, baro, messages.
Uses SET_MESSAGE_INTERVAL (not saved) and REQUEST_MESSAGE only; never writes parameters.

python -I fc_health.py <COMx> [seconds]"""
import statistics as st
import sys
import time
from collections import defaultdict

from pymavlink import mavutil

port = sys.argv[1]
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
m = mavutil.mavlink_connection(port, baud=115200)
hb = m.wait_heartbeat(timeout=10)
if hb is None:
    sys.exit("heartbeat 없음 (펌웨어가 안 돌거나 부트로더 상태)")
ML = mavutil.mavlink
print(f"heartbeat: type {hb.type}, autopilot {hb.autopilot}, system_status {hb.system_status}, "
      f"armed {bool(hb.base_mode & ML.MAV_MODE_FLAG_SAFETY_ARMED)}")

MSGS = {"SYS_STATUS": 1, "POWER_STATUS": 125, "RAW_IMU": 27, "SCALED_IMU2": 116, "SCALED_IMU3": 129,
        "SCALED_PRESSURE": 29, "BATTERY_STATUS": 147, "ATTITUDE": 30, "MEMINFO": 152, "DISTANCE_SENSOR": 132,
        "OPTICAL_FLOW": 100, "EKF_STATUS_REPORT": 193, "SYSTEM_TIME": 2}
for mid in MSGS.values():
    m.mav.command_long_send(m.target_system, m.target_component, ML.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                            mid, 200000, 0, 0, 0, 0, 0)
m.mav.command_long_send(m.target_system, m.target_component, ML.MAV_CMD_REQUEST_MESSAGE, 0,
                        148, 0, 0, 0, 0, 0, 0)  # AUTOPILOT_VERSION

got = defaultdict(list)
texts = []
end = time.time() + secs
while time.time() < end:
    r = m.recv_match(blocking=True, timeout=0.5)
    if r is None:
        continue
    t = r.get_type()
    if t == "STATUSTEXT":
        texts.append(r.text)
    elif t != "BAD_DATA":
        got[t].append(r)

av = got.get("AUTOPILOT_VERSION")
if av:
    a = av[-1]
    v = a.flight_sw_version
    print(f"firmware {v >> 24 & 255}.{v >> 16 & 255}.{v >> 8 & 255}, board_version {a.board_version}, uid2 {bytes(a.uid2).hex()}")

ss = got.get("SYS_STATUS")
if ss:
    s = ss[-1]
    bits = [(ML.MAV_SYS_STATUS_SENSOR_3D_GYRO, "gyro"), (ML.MAV_SYS_STATUS_SENSOR_3D_ACCEL, "accel"),
            (ML.MAV_SYS_STATUS_SENSOR_3D_MAG, "compass"), (ML.MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE, "baro"),
            (ML.MAV_SYS_STATUS_SENSOR_OPTICAL_FLOW, "optical flow"), (ML.MAV_SYS_STATUS_SENSOR_LASER_POSITION, "rangefinder"),
            (ML.MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS, "motor outputs"), (ML.MAV_SYS_STATUS_SENSOR_BATTERY, "battery"),
            (ML.MAV_SYS_STATUS_AHRS, "AHRS"), (ML.MAV_SYS_STATUS_LOGGING, "logging"), (ML.MAV_SYS_STATUS_PREARM_CHECK, "prearm")]
    print("\nsensors (present / enabled / healthy):")
    for b, name in bits:
        if s.onboard_control_sensors_present & b:
            print(f"   {name:14s} {'Y'} / {'Y' if s.onboard_control_sensors_enabled & b else 'n'} / "
                  f"{'OK' if s.onboard_control_sensors_health & b else 'UNHEALTHY'}")
    print(f"   battery voltage {s.voltage_battery / 1000:.2f} V, current {s.current_battery / 100:.2f} A, "
          f"CPU load {s.load / 10:.0f}%, comm errors {s.errors_comm}")
ps = got.get("POWER_STATUS")
if ps:
    print(f"board 5V (Vcc) {st.fmean(p.Vcc for p in ps) / 1000:.3f} V (min {min(p.Vcc for p in ps) / 1000:.3f}), "
          f"Vservo {ps[-1].Vservo / 1000:.2f} V, flags 0x{ps[-1].flags:x}")
for k, scale, unit in (("RAW_IMU", 1, "raw"), ("SCALED_IMU2", 1, "mG"), ("SCALED_IMU3", 1, "mG")):
    im = got.get(k)
    if im:
        print(f"{k}: n {len(im)}, acc mean x {st.fmean(i.xacc for i in im):+.0f} y {st.fmean(i.yacc for i in im):+.0f} "
              f"z {st.fmean(i.zacc for i in im):+.0f}, acc z std {st.pstdev(i.zacc for i in im):.1f}, "
              f"gyro mean x {st.fmean(i.xgyro for i in im):+.0f} y {st.fmean(i.ygyro for i in im):+.0f} z {st.fmean(i.zgyro for i in im):+.0f} "
              f"(mrad/s), temp {im[-1].temperature / 100 if hasattr(im[-1], 'temperature') else float('nan'):.1f} C")
sp = got.get("SCALED_PRESSURE")
if sp:
    print(f"baro: {st.fmean(p.press_abs for p in sp):.2f} hPa (std {st.pstdev(p.press_abs for p in sp):.3f}), "
          f"{sp[-1].temperature / 100:.1f} C")
at = got.get("ATTITUDE")
if at:
    print(f"attitude: roll {at[-1].roll * 57.3:+.1f} pitch {at[-1].pitch * 57.3:+.1f} yaw {at[-1].yaw * 57.3:+.1f} deg")
ds = got.get("DISTANCE_SENSOR")
print(f"rangefinder: {ds[-1].current_distance} cm ({len(ds)} msgs)" if ds else "rangefinder: no messages")
of = got.get("OPTICAL_FLOW")
print(f"optical flow: quality {of[-1].quality} ({len(of)} msgs)" if of else "optical flow: no messages")
mi = got.get("MEMINFO")
if mi:
    print(f"free memory {mi[-1].freemem} bytes")
print(f"\nmessage counts: { {k: len(v) for k, v in sorted(got.items())} }")
print("\nSTATUSTEXT:")
for t in dict.fromkeys(texts):
    print("   " + t)
