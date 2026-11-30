"""FC 로그의 사건을 시간순으로: MODE, EV, ERR, MSG, ARM, 그리고 throttle 이 바뀐 구간 요약.
python -I fclog_events.py <log.bin>"""
import sys

from pymavlink import mavutil

ERR_SUB = {1: "MAIN", 2: "RADIO", 3: "COMPASS", 5: "FS_THR", 6: "FS_BATT", 7: "FS_GPS", 8: "FS_GCS", 9: "FENCE",
           10: "FLIGHT_MODE", 11: "GPS", 12: "CRASH_CHECK", 13: "FLIP", 15: "PARACHUTE", 16: "EKFCHECK",
           17: "FS_EKFINAV", 18: "BARO", 19: "CPU", 20: "FS_ADSB", 21: "TERRAIN", 22: "NAVIGATION", 23: "FS_TERRAIN",
           24: "EKF_PRIMARY", 25: "THRUST_LOSS", 26: "FS_SENSORS", 27: "FS_LEAK", 28: "PILOT_INPUT", 29: "FS_VIBE",
           30: "INTERNAL_ERROR", 31: "FS_DEADRECKON"}
MODES = {0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND", 16: "POSHOLD",
         20: "GUIDED_NOGPS"}
m = mavutil.mavlink_connection(sys.argv[1], dialect="ardupilotmega")
t_last_ctun, tho_last = None, None
while True:
    r = m.recv_match(type=["MODE", "EV", "ERR", "MSG", "ARM", "CTUN"], blocking=False)
    if r is None:
        break
    t = r.TimeUS / 1e6
    k = r.get_type()
    if k == "MODE":
        print(f"{t:8.2f}  MODE  {MODES.get(r.Mode, r.Mode)} (reason {r.Rsn})")
    elif k == "EV":
        print(f"{t:8.2f}  EV    {r.Id}")
    elif k == "ERR":
        print(f"{t:8.2f}  ERR   {ERR_SUB.get(r.Subsys, r.Subsys)} code {r.ECode}")
    elif k == "MSG":
        print(f"{t:8.2f}  MSG   {r.Message}")
    elif k == "ARM":
        print(f"{t:8.2f}  ARM   state {r.ArmState} method {getattr(r, 'Method', '?')} force {getattr(r, 'Forced', '?')}")
    elif k == "CTUN":
        # print throttle-out changes greater than 0.1, at most every 0.5 s
        if tho_last is None or abs(r.ThO - tho_last) > 0.1 or (t - t_last_ctun) > 5.0:
            print(f"{t:8.2f}  CTUN  ThO {r.ThO:.2f} Alt {r.Alt:.2f} DAlt {r.DAlt:.2f} CRt {r.CRt:.2f}")
            tho_last, t_last_ctun = r.ThO, t
