"""Set ONE parameter on a disarmed FC and read it back.
python -I fc_param_set.py <COMx> <NAME> <VALUE>"""
import sys
import time

from pymavlink import mavutil

port, name, value = sys.argv[1], sys.argv[2], float(sys.argv[3])
m = mavutil.mavlink_connection(port, baud=115200)
hb = m.wait_heartbeat(timeout=10)
if hb is None:
    sys.exit("heartbeat 없음")
if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
    sys.exit("시동(arm) 상태라 중단")


def read(timeout=3.0):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    end = time.time() + timeout
    while time.time() < end:
        p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if p and p.param_id.rstrip("\x00") == name:
            return p
    return None


old = read()
if old is None:
    sys.exit(f"{name} 를 읽지 못함 (이름 확인)")
print(f"{name}: 현재 {old.param_value:g} (type {old.param_type})")
if abs(old.param_value - value) < 1e-6:
    sys.exit("이미 같은 값. 쓰지 않음")
m.mav.param_set_send(m.target_system, m.target_component, name.encode(), value, old.param_type)
time.sleep(0.5)
new = read()
if new is None:
    sys.exit("쓴 뒤 다시 읽기 실패")
print(f"{name}: {old.param_value:g} -> {new.param_value:g}  {'OK' if abs(new.param_value - value) < 1e-6 else '!! 값이 안 바뀜'}")
