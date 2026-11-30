"""Bench motor test over the FC's USB port (ArduCopter MAV_CMD_DO_MOTOR_TEST).

    REMOVE ALL FOUR PROPELLERS FIRST. Battery must be connected (ESCs need power).

python -I motor_test.py <COMx> [--pct 8] [--sec 2]

Each motor spins only when you press Enter. The test letters follow ArduPilot's order:
A = front right, then clockwise seen from above: B = back right, C = back left, D = front left.
"Front" is the drone's flying direction. For each motor, type what you saw:
  cw / ccw (seen from above), or 'x' if a different motor spun or nothing spun."""
import argparse
import sys
import time

from pymavlink import mavutil

ap = argparse.ArgumentParser()
ap.add_argument("port")
ap.add_argument("--pct", type=float, default=8.0, help="throttle percent (default 8)")
ap.add_argument("--sec", type=float, default=2.0, help="spin time per motor in seconds (default 2)")
args = ap.parse_args()
if not (3.0 <= args.pct <= 15.0):
    sys.exit("--pct must be between 3 and 15")
if not (0.5 <= args.sec <= 5.0):
    sys.exit("--sec must be between 0.5 and 5")

m = mavutil.mavlink_connection(args.port, baud=115200)
hb = m.wait_heartbeat(timeout=10)
if hb is None:
    sys.exit("FC heartbeat 없음. 포트 확인 (FC USB)")
print(f"FC 연결: sys {m.target_system} comp {m.target_component}")
if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
    sys.exit("FC 가 arm 상태입니다. 중단.")


def read_param(name, timeout=3.0):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    end = time.time() + timeout
    while time.time() < end:
        p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if p and p.param_id.rstrip("\x00") == name:
            return p.param_value
    return None


ftype = read_param("FRAME_TYPE")
fclass = read_param("FRAME_CLASS")
print(f"FRAME_CLASS {fclass}, FRAME_TYPE {ftype}")
if fclass is not None and int(fclass) != 1:
    sys.exit("쿼드(FRAME_CLASS 1)가 아닙니다. 중단.")
# Spin direction seen from above, per test letter A..D (A front right, clockwise).
EXPECT = {1: ("ccw", "cw", "ccw", "cw"),     # Quad X
          12: ("ccw", "cw", "ccw", "cw"),    # BetaFlightX: same directions, different numbering
          18: ("cw", "ccw", "cw", "ccw")}    # BetaFlightX reversed (props out)
exp = EXPECT.get(int(ftype)) if ftype is not None else None
if exp is None:
    print("이 FRAME_TYPE 의 기대 방향은 모릅니다. 위치만 확인하고 방향은 기록만 합니다.")

POS = ("앞 오른쪽", "뒤 오른쪽", "뒤 왼쪽", "앞 왼쪽")
print("\n프로펠러 4개를 모두 뺐습니까? 뺐으면 yes 를 입력하세요.")
if input("> ").strip().lower() != "yes":
    sys.exit("중단.")

results = []
seq = 1
while seq <= 4:
    letter = "ABCD"[seq - 1]
    want = f", 기대 방향 {exp[seq - 1].upper()} (위에서 볼 때)" if exp else ""
    print(f"\n[{letter}] {POS[seq - 1]} 모터{want}")
    cmd = input("Enter = 돌리기, s = 건너뛰기, q = 끝내기 > ").strip().lower()
    if cmd == "q":
        break
    if cmd == "s":
        results.append((letter, "skip", None))
        seq += 1
        continue
    m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST, 0,
                            seq, mavutil.mavlink.MOTOR_TEST_THROTTLE_PERCENT, args.pct, args.sec, 0, 0, 0)
    end = time.time() + args.sec + 1.0
    acked = None
    while time.time() < end:
        r = m.recv_match(type=["COMMAND_ACK", "STATUSTEXT"], blocking=True, timeout=0.3)
        if r is None:
            continue
        if r.get_type() == "STATUSTEXT":
            print(f"   FC: {r.text}")
        elif r.command == mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST:
            acked = r.result
    if acked != mavutil.mavlink.MAV_RESULT_ACCEPTED:
        print(f"   FC 가 거절함 (result {acked}). 위 FC 메시지를 확인하세요.")
    seen = input("   본 것: cw / ccw / x(다른 모터가 돌았거나 안 돔), r = 다시 > ").strip().lower()
    if seen == "r":
        continue
    results.append((letter, seen, exp[seq - 1] if exp else None))
    seq += 1

print("\n== 결과 ==")
bad = 0
for letter, seen, want in results:
    if seen == "skip":
        verdict = "건너뜀"
    elif seen == "x":
        verdict = "위치 틀림 / 안 돔  <-- 확인 필요"
        bad += 1
    elif want is None:
        verdict = f"{seen} (기대값 모름)"
    elif seen == want:
        verdict = f"{seen.upper()} 맞음"
    else:
        verdict = f"{seen.upper()} (기대 {want.upper()})  <-- 반대로 돎"
        bad += 1
    print(f"  {letter} {POS['ABCD'.index(letter)]}: {verdict}")
print("이상 없음" if bad == 0 else f"{bad} 개 확인 필요")
