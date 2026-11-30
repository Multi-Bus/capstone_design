"""Read-only FC mounting check: tilt the drone by hand and see whether the FC reports the same motion.
Catches a wrongly mounted FC (yaw-rotated or flipped) that the arming 'Leaning' check does not catch.
No motors are used; battery is not needed (USB only is fine).

python -I tilt_check.py <COMx>"""
import math
import sys
import time

from pymavlink import mavutil

m = mavutil.mavlink_connection(sys.argv[1], baud=115200)
if m.wait_heartbeat(timeout=10) is None:
    sys.exit("heartbeat 없음")
ML = mavutil.mavlink
m.mav.command_long_send(m.target_system, m.target_component, ML.MAV_CMD_SET_MESSAGE_INTERVAL, 0, 30, 50000, 0, 0, 0, 0, 0)


def attitude(sec=1.0):
    """Mean roll/pitch and last yaw (deg) over `sec` seconds."""
    r, p, y = [], [], None
    end = time.time() + sec
    while time.time() < end:
        a = m.recv_match(type="ATTITUDE", blocking=True, timeout=0.3)
        if a:
            r.append(math.degrees(a.roll))
            p.append(math.degrees(a.pitch))
            y = math.degrees(a.yaw)
    if not r:
        sys.exit("ATTITUDE 메시지가 안 옵니다")
    return sum(r) / len(r), sum(p) / len(p), y


def step(text):
    input(f"\n{text}\n  그 자세로 잡고 Enter > ")
    m.recv_match(type="ATTITUDE", blocking=False)
    return attitude(1.0)


print("앞 = 드론이 날아가는 방향. 프롭은 빼 두세요(모터는 안 돌지만 안전을 위해).")
r0, p0, y0 = step("1) 드론을 바닥에 똑바로(다리가 아래로) 수평으로 놓으세요.")
print(f"   수평: roll {r0:+.1f}  pitch {p0:+.1f}  yaw {y0:+.1f}")
ok = True
if abs(r0) > 20 or abs(p0) > 20:
    print("   !! 수평인데 FC 가 기울었다고 봅니다. FC 가 뒤집혀 달렸거나 AHRS_ORIENTATION 이 장착과 다릅니다.")
    ok = False

r1, p1, _ = step("2) 앞쪽을 약 30도 들어 올리세요 (머리 들기).")
print(f"   머리 들기: roll {r1 - r0:+.1f}  pitch {p1 - p0:+.1f}  (기대: pitch 약 +30, roll 약 0)")
r2, p2, _ = step("3) 다시 수평으로 놓았다가, 오른쪽을 약 30도 내리세요 (오른쪽으로 기울이기).")
print(f"   오른쪽 내리기: roll {r2 - r0:+.1f}  pitch {p2 - p0:+.1f}  (기대: roll 약 +30, pitch 약 0)")
_, _, y3 = step("4) 다시 수평으로 놓고, 위에서 볼 때 시계방향으로 약 90도 돌리세요.")
dy = (y3 - y0 + 180) % 360 - 180
print(f"   시계방향 90도: yaw 변화 {dy:+.0f}  (기대: 약 +90)")


def verdict(name, main, other, want_sign=+1):
    if main * want_sign > 15 and abs(other) < 0.5 * abs(main):
        return f"{name}: 맞음"
    if main * want_sign < -15:
        return f"{name}: 반대  <-- FC 가 180도 돌아가 있거나 방향 설정이 틀림"
    return f"{name}: 다른 축으로 나옴  <-- FC 가 90도 돌아가 있을 가능성"


print("\n== 결과 ==")
res = [verdict("머리 들기(pitch)", p1 - p0, r1 - r0), verdict("오른쪽 내리기(roll)", r2 - r0, p2 - p0)]
res.append("시계방향 회전(yaw): 맞음" if dy > 45 else "시계방향 회전(yaw): 틀림  <-- 방향 확인 필요")
for line in res:
    print("  " + line)
bad = [x for x in res if "맞음" not in x]
print("\n장착 방향 이상 없음" if ok and not bad else "\n!! 장착 방향 또는 AHRS_ORIENTATION 확인 필요. 이 상태로 띄우지 마세요.")
