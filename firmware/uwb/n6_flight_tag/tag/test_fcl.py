"""비행 제어기 연결 모듈(tag/fcl.c)을 PC 에서 시험한다. 가짜 비행 제어기와 가짜 노트북은 pymavlink 로 만든다.

    ../tools/.venv/bin/python tag/test_fcl.py        (이 저장소의 tools/.venv 에 pymavlink 가 있다)

보드와 실제 비행 제어기 없이 확인하는 것: 메시지 중계가 바이트 그대로인지, 보드가 만드는 명령을 pymavlink 가
제대로 읽는지(속도, 기준, 무시 표시), 대본의 줄과 시각, 안전 규칙.
확인할 수 없는 것: 실제 ArduCopter 가 이 명령에 어떻게 움직이는지, UART 인터럽트(flight.c), BLE 의 손실.
"""
__test__ = False  # 스크립트로 실행한다. pytest 가 test_* 함수를 모으지 않게 한다.

import ctypes
import math
import os
import shlex
import subprocess
import sys
import tempfile
from pathlib import Path

from pymavlink.dialects.v20 import ardupilotmega as mav

HERE = Path(__file__).resolve().parent
FRAME_US = 20000
GUIDED, LAND, LOITER = 4, 9, 5
RUN = 1
FAILS = []


def check(name, got, want=True, tol=None):
    ok = abs(got - want) <= tol if tol is not None else got == want
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {got}" + ("" if ok else f" (기대 {want})"))
    if not ok:
        FAILS.append(name)


def build():
    """CC 환경 변수로 컴파일러를 바꿀 수 있다 (기본 gcc). Windows 에서는 .dll 을 만든다."""
    out = Path(tempfile.mkdtemp(prefix="fcl_")) / ("fcl.dll" if sys.platform == "win32" else "libfcl.so")
    cc = shlex.split(os.environ.get("CC", "gcc"), posix=sys.platform != "win32")
    subprocess.run(cc + ["-O2", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fPIC", "-shared", f"-I{HERE}",
                         "-o", str(out), str(HERE / "fcl.c"), str(HERE / "upos.c"), str(HERE / "ufuse.c"), str(HERE / "fcl_test_shim.c"),
                         str(HERE / "ttderg.c")],   # v3.7: fcl.c 가 TT-D-ERG 를 부른다
                   check=True)
    lib = ctypes.CDLL(str(out))
    lib.fcl_uwb_ranges.argtypes = [ctypes.c_uint32, ctypes.POINTER(ctypes.c_int32), ctypes.c_uint8, ctypes.c_uint32]
    lib.fcl_uwb_ranges.restype = None
    lib.fcl_script_velocity.argtypes = [ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint32, ctypes.c_uint32,
                                        ctypes.POINTER(ctypes.c_int16), ctypes.POINTER(ctypes.c_int16),
                                        ctypes.POINTER(ctypes.c_uint16)]
    lib.fcl_script_velocity.restype = ctypes.c_bool
    return lib


class Bench:
    """보드 한 대 + 가짜 비행 제어기(sysid 1) + 가짜 노트북(sysid 250)"""

    def __init__(self, lib, tag=0):
        self.lib = lib
        lib.shim_init(tag, FRAME_US)
        self.fc = mav.MAVLink(None, srcSystem=1, srcComponent=1)
        self.gcs = mav.MAVLink(None, srcSystem=250, srcComponent=190)
        self.at_fc = mav.MAVLink(None)      # 비행 제어기 자리에서 받은 바이트를 푼다
        self.at_fc.robust_parsing = True
        self.at_gcs = mav.MAVLink(None)
        self.at_gcs.robust_parsing = True
        self.now = 1000
        self.mode, self.armed = GUIDED, True
        self.x = self.y = 0.0
        self.to_fc_raw = b""
        self.to_ble_raw = b""
        self.log = []                       # 보드가 기록하려고 낸 줄 (C, E)

    def fc_send(self, msg):
        data = msg.pack(self.fc)
        self.lib.fcl_from_fc(data, len(data), self.now)
        return data

    def gcs_send(self, msg):
        data = msg.pack(self.gcs)
        self.lib.fcl_from_ble(data, len(data), self.now)
        return data

    def heartbeat(self):
        base = mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mav.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
        self.fc_send(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, base,
                                                   self.mode, mav.MAV_STATE_ACTIVE, 3))

    def position(self, vx=0.0, vy=0.0):
        self.fc_send(mav.MAVLink_local_position_ned_message(self.now, self.x, self.y, -1.0, vx, vy, 0.0))

    def take(self):
        """보드가 내보낸 것을 꺼낸다: (비행 제어기 쪽 메시지들, 노트북 쪽 메시지들)"""
        buf = ctypes.create_string_buffer(65536)
        n = self.lib.shim_take_fc(buf, len(buf))
        fc_raw = buf.raw[:n]
        n = self.lib.shim_take_ble(buf, len(buf))
        ble_raw = buf.raw[:n]
        self.to_fc_raw += fc_raw
        self.to_ble_raw += ble_raw
        return (self.at_fc.parse_buffer(fc_raw) or []), (self.at_gcs.parse_buffer(ble_raw) or [])

    def drain(self):
        buf = ctypes.create_string_buffer(200)
        while True:
            n = self.lib.fcl_take_line(buf, len(buf))
            if n == 0:
                return
            self.log.append(buf.raw[:n].decode().strip())

    def lines(self):
        """지금까지 쌓인 줄을 돌려주고 비운다"""
        self.drain()
        out, self.log = self.log, []
        return out

    def run(self, first, last, script=1, start=1500, mover=255, speed=30, limit=50, log_ok=True, feed=True,
            control=True, hook=None):
        """프레임 first..last 를 돌린다. 프레임마다 20 ms, 위치는 프레임마다, HEARTBEAT 는 1초마다.
        돌려주는 것: 프레임마다 (프레임, 비행 제어기 쪽으로 나간 메시지들)"""
        sent = []
        for frame in range(first, last + 1):
            self.now += 20
            if hook:
                hook(self, frame)
            if feed:
                if frame % 50 == 0:
                    self.heartbeat()
                self.position()
            if control:
                self.lib.shim_control(frame, script, RUN if script else 0, start, mover, speed, limit, int(log_ok), self.now)
            self.lib.fcl_tick(self.now)
            to_fc, _ = self.take()
            self.drain()                    # 펌웨어도 조용한 구간마다 줄을 꺼내 간다
            sent.append((frame, to_fc))
        return sent


def velocities(sent):
    return [(f, round(m.vx, 3), round(m.vy, 3)) for f, msgs in sent for m in msgs
            if m.get_type() == "SET_POSITION_TARGET_LOCAL_NED"]


def test_relay(lib):
    print("\n--- 1) 중계")
    b = Bench(lib)
    wanted = b""
    wanted += b.gcs_send(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3))
    wanted += b.gcs_send(mav.MAVLink_command_long_message(1, 1, mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 0.5))
    wanted += b.gcs_send(mav.MAVLink_param_request_read_message(1, 1, b"FS_GCS_TIMEOUT", -1))
    b.take()
    check("노트북 -> 비행 제어기: 메시지 3개가 바이트 그대로", b.to_fc_raw == wanted, True)
    # 조각나서 들어와도, 사이에 쓰레기가 끼어도
    b = Bench(lib)
    one = mav.MAVLink_command_long_message(1, 1, mav.MAV_CMD_DO_SET_MODE, 0, 1, LAND, 0, 0, 0, 0, 0).pack(b.gcs)
    stream = b"\x00\x11" + one + b"\x7f" + one
    for i in range(0, len(stream), 7):
        chunk = stream[i:i + 7]
        lib.fcl_from_ble(chunk, len(chunk), b.now)
    b.take()
    check("7바이트씩 끊겨 오고 쓰레기가 끼어도 메시지 2개가 그대로", b.to_fc_raw == one + one, True)
    # MAVLink 1 도 넘긴다
    b = Bench(lib)
    v1 = mav.MAVLink(None, srcSystem=250, srcComponent=190)
    v1.WIRE_PROTOCOL_VERSION = "1.0"
    from pymavlink.dialects.v10 import ardupilotmega as mav1
    old = mav1.MAVLink_heartbeat_message(6, 8, 0, 0, 0, 3).pack(mav1.MAVLink(None, srcSystem=250, srcComponent=190))
    lib.fcl_from_ble(old, len(old), b.now)
    b.take()
    check("MAVLink 1 메시지도 그대로", b.to_fc_raw == old, True)

    b = Bench(lib)
    wanted = b""
    b.heartbeat()
    wanted_hb = b.to_ble_raw
    wanted += b.fc_send(mav.MAVLink_statustext_message(mav.MAV_SEVERITY_INFO, b"PreArm: test"))
    wanted += b.fc_send(mav.MAVLink_command_ack_message(mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 250, 190))
    wanted += b.fc_send(mav.MAVLink_distance_sensor_message(b.now, 1, 800, 30, 0, 0, 25, 0))
    b.fc_send(mav.MAVLink_command_ack_message(511, 0, 0, 0, 251, 191))      # 보드가 보낸 명령의 답
    _, to_gcs = b.take()
    check("비행 제어기 -> 노트북: 종류", [m.get_type() for m in to_gcs],
          ["HEARTBEAT", "STATUSTEXT", "COMMAND_ACK", "DISTANCE_SENSOR"])
    check("비행 제어기 -> 노트북: HEARTBEAT 뒤가 바이트 그대로", b.to_ble_raw.endswith(wanted), True)
    del wanted_hb
    # 위치 50 Hz, 자세 10 Hz 가 노트북 쪽으로는 5 Hz, 2 Hz
    count = {"LOCAL_POSITION_NED": 0, "ATTITUDE": 0}
    for i in range(500):
        b.now += 20
        b.position()
        if i % 5 == 0:
            b.fc_send(mav.MAVLink_attitude_message(b.now, 0.01, 0.02, 0.03, 0, 0, 0))
        _, to_gcs = b.take()
        for m in to_gcs:
            count[m.get_type()] += 1
    check("10초 동안 노트북으로 간 위치 (5 Hz)", count["LOCAL_POSITION_NED"], 50, tol=2)
    check("10초 동안 노트북으로 간 자세 (2 Hz)", count["ATTITUDE"], 20, tol=1)
    # 자리가 없으면 메시지를 통째로 버린다(반쪽을 넣지 않는다)
    b = Bench(lib)
    lib.shim_room(40)
    big = b.gcs_send(mav.MAVLink_command_long_message(1, 1, mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 0.5))
    small = b.gcs_send(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3))
    lib.shim_room(65536)
    b.take()
    check(f"자리가 40바이트뿐일 때: 큰 메시지({len(big)}바이트)는 통째로 버리고 작은 것({len(small)}바이트)만 들어감",
          b.to_fc_raw == small, True)


def test_requests(lib):
    print("\n--- 2) 위치와 자세 요청")
    b = Bench(lib)
    b.heartbeat()
    lib.fcl_tick(b.now)
    to_fc, _ = b.take()
    req = {int(m.param1): m.param2 for m in to_fc if m.get_type() == "COMMAND_LONG" and m.command == 511}
    check("HEARTBEAT 를 보면 위치(32), 자세(30), 거리 센서(132, 20 Hz)의 간격을 요청", req,
          {32: 20000.0, 30: 100000.0, 132: 50000.0})
    for _ in range(2):                         # 기록용 메시지는 tick 마다 하나씩
        b.now += 20
        lib.fcl_tick(b.now)
        req.update({int(m.param1): m.param2 for m in b.take()[0] if m.get_type() == "COMMAND_LONG"})
    check("그다음 tick 들에서 광류(100) 20 Hz, 배터리(1) 2 Hz", (req.get(100), req.get(1)), (50000.0, 500000.0))
    check("보내는 쪽 번호 (sysid 251, compid 191)", {(m.get_srcSystem(), m.get_srcComponent()) for m in to_fc}, {(251, 191)})
    check("받는 쪽 번호 (비행 제어기 1/1)", {(m.target_system, m.target_component) for m in to_fc}, {(1, 1)})
    n = 0
    for _ in range(100):                       # 2초 동안 위치가 계속 오면 다시 요청하지 않는다
        b.now += 20
        b.position()
        b.fc_send(mav.MAVLink_attitude_message(b.now, 0, 0, 0, 0, 0, 0))
        b.fc_send(mav.MAVLink_distance_sensor_message(b.now, 1, 800, 130, 0, 0, 25, 0))
        if _ % 50 == 0:
            b.heartbeat()
        lib.fcl_tick(b.now)
        n += sum(1 for m in b.take()[0] if int(m.param1) in (30, 32, 132))
    check("값이 오는 동안 다시 요청한 횟수", n, 0)
    for _ in range(200):                       # 위치가 끊기면 2초마다 다시
        b.now += 20
        if _ % 50 == 0:
            b.heartbeat()
        lib.fcl_tick(b.now)
        n += sum(1 for m in b.take()[0] if int(m.param1) == 32)
    check("위치가 4초 끊긴 동안 다시 요청한 횟수", n, 2, tol=1)

    # n6_fly 가 연결하면서 위치를 5 Hz 로 바꾼 경우 (5호기 2026-11-25 SD 에서 C 줄이 50 -> 5 Hz): 다시 50 Hz 를 요청
    b = Bench(lib)
    b.heartbeat()
    lib.fcl_tick(b.now)
    b.take()
    for i in range(150):                       # 3초 동안 50 Hz
        b.now += 20
        b.position()
        if i % 50 == 0:
            b.heartbeat()
        lib.fcl_tick(b.now)
        b.take()
    switched, asked, to_ble = b.now, [], 0
    for i in range(250):                       # 5초 동안 5 Hz (FC 가 따르지 않는 것으로: 계속 5 Hz)
        b.now += 20
        if i % 10 == 0:
            b.position()
        if i % 50 == 0:
            b.heartbeat()
        lib.fcl_tick(b.now)
        to_fc, ble = b.take()
        asked += [b.now - switched for m in to_fc
                  if m.get_type() == "COMMAND_LONG" and m.command == 511 and int(m.param1) == 32]
        to_ble += sum(1 for m in ble if m.get_type() == "LOCAL_POSITION_NED")
    check("위치가 5 Hz 로 늦어지면 0.6~1초 안에 50 Hz(20000 us)를 다시 요청", 0 < asked[0] <= 1000 if asked else False, True)
    check("  다시 요청은 2초에 한 번 이하", all(b_ - a_ > 2000 for a_, b_ in zip(asked, asked[1:])), True)
    check("  사건 pos_slow", any(",pos_slow," in line for line in b.lines()), True)
    check("  노트북 쪽으로는 그대로 5 Hz (5초에 25개)", to_ble, 25, tol=1)


def test_logging(lib):
    print("\n--- 8) 기록 줄: 거리센서, 광류, 배터리, 노트북 명령, C 줄의 FC 시각")
    b = Bench(lib)
    b.heartbeat()
    b.fc_send(mav.MAVLink_distance_sensor_message(123456, 5, 800, 131, 10, 0, 25, 0, signal_quality=77))
    b.fc_send(mav.MAVLink_optical_flow_message(123456789, 0, 12, -34, 0.25, -0.5, 255, 1.31, 0.0125, -0.5))
    b.fc_send(mav.MAVLink_sys_status_message(0, 0, 0, 345, 15890, 1234, 87, 0, 0, 0, 0, 0, 0))
    b.gcs_send(mav.MAVLink_set_position_target_local_ned_message(
        4321, 1, 1, 8, 0x5C7, 0.5, -1.0, -1.3, 0.3, -0.2, 0.0, 0, 0, 0, math.radians(90), math.radians(-10)))
    b.gcs_send(mav.MAVLink_command_long_message(1, 1, 400, 0, 0, 21196, 0, 0, float("nan"), 0, 0))
    b.fc_send(mav.MAVLink_attitude_message(777, 0.1, 0.0, 0.0, 0, 0, 0))
    b.fc_send(mav.MAVLink_local_position_ned_message(888, 1.0, 2.0, -1.0, 0, 0, 0))
    b.lib.shim_control(10, 0, 0, 0, 255, 0, 0, 1, b.now)
    rows = {line.split(",")[0]: line.split(",") for line in b.lines()}
    check("A 줄 (FC 시각, 거리 cm, 최소, 최대, 방향, 품질)", rows.get("A", [])[2:], ["123456", "131", "5", "800", "25", "77"])
    check("O 줄 (FC ms, flow_x, flow_y, 보정 mm/s, 높이 mm, 품질, 각속도 mrad/s)", rows.get("O", [])[2:],
          ["123456", "12", "-34", "250", "-500", "1310", "255", "12", "-500"])
    check("B 줄 (mV, cA, 남은 %, 부하, 손실)", rows.get("B", [])[2:], ["15890", "1234", "87", "345", "0"])
    check("H 줄 (노트북 250, FC ms, 기준 8, 표시, mm, mm/s, 요 cdeg, 요속 cdeg/s)", rows.get("H", [])[2:],
          ["250", "4321", "8", "05C7", "500", "-1000", "-1300", "300", "-200", "0", "9000", "-1000"])
    check("M 줄 (노트북 250, 명령 400, 값 x1000, NaN 은 0)", rows.get("M", [])[2:],
          ["250", "400", "0", "21196000", "0", "0", "0", "0", "0"])
    c = rows.get("C", [])
    check("C 줄 칸 수 22, 끝 두 칸 = 위치와 자세의 FC 시각", (len(c), c[-2:]), (22, ["888", "777"]))
    _, to_ble = b.take()
    check("거리센서, 광류, 배터리도 노트북에 넘김 (처음 한 번)",
          sorted({m.get_type() for m in to_ble} & {"DISTANCE_SENSOR", "OPTICAL_FLOW", "SYS_STATUS"}),
          ["DISTANCE_SENSOR", "OPTICAL_FLOW", "SYS_STATUS"])
    for _ in range(4):                         # 50 ms 마다 거리센서: 노트북에는 190 ms 안에 한 번만
        b.now += 50
        b.fc_send(mav.MAVLink_distance_sensor_message(b.now, 5, 800, 131, 10, 0, 25, 0))
    _, to_ble = b.take()
    lines = b.lines()
    check("20 Hz 거리센서: 기록은 4줄, 노트북에는 1개",
          (sum(1 for x in lines if x.startswith("A,")), sum(1 for m in to_ble if m.get_type() == "DISTANCE_SENSOR")),
          (4, 1))
    b.gcs_send(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3))
    check("노트북 HEARTBEAT 는 기록하지 않음", b.lines(), [])


def test_script(lib):
    print("\n--- 3) 대본 1 (앞 2 m, 원점, 오른쪽 2 m, 원점), 0.3 m/s")
    b = Bench(lib)
    b.heartbeat()
    sent = b.run(1300, 1499)
    check("시작 프레임 전에는 속도 명령 없음", velocities(sent), [])
    lines = b.lines()
    states = [line.split(",")[15] for line in lines if line.startswith("C,")]
    check("시작 2초 전부터 상태가 '준비됨'(1)", (states[0], states[-1]), ("0", "1"))
    move = math.ceil(200 / 30 * 50)            # 2 m 를 0.3 m/s 로: 334 프레임
    total = 4 * move + 4 * 250
    sent = b.run(1500, 1500 + total + 100)
    v = velocities(sent)
    check("첫 명령은 시작 프레임에, 앞으로 0.3 m/s", v[0], (1500, 0.3, 0.0))
    msg = next(m for _, msgs in sent for m in msgs if m.get_type() == "SET_POSITION_TARGET_LOCAL_NED")
    check("기준 = 기체 기준(MAV_FRAME_BODY_NED 8)", msg.coordinate_frame, 8)
    check("무시 표시 = 0x5C7 (속도와 회전 속도만 씀)", msg.type_mask, 0x5C7)
    check("vz, 회전 속도, 위치 칸은 0", (msg.vz, msg.yaw_rate, msg.x, msg.y, msg.z), (0.0, 0.0, 0.0, 0.0, 0.0))
    changes = [(f, vx, vy) for i, (f, vx, vy) in enumerate(v) if i == 0 or (vx, vy) != v[i - 1][1:]]
    want, at = [], 1500
    for vx, vy in ((0.3, 0.0), (0.0, 0.0), (-0.3, 0.0), (0.0, 0.0), (0.0, 0.3), (0.0, 0.0), (0.0, -0.3), (0.0, 0.0)):
        want.append((at, vx, vy))
        at += move if (vx, vy) != (0.0, 0.0) else 250
    check("속도가 바뀌는 프레임과 값", changes, want)
    gaps = [b_[0] - a_[0] for a_, b_ in zip(v, v[1:]) if b_[0] <= 1500 + total - 1]
    check("명령 사이 간격은 5 프레임 이하 (10 Hz)", max(gaps) <= 5, True)
    tail = [x for x in v if x[0] >= 1500 + total]
    check("끝난 뒤 속도 0 을 5번 보내고 그침", (len(tail), set(x[1:] for x in tail)), (5, {(0.0, 0.0)}))
    lines = b.lines()
    events = [line.split(",")[2] for line in lines if line.startswith("E,")]
    check("사건: start, done", [e for e in events if e in ("start", "done")], ["start", "done"])
    c = [line.split(",") for line in lines if line.startswith("C,")]
    check("C 줄: 칸 수 22 (끝 두 칸 FC 시각)", {len(x) for x in c}, {22})
    row = next(x for x in c if x[1] == "1600")
    check("C 줄(프레임 1600): 상태 2, 줄 0, 명령 300 mm/s", (row[15], row[16], row[17], row[18]), ("2", "0", "300", "0"))

    print("\n--- 4) 한 대만 움직이는 대본, 속도 한도")
    b = Bench(lib, tag=2)
    b.heartbeat()
    v = velocities(b.run(1500, 1700, script=2, mover=4, speed=70, limit=100))
    check("움직이는 기체가 아니면 속도 0 만 보냄(제자리)", set(x[1:] for x in v), {(0.0, 0.0)})
    b = Bench(lib, tag=4)
    b.heartbeat()
    v = velocities(b.run(1500, 1600, script=2, mover=4, speed=70, limit=100))
    check("움직이는 기체는 0.7 m/s", v[0][1:], (0.7, 0.0))
    b = Bench(lib)
    b.heartbeat()
    v = velocities(b.run(1500, 1600, script=2, speed=70, limit=50))
    check("Poll 의 한도(0.5)를 넘지 않음", v[0][1:], (0.5, 0.0))
    b = Bench(lib)
    b.heartbeat()
    v = velocities(b.run(1500, 1600, script=2, speed=200, limit=250))
    check("펌웨어의 절대 한도(1.0)를 넘지 않음", v[0][1:], (1.0, 0.0))


def test_safety(lib):
    print("\n--- 5) 안전")

    def started(**kw):
        b = Bench(lib)
        b.heartbeat()
        b.run(1400, 1499, **kw)
        return b

    b = Bench(lib)
    b.mode = LOITER
    b.heartbeat()
    v = velocities(b.run(1400, 1700))
    check("GUIDED 가 아니면 시작하지 않음", v, [])
    check("  사건 skip_notready", any(",skip_notready," in line for line in b.lines()), True)
    b.mode = GUIDED
    b.heartbeat()
    check("  나중에 GUIDED 가 돼도 그 대본에는 끼지 않음", velocities(b.run(1701, 1900)), [])

    b = Bench(lib)
    b.armed = False
    b.heartbeat()
    check("시동이 아니면 시작하지 않음", velocities(b.run(1400, 1700)), [])

    b = Bench(lib)
    b.heartbeat()
    check("기록이 안 되면 시작하지 않음", velocities(b.run(1400, 1700, log_ok=False)), [])

    b = Bench(lib)
    b.heartbeat()
    check("위치 값이 없으면 시작하지 않음", velocities(b.run(1400, 1700, feed=False)), [])

    b = Bench(lib)
    b.heartbeat()
    check("시작 프레임을 지나서 처음 들으면 끼지 않음", velocities(b.run(1600, 1800)), [])

    # 조종기가 모드를 바꿈
    b = started()
    def to_loiter(bench, frame):
        if frame == 1600:
            bench.mode = LOITER
            bench.heartbeat()
    sent = b.run(1500, 1800, hook=to_loiter)
    v = velocities(sent)
    check("모드가 바뀐 프레임(1600) 뒤로는 속도 명령 없음", max(f for f, _, _ in v) < 1600, True)
    others = [m.get_type() for f, msgs in sent if f >= 1600 for m in msgs
              if not (m.get_type() == "COMMAND_LONG" and m.command == 511)]     # 값 요청(자세가 안 와서)은 뺀다
    check("  그 뒤로 비행 제어기에 속도·모드 명령을 보내지 않음", others, [])
    check("  사건 abort_mode", any(",abort_mode,5," in line for line in b.lines()), True)

    # 구역 이탈
    b = started()
    def drift(bench, frame):
        if frame >= 1550:
            bench.x += 0.05
    sent = b.run(1500, 1800, hook=drift)
    lands = [(f, m.param2) for f, msgs in sent for m in msgs if m.get_type() == "COMMAND_LONG" and m.command == 176]
    check("구역(2 m + 1.5 m)을 벗어나면 LAND 모드 명령 3번", [p for _, p in lands], [9.0, 9.0, 9.0])
    first = lands[0][0]
    check("  벗어난 프레임 근처에서 (3.5 m / 0.05 m = 70 프레임 뒤)", first, 1550 + 70, tol=3)
    check("  그 뒤로 속도 명령 없음", max(f for f, _, _ in velocities(sent)) < first, True)
    check("  사건 abort_zone, land_sent", [e for e in (line.split(",")[2] for line in b.lines() if line.startswith("E,"))
                                          if e in ("abort_zone", "land_sent")], ["abort_zone", "land_sent"])

    # 기록이 멈춤
    b = started()
    sent = b.run(1500, 1560)
    sent += b.run(1561, 1800, log_ok=False)
    lands = [f for f, msgs in sent for m in msgs if m.get_type() == "COMMAND_LONG" and m.command == 176]
    check("기록이 2초 넘게 안 되면 LAND 명령 3번", len(lands), 3)
    check("  기록이 멈춘 뒤 2초쯤에 (프레임 1661)", lands[0], 1661, tol=3)

    # 기록이 잠깐(1초) 멈췄다 돌아오면 계속
    b = started()
    sent = b.run(1500, 1560) + b.run(1561, 1610, log_ok=False) + b.run(1611, 1700)
    check("기록이 1초 멈췄다 돌아오면 LAND 를 보내지 않음",
          sum(1 for _, msgs in sent for m in msgs if m.get_type() == "COMMAND_LONG" and m.command == 176), 0)

    # 앵커 1 의 Poll 이 끊김
    b = started()
    sent = b.run(1500, 1560) + b.run(1561, 1700, control=False)
    v = velocities(sent)
    tail = [x for x in v if x[0] > 1560]
    check("Poll 이 0.5초 끊기면 속도 0 을 5번 보내고 그침", (len(tail), set(x[1:] for x in tail)), (5, {(0.0, 0.0)}))
    check("  끊긴 뒤 0.5초쯤에 (프레임 1586)", tail[0][0], 1586, tol=3)
    check("  다시 들려도 이어서 하지 않음", velocities(b.run(1701, 1800)), [])

    # 비행 제어기의 위치가 끊김
    b = started()
    sent = b.run(1500, 1560)
    def only_heartbeat(bench, frame):
        if frame % 50 == 0:
            bench.heartbeat()
    sent = b.run(1561, 1700, feed=False, hook=only_heartbeat)
    tail = velocities(sent)
    check("위치가 0.5초 끊기면 속도 0 으로 멈춤", (set(x[1:] for x in tail if x[0] > 1590)), {(0.0, 0.0)})

    # 시동이 꺼짐
    b = started()
    def disarm(bench, frame):
        if frame == 1600:
            bench.armed = False
            bench.heartbeat()
    sent = b.run(1500, 1700, hook=disarm)
    check("시동이 꺼지면 더 보내지 않음", max(f for f, _, _ in velocities(sent)) < 1600, True)

    # 앵커 1 을 다시 켬 (프레임 번호가 처음부터): 새로 시작할 수 있다
    b = started()
    b.run(1500, 1600)
    sent = b.run(1, 60, start=50)
    check("앵커 1 을 다시 켜면(프레임 번호가 뒤로) 속도 0 을 보내고 새 대본을 기다림",
          set(x[1:] for x in velocities(sent) if x[0] < 50), {(0.0, 0.0)})
    check("  새 시작 프레임(50)에 다시 시작", [x for x in velocities(sent) if x[0] >= 50][0], (50, 0.3, 0.0))

    # 대본 없음
    b = Bench(lib)
    b.heartbeat()
    check("대본 번호 0 이면 아무 속도 명령도 없음", velocities(b.run(1400, 1700, script=0)), [])


def test_script_table(lib):
    print("\n--- 6) 대본 표 (tools/script_table.py 와 같은 값인지)")
    sys.path.insert(0, str(HERE.parent / "tools"))
    try:
        import script_table
    except ImportError:
        print("SKIP  tools/script_table.py 가 없음 (팀 저장소에서 돌리면 시험함)")
        return
    bad = 0
    for script in (1, 2, 3, 4):
        for speed in (30, 50, 70, 100):
            rows = script_table.table(script, speed, FRAME_US)
            step = 0
            for row, frames, vx, vy in rows:
                for s in (step, step + frames - 1):
                    a, b_, r = ctypes.c_int16(), ctypes.c_int16(), ctypes.c_uint16()
                    ok = lib.fcl_script_velocity(script, speed, FRAME_US, s, ctypes.byref(a), ctypes.byref(b_), ctypes.byref(r))
                    bad += not ok or (a.value, b_.value, r.value) != (vx, vy, row)
                step += frames
            a, b_, r = ctypes.c_int16(), ctypes.c_int16(), ctypes.c_uint16()
            bad += bool(lib.fcl_script_velocity(script, speed, FRAME_US, step, ctypes.byref(a), ctypes.byref(b_), ctypes.byref(r)))
            bad += lib.fcl_script_extent_cm(script) != script_table.extent_cm(script)
    check("대본 4개 x 속도 4개: 파이썬 표와 펌웨어가 다른 곳", bad, 0)


class LinkBench(Bench):
    """노트북 링크 끊김 시험용. 시각 t 는 시험을 시작한 때부터 ms. FC 와 노트북의 HEARTBEAT 는 1초마다."""

    def __init__(self, lib):
        super().__init__(lib)
        self.other = mav.MAVLink(None, srcSystem=255, srcComponent=190)   # 노트북이 아닌 지상국 (QGC 기본 번호)
        self.t0 = self.now
        self.cmds = []                      # (t, 명령, param1, param2, 메시지): 보드가 FC 에 보낸 LAND(176), DISARM(400)

    def gcs_heartbeat(self, who):
        msg = mav.MAVLink_heartbeat_message(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3)
        data = bytearray(msg.pack(self.other if who == 255 else self.gcs))
        if who == "bad":
            data[-1] ^= 0xFF                # CRC 가 틀린 것
        self.lib.fcl_from_ble(bytes(data), len(data), self.now)

    def run_ms(self, ms, gcs=lambda t: 250, fc_land_at=None, fc_disarm_at=None, range_mm=None, obey=True):
        """gcs(t): 그 초에 보낼 노트북 HEARTBEAT (250, 255, "bad", None = 안 보냄).
        fc_land_at: FC 가 스스로 LAND 로 가는 때 (GCS 페일세이프 흉내). fc_disarm_at: FC 가 스스로 시동을 끄는 때 (착지 감지).
        range_mm(t): 200 ms 마다의 거리 센서 값 (None = 안 보냄). obey: FC 가 보드의 LAND, DISARM 명령을 따른다."""
        for _ in range(ms // 20):
            self.now += 20
            t = self.now - self.t0
            if t % 1000 == 0:
                who = gcs(t)
                if who is not None:
                    self.gcs_heartbeat(who)
                if fc_land_at is not None and t >= fc_land_at and self.armed:
                    self.mode = LAND
                if fc_disarm_at is not None and t >= fc_disarm_at:
                    self.armed = False
                self.heartbeat()
            if range_mm is not None and t % 200 == 0 and range_mm(t) is not None:
                self.fc_send(mav.MAVLink_distance_sensor_message(self.now, 1, 800, range_mm(t) // 10, 0, 0, 25, 0))
            self.lib.fcl_tick(self.now)
            to_fc, _ = self.take()
            self.drain()
            for m in to_fc:
                if m.get_type() == "COMMAND_LONG" and m.command in (176, 400):
                    self.cmds.append((t, m.command, m.param1, m.param2, m))
                    if obey and m.command == 176 and int(m.param2) == LAND:
                        self.mode = LAND        # 보드는 다음 HEARTBEAT 에서 안다
                    if obey and m.command == 400 and m.param1 == 0:
                        self.armed = False

    def times(self, command):
        return [c[0] for c in self.cmds if c[1] == command]

    def events(self):
        return [line.split(",")[2] for line in self.lines() if line.startswith("E,")]


def test_gcs_link(lib):
    print("\n--- 7) 노트북 링크 끊김: 먼저 착륙, 그다음 시동 끔 (팀 link_failsafe.h 새 판의 규칙 + 2가지)")
    lost_at = 5000                              # 마지막 노트북 HEARTBEAT 의 시각
    alive = lambda t: 250 if t <= lost_at else None

    b = LinkBench(lib)
    b.mode = LAND
    b.run_ms(40000, gcs=lambda t: None)
    check("노트북을 한 번도 못 봤으면 LAND 40초에도 아무 명령 없음", b.cmds, [])

    b = LinkBench(lib)
    b.armed = False
    b.run_ms(30000, gcs=alive)
    check("시동이 꺼져 있으면 끊겨도 아무 명령 없음", b.cmds, [])

    # FC 의 GCS 페일세이프가 빠진 기체: 보드가 먼저 LAND 를 보낸다
    b = LinkBench(lib)
    b.run_ms(30000, gcs=alive)
    lands, disarms = b.times(176), b.times(400)
    check("FC 가 LAND 로 안 가면 끊긴 뒤 5초에 보드가 LAND 모드 명령", lands[:1], [lost_at + 5000])
    check("  FC 가 LAND 로 바뀐 뒤로는 LAND 를 더 보내지 않음", len(lands), 1)
    check("  시동 끔은 FC 가 LAND 를 보고한 때(t 11000)부터 9초 뒤", disarms[:1], [11000 + 9000])
    check("  FC 가 시동을 끈 뒤로는 더 보내지 않음", len(disarms), 1)
    m = next(c[4] for c in b.cmds if c[1] == 400)
    check("  DISARM 명령: param1 0, param2 21196 (강제), 받는 쪽 1/1, 보내는 쪽 251/191",
          (m.param1, m.param2, m.target_system, m.target_component, m.get_srcSystem(), m.get_srcComponent()),
          (0.0, 21196.0, 1, 1, 251, 191))
    m = next(c[4] for c in b.cmds if c[1] == 176)
    check("  LAND 명령: DO_SET_MODE (1, 9)", (m.param1, m.param2), (1.0, 9.0))
    check("  사건 gcs_lost, gcs_land, gcs_disarm", [e for e in b.events() if e.startswith("gcs_")],
          ["gcs_lost", "gcs_land", "gcs_disarm"])

    # 보통의 경우: FC 가 3초 뒤 스스로 LAND (FS_GCS_ENABLE 5)
    b = LinkBench(lib)
    b.run_ms(30000, gcs=alive, fc_land_at=lost_at + 3000)
    check("FC 가 스스로 LAND 로 가면 보드는 LAND 를 보내지 않음", b.times(176), [])
    check("  시동 끔은 끊긴 때가 아니라 LAND 가 시작된 때부터 9초 뒤", b.times(400)[:1], [lost_at + 3000 + 9000])
    check("  그 전(LAND 9초 안)에는 시동을 끄지 않음", [t for t in b.times(400) if t < lost_at + 3000 + 9000], [])

    b = LinkBench(lib)
    b.run_ms(30000, gcs=alive, fc_land_at=lost_at + 3000, fc_disarm_at=lost_at + 3000 + 4000)
    check("FC 가 착지해서 스스로 시동을 끄면 보드는 아무것도 보내지 않음", b.cmds, [])

    b = LinkBench(lib)
    b.run_ms(30000, gcs=lambda t: 250 if t <= lost_at or t >= 14000 else None, fc_land_at=lost_at + 3000)
    check("LAND 9초가 되기 전에 링크가 돌아오면 시동을 끄지 않음", b.times(400), [])
    check("  사건 gcs_back", "gcs_back" in b.events(), True)

    b = LinkBench(lib)
    b.run_ms(25000, gcs=alive, fc_land_at=lost_at + 3000, obey=False)
    t = b.times(400)
    check("FC 가 안 따르면 시동 끔을 1초마다 다시 보냄", (t[0], sorted({b_ - a_ for a_, b_ in zip(t, t[1:])})),
          (lost_at + 3000 + 9000, [1000]))

    b = LinkBench(lib)
    b.run_ms(30000, gcs=alive, obey=False)
    check("LAND 가 아닌 모드에서는 LAND 만 1초마다 보내고 시동은 끄지 않음",
          (b.times(400), sorted({b_ - a_ for a_, b_ in zip(b.times(176), b.times(176)[1:])})), ([], [1000]))

    b = LinkBench(lib)
    b.run_ms(30000, gcs=lambda t: 250 if t <= lost_at else 255, fc_land_at=lost_at + 3000)
    check("다른 지상국(sysid 255)의 HEARTBEAT 는 노트북 링크로 치지 않음", b.times(400)[:1], [lost_at + 3000 + 9000])

    b = LinkBench(lib)
    b.run_ms(30000, gcs=lambda t: 250 if t <= lost_at else "bad", fc_land_at=lost_at + 3000)
    check("CRC 가 틀린 노트북 HEARTBEAT 는 치지 않음", b.times(400)[:1], [lost_at + 3000 + 9000])

    # 거리 센서: tagf-v3.1 부터 팀 규칙 그대로 (값과 상관없이 LAND 9 s). 값은 gcs_disarm 줄에 기록만
    land = lost_at + 3000
    b = LinkBench(lib)
    b.run_ms(30000, gcs=alive, fc_land_at=land, range_mm=lambda t: 800)
    check("거리 센서가 0.8 m 라고 해도 LAND 9초에 끔 (팀 규칙, 11-25 사고 뒤 바꿈)", b.times(400)[:1], [land + 9000])
    disarm = [line.split(",") for line in b.lines() if ",gcs_disarm," in line]
    check("  gcs_disarm 줄: a = LAND ms, b = 거리 mm", (int(disarm[0][3]), int(disarm[0][4])), (9000, 800))
    b = LinkBench(lib)
    b.run_ms(30000, gcs=alive, fc_land_at=land, range_mm=lambda t: 800 if t < land + 2000 else None)
    disarm = [line.split(",") for line in b.lines() if ",gcs_disarm," in line]
    check("거리 센서 값이 끊겨도 LAND 9초에 끔, 줄의 b = -1", (b.times(400)[:1], int(disarm[0][4])), ([land + 9000], -1))
    b = LinkBench(lib)
    b.run_ms(30000, gcs=alive, fc_land_at=land, range_mm=lambda t: 20)
    check("거리 센서가 땅(2 cm)이어도 LAND 9초에 끔", b.times(400)[:1], [land + 9000])


def changes_of(v):
    return [(f, vx, vy) for i, (f, vx, vy) in enumerate(v) if i == 0 or (vx, vy) != v[i - 1][1:]]


def test_new_scripts(lib):
    print("\n--- 8) 대본 5 (십자 ±0.5 m), 대본 6 (네모 2 m, 기체마다 출발 모서리가 다름)")
    move = math.ceil(50 / 30 * 50)              # 0.5 m 를 0.3 m/s 로: 84 프레임
    hold = 150                                  # 3 s
    b = Bench(lib)
    b.heartbeat()
    b.run(1400, 1499, script=5)
    v = velocities(b.run(1500, 1500 + 8 * (move + hold) + 50, script=5))
    want, at = [], 1500
    for _ in range(2):
        for vx, vy in ((0.3, 0.0), (0.0, 0.0), (-0.3, 0.0), (0.0, 0.0), (0.0, -0.3), (0.0, 0.0), (0.0, 0.3), (0.0, 0.0)):
            if not want or (vx, vy) != want[-1][1:]:
                want.append((at, vx, vy))
            at += move if (vx, vy) != (0.0, 0.0) else hold
    check("대본 5: 앞, 원점, 왼쪽, 원점 (3 s 씩 멈춤) 두 번, 바뀌는 프레임과 값", changes_of(v)[:len(want)], want)
    check("  대본 5 가 끝나는 프레임 (약 37 s)", [f for f, _, _ in v if f >= at][:1], [at])
    check("  대본 5 가 가는 가장 먼 거리 0.5 m (구역 2.0 m)", lib.fcl_script_extent_cm(5), 50)

    side = math.ceil(200 / 30 * 50)             # 2 m: 334 프레임
    corner = 100                                # 2 s

    def square(tag, mover):
        b = Bench(lib, tag=tag)
        b.heartbeat()
        b.run(1400, 1499, script=6, mover=mover)
        return velocities(b.run(1500, 1500 + 4 * (side + corner) + 50, script=6, mover=mover))

    legs = [(0.3, 0.0), (0.0, 0.3), (-0.3, 0.0), (0.0, -0.3)]    # 앞, 오른쪽, 뒤, 왼쪽 (위에서 보면 시계 방향)
    for tag, mover, first in ((0, 2, 0), (1, 2, 2), (0, 255, 0), (1, 255, 1), (2, 255, 2), (3, 255, 3)):
        moves = [x[1:] for x in changes_of(square(tag, mover)) if x[1:] != (0.0, 0.0)]
        check(f"대본 6, 태그 {tag}, 간격 {1 if mover == 255 else mover}: 변 순서 (출발 모서리 {first})",
              moves, [legs[(first + i) % 4] for i in range(4)])
    for tag, mover in ((2, 2), (5, 2), (4, 255), (5, 255)):
        check(f"대본 6, 태그 {tag}, 간격 {1 if mover == 255 else mover}: 모서리가 모자라면 제자리 (속도 0 만)",
              {x[1:] for x in square(tag, mover)}, {(0.0, 0.0)})
    v0, v1 = square(0, 2), square(1, 2)
    check("대본 6: 두 기체가 같은 프레임에 변을 바꾸고 같은 프레임에 끝남", ([f for f, *_ in changes_of(v0)],
          max(f for f, *_ in v0)), ([f for f, *_ in changes_of(v1)], max(f for f, *_ in v1)))
    check("  대본 6 이 가는 가장 먼 거리 2 m (구역 3.5 m)", lib.fcl_script_extent_cm(6), 200)
    b = Bench(lib)
    b.heartbeat()
    check("대본 4 이하에서 '움직일 태그' 칸은 전과 같은 뜻 (1번만 움직일 때 0번은 제자리)",
          {x[1:] for x in velocities(b.run(1500, 1600, script=2, mover=1))}, {(0.0, 0.0)})


ANCHORS_1128 = {1: (4.954, -0.202, 2.58), 2: (-0.619, 2.895, 2.38), 3: (-2.219, -3.443, 2.38)}   # 2026-11-28 잰 자리


def uwb_mm(p, h, bias=0.0, anchors=ANCHORS_1128):
    return [int(round(1000 * (math.dist((p[0], p[1], h), anchors[k]) - bias))) for k in (1, 2, 3)]


def test_uwb(lib):
    print("\n--- 8) UWB 위치 (tagf-v3.3)")
    import random
    random.seed(7)
    b = Bench(lib)

    def feed_fc(range_cm=100):
        """FC 값: 위치(북 1.5, 동 -0.7, 높이 1.0), 거리 센서 range_cm (None 이면 안 보냄)"""
        b.fc_send(mav.MAVLink_local_position_ned_message(b.now, 1.5, -0.7, -1.0, 0, 0, 0))
        if range_cm is not None:
            b.fc_send(mav.MAVLink_distance_sensor_message(b.now, 1, 800, range_cm, 0, 0, 25, 0))

    def ranges(frame, mm, valid=7, fresh=True):
        if fresh:
            feed_fc()
        arr = (ctypes.c_int32 * 3)(*mm)
        lib.fcl_uwb_ranges(frame, arr, valid, b.now)
        to_fc, to_gcs = b.take()
        b.drain()
        return to_fc, [m for m in to_gcs if m.get_type() == "DEBUG_FLOAT_ARRAY"]

    def config(which, a=0.0, c=0.0, d=0.0, target=251):
        return b.gcs_send(mav.MAVLink_command_long_message(target, 191, 31010, 0, which, a, c, d, 0, 0, 0))

    # 좌표 받기 전
    b.take()
    to_fc, out = ranges(6, [3000, 3000, 3000])
    check("좌표 전: 상태 1(없음)을 노트북에 알림", [int(m.data[7]) % 16 for m in out], [1])
    check("좌표 전: 비행 제어기로는 아무것도 안 감", to_fc, [])
    check("좌표 전: Q 줄 없음", [x for x in b.lines() if x.startswith("Q,")], [])
    b.now += 300
    _, out = ranges(12, [3000, 3000, 3000])
    check("좌표 전: '없음'은 1 s 에 한 번만", len(out), 0)

    # 설정 명령: 보드가 받고 비행 제어기로는 넘기지 않음
    b.to_fc_raw = b""
    for k, (x, y, z) in ANCHORS_1128.items():
        config(k, x, y, z)
    config(0, 0.10, 0.0)
    bad = config(2, 1.0, 1.0, -5.0)
    _, gcs = b.take()
    acks = [(m.command, m.result, m.result_param2, m.target_system, m.get_srcSystem()) for m in gcs
            if m.get_type() == "COMMAND_ACK"]
    check("설정 5개에 답 5개 (앵커 1~3, 안테나 높이 = ACCEPTED, 높이 음수 = DENIED)", acks,
          [(31010, 0, 1, 250, 251), (31010, 0, 2, 250, 251), (31010, 0, 3, 250, 251), (31010, 0, 0, 250, 251),
           (31010, 2, 2, 250, 251)])
    check("설정 명령은 비행 제어기로 넘기지 않음", b.to_fc_raw, b"")
    check("E 줄 uwb_cfg 4개 + uwb_cfg_bad 1개", sorted(x.split(",")[2] for x in b.lines() if x.startswith("E,")),
          ["uwb_cfg"] * 4 + ["uwb_cfg_bad"])
    other = config(1, 1, 2, 3, target=1)                      # 같은 명령 번호라도 FC 에 보낸 것은 그대로
    fc_cmd = b.gcs_send(mav.MAVLink_command_long_message(1, 1, mav.MAV_CMD_DO_SET_MODE, 0, 1, LAND, 0, 0, 0, 0, 0))
    b.take()
    check("다른 시스템에 보낸 명령은 바이트 그대로 넘김", b.to_fc_raw, other + fc_cmd)
    del bad

    # FC 값: 위치(북 1.5, 동 -0.7, 높이 1.0), 거리 센서 1.00 m
    b.heartbeat()
    b.take()
    b.lines()
    truth, h = (0.8, -0.6), 1.10
    b.now += 300
    _, out = ranges(600, uwb_mm(truth, h))
    m = out[0] if out else None
    check("노트북으로 DEBUG_FLOAT_ARRAY 하나 (이름 UWBPOS, 태그 번호 0)",
          (len(out), m.name.rstrip("\x00") if m else None, m.array_id if m else None), (1, "UWBPOS", 0))
    if m:
        check("  x, y 가 맞음 (mm)", round(1000 * math.dist((m.data[0], m.data[1]), truth)), 0, tol=2)
        check("  잔차 2 mm 아래", m.data[2] < 0.002, True)
        check("  같은 때의 FC 위치 (1.5, -0.7)", (round(m.data[3], 3), round(m.data[4], 3)), (1.5, -0.7))
        check("  안테나 높이 = 거리 센서 1.00 + 0.10", round(m.data[6], 3), 1.1)
        check("  상태 0, 쓴 앵커 7", int(m.data[7]), 0 + 16 * 7)
        check("  time_usec = 프레임 x 20 ms", m.time_usec, 600 * 20000)
    q = [x for x in b.lines() if x.startswith("Q,")]
    check("Q 줄 하나: 프레임, x, y, 잔차, 앵커, 상태, 높이, FC x, y",
          [p.split(",")[:10] for p in q], [["Q", "600", "800", "-600", q[0].split(",")[4] if q else "", "7", "0", "1100",
                                            "1500", "-700"]])
    b.now += 120
    _, out = ranges(606, uwb_mm(truth, h))
    check("200 ms 안에는 노트북으로 다시 안 보냄 (Q 줄은 남김)",
          (len(out), len([x for x in b.lines() if x.startswith("Q,")])), (0, 1))

    # 이상한 거리 하나 (+1 m): 앵커가 셋뿐이라 잔차로는 잘 안 잡힌다 (여분 측정이 하나). 대신 위치가 크게 튀므로
    # 노트북이 FC 이동량으로 예상한 자리와 비교해 버린다 (n6_goto). 여기서는 "튄다"는 것만 확인
    b.now += 120
    mm = uwb_mm(truth, h)
    mm[1] += 1000
    _, out = ranges(612, mm)
    jump = [math.dist((x.data[0], x.data[1]), truth) for x in out]
    check("거리 하나가 1 m 틀리면 위치가 30 cm 넘게 튐 (노트북의 30 cm 기준에 걸림)", [j > 0.30 for j in jump], [True])
    b.now += 250
    _, out = ranges(618, uwb_mm(truth, h), valid=0b101)
    q = [x for x in b.lines() if x.startswith("Q,")]
    check("거리가 둘뿐이면 상태 2, 쓴 앵커 5", ([int(x.data[7]) for x in out], q[-1].split(",")[5:7] if q else None),
          ([2 + 16 * 5], ["5", "2"]))

    # 구역 전체 (4 x 5 m, 0.25 m 간격): 처음 값 없이(2 s 넘게 비움) 풀어도 모두 1 mm 안
    worst, bad_status = 0.0, 0
    for i, x in enumerate([v / 4 for v in range(-10, 11)]):
        for y in [v / 4 for v in range(-8, 9)]:
            b.now += 2500
            feed_fc()
            arr = (ctypes.c_int32 * 3)(*uwb_mm((x, y), h))
            lib.fcl_uwb_ranges(700 + i, arr, 7, b.now)
            _, out = b.take()
            for msg in out:
                if msg.get_type() == "DEBUG_FLOAT_ARRAY":
                    worst = max(worst, math.dist((msg.data[0], msg.data[1]), (x, y)))
                    bad_status += int(msg.data[7]) % 16 != 0
            b.lines()
    check("구역 전체 21 x 17 점: 상태 모두 0", bad_status, 0)
    check("구역 전체: 가장 큰 오차 mm", round(1000 * worst, 2), 0.0, tol=1.0)

    # 잡음 3 cm (11-26 정지 정밀도 수준): 오차와 잔차가 그 정도
    errs, ress = [], []
    for k in range(200):
        b.now += 250
        mm = [v + int(random.gauss(0, 30)) for v in uwb_mm(truth, h)]
        _, out = ranges(800 + 6 * k, mm)
        for msg in out:
            if int(msg.data[7]) % 16 == 0:
                errs.append(math.dist((msg.data[0], msg.data[1]), truth))
                ress.append(msg.data[2])
    errs.sort()
    ress.sort()
    check("잡음 3 cm: 200번 모두 받아들임", len(errs), 200)
    check("잡음 3 cm: 위치 오차 중간값 < 6 cm", errs[len(errs) // 2] < 0.06, True)
    check("잡음 3 cm: 잔차 90% < 30 cm (버리는 기준)", ress[int(0.9 * len(ress))] < 0.30, True)

    # 거리 센서가 없으면 FC 높이 (LPN z = -1.0) + 0.10
    b.now += 3000                                           # 거리 센서 값이 1 s 넘게 묵음
    feed_fc(range_cm=None)
    b.take()
    _, out = ranges(2000, uwb_mm(truth, h), fresh=False)
    check("거리 센서 없으면 높이 = FC 높이 1.0 + 0.10", [round(x.data[6], 3) for x in out], [1.1])
    # 둘 다 없으면 바닥 (안테나 높이만): 높이가 틀리면 잔차가 커져 버려진다
    b.now += 3000
    _, out = ranges(2006, uwb_mm(truth, h), fresh=False)
    check("FC 값이 다 묵으면 높이 0.10 (바닥으로 봄), 1.1 m 에서 잰 거리는 잔차로 버림",
          [(round(x.data[6], 3), int(x.data[7]) % 16) for x in out], [(0.1, 4)])

    # 보드를 다시 켜면 좌표가 지워짐 (노트북이 다시 보내야 함)
    b = Bench(lib)
    b.take()
    _, out = ranges(6, uwb_mm(truth, h))
    check("다시 켜면 상태 1(없음)", [int(x.data[7]) % 16 for x in out], [1])


def main():
    lib = build()
    lib.fcl_script_extent_cm.restype = ctypes.c_uint32
    test_relay(lib)
    test_requests(lib)
    test_script(lib)
    test_safety(lib)
    test_script_table(lib)
    test_logging(lib)
    test_gcs_link(lib)
    test_new_scripts(lib)
    test_uwb(lib)
    print(f"\n{'모두 통과' if not FAILS else '실패 ' + str(len(FAILS)) + '개: ' + ', '.join(FAILS)}")
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    main()
