r"""점 이동 제어(tag/fcl.c 의 7, tagf-v3.4)를 PC 에서 닫힌 고리로 시험한다.

    C:\n6\venv\Scripts\python.exe -I tag\test_tgoto.py [결과 폴더]
    (컴파일러: CC 환경 변수, 없으면 gcc, 그것도 없으면 python -m ziglang cc. 결과 폴더에 DLL 과 비행 기록 csv 를 둔다)

가짜 비행 제어기 (sysid 1): 점 질량. 속도는 받은 SET_POSITION_TARGET_LOCAL_NED 의 속도를 0.25 s 늦게, 2.5 m/s^2 까지로
  따라간다. GUID_TIMEOUT 0.5 s (명령이 끊기면 멈춤). 광류 밀림: 보고하는 위치 = 실제 + 밀림, 밀림은 날 때 (0.02, -0.01) m/s
  (북, 동) 로 늘고 FC 는 보고하는 속도를 맞추므로 실제 기체는 반대로 밀린다. LAND 는 0.5 m/s 로 내려와 땅에 닿고 1 s 뒤 시동을 끈다.
  FC 좌표는 일부러 지도와 다르다: 시작 자리 북 3.0, 동 -1.0, 기수 30°. 지도에서 놓은 자리는 (0.3, -0.2).
  HEARTBEAT 1 Hz, LOCAL_POSITION_NED 50 Hz, ATTITUDE 10 Hz, DISTANCE_SENSOR 5 Hz (아래, 최대 800 cm). 명령에는 COMMAND_ACK.
가짜 노트북 (sysid 250): HEARTBEAT 5 Hz, UWB 설정(31010), 점 이동 명령(31011). 보드의 답과 TGOTO, UWBPOS 를 읽는다.
UWB: 120 ms 마다 실제 자리(지도)에서 앵커 셋까지 거리 + 3 cm 잡음을 fcl_uwb_ranges 로 넣는다 (안테나 높이 = 높이 + 0.045).
보드: 20 ms 마다 fcl_control (앵커 1 의 Poll, 대본 없음), 1 ms 마다 fcl_tick. 시계는 가짜(1 ms 씩)라 실제로는 1분 안쪽.

확인할 수 없는 것: 실제 ArduCopter 의 속도 제어와 착지 감지, 실제 UWB 의 튀는 값, UART/BLE 지연과 손실, 보드의 계산 시간.
"""
__test__ = False  # 스크립트로 실행한다. pytest 가 test_* 함수를 모으지 않게 한다.

import csv
import ctypes
import math
import os
import random
import shlex
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

from pymavlink.dialects.v20 import ardupilotmega as mav

HERE = Path(__file__).resolve().parent
FRAME_US = 20000
GUIDED, LAND = 4, 9
TAG_SYSID, TAG_COMPID = 251, 191
GCS_SYSID, GCS_COMPID = 250, 190
CMD_UWB, CMD_TG = 31010, 31011
ANCHORS = {1: (4.954, 0.202, 2.58), 2: (-0.619, -2.895, 2.38), 3: (-2.219, 3.443, 2.38)}   # 11-28 고친 자리 (좌우 바로)
ANT = 0.045                     # 거리 센서 값에 더하는 안테나 높이
FENCE = (-1.2, 1.8, -1.2, 1.2)  # 시험 방: 앞 최소, 최대, 오른쪽 최소, 최대
MARGIN = 0.3
SPEED = 0.5
FC_START = (3.0, -1.0)          # 놓았을 때 FC 위치 (북, 동)
YAW0 = math.radians(30.0)
MAP_START = (0.3, -0.2)         # 놓은 자리 (지도)
DRIFT = (0.02, -0.01)           # FC 위치가 밀리는 빠르기 (북, 동 m/s)
MASK_VEL_YAW = 0x09C7
# fcl.c 의 enum tg_flag
F_BASE, F_STARTED, F_FROZEN, F_TRIP_REJ, F_TRIP_DRIFT = 1, 2, 4, 8, 16
F_ARRIVED, F_STALE, F_HOME_FAIL, F_FENCE = 32, 64, 128, 256
F_TRIP_TOTAL, F_UWB_STALE, F_LANDING, F_BRAKE, F_FC_ONLY, F_GCS_SP = 512, 1024, 2048, 4096, 8192, 16384
FLAG_NAMES = ((F_BASE, "BASE"), (F_STARTED, "STARTED"), (F_FROZEN, "FROZEN"), (F_TRIP_REJ, "TRIP_REJ"),
              (F_TRIP_DRIFT, "TRIP_DRIFT"), (F_ARRIVED, "ARRIVED"), (F_STALE, "POS_STALE"),
              (F_HOME_FAIL, "HOME_FAIL"), (F_FENCE, "FENCE"), (F_TRIP_TOTAL, "TRIP_TOTAL"),
              (F_UWB_STALE, "UWB_STALE"), (F_LANDING, "LANDING"), (F_BRAKE, "BRAKE"), (F_FC_ONLY, "FC_ONLY"),
              (F_GCS_SP, "GCS_SP"))
# fcl.c 의 enum tg_deny (COMMAND_ACK result_param2 >> 8)
D_STATE, D_FC, D_ARMED, D_BASE, D_UWB, D_FENCE, D_HEIGHT, D_YAW, D_LANDING = 1, 2, 3, 4, 5, 6, 7, 8, 9
PASSES, FAILS, BAD = [], [], []


def check(name, ok, detail=""):
    ok = bool(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f": {detail}" if detail != "" else ""))
    (PASSES if ok else FAILS).append(name)


def rot(th, a, b):
    c, s = math.cos(th), math.sin(th)
    return a * c - b * s, a * s + b * c


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def flag_text(f):
    if f is None:
        return "없음"
    return f"{f} ({'|'.join(n for bit, n in FLAG_NAMES if f & bit) or '-'})"


def rate_of(times):
    """받은 때들 -> (평균 Hz, 가장 짧은 간격 ms, 가장 긴 간격 ms). 둘 미만이면 (0, 0, 0)"""
    if len(times) < 2:
        return 0.0, 0, 0
    gaps = [q - p for p, q in zip(times, times[1:])]
    return 1000.0 * len(gaps) / (times[-1] - times[0]), min(gaps), max(gaps)


def ack_res(m):
    return None if m is None else m.result


def ack_tuple(m):
    if m is None:
        return None
    return m.command, m.result, m.progress, m.result_param2, m.target_system, m.get_srcSystem()


def compiler():
    cc = os.environ.get("CC")
    if cc:
        return shlex.split(cc, posix=sys.platform != "win32")
    if shutil.which("gcc"):
        return ["gcc"]
    return [sys.executable, "-m", "ziglang", "cc"]


def build(out_dir):
    """test_fcl.py 와 같은 방법 (같은 경고 옵션, 같은 파일 넷)"""
    out = out_dir / ("fcl_tgoto.dll" if sys.platform == "win32" else "libfcl_tgoto.so")
    subprocess.run(compiler() + ["-O2", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fPIC", "-shared", f"-I{HERE}",
                                 "-o", str(out), str(HERE / "fcl.c"), str(HERE / "upos.c"), str(HERE / "ufuse.c"),
                                 str(HERE / "fcl_test_shim.c"), str(HERE / "ttderg.c")], check=True)   # v3.7: TT-D-ERG
    lib = ctypes.CDLL(str(out))
    u, u32 = ctypes.c_uint, ctypes.c_uint32
    lib.shim_init.argtypes = [u, u]
    for f in (lib.shim_take_fc, lib.shim_take_ble, lib.fcl_take_line):
        f.argtypes = [ctypes.c_void_p, u]
        f.restype = u
    lib.shim_control.argtypes = [u, u, u, u, u, u, u, ctypes.c_int, u]
    lib.fcl_from_fc.argtypes = [ctypes.c_char_p, u, u32]
    lib.fcl_from_ble.argtypes = [ctypes.c_char_p, u, u32]
    lib.fcl_tick.argtypes = [u32]
    lib.fcl_uwb_ranges.argtypes = [u32, ctypes.POINTER(ctypes.c_int32), ctypes.c_uint8, u32]
    lib.fcl_uwb_ranges.restype = None
    return lib


class FakeFC:
    """가짜 ArduCopter (sysid 1, comp 1). 시간은 ms, 높이 alt 는 위 +, vd 는 아래 +"""

    def __init__(self, rng, drift=DRIFT, guid_timeout_ms=500):
        self.rng = rng
        self.mav = mav.MAVLink(None, srcSystem=1, srcComponent=1)
        self.n, self.e = FC_START
        self.alt = 0.0
        self.vn = self.ve = self.vd = 0.0
        self.yaw = YAW0
        self.yaw_target = None
        self.mode, self.armed = GUIDED, False
        self.drift_v = drift
        self.drift_off = [0.0, 0.0]
        self.guid_timeout_ms = guid_timeout_ms
        self.cmd = None                    # (vn, ve, vd, 받은 ms)
        self.climb_to = self.alt_hold = None
        self.ground_ms = None
        self.queue = []                    # 다음 ms 에 보드로 갈 바이트 (명령의 답)
        self.mute_position = False
        self.hb_skip = set()               # 이 초(ms // 1000)의 HEARTBEAT 는 보내지 않음
        self.nan_next = False              # 다음 LOCAL_POSITION_NED 의 vx 를 NaN 으로
        self.refuse_land = 0               # 이만큼의 LAND 명령은 답만 하고 따르지 않음 (UART 깨짐 흉내)
        self.range_override = None         # 거리 센서 값을 이 cm 로 붙임 (센서 이상 흉내)
        self.heartbeats = []               # (ms, 모드, 시동)
        self.ranges = []                   # (ms, cm) 보낸 거리 센서 값
        self.modes = []                    # (ms, 모드, 보낸 쪽 sysid)
        self.ignored = 0                   # GUIDED 가 아니어서 버린 속도 명령

    def airborne(self):
        return self.armed and self.alt > 0.02

    def reported(self):
        """FC 가 보고하는 위치·속도 = 실제 + 밀림"""
        dv = self.drift_v if self.airborne() else (0.0, 0.0)
        return self.n + self.drift_off[0], self.e + self.drift_off[1], self.vn + dv[0], self.ve + dv[1]

    def truth_map(self):
        qx, qy = rot(-YAW0, self.n - FC_START[0], self.e - FC_START[1])
        return qx + MAP_START[0], qy + MAP_START[1]

    def truth_map_vel(self):
        return rot(-YAW0, self.vn, self.ve)

    def fc_only_map(self):
        """밀림을 안 고치고 FC 위치만 믿었을 때의 지도 위치 (비교용)"""
        n, e, _, _ = self.reported()
        qx, qy = rot(-YAW0, n - FC_START[0], e - FC_START[1])
        return qx + MAP_START[0], qy + MAP_START[1]

    def teleport_map(self, x, y):
        dn, de = rot(YAW0, x - MAP_START[0], y - MAP_START[1])
        self.n, self.e = FC_START[0] + dn, FC_START[1] + de

    def takeoff(self, alt=1.0):
        self.climb_to, self.alt_hold = alt, None

    def set_mode(self, mode, now, who):
        self.mode = mode
        if mode != GUIDED:
            self.climb_to = None
            self.cmd = None
        self.modes.append((now, mode, who))

    def step(self, dt, now):
        if not self.armed:
            self.vn = self.ve = self.vd = 0.0
            return
        vt_n = vt_e = vt_d = 0.0
        if self.mode == GUIDED:
            if self.climb_to is not None:
                if self.alt < self.climb_to - 0.005:
                    vt_d = -0.5
                else:
                    self.alt_hold, self.climb_to = self.climb_to, None
            else:
                fresh = self.cmd is not None and now - self.cmd[3] <= self.guid_timeout_ms
                if fresh:
                    vt_n, vt_e = self.cmd[0], self.cmd[1]
                if fresh and abs(self.cmd[2]) > 1e-3:      # 높이 속도 명령: 그대로, 붙잡는 높이도 따라 옮김
                    vt_d = self.cmd[2]
                    self.alt_hold = self.alt
                elif self.alt_hold is not None:            # 높이 속도 0 = 높이를 붙잡음
                    vt_d = max(-0.5, min(0.5, 1.5 * (self.alt - self.alt_hold)))
        elif self.mode == LAND:
            vt_d = 0.5
        if self.airborne():          # FC 는 자기 추정(실제 + 밀림)의 속도를 맞춘다 -> 실제로는 밀림만큼 반대로
            vt_n -= self.drift_v[0]
            vt_e -= self.drift_v[1]
            self.drift_off[0] += self.drift_v[0] * dt
            self.drift_off[1] += self.drift_v[1] * dt
        k, a = min(1.0, dt / 0.25), 2.5 * dt
        self.vn += max(-a, min(a, (vt_n - self.vn) * k))
        self.ve += max(-a, min(a, (vt_e - self.ve) * k))
        self.vd += max(-a, min(a, (vt_d - self.vd) * k))
        self.n += self.vn * dt
        self.e += self.ve * dt
        self.alt -= self.vd * dt
        if self.yaw_target is not None:
            err = wrap_pi(self.yaw_target - self.yaw)
            lim = math.radians(90.0) * dt
            self.yaw += max(-lim, min(lim, err))
        if self.alt <= 0.0:
            self.alt = 0.0
            self.vd = min(self.vd, 0.0)
            self.vn = self.ve = 0.0                     # 땅에서는 미끄러지지 않음
            if self.mode == LAND:
                if self.ground_ms is None:
                    self.ground_ms = now
                elif now - self.ground_ms >= 1000:
                    self.armed = False
                    self.ground_ms = None
        else:
            self.ground_ms = None

    def emit(self, now):
        """이 ms 에 보드로 보낼 바이트들"""
        out, self.queue = self.queue, []
        if now % 1000 == 0 and now // 1000 not in self.hb_skip:
            base = mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mav.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
            out.append(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, base,
                                                     self.mode, mav.MAV_STATE_ACTIVE, 3).pack(self.mav))
            self.heartbeats.append((now, self.mode, self.armed))
        if now % 20 == 0 and not self.mute_position:
            n, e, vn, ve = self.reported()
            if self.nan_next:
                vn, self.nan_next = float("nan"), False
            out.append(mav.MAVLink_local_position_ned_message(now, n + self.rng.gauss(0, 0.002),
                                                              e + self.rng.gauss(0, 0.002), -self.alt,
                                                              vn, ve, self.vd).pack(self.mav))
        if now % 100 == 5:
            out.append(mav.MAVLink_attitude_message(now, 0.0, 0.0, wrap_pi(self.yaw), 0.0, 0.0, 0.0).pack(self.mav))
        if now % 200 == 15:
            cm = max(1, int(round(self.alt * 100))) if self.range_override is None else self.range_override
            out.append(mav.MAVLink_distance_sensor_message(now, 1, 800, cm, 0, 0, 25, 0).pack(self.mav))
            self.ranges.append((now, cm))
        return out

    def receive(self, m, now):
        t = m.get_type()
        if t == "SET_POSITION_TARGET_LOCAL_NED":
            if self.armed and self.mode == GUIDED:
                self.cmd = (m.vx, m.vy, m.vz, now)
                self.climb_to = None       # ArduCopter: GUIDED 에서 속도 명령을 받으면 이륙(오르기)을 그만두고 명령을 따른다
                if not m.type_mask & 0x0400:
                    self.yaw_target = m.yaw
            else:
                self.ignored += 1
        elif t == "COMMAND_LONG" and m.target_system == 1:
            ok = True
            if m.command == mav.MAV_CMD_DO_SET_MODE:
                mode = int(round(m.param2))
                ok = mode in (GUIDED, LAND)
                if ok and mode == LAND and self.refuse_land > 0:
                    self.refuse_land -= 1
                    return                                  # 깨져서 못 받은 것처럼 (답도 없음)
                if ok:
                    self.set_mode(mode, now, m.get_srcSystem())
            elif m.command == mav.MAV_CMD_COMPONENT_ARM_DISARM and m.param1 < 0.5:
                self.armed = False
            self.queue.append(mav.MAVLink_command_ack_message(m.command, 0 if ok else 2, 0, 0, m.get_srcSystem(),
                                                              m.get_srcComponent()).pack(self.mav))


class Bench:
    """보드 한 대 (fcl.c + upos.c + ufuse.c) + 가짜 FC + 가짜 노트북 + UWB 거리"""

    def __init__(self, lib, seed, drift=DRIFT):
        self.lib = lib
        lib.shim_init(0, FRAME_US)
        self.rng = random.Random(seed)
        self.fc = FakeFC(self.rng, drift)
        self.gcs = mav.MAVLink(None, srcSystem=GCS_SYSID, srcComponent=GCS_COMPID)
        self.at_fc = mav.MAVLink(None)
        self.at_fc.robust_parsing = True
        self.at_ble = mav.MAVLink(None)
        self.at_ble.robust_parsing = True
        self.buf = ctypes.create_string_buffer(65536)
        self.line_buf = ctypes.create_string_buffer(256)
        self.now = 1000
        self.uwb_on = True
        self.uwb_jump = (0.0, 0.0)
        self.uwb_noise_mm = 30.0
        self.gcs_quiet = False   # 참이면 노트북 HEARTBEAT 를 안 보냄 (끊김 흉내)
        self.sp = []          # (ms, 메시지) 보드 -> FC 속도 명령
        self.cmds = []        # (ms, 메시지) 보드가 만든 그 밖의 명령 (COMMAND_LONG)
        self.relayed = []     # (ms, 메시지) 노트북 -> 보드 -> FC 로 넘어간 것
        self.ble = []         # (ms, 메시지) 보드 -> 노트북
        self.tgoto = []       # (ms, TGOTO 값 14개)
        self.lines = []       # (ms, 줄) 보드가 기록하려고 낸 줄
        self.events = {}      # E 줄: 이름 -> [(ms, a, b)]
        self.truth = {}       # ms -> (x, y, 높이, vx, vy) 지도, 20 ms 마다
        self.bad = 0

    # ---------------------------------------------------------------- 시계
    def tick(self):
        self.now += 1
        now = self.now
        self.fc.step(0.001, now)
        for data in self.fc.emit(now):
            self.lib.fcl_from_fc(data, len(data), now)
        if now % 200 == 50 and not self.gcs_quiet:
            self.gcs_send(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3))
        frame = now // 20
        if now % 120 == 10 and self.uwb_on:
            self.uwb(frame)
        if now % 20 == 10:
            self.lib.shim_control(frame, 0, 0, 0, 255, 0, 0, 1, now)    # 앵커 1 의 Poll, 대본 없음
        self.lib.fcl_tick(now)
        self.collect()
        if now % 20 == 0:
            x, y = self.fc.truth_map()
            vx, vy = self.fc.truth_map_vel()
            self.truth[now] = (x, y, self.fc.alt, vx, vy)

    def run(self, ms, until=None):
        end = self.now + ms
        while self.now < end:
            self.tick()
            if until is not None and until():
                return True
        return bool(until()) if until is not None else True

    def uwb(self, frame):
        x, y = self.fc.truth_map()
        x, y = x + self.uwb_jump[0], y + self.uwb_jump[1]
        h = self.fc.alt + ANT
        mm = [int(round(1000 * math.dist((x, y, h), ANCHORS[k]) + self.rng.gauss(0, self.uwb_noise_mm)))
              for k in (1, 2, 3)]
        self.lib.fcl_uwb_ranges(frame, (ctypes.c_int32 * 3)(*mm), 7, self.now)

    def collect(self):
        now = self.now
        n = self.lib.shim_take_fc(self.buf, len(self.buf))
        if n:
            for m in self.at_fc.parse_buffer(ctypes.string_at(self.buf, n)) or []:
                if m.get_type() == "BAD_DATA":
                    self.bad += 1
                    continue
                if m.get_srcSystem() == TAG_SYSID:
                    (self.sp if m.get_type() == "SET_POSITION_TARGET_LOCAL_NED" else self.cmds).append((now, m))
                else:
                    self.relayed.append((now, m))
                self.fc.receive(m, now)
        n = self.lib.shim_take_ble(self.buf, len(self.buf))
        if n:
            for m in self.at_ble.parse_buffer(ctypes.string_at(self.buf, n)) or []:
                if m.get_type() == "BAD_DATA":
                    self.bad += 1
                    continue
                self.ble.append((now, m))
                if m.get_type() == "DEBUG_FLOAT_ARRAY" and m.name.rstrip("\x00") == "TGOTO":
                    self.tgoto.append((now, list(m.data[:16])))
        while True:
            n = self.lib.fcl_take_line(self.line_buf, len(self.line_buf))
            if not n:
                break
            line = ctypes.string_at(self.line_buf, n).decode().strip()
            self.lines.append((now, line))
            if line.startswith("E,"):
                p = line.split(",")
                self.events.setdefault(p[2], []).append((now, int(p[3]), int(p[4])))

    # ---------------------------------------------------------------- 노트북
    def gcs_send(self, msg):
        data = msg.pack(self.gcs)
        self.lib.fcl_from_ble(data, len(data), self.now)

    def tg(self, op, a=0.0, b=0.0, c=0.0, d=0.0, e=0.0, conf=0, token=0.0):
        """점 이동 명령 (31011). 보드의 답(COMMAND_ACK)을 돌려준다 (없으면 None). conf = 다시 보낸 횟수, token = param7"""
        k = len(self.ble)
        self.gcs_send(mav.MAVLink_command_long_message(TAG_SYSID, TAG_COMPID, CMD_TG, conf, op, a, b, c, d, e, token))
        self.collect()
        acks = [m for _, m in self.ble[k:] if m.get_type() == "COMMAND_ACK" and m.command == CMD_TG]
        return acks[-1] if acks else None

    def config_uwb(self):
        k = len(self.ble)
        for i, (x, y, z) in ANCHORS.items():
            self.gcs_send(mav.MAVLink_command_long_message(TAG_SYSID, TAG_COMPID, CMD_UWB, 0, i, x, y, z, 0, 0, 0))
        self.gcs_send(mav.MAVLink_command_long_message(TAG_SYSID, TAG_COMPID, CMD_UWB, 0, 0, ANT, 0.0, 0, 0, 0, 0))
        self.collect()
        return [m for _, m in self.ble[k:] if m.get_type() == "COMMAND_ACK" and m.command == CMD_UWB]

    # ---------------------------------------------------------------- 찾기
    def ev(self, name, since=0):
        return [e for e in self.events.get(name, []) if e[0] >= since]

    def lands(self, since=0):
        return [(ms, m) for ms, m in self.cmds if ms >= since and m.get_type() == "COMMAND_LONG" and
                m.command == mav.MAV_CMD_DO_SET_MODE and int(round(m.param2)) == LAND]

    def sp_in(self, t0, t1):
        return [(ms, m) for ms, m in self.sp if t0 <= ms <= t1]

    def ble_in(self, t0, t1, kind, name=None):
        return [ms for ms, m in self.ble if t0 <= ms <= t1 and m.get_type() == kind and
                (name is None or m.name.rstrip("\x00") == name)]

    def flags(self):
        return int(self.tgoto[-1][1][8]) if self.tgoto else None

    def truth_in(self, t0, t1):
        return [(ms, v) for ms, v in self.truth.items() if t0 <= ms <= t1]

    def glines(self, t0, t1):
        return [(ms, line.split(",")) for ms, line in self.lines if line.startswith("G,") and t0 <= ms <= t1]


def prepare(b):
    """연결 -> UWB 설정 -> 시작 자리 -> 시동 -> 1 m 이륙 -> 최고 속도, 구역 -> 시작. 시작을 받았으면 True"""
    b.run(1500)
    b.config_uwb()
    b.run(200)
    t = b.now
    b.tg(1)
    b.run(3000, until=lambda: b.ev("tg_home_ok", t))
    b.fc.armed = True
    b.run(1100)
    b.fc.takeoff(1.0)
    b.run(5000, until=lambda: b.fc.climb_to is None)
    b.run(1500)
    b.tg(7, SPEED)
    b.tg(8, *FENCE, MARGIN)
    return ack_res(b.tg(2)) == 0


def g_line_problems(b, glines, sp, want_state, alt):
    """G 줄 하나하나: 13칸, ms, 프레임, 상태, 구역 안, 명령 = FC 로 간 속도(지도로 돌림), 추정이 실제와 0.15 m 안, 높이"""
    sp_at = {ms: m for ms, m in sp}
    bad = []
    for ms, p in glines:
        if len(p) != 13:
            bad.append((ms, "칸 수"))
            continue
        try:
            frame, gms, x, y, _vx, _vy, _tx, _ty, cvx, cvy, state, h = (int(v) for v in p[1:])
        except ValueError:
            bad.append((ms, "숫자 아님"))
            continue
        why = []
        if gms != ms:
            why.append("ms")
        if abs(frame - ms // 20) > 1:
            why.append("프레임")
        if state != want_state:
            why.append(f"상태 {state}")
        if not (FENCE[0] * 1000 <= x <= FENCE[1] * 1000 and FENCE[2] * 1000 <= y <= FENCE[3] * 1000):
            why.append("구역 밖")
        if math.hypot(cvx, cvy) > SPEED * 1000 + 1:
            why.append("명령 속도")
        m = sp_at.get(ms)
        if m is None:
            why.append("같은 때 명령 없음")
        else:
            mx, my = rot(-YAW0, m.vx, m.vy)
            if math.hypot(mx * 1000 - cvx, my * 1000 - cvy) > max(3.0, 0.06 * math.hypot(cvx, cvy)):
                why.append("명령과 다름")
        tr = b.truth.get(ms)
        if tr is not None and math.hypot(x / 1000 - tr[0], y / 1000 - tr[1]) > 0.15:
            why.append("추정 오차")
        if alt is not None and not (alt[0] <= h <= alt[1]):
            why.append(f"높이 {h}")
        if why:
            bad.append((ms, ",".join(why)))
    return bad


def write_trace(b, path):
    g = {ms: p for ms, p in b.glines(0, b.now)}
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["ms", "true_x", "true_y", "alt", "est_x", "est_y", "target_x", "target_y", "cmd_vx", "cmd_vy",
                    "state", "h_mm"])
        for ms in sorted(b.truth):
            x, y, alt, _, _ = b.truth[ms]
            p = g.get(ms)
            extra = [p[3], p[4], p[7], p[8], p[9], p[10], p[11], p[12]] if p else [""] * 8
            w.writerow([ms, f"{x:.4f}", f"{y:.4f}", f"{alt:.3f}"] + extra)


# ====================================================================== 장면
def test_main(lib, out):
    print("\n--- 1) 인사, 시작 자리, 거부, 점 이동, 멈춤, UWB 튐, 그만")
    b = Bench(lib, seed=11)
    b.run(1500)
    acks = b.config_uwb()
    got = [(m.result, m.result_param2) for m in acks]
    check("UWB 설정 4개 (앵커 1~3, 안테나 0.045 m): 모두 받음", got == [(0, 1), (0, 2), (0, 3), (0, 0)], got)
    got = ack_tuple(b.tg(0))
    check("op 0 인사: COMMAND_ACK (31011, 받음, progress = 판 4, result_param2 0, 250 에게, 251 이 보냄)",
          got == (CMD_TG, 0, 4, 0, GCS_SYSID, TAG_SYSID), got)
    check("시작 자리 전 op 2 시작: 거부", ack_res(b.tg(2)) == 2, ack_res(b.tg(2)))

    # 시작 자리: UWB 없음
    b.uwb_on = False
    b.run(500)
    t = b.now
    ack = b.tg(1)
    check("op 1 시작 자리 (바닥, 시동 전, UWB 없음): 일단 받음", ack_res(ack) == 0, ack_res(ack))
    b.run(3500, until=lambda: b.ev("tg_home_fail", t))
    ev = b.ev("tg_home_fail", t)
    dt = ev[0][0] - t if ev else None
    check("UWB 없음: 3 s 뒤 E tg_home_fail", ev and 3000 <= dt <= 3050, f"{dt} ms, {ev[:1]}")
    b.run(300)
    fl = b.flags()
    check("  TGOTO 표시에 HOME_FAIL, STARTED 없음", fl is not None and fl & F_HOME_FAIL and not fl & F_STARTED,
          flag_text(fl))

    # 시작 자리: UWB 있음
    b.uwb_on = True
    b.run(500)
    t = b.now
    ack = b.tg(1)
    b.run(3000, until=lambda: b.ev("tg_home_ok", t))
    ev = b.ev("tg_home_ok", t)
    dt = ev[0][0] - t if ev else None
    check("op 1 시작 자리 (UWB 있음): 받음, 3 s 안에 E tg_home_ok", ack_res(ack) == 0 and ev and dt <= 3000,
          f"{dt} ms, {ev[:1]}")
    b.run(300)
    fl = b.flags()
    check("  TGOTO 표시 BASE|STARTED, HOME_FAIL 지워짐",
          fl is not None and (fl & (F_BASE | F_STARTED)) == (F_BASE | F_STARTED) and not fl & F_HOME_FAIL,
          flag_text(fl))
    d = b.tgoto[-1][1] if b.tgoto else [math.nan] * 14
    check("  잡은 b 와 지도 위치 = 놓은 자리 (0.30, -0.20) ±5 cm",
          math.dist((d[9], d[10]), MAP_START) <= 0.05 and math.dist((d[0], d[1]), MAP_START) <= 0.05,
          f"b ({d[9]:+.3f}, {d[10]:+.3f}), x y ({d[0]:+.3f}, {d[1]:+.3f})")

    # 시동 (바닥, GUIDED)
    b.fc.armed = True
    b.run(1100)
    check("시동 중 op 1 시작 자리: 거부", ack_res(b.tg(1)) == 2)
    ack = b.tg(2)
    check("구역(op 8) 전 op 2 시작: 거부 (시동 + GUIDED + 시작 자리는 됨)", ack_res(ack) == 2, ack_res(ack))

    # 이륙 (FC 가 스스로 1 m 까지), 구역, 시작
    b.fc.takeoff(1.0)
    b.run(5000, until=lambda: b.fc.climb_to is None)
    b.run(1500)
    check("op 7 최고 속도 0.9 m/s (0.8 넘음): 거부", ack_res(b.tg(7, 0.9)) == 2)
    check("op 7 최고 속도 0.5 m/s: 받음", ack_res(b.tg(7, SPEED)) == 0)
    check("op 8 구역 앞 -1.2..1.8, 오른쪽 -1.2..1.2, 여유 0.3: 받음", ack_res(b.tg(8, *FENCE, MARGIN)) == 0)
    t_start = b.now
    ack = b.tg(2)
    ev = b.ev("tg_start", t_start)
    check("op 2 시작 (시동 + GUIDED + 구역 + 시작 자리): 받음, E tg_start", ack_res(ack) == 0 and ev, ev[:1])
    check("구역 - 여유 밖 목표 (1.7, 0.0): 거부", ack_res(b.tg(3, 1.7, 0.0)) == 2)
    check("op 7 은 날면서도 바꿀 수 있지만 op 8 구역은 제어 중 거부", ack_res(b.tg(8, *FENCE, MARGIN)) == 2)

    # 점 이동 (1.0, 0.5)
    target = (1.0, 0.5)
    t_goto = b.now
    ack = b.tg(3, *target)
    b.run(15000, until=lambda: b.ev("tg_arrived", t_goto))
    ev = b.ev("tg_arrived", t_goto)
    err0 = math.dist(b.fc.truth_map(), target)
    check("목표 (1.0, 0.5): 받음, E tg_arrived", ack_res(ack) == 0 and ev,
          f"{(ev[0][0] - t_goto) / 1000 if ev else None} s 만에, 보드가 본 거리 {ev[0][1] if ev else None} mm, "
          f"그때 실제 오차 {err0:.3f} m")
    b.run(5000)
    tail = b.truth_in(b.now - 2000, b.now)
    errs = [math.dist(v[:2], target) for _, v in tail]
    fc_only = math.dist(b.fc.fc_only_map(), b.fc.truth_map())
    check("도착 뒤 3~5 s: 실제 자리가 목표에서 0.08 m 안 (광류 밀림을 UWB 가 고침)", max(errs) <= 0.08,
          f"최대 {max(errs):.3f}, 평균 {sum(errs) / len(errs):.3f} m; FC 위치만 믿었으면 {fc_only:.3f} m 틀림")
    t_end = b.now

    # 명령: 빠르기, 한도, 기수, 형식
    sp = b.sp_in(t_start, t_end)
    secs = (t_end - t_start) / 1000
    gaps = [q - p for (p, _), (q, _) in zip(sp, sp[1:])] or [0]
    check("FC 로 가는 속도 명령 약 50 Hz (간격 25 ms 이하)", 48.0 <= len(sp) / secs <= 51.0 and max(gaps) <= 25,
          f"{len(sp) / secs:.1f} Hz ({len(sp)}개 / {secs:.1f} s), 간격 {min(gaps)}..{max(gaps)} ms")
    vmax = max((math.hypot(m.vx, m.vy) for _, m in sp), default=math.nan)
    check("수평 속도 명령이 op 7 한도 0.5 m/s 를 넘지 않음", vmax <= SPEED + 1e-4, f"최대 {vmax:.4f} m/s")
    yaws = [m.yaw for _, m in sp] or [math.nan]
    check("모든 명령의 기수 = 시작 때 기수 30°", all(abs(y - YAW0) < 1e-5 for y in yaws),
          f"{math.degrees(min(yaws)):.4f}..{math.degrees(max(yaws)):.4f}°")
    form = {(m.coordinate_frame, m.type_mask, m.target_system, m.target_component, round(m.vz, 6), m.get_srcComponent())
            for _, m in sp}
    check("명령 형식: frame 1 (LOCAL_NED), type_mask 0x09C7, 대상 1/1, vz 0, 보낸 쪽 251/191",
          form == {(1, MASK_VEL_YAW, 1, 1, 0.0, TAG_COMPID)}, form)
    mine = [m.command for ms, m in b.relayed if m.get_type() == "COMMAND_LONG" and m.command in (CMD_UWB, CMD_TG)]
    check("보드에 온 명령(31010, 31011)은 FC 로 넘기지 않음", not mine, mine)

    # 노트북으로 가는 것 (제어 중). 빠르기는 간격으로 잰다 (창 끝에 걸리는 하나 때문에 틀리지 않게)
    w0, w1 = t_start + 1000, t_end
    lpn = b.ble_in(w0, w1, "LOCAL_POSITION_NED")
    uwbp = b.ble_in(w0, w1, "DEBUG_FLOAT_ARRAY", "UWBPOS")
    tgm = b.ble_in(w0, w1, "DEBUG_FLOAT_ARRAY", "TGOTO")
    lpn_before = b.ble_in(t_start - 3000, t_start - 1, "LOCAL_POSITION_NED")
    hz_before = rate_of(lpn_before)[0]
    hz, gmin, gmax = rate_of(lpn)
    check("제어 중 노트북으로 넘기는 LOCAL_POSITION_NED ≤ 약 1 Hz (간격 950 ms 이상)", len(lpn) >= 3 and gmin >= 950,
          f"{hz:.2f} Hz, 간격 {gmin}..{gmax} ms ({len(lpn)}개); 제어 전에는 {hz_before:.2f} Hz")
    hz, gmin, gmax = rate_of(uwbp)
    check("제어 중 UWBPOS ≤ 약 1 Hz (간격 950 ms 이상)", len(uwbp) >= 3 and gmin >= 950,
          f"{hz:.2f} Hz, 간격 {gmin}..{gmax} ms ({len(uwbp)}개)")
    hz, gmin, gmax = rate_of(tgm)
    check("제어 중 TGOTO 약 4 Hz (간격 240~260 ms)", len(tgm) >= 10 and 3.9 <= hz <= 4.1 and gmin >= 240 and gmax <= 260,
          f"{hz:.2f} Hz, 간격 {gmin}..{gmax} ms ({len(tgm)}개)")
    near = [(ms, d) for ms, d in b.tgoto if w0 <= ms <= w1]
    worst = 0.0
    for ms, d in near:
        tr = b.truth.get(ms - ms % 20)
        if tr is not None:
            worst = max(worst, math.dist(d[:2], tr[:2]))
    states = {(int(d[7]), round(d[13], 3)) for _, d in near}
    fl = {int(d[8]) & (F_BASE | F_STARTED | F_FENCE | F_FROZEN | F_STALE) for _, d in near}
    check("TGOTO 값: 상태 1, 최고 속도 0.5, 표시 BASE|STARTED|FENCE, 지도 위치가 실제와 0.15 m 안",
          states == {(1, SPEED)} and fl == {F_BASE | F_STARTED | F_FENCE} and worst <= 0.15,
          f"상태·속도 {states}, 표시 {[flag_text(f) for f in fl]}, 가장 큰 차이 {worst:.3f} m")

    # G 줄
    gl = b.glines(t_start, t_end)
    check("G 줄이 걸음마다 하나 (속도 명령 수와 같음)", len(gl) == len(sp) and gl, f"G {len(gl)}, 명령 {len(sp)}")
    bad = g_line_problems(b, gl, sp, 1, (900, 1100))
    check("G 줄 칸이 맞음 (13칸, ms, 프레임, 상태 1, 구역 안, 명령 = FC 로 간 속도, 추정이 실제와 0.15 m 안, 높이 1 m)",
          not bad, f"{len(gl)}줄 중 틀린 것 {len(bad)}: {bad[:3]}")
    tgt = {(int(p[7]), int(p[8])) for ms, p in gl if ms > t_goto}
    check("  G 줄의 목표 = (1000, 500) mm", tgt == {(1000, 500)}, tgt)

    # 멈춤 (가던 중에)
    b.tg(3, -0.8, -0.8)
    b.run(1500)
    p_cmd, v_cmd = b.fc.truth_map(), math.hypot(*b.fc.truth_map_vel())
    t_hold = b.now
    ack = b.tg(4)
    ev = b.ev("tg_hold", t_hold)
    hold = (ev[0][1] / 1000, ev[0][2] / 1000) if ev else (math.nan, math.nan)
    b.run(4000)
    p_end, v_end = b.fc.truth_map(), math.hypot(*b.fc.truth_map_vel())
    check("op 4 멈춤 (가던 중): 받음, E tg_hold, 멈출 자리 = 지금 자리 + 멈추는 거리 (0.25 m 안)",
          ack_res(ack) == 0 and ev and math.dist(hold, p_cmd) <= 0.25,
          f"그때 속도 {v_cmd:.2f} m/s, 멈출 자리 ({hold[0]:+.3f}, {hold[1]:+.3f}) 는 지금에서 {math.dist(hold, p_cmd):.3f} m")
    check("멈춤 4 s 뒤: 멈춰 있음 (< 0.05 m/s), 멈출 자리에서 0.08 m 안, 명령한 자리에서 0.3 m 안",
          v_end < 0.05 and math.dist(p_end, hold) <= 0.08 and math.dist(p_end, p_cmd) <= 0.3,
          f"속도 {v_end:.3f} m/s, 멈출 자리에서 {math.dist(p_end, hold):.3f} m, 명령한 자리에서 {math.dist(p_end, p_cmd):.3f} m")

    # UWB 가 0.5 m 튄 채로 (거리 하나가 틀어진 것처럼)
    def tripped():
        f = b.flags()
        return f is not None and f & F_FROZEN and f & (F_TRIP_REJ | F_TRIP_DRIFT)
    p0, t_jump = b.fc.truth_map(), b.now
    b.uwb_jump = (0.0, 0.5)
    b.run(10000, until=tripped)
    t_trip = b.now
    d = b.tgoto[-1][1]
    check("UWB 가 0.5 m 튄 채로 이어짐: 보정이 스스로 멈춤 (FROZEN + TRIP)", tripped(),
          f"{(t_trip - t_jump) / 1000:.1f} s 뒤, 표시 {flag_text(b.flags())}, UWB 차이 {d[12]:.2f} m")
    b.run(2000)
    disp = [(math.dist(v[:2], p0), v[1] - p0[1]) for _, v in b.truth_in(t_jump, b.now)]
    worst = max(disp)
    pull = min(dy for _, dy in disp)          # 끌려간다면 튄 쪽(+y)의 반대(-y)로
    check("튄 때부터 멈춘 뒤 2 s 까지: 기체가 0.15 m 넘게 끌려가지 않음", worst[0] <= 0.15,
          f"가장 멀리 {worst[0]:.3f} m, 튄 쪽 반대로 {-pull:.3f} m (나머지는 고치지 못한 FC 밀림 {math.hypot(*DRIFT):.3f} m/s)")
    sp2 = b.sp_in(t_trip + 1, b.now)
    st = int(b.tgoto[-1][1][7])
    check("보정이 멈춘 뒤에도 FC 위치만으로 제어 계속 (명령 약 50 Hz, 상태 1)",
          48.0 <= len(sp2) / 2.0 <= 51.0 and st == 1, f"{len(sp2) / 2.0:.1f} Hz, 상태 {st}")
    b.uwb_jump = (0.0, 0.0)

    # 그만
    t_stop = b.now
    ack = b.tg(6)
    ev = b.ev("tg_stop", t_stop)
    b.run(2000)
    after = [m for ms, m in b.sp if ms > t_stop]
    zero = all(abs(m.vx) < 1e-6 and abs(m.vy) < 1e-6 and abs(m.vz) < 1e-6 and m.coordinate_frame == 1 for m in after)
    check("op 6 그만: 받음, E tg_stop, 그 뒤 2 s 동안 속도 0 만 약 10 Hz (마지막 속도로 가지 않게)",
          ack_res(ack) == 0 and ev and 18 <= len(after) <= 21 and zero, f"{len(after)}개, 모두 0 {zero}, {ev[:1]}")
    b.run(2000)
    late = [ms for ms, _ in b.sp if ms > t_stop + 3600]
    check("  그만 3.5 s 뒤로는 명령 없음", not late, f"{len(late)}개")
    check("  그만 뒤 op 3 목표: 거부", ack_res(b.tg(3, 0.0, 0.0)) == 2)
    write_trace(b, out / "tgoto_trace_main.csv")
    BAD.append(b.bad)


def test_land(lib, out):
    print("\n--- 2) 정밀 착륙 (op 5)")
    b = Bench(lib, seed=12)
    check("(준비) 시작 자리, 시동, 1 m 이륙, op 2 시작", prepare(b))
    t = b.now
    b.tg(3, 0.5, 0.3)
    b.run(12000, until=lambda: b.ev("tg_arrived", t))
    b.run(1500)
    p0 = b.fc.truth_map()
    t_desc = b.now
    ack = b.tg(5)
    ev = b.ev("tg_descend", t_desc)
    check("op 5 정밀 착륙: 받음, E tg_descend", ack_res(ack) == 0 and ev, ev[:1])
    b.run(10000, until=lambda: b.lands(t_desc))
    first = b.lands(t_desc)
    t_land = first[0][0] if first else b.now
    alt_land = b.fc.alt
    sp = b.sp_in(t_desc + 1, t_land)
    vzs = [m.vz for _, m in sp] or [math.nan]
    # v3.5: 0.5 m 까지 0.30 m/s, 그 아래 0.15 m/s (옆으로 밀려 멈추면 0). 빠른 것이 먼저, 느린 것이 뒤
    kinds = [0.30 if abs(v - 0.30) < 1e-4 else 0.15 if abs(v - 0.15) < 1e-4 else 0.0 if abs(v) < 1e-4 else None
             for v in vzs]
    first_slow = kinds.index(0.15) if 0.15 in kinds else len(kinds)
    check("내려오는 동안 명령 vz: 0.30 m/s 다음 0.5 m 아래 0.15 m/s (v3.5), 다른 값 없음",
          sp and None not in kinds and 0.30 in kinds and 0.15 in kinds and 0.30 not in kinds[first_slow:],
          f"{len(sp)}개, 0.30 x{kinds.count(0.30)}, 0.15 x{kinds.count(0.15)}, 0 x{kinds.count(0.0)}")
    rng = [cm for ms, cm in b.fc.ranges if ms <= t_land]
    check("LAND 는 거리 센서가 0.20 m 이하가 된 첫 값에서", first and rng[-1] <= 20 < rng[-2],
          f"마지막 두 값 {rng[-2:]} cm, 그때 실제 높이 {alt_land:.2f} m, {(t_land - t_desc) / 1000:.1f} s 걸림")
    hd = b.ev("tg_handoff", t_desc)
    check("  E tg_handoff (a = 높이 mm ≤ 200)", hd and hd[0][1] <= 200, hd[:1])
    disp = max((math.dist(v[:2], p0) for _, v in b.truth_in(t_desc, t_land)), default=math.nan)
    check("내려오는 동안 수평 자리 유지 (실제 자리가 0.10 m 안)", disp <= 0.10, f"최대 {disp:.3f} m")
    gl = b.glines(t_desc + 1, t_land)
    bad = g_line_problems(b, gl, sp, 2, (150, 1100))
    check("  내려오는 동안 G 줄: 걸음마다 하나, 상태 2, 칸이 맞음", len(gl) == len(sp) and not bad,
          f"G {len(gl)}, 명령 {len(sp)}, 틀린 것 {bad[:3]}")
    b.run(4000)
    lands = b.lands(t_desc)
    gaps = [q - p for (p, _), (q, _) in zip(lands, lands[1:])]
    form = {(round(m.param1), round(m.param2), m.target_system, m.target_component) for _, m in lands}
    check("LAND 명령 (COMMAND_LONG 176, param1 1, param2 9, 251 -> 1/1) 3번, 약 100 ms 간격",
          len(lands) == 3 and form == {(1, LAND, 1, 1)} and all(95 <= g <= 105 for g in gaps),
          f"{len(lands)}번, 간격 {gaps} ms, {form}")
    after = len([1 for ms, _ in b.sp if ms >= t_land])
    check("LAND 뒤 속도 명령 없음", after == 0, f"{after}개")
    check("(가짜 FC) LAND 모드로 바뀌고 땅에 닿은 뒤 시동 꺼짐", b.fc.mode == LAND and not b.fc.armed and b.fc.alt == 0.0,
          f"모드 {b.fc.mode}, 시동 {b.fc.armed}, 높이 {b.fc.alt:.2f}")
    BAD.append(b.bad)


def test_kill(lib, out):
    print("\n--- 3) FC 가 LAND 로 바뀜 (노트북의 킬)")
    b = Bench(lib, seed=13)
    check("(준비) 시작 자리, 시동, 1 m 이륙, op 2 시작", prepare(b))
    b.tg(3, 1.0, -0.5)
    b.run(1000)
    b.run(1000, until=lambda: b.now % 1000 == 400)      # 다음 FC HEARTBEAT 0.6 s 전에
    t_kill = b.now
    b.gcs_send(mav.MAVLink_command_long_message(1, 1, mav.MAV_CMD_DO_SET_MODE, 0, 1, LAND, 0, 0, 0, 0, 0))
    b.collect()
    relayed = [m for ms, m in b.relayed if ms >= t_kill and m.get_type() == "COMMAND_LONG"]
    check("노트북의 킬 (DO_SET_MODE LAND, FC 앞) 이 보드를 거쳐 FC 로 감 -> FC 모드 LAND",
          b.fc.mode == LAND and relayed, f"모드 {b.fc.mode}, 넘어간 명령 {len(relayed)}")
    b.run(3000)
    t_hb = next((ms for ms, mode, _ in b.fc.heartbeats if ms > t_kill), None)
    before = len(b.sp_in(t_kill + 1, t_hb - 1)) if t_hb else None
    after = len([1 for ms, _ in b.sp if t_hb is not None and ms >= t_hb])
    ev = b.ev("tg_off_mode", t_kill)
    lag = ev[0][0] - t_hb if ev and t_hb else None
    check("LAND 가 보이는 HEARTBEAT 를 받은 걸음에서 그만둠 (그 뒤 속도 명령 0개)",
          ev and lag is not None and 0 <= lag <= 20 and after == 0,
          f"HEARTBEAT 까지 {before}개 (FC 는 GUIDED 가 아니라 버림: {b.fc.ignored}), 그 뒤 {after}개, "
          f"tg_off_mode 는 HEARTBEAT {lag} ms 뒤")
    check("  E tg_off_mode a = 9 (LAND), b = 1 (시동)", ev and ev[0][1:] == (LAND, 1), ev[:1])
    lands = b.lands(t_kill)
    check("  보드는 LAND 를 따로 보내지 않음 (FC 가 이미 LAND)", not lands, len(lands))
    BAD.append(b.bad)


def test_stall(lib, out):
    print("\n--- 4) FC 위치(LOCAL_POSITION_NED)가 끊김")
    b = Bench(lib, seed=14)
    check("(준비) 시작 자리, 시동, 1 m 이륙, op 2 시작", prepare(b))
    b.run(2000)
    b.run(40, until=lambda: b.now % 20 == 0)            # 위치를 막 받은 때
    t0 = b.now
    b.fc.mute_position = True
    b.run(1500)
    all_sp = b.sp_in(t0 + 1, b.now)
    win = b.sp_in(t0 + 300, t0 + 1000)
    check("위치가 0.3 s 넘게 끊기면 속도 0 명령을 보냄", win and all(math.hypot(m.vx, m.vy) < 1e-6 for _, m in win),
          f"0.3~1.0 s 사이 명령 {len(win)}개 (끊긴 1.5 s 동안 모두 {len(all_sp)}개, "
          f"마지막 명령 {all_sp[-1][0] - t0 if all_sp else '-'} ms)")
    lands = b.lands(t0)
    ev = b.ev("tg_land_pos", t0)
    check("위치가 1.0 s 넘게 끊기면 LAND (E tg_land_pos + LAND 명령)",
          ev and lands and 1000 <= lands[0][0] - t0 <= 1100,
          f"E tg_land_pos {ev[:1]}, LAND {[ms - t0 for ms, _ in lands]} ms")
    during = [(ms - t0, int(d[7]), int(d[8])) for ms, d in b.tgoto if t0 < ms <= t0 + 1500]
    stale = [x for x in during if x[2] & F_STALE]
    check("  끊긴 동안 TGOTO 표시에 POS_STALE", stale,
          f"{len(stale)}번; 끊긴 동안 TGOTO (ms, 상태, 표시) {during[:2]} ... {during[-1:]}, "
          f"FC 는 GUID_TIMEOUT 으로 멈춤 (실제 속도 {math.hypot(*b.fc.truth_map_vel()):.3f} m/s)")
    b.fc.mute_position = False
    b.run(1000)
    st = int(b.tgoto[-1][1][7]) if b.tgoto else None
    print(f"      (참고) 위치가 다시 오고 1 s 뒤 상태 {st}, 명령 {len(b.sp_in(b.now - 1000, b.now))}개, "
          f"FC 모드 {b.fc.mode}, 실제 속도 {math.hypot(*b.fc.truth_map_vel()):.3f} m/s")
    BAD.append(b.bad)


def test_fence(lib, out):
    print("\n--- 5) 지도 구역 밖 (실제 자리를 구역 밖으로 옮김)")
    for seed, label, where in ((15, "앞 x 2.0", (2.0, 0.0)), (16, "오른쪽 y -1.4", (0.3, -1.4))):
        b = Bench(lib, seed=seed)
        check(f"(준비, {label}) 시작 자리, 시동, 1 m 이륙, op 2 시작", prepare(b))
        b.run(1500)
        b.run(40, until=lambda: b.now % 20 == 10)
        t0 = b.now
        b.fc.teleport_map(*where)
        b.run(1000)
        ev = b.ev("tg_land_fence", t0)
        lands = b.lands(t0)
        t_ev = ev[0][0] if ev else None
        after = len([1 for ms, _ in b.sp if t_ev is not None and ms >= t_ev])
        check(f"구역 밖 ({label}): 다음 걸음에 E tg_land_fence, LAND 3번, 그 뒤 속도 명령 없음",
              ev and t_ev - t0 <= 20 and len(lands) == 3 and after == 0,
              f"E {t_ev - t0 if t_ev else None} ms 뒤 {ev[:1]}, LAND {len(lands)}번, 뒤 명령 {after}개")
        BAD.append(b.bad)


def deny_why(m):
    return None if m is None else (m.result, m.result_param2 & 0xFF, m.result_param2 >> 8)


def test_safety(lib, out):
    print("\n--- 6) 검토 뒤 더한 안전장치 (시작 거절 이유, 다시 보낸 명령, 노트북 속도 명령 막기, HEARTBEAT 하나 빠짐,"
          " NaN, UWB 끊김, LAND 다시 보내기, 비행 중 다시 켜짐)")
    b = Bench(lib, seed=17)
    b.run(1500)
    b.config_uwb()
    b.run(200)
    b.tg(7, SPEED)
    b.tg(8, *FENCE, MARGIN)
    t = b.now
    b.tg(1)
    check("(준비) 시작 자리", b.run(3000, until=lambda: b.ev("tg_home_ok", t)))
    b.fc.armed = True
    b.run(1100)
    got = deny_why(b.tg(2))
    check("땅에서(시동, GUIDED) op 2 시작: 거부, 이유 7 (높이)", got == (2, 2, D_HEIGHT), got)
    b.fc.takeoff(1.0)
    b.run(5000, until=lambda: b.fc.climb_to is None)
    b.run(1500)
    b.fc.yaw = YAW0 + math.radians(40.0)
    b.run(300)
    got = deny_why(b.tg(2))
    check("기수가 시작 자리 때보다 40도 돌아감: 거부, 이유 8 (기수)", got == (2, 2, D_YAW), got)
    b.fc.yaw = YAW0
    b.run(300)
    b.uwb_on = False
    b.run(2500)
    got = deny_why(b.tg(2))
    check("UWB 가 2.5 s 없음: 거부, 이유 5 (UWB)", got == (2, 2, D_UWB), got)
    got = deny_why(b.tg(2, 1.0))
    b.run(300)
    check("  같은 때 op 2 (param2 = 1, FC 만): 받음, 표시 FC_ONLY", got == (0, 2, 0) and b.flags() & F_FC_ONLY,
          f"{got}, 표시 {flag_text(b.flags())}")
    b.tg(6)
    b.uwb_on = True
    b.run(4000)
    t = b.now
    got = deny_why(b.tg(2))
    check("UWB 가 다시 옴: op 2 받음 (FC_ONLY 지워짐)", got == (0, 2, 0), got)
    b.run(300)
    check("  표시에 FC_ONLY 없음", not b.flags() & F_FC_ONLY, flag_text(b.flags()))
    got = deny_why(b.tg(2))
    check("날고 있을 때 op 2 다시 (답이 사라져 다시 보낸 것): 받음, tg_start 는 한 번", got == (0, 2, 0) and
          len(b.ev("tg_start", t)) == 1, f"{got}, tg_start {len(b.ev('tg_start', t))}번")

    # 다시 보낸 명령 (confirmation > 0)
    t = b.now
    a1 = deny_why(b.tg(3, 0.8, 0.3))
    a2 = deny_why(b.tg(3, 0.8, 0.3, conf=1))
    check("op 3 을 confirmation 1 로 다시: 같은 답, 한 번만 함 (tg_goto 1번, tg_retry 1번)",
          a1 == a2 == (0, 3, 0) and len(b.ev("tg_goto", t)) == 1 and len(b.ev("tg_retry", t)) == 1,
          f"{a1} {a2}, tg_goto {len(b.ev('tg_goto', t))}, tg_retry {len(b.ev('tg_retry', t))}")
    a1 = deny_why(b.tg(3, 5.0, 0.0))
    a2 = deny_why(b.tg(3, 5.0, 0.0, conf=1))
    check("  구역 밖 목표: 거부 이유 6, 다시 보내도 같은 거부", a1 == a2 == (2, 3, D_FENCE), f"{a1} {a2}")
    b.run(3000)

    # 노트북 속도 명령 막기
    t = b.now
    b.gcs_send(mav.MAVLink_set_position_target_local_ned_message(0, 1, 1, 1, 0x09C7, 0, 0, 0, 0.5, 0, 0,
                                                                 0, 0, 0, 0, 0))
    b.run(600)
    leaked = [m for ms, m in b.relayed if ms >= t and m.get_type() == "SET_POSITION_TARGET_LOCAL_NED"]
    check("보드가 제어하는 동안 노트북의 SET_POSITION_TARGET_LOCAL_NED: FC 로 안 넘김, E tg_block_gcs_sp, 표시 GCS_SP",
          not leaked and b.ev("tg_block_gcs_sp", t) and b.flags() & F_GCS_SP,
          f"넘어감 {len(leaked)}, E {b.ev('tg_block_gcs_sp', t)[:1]}, 표시 {flag_text(b.flags())}")

    # HEARTBEAT 하나 빠짐
    t = b.now
    b.fc.hb_skip = {t // 1000 + 1}
    b.run(2500)
    st = int(b.tgoto[-1][1][7])
    check("FC HEARTBEAT 하나 빠짐 (2 s 간격): 제어 계속 (상태 1, LAND 없음, 명령 약 50 Hz)",
          st == 1 and not b.lands(t) and not b.ev("tg_land_fc", t) and len(b.sp_in(t, b.now)) > 110,
          f"상태 {st}, LAND {len(b.lands(t))}, 명령 {len(b.sp_in(t, b.now))}개 / 2.5 s")
    b.fc.hb_skip = set()

    # NaN 한 번
    t = b.now
    b.fc.nan_next = True
    b.run(1000)
    sp = b.sp_in(t, b.now)
    nan = [m for _, m in sp if not (math.isfinite(m.vx) and math.isfinite(m.vy))]
    st = int(b.tgoto[-1][1][7])
    check("FC 속도에 NaN 한 번: 그 값은 버림, NaN 명령 0개, 제어 계속 (상태 1, LAND 없음)",
          not nan and st == 1 and not b.lands(t) and len(sp) > 40, f"NaN {len(nan)}, 명령 {len(sp)}, 상태 {st}")

    # UWB 끊김 3.5 s
    t = b.now
    b.uwb_on = False
    b.run(3500)
    check("정상 UWB 가 3 s 넘게 없음: 표시 UWB_STALE, 제어 계속", b.flags() & F_UWB_STALE and
          int(b.tgoto[-1][1][7]) == 1, flag_text(b.flags()))
    b.uwb_on = True
    b.run(1500)
    check("  UWB 가 다시 옴: UWB_STALE 지워짐", not b.flags() & F_UWB_STALE, flag_text(b.flags()))

    # LAND 가 FC 에 안 닿음 -> 1 s 뒤 다시
    b.run(40, until=lambda: b.now % 20 == 10)
    t = b.now
    b.fc.refuse_land = 3
    b.fc.teleport_map(2.0, 0.0)
    b.run(3000, until=lambda: b.fc.mode == LAND)
    lands = [ms - t for ms, _ in b.lands(t)]
    landing = [ms for ms, d in b.tgoto if ms >= t and int(d[8]) & F_LANDING]
    b.run(1500)
    check("구역 밖 LAND 3번이 FC 에 안 닿음: 1 s 뒤 다시 LAND, FC 가 LAND 로, 표시 LANDING, E tg_land_ok",
          b.fc.mode == LAND and len(lands) >= 4 and 950 <= lands[3] - lands[0] <= 1100 and landing and
          b.ev("tg_land_ok", t), f"LAND {lands} ms, 모드 {b.fc.mode}, LANDING {len(landing)}번, "
                                 f"E {b.ev('tg_land_ok', t)[:1]}")
    BAD.append(b.bad)

    # 비행 중 보드가 다시 켜짐
    b = Bench(lib, seed=18)
    lib.fcl_set_orphan_land(1)
    b.fc.armed, b.fc.alt, b.fc.alt_hold = True, 1.0, 1.0
    b.run(2500)
    lands = b.lands(0)
    check("켰을 때 FC 가 이미 시동 + GUIDED (비행 중 다시 켜짐): E tg_orphan_land, LAND, FC 가 LAND 로",
          b.ev("tg_orphan_land") and lands and b.fc.mode == LAND, f"E {b.ev('tg_orphan_land')[:1]}, LAND {len(lands)}번")
    b = Bench(lib, seed=19)
    lib.fcl_set_orphan_land(1)
    b.run(2500)
    check("  켰을 때 FC 가 시동 전이면: LAND 없음", not b.lands(0) and not b.ev("tg_orphan_land"), len(b.lands(0)))
    BAD.append(b.bad)

    # op 9 끔이 op 1 뒤에도 남음 + 바닥에서 늦게 시작 자리
    b = Bench(lib, seed=20)
    b.run(1500)
    b.config_uwb()
    b.uwb_on = False
    b.tg(9, 0.0)
    t = b.now
    b.tg(1)
    b.run(3300)
    f1 = b.flags()
    b.uwb_on = True
    b.run(2000)
    f2 = b.flags()
    check("UWB 끔(op 9) 뒤 시작 자리(op 1): 3 s 실패 -> UWB 가 오면 바닥에서 늦게 잡음 (E tg_home_late), 끔은 그대로 (FROZEN)",
          b.ev("tg_home_fail", t) and b.ev("tg_home_late", t) and f1 & F_HOME_FAIL and f2 & F_STARTED and
          f2 & F_FROZEN and not f2 & F_HOME_FAIL, f"전 {flag_text(f1)} -> 뒤 {flag_text(f2)}")
    h = b.tgoto[-1][1][6]
    check("  바닥에서도 TGOTO 높이 = 거리 센서 (0)", abs(h) < 0.02, f"{h:.3f}")
    BAD.append(b.bad)


def test_v35(lib, out):
    print("\n--- 7) v3.5 (11-29 비행 분석 뒤): 답 echo/token, 태그 모드에서 넘기는 양, op 2 로 오르기, 도착 0.5 s, "
          "정밀 착륙 멈춤, UWB 끊김 착륙, 스트림 바꾸기 막기")
    b = Bench(lib, seed=21)
    b.run(1500)
    b.config_uwb()
    b.run(200)
    t0 = b.now
    b.run(3000)
    lpn_before = len([1 for ms, m in b.ble if ms > t0 and m.get_type() == "LOCAL_POSITION_NED"]) / 3.0
    got = ack_tuple(b.tg(0, token=41))
    check("op 0 인사: 판 4 (tagf-v3.7, TG_PROTOCOL 3 -> 4)", got is not None and got[2] == 4, got)
    t1 = b.now
    b.run(4000)
    rate = {k: len([1 for ms, m in b.ble if ms > t1 and m.get_type() == k]) / 4.0
            for k in ("LOCAL_POSITION_NED", "ATTITUDE", "DISTANCE_SENSOR")}
    uwbpos = len(b.ble_in(t1 + 1, b.now, "DEBUG_FLOAT_ARRAY", "UWBPOS")) / 4.0
    tgoto = len(b.ble_in(t1 + 1, b.now, "DEBUG_FLOAT_ARRAY", "TGOTO")) / 4.0
    check("태그 모드(op 0 뒤) 바닥: FC 위치·자세·거리 센서·UWBPOS 약 1 Hz, TGOTO 약 2 Hz (시작 자리 전에도)",
          all(0.75 <= v <= 1.25 for v in rate.values()) and 0.75 <= uwbpos <= 1.25 and 1.75 <= tgoto <= 2.25,
          f"op 0 전 FC 위치 {lpn_before:.2f} Hz -> 뒤 {rate}, UWBPOS {uwbpos:.2f}, TGOTO {tgoto:.2f} Hz")
    st = b.tgoto[-1][1] if b.tgoto else None
    check("  TGOTO echo/token: op 0 받음 (65536), token 41", st is not None and int(st[14]) == 65536 and int(st[15]) == 41,
          st[14:16] if st else None)
    b.tg(7, SPEED, token=42)
    b.tg(8, *FENCE, MARGIN, token=43)
    b.run(700)
    st = b.tgoto[-1][1]
    check("  echo = 마지막 명령 op 8 받음 (65544), token 43; E tg_speed 500, tg_fence_x/y",
          int(st[14]) == 65536 + 8 and int(st[15]) == 43 and b.ev("tg_speed") and b.ev("tg_fence_x") and
          b.ev("tg_fence_y"), (st[14], st[15], b.ev("tg_speed")[:1], b.ev("tg_fence_x")[:1]))
    t = b.now
    b.tg(1, token=44)
    check("(준비) 시작 자리", b.run(3000, until=lambda: b.ev("tg_home_ok", t)))
    b.fc.armed = True
    b.run(1100)
    b.fc.takeoff(1.0)
    b.run(4000, until=lambda: b.fc.alt >= 0.45)   # 거리 센서는 5 Hz 라 태그가 보는 높이는 0.1 m 쯤 늦다 (시작 조건 0.3 m)
    alt_at = b.fc.alt
    t2 = b.now
    got = deny_why(b.tg(2, 0.0, 1.0, token=45))
    check("이륙 중 0.45 m 에서 op 2 (높이 1.0): 받음, E tg_alt 1000", got == (0, 2, 0) and b.ev("tg_alt", t2),
          f"{got}, 그때 높이 {alt_at:.2f} m, {b.ev('tg_alt', t2)[:1]}")
    b.run(4000)
    sp = b.sp_in(t2, t2 + 1500)
    up = [m.vz for _, m in sp]
    check("  태그가 위로 오르는 명령 (vz < 0, 최대 0.5 m/s) 을 보내고 1.0 m 에 섬 (± 5 cm)",
          up and min(up) < -0.2 and min(up) >= -0.5001 and abs(b.fc.alt - 1.0) < 0.05,
          f"vz {min(up):.2f}..{max(up):.2f}, 지금 높이 {b.fc.alt:.3f} m")
    x0, y0 = b.truth[t2 - t2 % 20][:2]
    xs = [v for ms, v in b.truth_in(t2, b.now)]
    drift = max(math.hypot(v[0] - x0, v[1] - y0) for v in xs)
    check("  오르는 동안 옆으로 8 cm 안 (태그가 자리를 잡음. 11-29 노트북 판은 이륙 중 22~35 cm 밀렸다)", drift < 0.08,
          f"최대 {drift:.3f} m")
    b.fc.alt_hold = 0.85                                   # FC 가 높이를 0.85 m 로 처지게 (11-29 2번 비행 0.75 m)
    b.fc.alt -= 0.15
    b.run(3000)
    check("  높이가 0.15 m 처지면 태그가 다시 1.0 m 로 (± 5 cm)", abs(b.fc.alt - 1.0) < 0.05, f"{b.fc.alt:.3f} m")
    # 도착: 0.5 s 이어진 뒤
    t = b.now
    b.tg(3, 1.0, 0.4, token=46)
    b.run(8000, until=lambda: b.ev("tg_arrived", t))
    ev = b.ev("tg_arrived", t)
    check("목표 도착 E tg_arrived 의 b (가까이 이어진 시간) >= 500 ms", ev and ev[0][2] >= 500, ev[:1])
    # 스트림 바꾸기 막기
    t = b.now
    b.gcs_send(mav.MAVLink_command_long_message(1, 1, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0, 32, 200000, 0, 0, 0, 0, 0))
    b.gcs_send(mav.MAVLink_request_data_stream_message(1, 1, 0, 0, 0))
    b.run(300)
    leaked = [m for ms, m in b.relayed if ms >= t and (m.get_type() == "REQUEST_DATA_STREAM" or
                                                        (m.get_type() == "COMMAND_LONG" and m.command == 511))]
    check("제어 중 노트북의 SET_MESSAGE_INTERVAL(32)·REQUEST_DATA_STREAM: FC 로 안 넘김, E tg_block_stream",
          not leaked and b.ev("tg_block_stream", t), f"넘어감 {len(leaked)}, {b.ev('tg_block_stream', t)[:1]}")
    # 정밀 착륙: 옆으로 밀리면 멈춤
    t = b.now
    b.tg(5, token=47)
    b.run(700)
    x, y = b.fc.truth_map()
    b.fc.teleport_map(x + 0.12, y)                         # 옆으로 12 cm 밀림
    b.run(10000, until=lambda: b.fc.mode == LAND)
    sp = b.sp_in(t, b.now)
    zero_vz = len([1 for _, m in sp if abs(m.vz) < 1e-4])
    check("정밀 착륙 중 옆으로 12 cm 밀림: E tg_descend_pause, 멈춘 동안 vz 0, 다시 내려와 LAND (handoff)",
          b.ev("tg_descend_pause", t) and zero_vz > 5 and b.ev("tg_handoff", t) and not b.ev("tg_handoff_stall", t),
          f"pause {b.ev('tg_descend_pause', t)[:1]}, vz 0 명령 {zero_vz}개, handoff {b.ev('tg_handoff', t)[:1]}")
    b.run(3000)
    BAD.append(b.bad)

    # 검토 뒤: 높이 값 이상 (거리 센서가 낮게 붙음 / 0 cm) 에도 계속 오르지 않음
    for seed, cm, label in ((23, 60, "60 cm 로 붙음"), (24, 0, "0 cm (최소보다 짧음)")):
        b = Bench(lib, seed=seed)
        b.run(1500)
        b.config_uwb()
        b.run(200)
        b.tg(0, token=1)
        b.tg(7, SPEED, token=2)
        b.tg(8, *FENCE, MARGIN, token=3)
        t = b.now
        b.tg(1, token=4)
        b.run(3000, until=lambda: b.ev("tg_home_ok", t))
        b.fc.armed = True
        b.run(1100)
        b.fc.takeoff(1.0)
        b.run(4000, until=lambda: b.fc.alt >= 0.45)
        b.tg(2, 0.0, 1.0, token=5)
        b.run(4000)
        t = b.now
        b.fc.range_override = cm
        b.run(12000)
        top = max(v[2] for ms, v in b.truth_in(t, b.now))
        bad = b.ev("tg_alt_stuck", t) + b.ev("tg_alt_disagree", t)
        check(f"높이 지키기 중 거리 센서 {label}: 계속 오르지 않음 (최고 < 1.35 m), "
              + ("E tg_alt_stuck/disagree, 표시 ALT_BAD" if cm else "센서 값을 버리고 FC 높이로"),
              top < 1.35 and (not cm or (bad and b.flags() & 32768)), f"최고 {top:.2f} m, {bad[:1]}, 표시 {b.flags()}")
        BAD.append(b.bad)
    # 검토 뒤: op 3 의 늦은 재전송이 그 뒤 HOLD 를 덮지 않음 (token 으로 알아봄)
    b = Bench(lib, seed=25)
    check("(준비) 시작 자리, 시동, 이륙, op 2", prepare(b))
    b.run(1000)
    t = b.now
    b.tg(3, 1.2, -0.6, token=500)
    b.run(150)
    b.tg(4, token=501)
    hold = (b.tgoto[-1][1][4], b.tgoto[-1][1][5]) if b.tgoto else None
    b.run(300)
    hold = (b.tgoto[-1][1][4], b.tgoto[-1][1][5])
    got = deny_why(b.tg(3, 1.2, -0.6, conf=1, token=500))
    b.run(1500)
    st = b.tgoto[-1][1]
    check("op 3 (token 500) -> op 4 (501) -> op 3 재전송(conf 1, token 500): 처음 답, 다시 안 함 (tg_goto 1번), 목표는 멈춘 자리",
          got == (0, 3, 0) and len(b.ev("tg_goto", t)) == 1 and abs(st[4] - hold[0]) < 1e-3 and abs(st[5] - hold[1]) < 1e-3,
          f"{got}, tg_goto {len(b.ev('tg_goto', t))}, 목표 ({st[4]:+.2f},{st[5]:+.2f}) vs 멈춘 자리 ({hold[0]:+.2f},{hold[1]:+.2f})")
    BAD.append(b.bad)
    # 검토 뒤: 날 때 op 2 를 새 높이로 보내면 그 높이로 (말없이 버리지 않음)
    b = Bench(lib, seed=26)
    b.run(1500)
    b.config_uwb()
    b.run(200)
    b.tg(0, token=1)
    b.tg(7, SPEED, token=2)
    b.tg(8, *FENCE, MARGIN, token=3)
    t = b.now
    b.tg(1, token=4)
    b.run(3000, until=lambda: b.ev("tg_home_ok", t))
    b.fc.armed = True
    b.run(1100)
    b.fc.takeoff(1.0)
    b.run(4000, until=lambda: b.fc.alt >= 0.45)
    b.tg(2, 0.0, 1.0, token=5)
    b.run(4000)
    t = b.now
    got = deny_why(b.tg(2, 0.0, 0.6, token=6))
    b.run(4000)
    check("날 때 op 2 를 새 높이 0.6 으로: 받음, E tg_alt 600, 0.6 m 에 섬 (± 5 cm)",
          got == (0, 2, 0) and b.ev("tg_alt", t) and abs(b.fc.alt - 0.6) < 0.05, f"{got}, {b.ev('tg_alt', t)[:1]}, {b.fc.alt:.2f} m")
    got = deny_why(b.tg(2, 1.0, 0.6, token=7))
    check("  날 때 op 2 의 FC 만(param2) 이 다르면 거부 (이유 1)", got == (2, 2, D_STATE), got)
    BAD.append(b.bad)
    # 검토 뒤: 노트북이 끊기면(바닥) 태그 모드를 풀어 예전처럼 넘김
    b = Bench(lib, seed=27)
    b.run(1500)
    b.tg(0, token=1)
    b.run(2000)
    t = b.now
    b.gcs_quiet = True
    b.run(6000)
    b.gcs_quiet = False
    t2 = b.now
    b.run(3000)
    lpn = len([1 for ms, m in b.ble if ms > t2 and m.get_type() == "LOCAL_POSITION_NED"]) / 3.0
    check("바닥에서 노트북이 5 s 끊김: E tg_mode_off, 그 뒤 FC 위치를 다시 약 5 Hz 로 넘김", b.ev("tg_mode_off", t) and lpn > 4.0,
          f"{b.ev('tg_mode_off', t)[:1]}, {lpn:.1f} Hz")
    BAD.append(b.bad)

    # UWB 가 날 때 끊김 -> 5 s 뒤 그 자리에 정밀 착륙
    b = Bench(lib, seed=22)
    check("(준비) 시작 자리, 시동, 이륙, op 2", prepare(b))
    b.run(1500)
    t = b.now
    b.uwb_on = False
    b.run(7000, until=lambda: b.ev("tg_uwb_lost", t))
    ev = b.ev("tg_uwb_lost", t)
    check("날 때 UWB 5 s 없음: E tg_uwb_lost (약 5 s), 정밀 착륙 시작 (tg_descend)",
          ev and 4800 <= ev[0][0] - t <= 6000 and b.ev("tg_descend", t), f"{ev[:1]}, {ev[0][0] - t if ev else None} ms")
    BAD.append(b.bad)


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(tempfile.mkdtemp(prefix="tgoto_"))
    out.mkdir(parents=True, exist_ok=True)
    lib = build(out)
    test_main(lib, out)
    test_land(lib, out)
    test_kill(lib, out)
    test_stall(lib, out)
    test_fence(lib, out)
    test_safety(lib, out)
    test_v35(lib, out)
    check("모든 장면을 끝까지 돌림 (멈추거나 죽지 않음), 보드가 낸 MAVLink 에 깨진 것 없음", sum(BAD) == 0,
          f"깨진 것 {sum(BAD)}")
    print(f"\n통과 {len(PASSES)}, 실패 {len(FAILS)}" + (": " + " / ".join(FAILS) if FAILS else " (모두 통과)"))
    print(f"결과 폴더: {out}")
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    main()
