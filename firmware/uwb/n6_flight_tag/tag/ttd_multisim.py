r"""여러 대 모의시험기 (tagf-v3.7, TT-D-ERG): 기체마다 따로인 fcl DLL + 가짜 FC + 가짜 UWB + 무선 흉내.

    C:\n6\venv\Scripts\python.exe -I -X utf8 tag\ttd_multisim.py [결과 폴더]      # 예: 시험 방 2대 정면 바꾸기 한 번
    (컴파일러: CC 환경 변수, 없으면 gcc, 그것도 없으면 python -m ziglang cc)

보드 하나 = fcl.c + upos.c + ufuse.c + ttderg.c + fcl_test_shim.c 로 만든 DLL 하나. 같은 파일을 두 번 부르면 Windows 는 같은
모듈(같은 전역 변수)을 돌려주므로, DLL 을 기체 수만큼 다른 이름으로 복사해 부른다 (기체마다 자기 전역 변수).
fcl_test_shim.c 의 shim_frame / shim_tx_broadcast / shim_rx_fragment 가 tag_f.c 의 제어 계산·방송·받기를 그대로 흉내 낸다
(상태 기록 -> 바이트 -> 받기, 관 기록 -> 둘째 조각 -> 받기).

시간 (1 ms 씩, 모든 기체 같은 시계):
  - 프레임 = 20 ms (앵커 1 의 Poll). 프레임 f 의 +2 ms: 차례(f % 6)인 기체의 거리 셋 (실제 자리 + 3 cm 잡음).
  - +5 ms: 무선. K3: heartbeat 는 차례인 기체 (슬롯 0), 추가 슬롯 j = 0..2 의 주인은 (차례 + 1 + j) % 6. 주인이 있는 기체면
    조각 2개를 방송하고, 다른 기체마다 조각마다 loss (기본 0.5 %) 로 잃는다. silence(id, t0, t1) 동안 그 기체는 보내지 않는다.
  - +10 ms: 조용한 구간. 기체마다 shim_frame (tag_f.c 의 control_step 순서, 그 안의 fcl_tick 에서 TT-D-ERG 한 걸음).
  - 매 ms: 가짜 FC 한 걸음, FC -> 보드 바이트, 노트북 HEARTBEAT (200 ms), fcl_tick, 보드에서 나온 것 모으기.
가짜 FC (MeasuredFC): 11-29 3호기에서 잰 것. 수평 속도는 명령을 0.36 s 늦게 받아 0.24 s 1차로 따라감 (가속 2.5 m/s^2 까지),
  멈춘 뒤 미끄러짐 (명령의 1.5 s 평균과의 차이 x 0.1). plant="fake" 면 test_tgoto 의 FakeFC (0.25 s 1차, 늦음 없음).
  광류 밀림 (기체마다 다른 2 cm/s 안쪽), GUID_TIMEOUT 0.5 s, LAND 0.5 m/s, HEARTBEAT 1 Hz, 위치 50 Hz (기체마다 위상이 다름),
  자세 10 Hz, 거리 센서 5 Hz. FC 좌표는 기체마다 다르다 (놓은 자리 FC_START + 기수 yaw0).
노트북 (가짜): 명령은 잃지 않는다 (11-29: 명령은 모두 왔다).

API (노트북 쪽에서도 다시 쓸 수 있게)
  build(out_dir, cc=None) -> Path                  DLL 하나 만들기
  load(dll, n, out_dir) -> [ctypes.CDLL]           기체 수만큼 복사해 부르기 (argtypes 를 맞춘 것)
  MeasuredFC(map_start, yaw0, rng, plant, drift)   가짜 FC
  Drone(lib, tag, fc, rng)                         보드 하나 (+ FC, 노트북 쪽 parser, 기록)
      .tg(op, a, b, c, d, e, conf, token) -> COMMAND_ACK 또는 None      31011 명령
      .ev(name, since) -> [(ms, a, b)]             E 줄
      .tlines / .glines / .jlines                  T, G, J 줄 (ms, 칸 목록)
      .ttd_info() -> dict                          fcl_ttd_info
  Swarm(starts, out_dir=None, seed=1, loss=0.005, plant="measured", lib_paths=None, yaws=None)
      .run(ms, until=None) -> bool                 시간을 보낸다
      .prepare(alt=1.0) -> bool                    UWB 설정, op 0, 시작 자리, 시동, 이륙, op 7, op 8, op 2 (모두 받았으면 True)
      .ttd_start(goals, need=None, lead_frames=100, obstacles=(), params=None, stagger_ms=0) -> list
                                                   op 14 값, op 11 장애물, op 13 (c = 지금 프레임 + lead), op 3 목표
      .silence(tag, t0_ms, t1_ms)                  그 기체의 방송을 끈다 (꼬리표가 꺼진 것처럼)
      .metrics(goals, obstacles=()) -> dict        도착, 가장 가까운 중심 거리, 장애물 여유, 구역 여유, 최고 속도, binding, 멈춤
  scenario(starts, goals, ...) -> dict             위를 한 번에 (test_ttd.py 가 쓴다)
  command_long(op, a=0, ..., token=0, conf=0) -> bytes
                                                   실물 노트북용: 31011 COMMAND_LONG 바이트 (sysid 250 -> 251)
확인할 수 없는 것: 실제 FC 의 가속 앞먹임 반응, 실제 무선의 몰아서 잃음, BLE 늦음, 보드 계산 시간.
"""
import ctypes
import math
import os
import random
import shlex
import shutil
import subprocess
import sys
import tempfile
from collections import Counter, deque
from pathlib import Path

from pymavlink.dialects.v20 import ardupilotmega as mav

HERE = Path(__file__).resolve().parent
FRAME_MS = 20
FRAME_US = 20000
SOURCES = ("fcl.c", "upos.c", "ufuse.c", "ttderg.c", "fcl_test_shim.c")
GUIDED, LAND = 4, 9
TAG_SYSID, TAG_COMPID = 251, 191
GCS_SYSID, GCS_COMPID = 250, 190
CMD_UWB, CMD_TG = 31010, 31011
ANCHORS = {1: (4.954, 0.202, 2.58), 2: (-0.619, -2.895, 2.38), 3: (-2.219, 3.443, 2.38)}   # 11-28 앵커
ANT = 0.045
FENCE = (-1.2, 1.8, -1.2, 1.2)      # 시험 방: x 최소, 최대, y 최소, 최대 (지도)
MARGIN = 0.3
SPEED = 0.5
K_EXTRA = 3                         # 추가 슬롯 수 (K3)
TAGS = 6
DATA_LEN = 110
BIND_NAMES = {0: "sat", 1: "tube1", 2: "nbr", 3: "wall", 4: "speed"}
# 시험 방 TT-D-ERG 값 (op 14 번호: 값). 펌웨어 기본값과 같다 (fcl.h 의 9)
ROOM_PARAMS = {0: 0.25, 1: 1.0, 2: 0.5, 3: 0.35, 4: 1.0, 5: 0.1, 6: 0.4, 7: 1.0, 8: 0.3, 9: 0.6, 10: 1.0}


def rot(th, a, b):
    c, s = math.cos(th), math.sin(th)
    return a * c - b * s, a * s + b * c


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def compiler(cc=None):
    cc = cc or os.environ.get("CC")
    if cc:
        return shlex.split(cc, posix=sys.platform != "win32")
    if shutil.which("gcc"):
        return ["gcc"]
    return [sys.executable, "-m", "ziglang", "cc"]


def build(out_dir, cc=None, extra=()):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / ("fcl_ttd.dll" if sys.platform == "win32" else "libfcl_ttd.so")
    subprocess.run(compiler(cc) + ["-O2", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fPIC", "-shared", f"-I{HERE}",
                                   "-o", str(out)] + [str(HERE / f) for f in SOURCES] + [str(x) for x in extra],
                   check=True)
    return out


def _types(lib):
    u, u32, i32p, u8p = ctypes.c_uint, ctypes.c_uint32, ctypes.POINTER(ctypes.c_int32), ctypes.POINTER(ctypes.c_uint8)
    lib.shim_init.argtypes = [u, u]
    for f in (lib.shim_take_fc, lib.shim_take_ble, lib.fcl_take_line):
        f.argtypes = [ctypes.c_void_p, u]
        f.restype = u
    lib.shim_control.argtypes = [u, u, u, u, u, u, u, ctypes.c_int, u]
    lib.shim_frame.argtypes = [u, ctypes.c_int, i32p, u, ctypes.c_int, u]
    lib.shim_frame.restype = None
    lib.shim_tx_broadcast.argtypes = [u, u, u, u8p, u8p]
    lib.shim_tx_broadcast.restype = ctypes.c_int
    lib.shim_rx_fragment.argtypes = [ctypes.c_char_p, u]
    lib.shim_rx_fragment.restype = ctypes.c_int
    lib.fcl_from_fc.argtypes = [ctypes.c_char_p, u, u32]
    lib.fcl_from_ble.argtypes = [ctypes.c_char_p, u, u32]
    lib.fcl_tick.argtypes = [u32]
    lib.fcl_uwb_ranges.argtypes = [u32, i32p, ctypes.c_uint8, u32]
    lib.fcl_uwb_ranges.restype = None
    lib.fcl_ttd_info.argtypes = [ctypes.POINTER(ctypes.c_float)]
    lib.fcl_ttd_info.restype = None
    lib.fcl_tube_get.argtypes = [ctypes.c_uint8, ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_uint32)]
    lib.fcl_tube_get.restype = ctypes.c_bool
    lib.fcl_state_record.argtypes = [u8p, u32]
    lib.fcl_state_record.restype = None
    lib.fcl_tube_record.argtypes = [u8p, u32]
    lib.fcl_tube_record.restype = ctypes.c_bool
    lib.fcl_tube.argtypes = [ctypes.c_uint8, ctypes.c_char_p, u32, u32]
    lib.fcl_tube.restype = None
    lib.ttd_param_get.argtypes = [u]
    lib.ttd_param_get.restype = ctypes.c_double
    return lib


def load(dll, n, out_dir=None):
    """dll 을 n 개 이름으로 복사해 부른다. 기체마다 자기 전역 변수 (fcl, ufuse, upos, ttderg)"""
    dll = Path(dll)
    out_dir = Path(out_dir) if out_dir else dll.parent
    libs = []
    for k in range(n):
        p = out_dir / f"{dll.stem}_{k}{dll.suffix}"
        if not p.exists() or p.stat().st_mtime < dll.stat().st_mtime or p.stat().st_size != dll.stat().st_size:
            shutil.copyfile(dll, p)
        libs.append(_types(ctypes.CDLL(str(p))))
    return libs


def command_long(op, a=0.0, b=0.0, c=0.0, d=0.0, e=0.0, token=0.0, conf=0, seq=0):
    """실물 노트북용: 31011 (점 이동·TT-D-ERG) COMMAND_LONG 한 개의 바이트 (sysid 250 / comp 190 -> 251 / 191)"""
    m = mav.MAVLink(None, srcSystem=GCS_SYSID, srcComponent=GCS_COMPID)
    m.seq = seq & 0xFF
    return mav.MAVLink_command_long_message(TAG_SYSID, TAG_COMPID, CMD_TG, conf, op, a, b, c, d, e, token).pack(m)


class MeasuredFC:
    """가짜 ArduCopter. 수평: 명령 속도 -> dead ms 늦음 -> 미끄러짐 -> tau 1차 (가속 한도 2.5). 시간 ms, alt 위 +, vd 아래 +"""

    def __init__(self, map_start, yaw0, rng, plant="measured", drift=(0.02, -0.01), fc_start=(3.0, -1.0),
                 guid_timeout_ms=500, phase_ms=0):
        self.rng = rng
        self.mav = mav.MAVLink(None, srcSystem=1, srcComponent=1)
        self.map_start, self.yaw0, self.fc_start = tuple(map_start), yaw0, tuple(fc_start)
        self.n, self.e = self.fc_start
        self.alt = 0.0
        self.vn = self.ve = self.vd = 0.0
        self.yaw = yaw0
        self.yaw_target = None
        self.mode, self.armed = GUIDED, False
        self.drift_v = drift
        self.drift_off = [0.0, 0.0]
        self.guid_timeout_ms = guid_timeout_ms
        self.cmd = None
        self.climb_to = self.alt_hold = None
        self.ground_ms = None
        self.queue = []
        self.phase = phase_ms % 20
        self.mute = False                    # 위치를 보내지 않음
        if plant == "measured":
            self.dead_ms, self.tau, self.creep = 360, 0.24, 0.10
        elif plant == "measured_nocreep":
            self.dead_ms, self.tau, self.creep = 360, 0.24, 0.0
        elif plant == "fake":
            self.dead_ms, self.tau, self.creep = 0, 0.25, 0.0
        else:
            raise ValueError(plant)
        self.hist = deque([(0.0, 0.0)] * (self.dead_ms + 1), maxlen=self.dead_ms + 1)
        self.lp = [0.0, 0.0]
        self.cmds = 0

    def airborne(self):
        return self.armed and self.alt > 0.02

    def reported(self):
        dv = self.drift_v if self.airborne() else (0.0, 0.0)
        return self.n + self.drift_off[0], self.e + self.drift_off[1], self.vn + dv[0], self.ve + dv[1]

    def truth_map(self):
        qx, qy = rot(-self.yaw0, self.n - self.fc_start[0], self.e - self.fc_start[1])
        return qx + self.map_start[0], qy + self.map_start[1]

    def truth_map_vel(self):
        return rot(-self.yaw0, self.vn, self.ve)

    def teleport_map(self, x, y):
        dn, de = rot(self.yaw0, x - self.map_start[0], y - self.map_start[1])
        self.n, self.e = self.fc_start[0] + dn, self.fc_start[1] + de

    def takeoff(self, alt=1.0):
        self.climb_to, self.alt_hold = alt, None

    def step(self, dt, now):
        if not self.armed:
            self.vn = self.ve = self.vd = 0.0
            self.hist.append((0.0, 0.0))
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
                if fresh and abs(self.cmd[2]) > 1e-3:
                    vt_d = self.cmd[2]
                    self.alt_hold = self.alt
                elif self.alt_hold is not None:
                    vt_d = max(-0.5, min(0.5, 1.5 * (self.alt - self.alt_hold)))
        elif self.mode == LAND:
            vt_d = 0.5
        if self.airborne():
            vt_n -= self.drift_v[0]
            vt_e -= self.drift_v[1]
            self.drift_off[0] += self.drift_v[0] * dt
            self.drift_off[1] += self.drift_v[1] * dt
        self.hist.append((vt_n, vt_e))
        dn, de = self.hist[0]                  # dead_ms 전의 명령
        a = 2.5
        for j, d in enumerate((dn, de)):
            self.lp[j] += (d - self.lp[j]) * dt / 1.5
            target = d + self.creep * (self.lp[j] - d)
            v = self.vn if j == 0 else self.ve
            acc = max(-a, min(a, (target - v) / self.tau))
            if j == 0:
                self.vn += acc * dt
            else:
                self.ve += acc * dt
        k, av = min(1.0, dt / 0.25), 2.5 * dt
        self.vd += max(-av, min(av, (vt_d - self.vd) * k))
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
            self.vn = self.ve = 0.0
            if self.mode == LAND:
                if self.ground_ms is None:
                    self.ground_ms = now
                elif now - self.ground_ms >= 1000:
                    self.armed = False
                    self.ground_ms = None
        else:
            self.ground_ms = None

    def emit(self, now):
        out, self.queue = self.queue, []
        if now % 1000 == 0:
            base = mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mav.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
            out.append(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, base,
                                                     self.mode, mav.MAV_STATE_ACTIVE, 3).pack(self.mav))
        if (now + self.phase) % 20 == 0 and not self.mute:
            n, e, vn, ve = self.reported()
            out.append(mav.MAVLink_local_position_ned_message(now, n + self.rng.gauss(0, 0.002),
                                                              e + self.rng.gauss(0, 0.002), -self.alt,
                                                              vn, ve, self.vd).pack(self.mav))
        if now % 100 == 5:
            out.append(mav.MAVLink_attitude_message(now, 0.0, 0.0, wrap_pi(self.yaw), 0.0, 0.0, 0.0).pack(self.mav))
        if now % 200 == 15:
            cm = max(1, int(round(self.alt * 100)))
            out.append(mav.MAVLink_distance_sensor_message(now, 1, 800, cm, 0, 0, 25, 0).pack(self.mav))
        return out

    def receive(self, m, now):
        t = m.get_type()
        if t == "SET_POSITION_TARGET_LOCAL_NED":
            if self.armed and self.mode == GUIDED:
                self.cmd = (m.vx, m.vy, m.vz, now)
                self.cmds += 1
                self.climb_to = None
                if not m.type_mask & 0x0400:
                    self.yaw_target = m.yaw
        elif t == "COMMAND_LONG" and m.target_system == 1:
            ok = True
            if m.command == mav.MAV_CMD_DO_SET_MODE:
                mode = int(round(m.param2))
                ok = mode in (GUIDED, LAND)
                if ok:
                    self.mode = mode
                    if mode != GUIDED:
                        self.climb_to = None
                        self.cmd = None
            elif m.command == mav.MAV_CMD_COMPONENT_ARM_DISARM and m.param1 < 0.5:
                self.armed = False
            self.queue.append(mav.MAVLink_command_ack_message(m.command, 0 if ok else 2, 0, 0, m.get_srcSystem(),
                                                              m.get_srcComponent()).pack(self.mav))


class Drone:
    """보드 하나 (DLL 하나) + 가짜 FC + 노트북 쪽 parser + 기록"""

    def __init__(self, lib, tag, fc, rng):
        self.lib, self.tag, self.fc, self.rng = lib, tag, fc, rng
        lib.shim_init(tag, FRAME_US)
        self.gcs = mav.MAVLink(None, srcSystem=GCS_SYSID, srcComponent=GCS_COMPID)
        self.at_fc = mav.MAVLink(None)
        self.at_fc.robust_parsing = True
        self.at_ble = mav.MAVLink(None)
        self.at_ble.robust_parsing = True
        self.buf = ctypes.create_string_buffer(65536)
        self.lbuf = ctypes.create_string_buffer(256)
        self.now = 0
        self.ble = []          # (ms, 메시지) 보드 -> 노트북 (TTD, TGOTO, COMMAND_ACK 만 남긴다)
        self.events = {}
        self.tlines, self.glines, self.jlines = [], [], []
        self.sp = 0            # 보드 -> FC 속도 명령 수
        self.bad = 0
        self.ranges = None     # 이번 프레임의 거리 (차례일 때)
        self.tx_tubes = 0      # 둘째 조각에 관을 실은 방송 수
        self.tx_count = 0

    def tick(self, now, quiet_gcs=False):
        self.now = now
        self.fc.step(0.001, now)
        for data in self.fc.emit(now):
            self.lib.fcl_from_fc(data, len(data), now)
        if now % 200 == 50 and not quiet_gcs:
            self.gcs_send(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3))
        self.lib.fcl_tick(now)
        self.collect()

    def collect(self):
        now = self.now
        n = self.lib.shim_take_fc(self.buf, len(self.buf))
        if n:
            for m in self.at_fc.parse_buffer(ctypes.string_at(self.buf, n)) or []:
                if m.get_type() == "BAD_DATA":
                    self.bad += 1
                    continue
                if m.get_type() == "SET_POSITION_TARGET_LOCAL_NED":
                    self.sp += 1
                self.fc.receive(m, now)
        n = self.lib.shim_take_ble(self.buf, len(self.buf))
        if n:
            for m in self.at_ble.parse_buffer(ctypes.string_at(self.buf, n)) or []:
                t = m.get_type()
                if t == "BAD_DATA":
                    self.bad += 1
                elif t == "COMMAND_ACK" or (t == "DEBUG_FLOAT_ARRAY" and m.name.rstrip("\x00") in ("TTD", "TGOTO")):
                    self.ble.append((now, m))
        while True:
            n = self.lib.fcl_take_line(self.lbuf, len(self.lbuf))
            if not n:
                break
            line = ctypes.string_at(self.lbuf, n).decode()
            k = line[0]
            if k == "E":
                p = line.strip().split(",")
                self.events.setdefault(p[2], []).append((now, int(p[3]), int(p[4])))
            elif k == "T":
                self.tlines.append((now, line.strip().split(",")))
            elif k == "G":
                self.glines.append((now, line.strip().split(",")))
            elif k == "J":
                self.jlines.append((now, line.strip().split(",")))

    def gcs_send(self, msg):
        data = msg.pack(self.gcs)
        self.lib.fcl_from_ble(data, len(data), self.now)

    def tg(self, op, a=0.0, b=0.0, c=0.0, d=0.0, e=0.0, conf=0, token=0.0):
        k = len(self.ble)
        self.gcs_send(mav.MAVLink_command_long_message(TAG_SYSID, TAG_COMPID, CMD_TG, conf, op, a, b, c, d, e, token))
        self.collect()
        acks = [m for _, m in self.ble[k:] if m.get_type() == "COMMAND_ACK" and m.command == CMD_TG]
        return acks[-1] if acks else None

    def config_uwb(self, anchors=ANCHORS):
        for i, (x, y, z) in anchors.items():
            self.gcs_send(mav.MAVLink_command_long_message(TAG_SYSID, TAG_COMPID, CMD_UWB, 0, i, x, y, z, 0, 0, 0))
        self.gcs_send(mav.MAVLink_command_long_message(TAG_SYSID, TAG_COMPID, CMD_UWB, 0, 0, ANT, 0.0, 0, 0, 0, 0))
        self.collect()

    def measure(self, noise_mm=30.0, anchors=ANCHORS, ranger=None):
        x, y = self.fc.truth_map()
        h = self.fc.alt + ANT
        out = []
        for k in anchors:
            true_mm = 1000 * math.dist((x, y, h), anchors[k])
            out.append(ranger(k, true_mm, self.rng) if ranger else int(round(true_mm + self.rng.gauss(0, noise_mm))))
        self.ranges = out

    def control(self, frame):
        mm = self.ranges
        self.ranges = None
        arr = (ctypes.c_int32 * 3)(*(mm or [0, 0, 0]))
        self.lib.shim_frame(frame, 1 if mm else 0, arr, 7 if mm else 0, 1, self.now)
        self.collect()

    def tx(self, frame, slot, frag_10us=60):
        a = (ctypes.c_uint8 * DATA_LEN)()
        b = (ctypes.c_uint8 * DATA_LEN)()
        tube = self.lib.shim_tx_broadcast(frame, slot, frag_10us, a, b)
        self.tx_count += 1
        self.tx_tubes += tube
        return bytes(a), bytes(b)

    def rx(self, frag):
        return self.lib.shim_rx_fragment(frag, len(frag) + 2)

    def ev(self, name, since=0):
        return [e for e in self.events.get(name, []) if e[0] >= since]

    def ttd_info(self):
        v = (ctypes.c_float * 16)()
        self.lib.fcl_ttd_info(v)
        keys = ("mode", "pv_x", "pv_y", "pr_x", "pr_y", "u_x", "u_y", "delta", "binding", "n_held", "min_gap",
                "steps", "fails", "arrived", "n_obs", "lines_skipped")
        return dict(zip(keys, list(v)))

    def ttd_msgs(self, since=0):
        """TTD 메시지 값 14개 (v3.7b: [12] |p^v - p^r| m, [13] p^r 을 멈추게 한 관 없이 나는 이웃 번호, 없으면 -1)"""
        return [(ms, list(m.data[:14])) for ms, m in self.ble
                if ms >= since and m.get_type() == "DEBUG_FLOAT_ARRAY" and m.name.rstrip("\x00") == "TTD"]


class Swarm:
    def __init__(self, starts, out_dir=None, seed=1, loss=0.005, plant="measured", lib_paths=None, yaws=None,
                 libs=None, poll_loss=0.0, anchors=ANCHORS, fence=FENCE, groups=None, cross=True, fc_factory=None,
                 ranger=None):
        self.rng = random.Random(seed)
        self.n = len(starts)
        if libs is None:
            out_dir = Path(out_dir or tempfile.mkdtemp(prefix="ttdsim_"))
            dll = lib_paths or build(out_dir)
            libs = load(dll, self.n, out_dir)
        assert len(libs) >= self.n
        yaws = list(yaws or [math.radians(a) for a in (30.0, -20.0, 75.0, 0.0, 140.0, -100.0)])
        yaws = [yaws[k % len(yaws)] for k in range(self.n)]
        make_fc = fc_factory or (lambda k, start, yaw, rng, drift, fc_start, phase_ms: MeasuredFC(
            start, yaw, rng, plant=plant, drift=drift, fc_start=fc_start, phase_ms=phase_ms))
        self.drones = []
        for k in range(self.n):
            drift = (self.rng.uniform(-0.02, 0.02), self.rng.uniform(-0.02, 0.02))
            fc = make_fc(k, starts[k], yaws[k], random.Random(seed * 100 + k), drift, (3.0 + k, -1.0 - 0.5 * k),
                         self.rng.randrange(20))
            self.drones.append(Drone(libs[k], k, fc, random.Random(seed * 1000 + k)))
        self.loss = loss
        self.poll_loss = poll_loss
        self.anchors, self.fence, self.ranger, self.cross = anchors, fence, ranger, cross
        self.groups = groups or [list(range(self.n))]    # 무선 차례와 측정 차례는 묶음 안에서 TAGS 칸을 돈다
        self.now = 1000
        self.silent = {}       # tag -> (t0, t1)
        self.truth = []        # (ms, [(x, y, vx, vy, alt) ...]) 20 ms 마다
        self.delivered = Counter()
        self.delivered_pair = Counter()   # (받은 기체, 보낸 기체) -> 조각 수
        self.lost = Counter()
        self.gcs_quiet = False
        self.poll_ok = [True] * self.n
        self.no_frames = False                 # 참이면 앵커 1 의 Poll 이 없음 (제어 계산·무선 없음, tick 은 계속)
        self.tube_exc = -9.0                   # 이웃이 쥔 내 관 밖으로 실제 자리가 나간 가장 큰 거리 (m, 반지름 밖)
        self.tube_exc_ttd = -9.0               # 그 가운데 보낸 쪽이 TT-D-ERG 관 (표시 1) 일 때만
        self._f5 = (ctypes.c_float * 5)()
        self._u32 = ctypes.c_uint32()

    def run(self, ms, until=None):
        end = self.now + ms
        while self.now < end:
            self.now += 1
            now = self.now
            frame, ph = divmod(now, FRAME_MS)
            for d in self.drones:
                d.tick(now, self.gcs_quiet)
            if ph == 0:
                self.poll_ok = [self.rng.random() >= self.poll_loss and not self.no_frames for _ in range(self.n)]
            if ph == 2:
                turn = frame % TAGS
                for g in self.groups:
                    if turn < len(g) and self.poll_ok[g[turn]]:
                        self.drones[g[turn]].measure(anchors=self.anchors, ranger=self.ranger)
            elif ph == 5:
                self.radio(frame)
            elif ph == 10:
                for k, d in enumerate(self.drones):
                    if self.poll_ok[k]:
                        d.control(frame)
                    else:
                        d.ranges = None
                if self.n > 1:
                    self.tube_check()
            if ph == 0:
                self.truth.append((now, [(*d.fc.truth_map(), *d.fc.truth_map_vel(), d.fc.alt) for d in self.drones]))
            if until is not None and ph == 11 and until():
                return True
        return bool(until()) if until is not None else True

    def radio(self, frame):
        turn = frame % TAGS
        for g in self.groups:
            senders = [(turn, 0)] + [((turn + 1 + j) % TAGS, j + 1) for j in range(K_EXTRA)]
            for pos, slot in senders:
                if pos >= len(g) or not self.poll_ok[g[pos]]:
                    continue
                tag = g[pos]
                s = self.silent.get(tag)
                d = self.drones[tag]
                frags = d.tx(frame, slot)
                if s and s[0] <= self.now < s[1]:
                    continue                   # 꼬리표가 꺼졌다: 아무도 못 받는다
                for k in (range(self.n) if self.cross else g):
                    if k == tag or not self.poll_ok[k]:
                        continue
                    for f in frags:
                        if self.rng.random() < self.loss:
                            self.lost[tag] += 1
                            continue
                        self.delivered[tag] += 1
                        self.delivered_pair[(k, tag)] += 1
                        self.drones[k].rx(f)

    def delivered_between(self, rx_tag, tx_tag):
        return self.delivered_pair[(rx_tag, tx_tag)]

    def tube_check(self):
        """이웃이 쥔 관 (fcl_tube_get) 과 보낸 기체의 실제 자리: 반지름 밖으로 나간 거리의 가장 큰 값"""
        for r in self.drones:
            for k, d in enumerate(self.drones):
                if k == r.tag or not r.lib.fcl_tube_get(k, self._f5, ctypes.byref(self._u32)):
                    continue
                t = list(self._f5)
                e = seg_dist(d.fc.truth_map(), (t[0], t[1]), (t[2], t[3])) - t[4]
                self.tube_exc = max(self.tube_exc, e)
                if d.ttd_info()["mode"] == 2.0:
                    self.tube_exc_ttd = max(self.tube_exc_ttd, e)

    def silence(self, tag, t0_ms, t1_ms):
        self.silent[tag] = (t0_ms, t1_ms)

    def frame(self):
        return self.now // FRAME_MS

    def prepare(self, alt=1.0):
        """연결 -> UWB -> 인사 -> 시작 자리 -> 시동 -> 이륙 -> 최고 속도, 구역 -> 시작 (op 2). 모두 받았으면 True"""
        self.run(1500)
        for d in self.drones:
            d.config_uwb(self.anchors)
            d.tg(0)
        self.run(300)
        t = self.now
        for d in self.drones:
            d.tg(1)
        self.run(3000, until=lambda: all(d.ev("tg_home_ok", t) for d in self.drones))
        for d in self.drones:
            d.fc.armed = True
        self.run(1100)
        for d in self.drones:
            d.fc.takeoff(alt)
        self.run(6000, until=lambda: all(d.fc.climb_to is None for d in self.drones))
        self.run(1500)
        ok = True
        for d in self.drones:
            ok &= ack_ok(d.tg(7, SPEED)) and ack_ok(d.tg(8, *self.fence, MARGIN)) and ack_ok(d.tg(2))
        self.run(500)
        return ok

    def ttd_start(self, goals, need=None, lead_frames=100, obstacles=(), params=None, stagger_ms=0, masks=None):
        """op 14 (값), op 11 (장애물, 기체마다), op 13 (c = 지금 프레임 + lead_frames, 모두 같은 c, d = 마스크), op 3 (목표). ACK 목록"""
        need = self.n - 1 if need is None else need
        c = self.frame() + lead_frames if lead_frames else 0
        acks = []
        for k, d in enumerate(self.drones):
            for idx, val in (params or {}).items():
                acks.append(("op14", k, idx, ack_why(d.tg(14, idx, val))))
            for (x, y, r) in obstacles:
                acks.append(("op11", k, ack_why(d.tg(11, x, y, r))))
            acks.append(("op13", k, ack_why(d.tg(13, 1, need, c, masks[k] if masks else 0))))
            acks.append(("op3", k, ack_why(d.tg(3, *goals[k]))))
            if stagger_ms:
                self.run(stagger_ms)
        self.start_frame = c
        return acks

    def metrics(self, goals, obstacles=(), since=0, R_a=0.25):
        n = self.n
        dmin, pair = 9.0, None
        obs_clr = [9.0] * len(obstacles)
        fmin, vmax = 9.0, 0.0
        for ms, row in self.truth:
            if ms < since:
                continue
            for i in range(n):
                x, y, vx, vy, _ = row[i]
                fmin = min(fmin, x - self.fence[0], self.fence[1] - x, y - self.fence[2], self.fence[3] - y)
                vmax = max(vmax, math.hypot(vx, vy))
                for j, (ox, oy, ro) in enumerate(obstacles):
                    obs_clr[j] = min(obs_clr[j], math.dist((x, y), (ox, oy)) - ro)
                for k in range(i + 1, n):
                    dd = math.dist((x, y), row[k][:2])
                    if dd < dmin:
                        dmin, pair = dd, (i, k, ms)
        arr, bind, frozen, steps, starts = [], Counter(), 0, [], []
        for k, d in enumerate(self.drones):
            ev = d.ev("ttd_arrived", since)
            st = d.ev("ttd_start", since)
            starts.append(st[0][1] if st else None)
            t0 = st[0][0] if st else None
            arr.append(round((ev[0][0] - t0) / 1000, 2) if ev and t0 is not None else None)
            for ms, p in d.tlines:
                if ms >= since:
                    bind[BIND_NAMES.get(int(p[12]), p[12])] += 1
                    frozen += int(p[11]) <= 0
            steps.append(sum(1 for ms, _ in d.tlines if ms >= since))
        tot = sum(bind.values()) or 1
        final = [math.dist(self.truth[-1][1][k][:2], goals[k]) for k in range(n)]
        return dict(arrival_s=arr, min_center=dmin, min_pair=pair, obstacle_clear=obs_clr, min_fence=fmin, vmax=vmax,
                    bindings={k: round(100 * v / tot, 1) for k, v in sorted(bind.items())},
                    frozen_pct=round(100 * frozen / tot, 1), t_steps=steps, start_frames=starts, final_err=final,
                    fails=[len(d.ev("ttd_fail", since)) for d in self.drones],
                    frozen_events=[len(d.ev("ttd_frozen", since)) for d in self.drones],
                    lands=[len(d.ev("tg_land_fence", since)) + len(d.ev("tg_land_pos", since)) +
                           len(d.ev("tg_land_uwb_fence", since)) for d in self.drones],
                    tube_exc=self.tube_exc, tube_exc_ttd=self.tube_exc_ttd,
                    bad=sum(d.bad for d in self.drones))


def seg_dist(p, a, b):
    abx, aby = b[0] - a[0], b[1] - a[1]
    L2 = abx * abx + aby * aby
    s = 0.0 if L2 < 1e-18 else max(0.0, min(1.0, ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / L2))
    return math.hypot(p[0] - a[0] - s * abx, p[1] - a[1] - s * aby)


def ack_ok(m):
    return m is not None and m.result == 0


def ack_why(m):
    return None if m is None else (m.result, m.result_param2 & 0xFF, m.result_param2 >> 8)


def scenario(starts, goals, obstacles=(), seed=1, loss=0.005, plant="measured", params=None, T_s=30.0,
             silence=None, libs=None, out_dir=None, lead_frames=100, stagger_ms=0, need=None):
    """시험 방 장면 하나: 준비 -> TT-D-ERG 시작 (같은 프레임) -> 모두 도착하거나 T_s 까지. 지표 dict"""
    sw = Swarm(starts, out_dir=out_dir, seed=seed, loss=loss, plant=plant, libs=libs)
    ok = sw.prepare()
    t_cmd = sw.now
    acks = sw.ttd_start(goals, need=need, lead_frames=lead_frames, obstacles=obstacles, params=params,
                        stagger_ms=stagger_ms)
    if silence:
        tag, dt0, dur = silence
        sw.silence(tag, t_cmd + dt0, t_cmd + dt0 + dur)
    sw.run(int((lead_frames * FRAME_MS) + T_s * 1000),
           until=lambda: all(d.ev("ttd_arrived", t_cmd) for d in sw.drones) and sw.now > t_cmd + lead_frames * 20 + 1500)
    m = sw.metrics(goals, obstacles, since=t_cmd)
    m.update(prepared=ok, acks=acks, swarm=sw, t_cmd=t_cmd)
    return m


def fmt(m):
    oc = " ".join(f"{c:+.3f}" for c in m["obstacle_clear"])
    return (f"arr {m['arrival_s']} min_center {m['min_center']:.3f} m {m['min_pair']} "
            + (f"obs_clear(centre-R_o) {oc} " if oc else "")
            + f"fence {m['min_fence']:.3f} vmax {m['vmax']:.2f} frozen {m['frozen_pct']}% bind {m['bindings']} "
            f"steps {m['t_steps']} start {m['start_frames']} fails {m['fails']} lands {m['lands']} "
            f"tube_exc {m['tube_exc']:+.3f} (TTD {m['tube_exc_ttd']:+.3f})")


if __name__ == "__main__":
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(tempfile.mkdtemp(prefix="ttdsim_"))
    m = scenario([(-0.6, 0.0), (1.2, 0.0)], [(1.2, 0.0), (-0.6, 0.0)], out_dir=out)
    print("2대 정면 바꾸기:", fmt(m))
