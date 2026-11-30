r"""위치 합치기(tag/ufuse.c)가 n6_goto.py 의 UwbFusion 과 같게 도는지 PC 에서 시험한다. 보드도 기체도 없이 돈다.

    C:\n6\venv\Scripts\python.exe -I tag/test_ufuse.py

ufuse.c 만으로 DLL 을 만든다 (컴파일러: CC 환경 변수, 없으면 gcc, 그것도 없으면 이 파이썬에 깔린 ziglang).
같은 입력을 C 와 파이썬 UwbFusion(C:\n6\fly\n6_goto.py, 다른 곳이면 N6_FLY 환경 변수)에 넣고 한 점마다 비교한다.
  1) 실제 비행 기록 셋(C:\n6\fly\logs\*_uwb.csv)을 다시 넣기. 원점 = 정상인 첫 줄(상태 0, FC 나이 0~0.5 s)의 FC 위치,
     기수 0.05 rad. 시동이 걸린 첫 줄 바로 앞에서 start (시동이 여러 번이면 그때마다: 같은 원점으로 다시 이륙한 것).
     22:25 기록은 한 번 더: 기록에서 frozen 이 1 -> 0 이 된 곳(사람이 다시 켬)에서 set_use(True).
  2) 만든 비행 (태그처럼 120 ms 마다): FC 밀림 3 cm/s, 놓은 방향 4도, UWB 잡음 3 cm, 튀는 점 3 % (0.5~1.4 m),
     태그가 버린 점 5 %, 보정 끔/켬, 끊긴 바로 뒤 다시 맞춤(못 함), 날던 중 다시 맞춤, 좌우가 뒤집힌 구간(안전장치가
     걸려야 함). 같은 비행을 C 시각이 40 s 에 uint32 를 넘어가게 한 번 더. 쉬지 않고 원을 40 s 도는 비행 (pairs 가 가장 많음).
  3) 문턱: 파이썬이 예상한 자리에서 0.2985~0.3015 m 떨어뜨린 UWB. 고리 버퍼: 모든 판에서 파이썬 deque 가 가장 길었던
     때가 ufuse.c 의 고리 크기보다 작은지 (C 는 꽉 차면 가장 오래된 것을 버린다).
  set_use 는 N6Goto.set_uwb_use 의 노트북 판과 같게: frozen = not on, 켜면 tripped, results, b_hist 를 비움.
점마다 비교: 결과(skip/wait/reject/ok), b, b0, delta, rate, 밀림 빠르기, 마지막 차이, frozen, 끈 까닭, n_ok, n_rej,
  마지막 받은 시각. start 마다, set_use 마다, 50 점마다: to_map, vel_to_map, vel_to_ned 를 격자 입력으로.
  vel_to_map 은 파이썬의 vel_to_room + drift_rate 와 비교한다 (N6Goto.gui_state 가 그렇게 쓴다).
허용: b, rate, 지도 변환 2e-3 (m, m/s), delta 1e-3 rad. 결과는 파이썬의 차이(innovation)가 0.30 m 문턱에서 1 mm 안인
  줄만 달라도 된다 (C 는 float, 파이썬은 double). 그런 줄은 따로 세고, 거기서 갈리면 그 판의 나머지는 비교하지 않는다.
C 쪽 규칙(태그 상태 0, FC 나이 0~0.5 s 인 것만 넣음)에 맞춰 둘 다에 같은 점만 넣는다. 입력 값은 float 로 맞춰 둘에 같게.
파이썬 쪽 시각은 Fraction(ms, 1000) 이다: 1.5 s 같은 경계에서 부동소수 빼기 오차로 C(ms 정수)와 갈리지 않게.
  같은 까닭으로 이진 소수로 딱 안 떨어지는 시간 상수(PAIR_MIN_S = 0.8)는 인스턴스에 Fraction 으로 둔다. 값의 뜻은 같다.
"""
__test__ = False  # 스크립트로 실행한다. pytest 가 test_* 함수를 모으지 않게 한다.

import collections
import csv
import ctypes
import importlib.util
import math
import os
import random
import re
import shlex
import shutil
import struct
import subprocess
import sys
import tempfile
from fractions import Fraction
from pathlib import Path

HERE = Path(__file__).resolve().parent
FLY = Path(os.environ.get("N6_FLY") or HERE.parents[3] / "gcs" / "tools")
sys.path.insert(0, str(FLY))
import n6_goto as g  # noqa: E402

FAILS = []
PASSES = []
GATE = g.UwbFusion.GATE_M
GATE_BAND = 1e-3            # 문턱에서 이만큼 안이면 결과가 달라도 됨 (따로 셈)
TOL_B = 2e-3
TOL_RATE = 2e-3
TOL_DELTA = 1e-3
TOL_INNOV = 2e-3
TOL_MAP = 2e-3
YAW0_LOG = 0.05             # 기록을 다시 넣을 때의 기수 (기록에 없음. 둘 다 같은 값이면 됨)
GRID_P = (-2.5, -1.0, 0.0, 0.7, 2.5)        # 원점에서 떨어진 FC 위치 m
GRID_V = (-1.0, -0.35, 0.0, 0.5, 1.0)       # 속도 m/s
RESULT_NAME = {0: "skip", 1: "wait", 2: "reject", 3: "ok"}
TRIP_NAME = {0: "없음", 1: "버림 많음", 2: "보정량 큼", 3: "모두 옮겨 감"}
# 파이썬 deque 이름 -> ufuse.c 고리 버퍼 크기 이름. C 는 꽉 차면 가장 오래된 것을 버리므로 파이썬 길이가 그보다 작아야 같다
RINGS = {"raw": "RAW_N", "window": "WIN_N", "pairs": "PAIR_N", "results": "RES_N", "b_hist": "BH_N"}
MAXLEN = collections.defaultdict(int)      # 모든 판에서 파이썬 deque 가 가장 길었던 때 (점을 넣은 뒤)
_F32 = struct.Struct("<f")


def f32(v):
    """C 에 넘어가는 float 와 같은 값 (파이썬에도 이 값을 넣는다)"""
    return _F32.unpack(_F32.pack(v))[0]


def check(name, got, want=True, tol=None):
    ok = abs(got - want) <= tol if tol is not None else got == want
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {got}" + ("" if ok else f" (기대 {want})"))
    (PASSES if ok else FAILS).append(name)
    return ok


def py_trip(text):
    """파이썬의 끈 까닭(문장) -> C 의 enum ufuse_trip"""
    if not text:
        return 0
    if "모두" in text:
        return 3
    if "벗어남" in text:
        return 1
    if "보정량" in text:
        return 2
    return -1


def diff2(a, b):
    return max(abs(a[0] - b[0]), abs(a[1] - b[1]))


def fmt(v):
    if v is None:
        return "None"
    if isinstance(v, tuple):
        return "(" + ", ".join(f"{float(x):.6f}" for x in v) + ")"
    if isinstance(v, float):
        return f"{v:.6f}"
    return str(v)


# --------------------------------------------------------------------------------------------- C 쪽
class Stats(ctypes.Structure):
    """ufuse.h 의 struct ufuse_stats (칸 순서 그대로). 자리가 맞는지는 C 의 sizeof/offsetof 와 비교한다"""
    _fields_ = [("b_x", ctypes.c_float), ("b_y", ctypes.c_float), ("b0_x", ctypes.c_float), ("b0_y", ctypes.c_float),
                ("rate_x", ctypes.c_float), ("rate_y", ctypes.c_float), ("delta", ctypes.c_float),
                ("last_innov", ctypes.c_float),
                ("n_ok", ctypes.c_uint32), ("n_rej", ctypes.c_uint32), ("last_ok_ms", ctypes.c_uint32),
                ("has_base", ctypes.c_bool), ("started", ctypes.c_bool), ("frozen", ctypes.c_bool),
                ("tripped", ctypes.c_uint8)]


LAYOUT_C = r"""/* test_ufuse.py 가 시험 때만 만든다: struct ufuse_stats 의 크기와 칸 자리 (ctypes 쪽과 맞는지 보려고) */
#include <stddef.h>
#include <stdint.h>
#include "ufuse.h"

uint32_t test_ufuse_layout(uint32_t i);

static const uint32_t layout[] = {
    (uint32_t)sizeof(struct ufuse_stats),
@FIELDS@
};

uint32_t test_ufuse_layout(uint32_t i)
{
    return i < sizeof(layout) / sizeof(layout[0]) ? layout[i] : 0xFFFFFFFFu;
}
"""


def compiler():
    if os.environ.get("CC"):
        return shlex.split(os.environ["CC"], posix=sys.platform != "win32")
    if shutil.which("gcc"):
        return ["gcc"]
    if importlib.util.find_spec("ziglang") is not None:
        return [sys.executable, "-m", "ziglang", "cc"]
    return ["gcc"]


def build():
    """ufuse.c + 자리 확인용 작은 C 파일 -> DLL (Windows) 또는 .so"""
    out_dir = Path(tempfile.mkdtemp(prefix="ufuse_"))
    helper = out_dir / "ufuse_layout.c"
    fields = "\n".join(f"    (uint32_t)offsetof(struct ufuse_stats, {name})," for name, _ in Stats._fields_)
    helper.write_text(LAYOUT_C.replace("@FIELDS@", fields), encoding="utf-8")
    out = out_dir / ("ufuse.dll" if sys.platform == "win32" else "libufuse.so")
    subprocess.run(compiler() + ["-O2", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fPIC", "-shared", f"-I{HERE}",
                                 "-o", str(out), str(HERE / "ufuse.c"), str(helper)]
                   + ([] if sys.platform == "win32" else ["-lm"]), check=True)
    lib = ctypes.CDLL(str(out))
    fl, pf, u32 = ctypes.c_float, ctypes.POINTER(ctypes.c_float), ctypes.c_uint32
    for name, res, args in (("ufuse_reset", None, []),
                            ("ufuse_set_base", None, [fl, fl, fl]),
                            ("ufuse_add", ctypes.c_int, [u32, fl, fl, fl, fl]),
                            ("ufuse_start", ctypes.c_bool, [u32, pf, pf]),
                            ("ufuse_to_map", None, [fl, fl, pf, pf]),
                            ("ufuse_vel_to_map", None, [fl, fl, pf, pf]),
                            ("ufuse_vel_to_ned", None, [fl, fl, pf, pf]),
                            ("ufuse_drift_rate", None, [pf, pf]),
                            ("ufuse_set_use", None, [ctypes.c_bool]),
                            ("ufuse_yaw0", fl, []),
                            ("ufuse_get", ctypes.POINTER(Stats), []),
                            ("test_ufuse_layout", u32, [u32])):
        fn = getattr(lib, name)
        fn.restype = res
        fn.argtypes = args
    return lib


class Fw:
    """C 쪽 (ufuse.c). 상태가 전역 하나라서 한 번에 한 판만 돌린다"""

    def __init__(self, lib):
        self.lib = lib

    def _two(self, fn, *args):
        x, y = ctypes.c_float(), ctypes.c_float()
        fn(*args, ctypes.byref(x), ctypes.byref(y))
        return x.value, y.value

    def to_map(self, n, e):
        return self._two(self.lib.ufuse_to_map, n, e)

    def vel_to_map(self, vn, ve):
        return self._two(self.lib.ufuse_vel_to_map, vn, ve)

    def vel_to_ned(self, vx, vy):
        return self._two(self.lib.ufuse_vel_to_ned, vx, vy)

    def drift_rate(self):
        return self._two(self.lib.ufuse_drift_rate)

    def start(self, ms):
        x, y = ctypes.c_float(), ctypes.c_float()
        ok = self.lib.ufuse_start(ms, ctypes.byref(x), ctypes.byref(y))
        return (x.value, y.value) if ok else None

    def get(self):
        s = self.lib.ufuse_get().contents
        return {name: getattr(s, name) for name, _ in Stats._fields_}


# --------------------------------------------------------------------------------------------- 한 판
class Run:
    """같은 사건을 C 와 파이썬에 같이 넣고 점마다 비교한다.
    사건: ("base", n0, e0, yaw0), ("add", ms, ux, uy, fc_n, fc_e, fc_age), ("start", ms), ("use", ms, 켬), ("mark", ms, 이름)
    t_off: C 에 넘기는 시각에 더하는 값 (uint32 넘어감 시험). 파이썬은 그대로"""

    def __init__(self, fw, name, t_off=0, wall=None):
        self.fw, self.name, self.t_off, self.wall = fw, name, t_off, wall or {}
        fw.lib.ufuse_reset()
        self.py = g.UwbFusion()
        for const in ("PAIR_MIN_S", "PAIR_MAX_S", "WINDOW_S", "INIT_S", "TRIP_WINDOW_S", "TRIP_DRIFT_S"):
            v = getattr(g.UwbFusion, const)
            exact = Fraction(round(v * 1000), 1000)
            if Fraction(v) != exact:              # 0.8 처럼 이진 소수로 딱 안 떨어지는 것만
                setattr(self.py, const, exact)
        self.n = 0
        self.codes = collections.Counter()        # (파이썬 결과, C 결과) -> 개수
        self.worst = collections.defaultdict(float)
        self.bad = collections.Counter()          # 칸 -> 허용을 넘은(또는 다른) 줄 수
        self.first = {}                           # 칸 -> 처음 다른 곳
        self.near = 0                             # 문턱 1 mm 안 줄
        self.closest = float("inf")               # 문턱에 가장 가까웠던 |차이 - 0.30|
        self.split = None                        # 문턱 근처에서 결과가 갈린 곳 (그 뒤는 비교 안 함)
        self.after_split = 0
        self.starts = []                          # (ms, 파이썬, C)
        self.trips = []                           # (ms, 파이썬 까닭, C 까닭): 바뀔 때마다
        self._trip = (0, 0)
        self.marks = {}
        self.grids = 0

    def pt(self, ms):
        return Fraction(ms, 1000)

    def cms(self, ms):
        return (ms + self.t_off) & 0xFFFFFFFF

    def when(self, ms):
        return f"{self.wall[ms]} ({ms} ms)" if ms in self.wall else f"{ms} ms"

    # ---- 비교
    def _close(self, field, diff, tol, where, pv, cv):
        if diff > self.worst[field]:
            self.worst[field] = diff
        if diff > tol:
            self.bad[field] += 1
            self.first.setdefault(field, f"{where}: 파이썬 {fmt(pv)} / C {fmt(cv)} (차이 {diff:.3g})")

    def _same(self, field, pv, cv, where):
        if pv != cv:
            self.bad[field] += 1
            self.first.setdefault(field, f"{where}: 파이썬 {fmt(pv)} / C {fmt(cv)}")

    def compare(self, where, ms):
        p, s = self.py, self.fw.get()
        cb = (s["b_x"], s["b_y"])
        self._same("시작함", p.b is not None, bool(s["started"]), where)
        self._same("원점 있음", p.base is not None, bool(s["has_base"]), where)
        if p.b is not None and s["started"]:
            self._close("b", diff2(p.b, cb), TOL_B, where, p.b, cb)
        if p.b0 is not None and s["started"]:
            self._close("b0", diff2(p.b0, (s["b0_x"], s["b0_y"])), TOL_B, where, p.b0, (s["b0_x"], s["b0_y"]))
        self._close("delta", abs(p.delta - s["delta"]), TOL_DELTA, where, p.delta, s["delta"])
        self._close("rate", diff2(p.rate, (s["rate_x"], s["rate_y"])), TOL_RATE, where, p.rate,
                    (s["rate_x"], s["rate_y"]))
        pr, cr = p.drift_rate(), self.fw.drift_rate()
        self._close("밀림 빠르기", diff2(pr, cr), TOL_RATE, where, tuple(pr), cr)
        self._close("마지막 차이", abs(p.last_innov - s["last_innov"]), TOL_INNOV, where, p.last_innov, s["last_innov"])
        self._same("frozen", bool(p.frozen), bool(s["frozen"]), where)
        trip = (py_trip(p.tripped), s["tripped"])
        self._same("끈 까닭", trip[0], trip[1], where)
        self._same("n_ok", p.n_ok, s["n_ok"], where)
        self._same("n_rej", p.n_rej, s["n_rej"], where)
        want_ok = 0 if p.n_ok == 0 else self.cms(int(p.last_ok_t * 1000))
        self._same("마지막 받은 시각", want_ok, s["last_ok_ms"], where)
        if trip != self._trip:
            self.trips.append((ms, trip[0], trip[1]))
            self._trip = trip

    def grid(self, where):
        """FC 위치·속도 격자를 지도로, 지도 속도 격자를 FC 로"""
        p, fw = self.py, self.fw
        if p.base is None:
            return
        self.grids += 1
        n0, e0, th = p.base
        self._close("yaw0", abs(-th - fw.lib.ufuse_yaw0()), 1e-6, where, -th, fw.lib.ufuse_yaw0())
        for dn in GRID_P:
            for de in GRID_P:
                n, e = f32(n0 + dn), f32(e0 + de)
                self._close("to_map", diff2(p.to_room(n, e), fw.to_map(n, e)), TOL_MAP,
                            f"{where} to_map({n!r}, {e!r})", p.to_room(n, e), fw.to_map(n, e))
        rx, ry = p.drift_rate()
        for a in GRID_V:
            for b in GRID_V:
                vx, vy = p.vel_to_room(a, b)
                want = (vx + rx, vy + ry)
                self._close("vel_to_map", diff2(want, fw.vel_to_map(a, b)), TOL_MAP,
                            f"{where} vel_to_map({a}, {b})", want, fw.vel_to_map(a, b))
                self._close("vel_to_ned", diff2(p.vel_to_ned(a, b), fw.vel_to_ned(a, b)), TOL_MAP,
                            f"{where} vel_to_ned({a}, {b})", p.vel_to_ned(a, b), fw.vel_to_ned(a, b))

    # ---- 사건
    def set_base(self, n0, e0, yaw0):
        n0, e0, yaw0 = f32(n0), f32(e0), f32(yaw0)
        self.py.set_base(n0, e0, yaw0)
        self.fw.lib.ufuse_set_base(n0, e0, yaw0)
        self.grid(f"{self.name} set_base({n0!r}, {e0!r}, {yaw0!r})")

    def add(self, ms, ux, uy, fc_n, fc_e, fc_age=0.02):
        ux, uy, fc_n, fc_e = f32(ux), f32(uy), f32(fc_n), f32(fc_e)
        where = f"{self.name} {self.when(ms)} add(ux={ux!r}, uy={uy!r}, fc_n={fc_n!r}, fc_e={fc_e!r})"
        frozen = self.py.frozen
        rp = self.py.add(self.pt(ms), ux, uy, 0, fc_n, fc_e, fc_age)
        rc = RESULT_NAME.get(self.fw.lib.ufuse_add(self.cms(ms), ux, uy, fc_n, fc_e), "?")
        self.n += 1
        self.codes[(rp, rc)] += 1
        for name in RINGS:
            MAXLEN[name] = max(MAXLEN[name], len(getattr(self.py, name)))
        if self.split is not None:
            self.after_split += 1
            return rp, rc
        gated = rp in ("ok", "reject") and not frozen
        if gated:
            self.closest = min(self.closest, abs(self.py.last_innov - GATE))
        near = gated and abs(self.py.last_innov - GATE) <= GATE_BAND
        self.near += near
        if rp != rc:
            if near:
                self.split = f"{where}: 파이썬 {rp} (차이 {self.py.last_innov:.9f}) / C {rc}"
                return rp, rc
            self.bad["결과"] += 1
            self.first.setdefault("결과", f"{where}: 파이썬 {rp} (차이 {self.py.last_innov:.4f}) / C {rc}")
        self.compare(where, ms)
        if self.n % 50 == 0:
            self.grid(where)
        return rp, rc

    def start(self, ms):
        where = f"{self.name} {self.when(ms)} start"
        rp = self.py.start(self.pt(ms))
        rc = self.fw.start(self.cms(ms))
        self.starts.append((ms, rp, rc))
        if self.split is not None:
            return
        self._same("start 됨", rp is not None, rc is not None, where)
        if rp is not None and rc is not None:
            self._close("start 옮긴 양", diff2(rp, rc), TOL_B, where, rp, rc)
        self.compare(where, ms)
        self.grid(where)

    def set_use(self, ms, on):
        """파이썬 쪽은 N6Goto.set_uwb_use 의 노트북 판(태그 판이 아닐 때)이 UwbFusion 에 하는 것과 같다.
        그 메서드를 직접 부르지 않는 까닭: 화면·링크 상태(tag_mode, link 등)를 보므로 빈 객체로는 못 부른다"""
        self.py.set_use(on)                       # 파이썬 UwbFusion.set_use = 태그 ufuse_set_use
        self.fw.lib.ufuse_set_use(on)
        if self.split is not None:
            return
        where = f"{self.name} {self.when(ms)} set_use({on})"
        self.compare(where, ms)
        self.grid(where)

    def mark(self, ms, name):
        s = self.fw.get()
        self.marks[name] = {"ms": ms, "py_b": self.py.b, "c_b": (s["b_x"], s["b_y"]) if s["started"] else None,
                            "py_delta": self.py.delta, "c_delta": s["delta"],
                            "py_trip": py_trip(self.py.tripped), "c_trip": s["tripped"],
                            "py_frozen": bool(self.py.frozen), "c_frozen": bool(s["frozen"])}

    def play(self, events):
        for ev in events:
            kind = ev[0]
            if kind == "base":
                self.set_base(*ev[1:])
            elif kind == "add":
                self.add(*ev[1:])
            elif kind == "start":
                self.start(ev[1])
            elif kind == "use":
                self.set_use(ev[1], ev[2])
            elif kind == "mark":
                self.mark(ev[1], ev[2])
        self.grid(f"{self.name} 끝")
        return self

    # ---- 결과
    def report(self):
        nm = self.name
        codes = ", ".join(f"{a}/{b} {n}" for (a, b), n in sorted(self.codes.items()))
        print(f"\n--- {nm}: 점 {self.n}개 (파이썬/C 결과: {codes}), 격자 비교 {self.grids}번")
        check(f"{nm}: 결과가 다른 줄 (문턱 1 mm 안 빼고)", self.bad["결과"], 0)
        for field, tol in (("b", TOL_B), ("b0", TOL_B), ("delta", TOL_DELTA), ("rate", TOL_RATE),
                           ("밀림 빠르기", TOL_RATE), ("마지막 차이", TOL_INNOV), ("start 옮긴 양", TOL_B),
                           ("to_map", TOL_MAP), ("vel_to_map", TOL_MAP), ("vel_to_ned", TOL_MAP), ("yaw0", 1e-6)):
            check(f"{nm}: {field} 가장 큰 차이", float(f"{self.worst[field]:.3g}"), 0.0, tol=tol)
        same = ("시작함", "원점 있음", "frozen", "끈 까닭", "n_ok", "n_rej", "마지막 받은 시각", "start 됨")
        check(f"{nm}: frozen, 끈 까닭, n_ok, n_rej, 시작 여부, 마지막 받은 시각, start 성공이 다른 곳",
              sum(self.bad[f] for f in same), 0)
        print(f"      문턱 0.30 m 에서 1 mm 안인 줄 {self.near}개 (따로 셈, 가장 가까운 것 {self.closest * 1000:.3f} mm), "
              + (f"거기서 결과가 갈림 -> 뒤 {self.after_split}점은 비교 안 함: {self.split}" if self.split
                 else "결과가 갈린 곳 없음"))
        print("      start: " + "; ".join(
            f"{self.when(ms)} 파이썬 {fmt(rp)} / C {fmt(rc)}" for ms, rp, rc in self.starts))
        print("      안전장치 (파이썬/C): " + ("; ".join(
            f"{self.when(ms)} {TRIP_NAME.get(a, a)}/{TRIP_NAME.get(b, b)}" for ms, a, b in self.trips) or "안 걸림"))
        p, s = self.py, self.fw.get()
        if p.b is not None:
            print(f"      끝: b 파이썬 {fmt(p.b)} / C {fmt((s['b_x'], s['b_y']))}, delta {math.degrees(p.delta):.3f} / "
                  f"{math.degrees(s['delta']):.3f} 도, rate {fmt(p.rate)} / {fmt((s['rate_x'], s['rate_y']))}, "
                  f"n_ok {p.n_ok}/{s['n_ok']}, n_rej {p.n_rej}/{s['n_rej']}")
        for field, desc in self.first.items():
            print(f"      처음 다른 곳 [{field}] {desc}")


# --------------------------------------------------------------------------------------------- 1) 기록 다시 넣기
def replay_events(path, toggles=False):
    """기록 CSV -> 사건. toggles: 기록에서 frozen 이 1 -> 0 이 된 줄 앞에서 set_use(True) (사람이 다시 켬)"""
    with open(path, encoding="utf-8", newline="") as fh:
        rows = list(csv.DictReader(fh))

    def valid(r):
        return r["status"] == "0" and 0.0 <= float(r["fc_age"]) <= 0.5

    first = next(r for r in rows if valid(r))
    events, wall = [("base", float(first["fc_n"]), float(first["fc_e"]), YAW0_LOG)], {}
    prev_armed, prev_frozen = "0", "0"
    for r in rows:
        ms = round(float(r["t"]) * 1000)
        wall.setdefault(ms, r["wall"])
        if r["armed"] == "1" and prev_armed != "1":
            events.append(("start", ms))
        if toggles and r["frozen"] == "0" and prev_frozen == "1":
            events.append(("use", ms, True))
        prev_armed, prev_frozen = r["armed"], r["frozen"]
        if valid(r):
            events.append(("add", ms, float(r["uwb_x"]), float(r["uwb_y"]), float(r["fc_n"]), float(r["fc_e"]),
                           float(r["fc_age"])))
    return events, wall


# --------------------------------------------------------------------------------------------- 2) 만든 비행
class Sim:
    """참값 p(지도)로 FC 위치와 UWB 를 만든다. 120 ms 마다 한 점 (태그가 ufuse_add 를 부르는 빠르기).
    FC: q = Rot(-DELTA)(p - b(t)), fc = FC0 + Rot(YAW0) q + 2 mm 잡음,  b(t) = 처음 자리 + 밀림 3 cm/s x t
    UWB: p + 3 cm 잡음, 3 % 는 0.5~1.4 m 튐, 5 % 는 태그가 버림(넣지 않음). mirror: y 부호가 뒤집힘 (좌우 바뀐 앵커)"""
    YAW0 = 0.7
    DELTA = math.radians(4.0)
    # 밀림 1.5 cm/s (11-28 실제 비행은 시작 뒤 최대 0.45 m / 약 2분, 11-29 는 1.16 cm/s). 3 cm/s 는 creep_events
    DRIFT = (0.015 * math.cos(-0.9), 0.015 * math.sin(-0.9))
    FC0 = (12.3, -4.6)
    STEP_MS = 120
    SPEED = 0.4

    def __init__(self, seed):
        self.rnd = random.Random(seed)
        self.ev = []
        self.ms = 1000
        self.p = [0.3, -0.2]
        self.p0 = tuple(self.p)
        self.mirror = False

    def fix(self):
        r = self.rnd
        t = self.ms / 1000.0
        bx, by = self.p0[0] + self.DRIFT[0] * t, self.p0[1] + self.DRIFT[1] * t
        qx, qy = g.rot(-self.DELTA, self.p[0] - bx, self.p[1] - by)
        dn, de = g.rot(self.YAW0, qx, qy)
        n, e = self.FC0[0] + dn + r.gauss(0, 0.002), self.FC0[1] + de + r.gauss(0, 0.002)
        ux, uy = self.p[0] + r.gauss(0, 0.03), (-self.p[1] if self.mirror else self.p[1]) + r.gauss(0, 0.03)
        if r.random() < 0.03:
            d, a = r.uniform(0.5, 1.4), r.uniform(-math.pi, math.pi)
            ux, uy = ux + d * math.cos(a), uy + d * math.sin(a)
        if r.random() < 0.05:
            return
        self.ev.append(("add", self.ms, ux, uy, n, e, 0.02))

    def tick(self):
        self.ms += self.STEP_MS
        self.fix()

    def hold(self, s):
        for _ in range(round(s * 1000 / self.STEP_MS)):
            self.tick()

    def gap(self, s):
        self.ms += round(s * 1000 / self.STEP_MS) * self.STEP_MS

    def go(self, x, y):
        step = self.SPEED * self.STEP_MS / 1000.0
        while True:
            dx, dy = x - self.p[0], y - self.p[1]
            d = math.hypot(dx, dy)
            if d <= step:
                self.p = [x, y]
                self.tick()
                return
            self.p = [self.p[0] + dx / d * step, self.p[1] + dy / d * step]
            self.tick()

    def put(self, kind, *args):
        self.ev.append((kind, self.ms) + args)


def synthetic_events(seed):
    s = Sim(seed)
    s.hold(0.6)                                   # 원점 전: 둘 다 skip
    s.ev.append(("base", s.FC0[0], s.FC0[1], s.YAW0))
    s.hold(3.0)                                   # 바닥: wait
    s.put("start")                                # 시동
    for x, y in ((1.5, -0.2), (1.5, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.5, -1.0), (0.3, 0.0)):
        s.go(x, y)
        s.hold(2.0)
    s.put("use", False)                           # 사람이 끔: b, delta 그대로
    s.put("mark", "off_start")
    s.go(1.2, 0.8)
    s.hold(3.0)
    s.put("mark", "off_end")
    s.put("use", True)
    s.hold(2.0)
    s.gap(2.2)
    s.put("mark", "after_gap")
    s.put("start")                                # 끊긴 바로 뒤: 최근 1.5 s 에 점이 없음 -> 못 함
    s.hold(1.0)
    s.put("start")                                # 날던 중 다시 맞춤
    for x, y in ((-0.8, 0.0), (1.4, 0.3), (0.0, 0.0)):
        s.go(x, y)
        s.hold(1.0)
    s.hold(1.0)
    s.put("mark", "before_mirror")
    s.mirror = True                               # 좌우가 뒤집힌 UWB
    for x, y in ((0.0, 1.0), (0.0, -1.0), (0.0, 1.0), (0.0, 0.0)):
        s.go(x, y)
    s.put("mark", "mirror_end")
    s.mirror = False
    s.hold(2.0)
    s.put("start")
    s.put("use", True)
    for x, y in ((0.8, 0.0), (0.0, 0.0)):
        s.go(x, y)
        s.hold(1.0)
    s.put("mark", "end")
    return s.ev


def synthetic_checks(run):
    """만든 비행에서 둘 다 해야 하는 일"""
    m, nm = run.marks, run.name
    a, b = m["off_start"], m["off_end"]
    check(f"{nm}: 보정을 끈 동안 b, delta 그대로 (파이썬, C)",
          (a["py_b"] == b["py_b"] and a["py_delta"] == b["py_delta"], a["c_b"] == b["c_b"] and a["c_delta"] == b["c_delta"]),
          (True, True))
    gap = [(rp, rc) for ms, rp, rc in run.starts if ms == m["after_gap"]["ms"]]
    check(f"{nm}: 2.2 s 끊긴 바로 뒤 다시 맞춤은 둘 다 못 함 (최근 1.5 s 에 3점 미만)", gap, [(None, None)])
    check(f"{nm}: 나머지 start 는 둘 다 됨", all(rp is not None and rc is not None for ms, rp, rc in run.starts
                                                if ms != m["after_gap"]["ms"]), True)
    bm = m["before_mirror"]
    check(f"{nm}: 뒤집힌 구간 전에는 안전장치 안 걸림 (파이썬, C)", (bm["py_trip"], bm["c_trip"]), (0, 0))
    check(f"{nm}: 뒤집힌 구간 전 delta 가 놓은 방향 4도 근처 (파이썬)", round(math.degrees(bm["py_delta"]), 2), 4.0, tol=1.5)
    check(f"{nm}: 뒤집힌 구간 전 delta 가 놓은 방향 4도 근처 (C)", round(math.degrees(bm["c_delta"]), 2), 4.0, tol=1.5)
    me = m["mirror_end"]
    check(f"{nm}: 좌우가 뒤집힌 구간에서 둘 다 안전장치가 걸리고 까닭이 같음",
          (me["py_frozen"], me["c_frozen"], me["py_trip"] != 0, me["py_trip"] == me["c_trip"]), (True, True, True, True))
    check(f"{nm}: 튀는 점을 둘 다 버림 (reject/reject 수 > 0)", run.codes[("reject", "reject")] > 0, True)
    check(f"{nm}: 원점 전 점은 둘 다 skip", run.codes[("skip", "skip")] > 0, True)


def circle_events(seed):
    """쉬지 않고 원을 40 s 돈다 (반지름 1 m, 0.4 m/s): 점마다 방향 비교 구간이 생겨 pairs 가 가장 많이 찬다"""
    s = Sim(seed)
    s.ev.append(("base", s.FC0[0], s.FC0[1], s.YAW0))
    s.hold(3.0)
    s.put("start")
    s.go(1.3, 0.0)
    cx, cy, r = 0.3, 0.0, 1.0
    a, step = 0.0, s.SPEED * s.STEP_MS / 1000.0 / r
    for _ in range(round(40000 / s.STEP_MS)):
        a += step
        s.p = [cx + r * math.cos(a), cy + r * math.sin(a)]
        s.tick()
    s.hold(2.0)
    return s.ev


class CreepSim(Sim):
    DRIFT = (0.03, -0.01)           # 3.2 cm/s: 10 s 에 0.32 m (빨리 바뀜 0.5 m 는 안 걸림), 40 s 에 1.3 m


def creep_events(seed):
    """제자리에서 FC 가 3 cm/s 로 꾸준히 밀림 40 s: 둘 다 끝까지 따라가고 안전장치는 안 걸려야 한다"""
    s = CreepSim(seed)
    s.ev.append(("base", s.FC0[0], s.FC0[1], s.YAW0))
    s.hold(3.0)
    s.put("start")
    s.hold(40.0)
    s.put("mark", "end")
    return s.ev


def test_gate(fw):
    """UWB 를 파이썬이 예상한 자리에서 정한 거리만큼 떨어뜨려 넣는다 (그 거리 = 파이썬의 차이).
    문턱 밖 1 mm 넘게 떨어진 것은 결과가 같아야 하고, 1 mm 안(0.2995, 0.3005)도 float 오차보다 훨씬 멀어서 같아야 한다.
    마지막 한 점은 딱 0.30 m: C(float)와 파이썬(double)이 갈려도 되는 경우 (갈리면 따로 셈)"""
    run = Run(fw, "문턱 시험 (차이를 0.30 m 둘레로 맞춘 점)")
    n0, e0 = 3.0, -1.0
    run.set_base(n0, e0, 0.4)
    ms = 1000
    for _ in range(12):                         # 바닥에서 시작 자리
        ms += 120
        run.add(ms, 0.5, -0.3, n0, e0)
    run.start(ms)
    probes = (0.2985, 0.3015, 0.2995, 0.3005, 0.25, 0.35, 0.2989, 0.3011)
    got = []

    def put(d, a):
        nonlocal ms
        ms += 120
        p = run.py
        t = Fraction(ms, 1000)
        dt = 0.25 if p.last_add_t is None else min(1.0, max(0.0, t - p.last_add_t))
        bx, by = p.b[0] + p.rate[0] * dt, p.b[1] + p.rate[1] * dt
        fn, fe = n0 + 0.01 * math.sin(ms / 700.0), e0       # FC 가 조금 흔들림
        qx, qy = p.q_of(f32(fn), f32(fe))
        dx, dy = g.rot(p.delta, qx, qy)
        return run.add(ms, dx + bx + d * math.cos(a), dy + by + d * math.sin(a), fn, fe)

    for k in range(96):
        d = probes[(k // 4) % len(probes)] if k % 4 == 0 else 0.0
        rp, rc = put(d, 0.7 * k)
        if d:
            got.append((d, rp, rc))
    rp, rc = put(GATE, 2.0)                       # 딱 문턱
    run.report()
    want = [(d, "ok" if d < GATE else "reject", "ok" if d < GATE else "reject") for d, _, _ in got]
    check("문턱 시험: 0.30 m 보다 작으면 ok, 크면 reject (파이썬, C 모두)", got == want, True)
    check("문턱 시험: 1 mm 안으로 센 줄 (0.2995, 0.3005 가 3번씩 + 딱 문턱 1번)", run.near, 7)
    print(f"      딱 0.30 m 인 점: 파이썬 {rp} / C {rc} (차이 파이썬 {run.py.last_innov!r}, "
          f"C {fw.get()['last_innov']!r}) " + ("- 갈림 (따로 셈)" if rp != rc else "- 같음"))
    check("문턱 시험: 안전장치 안 걸림", (run.py.tripped, fw.get()["tripped"]), ("", 0))


def test_rings():
    """파이썬 deque 가 가장 길었던 때가 C 고리 크기보다 작은가 (작아야 C 가 버리는 것 없이 같은 것을 갖는다)"""
    text = (HERE / "ufuse.c").read_text(encoding="utf-8")
    size = {}
    for name, cname in RINGS.items():
        m = re.search(rf"\b{cname}\s*=\s*(\d+)", text)
        if m:
            size[name] = int(m.group(1))
    if len(size) != len(RINGS):
        print("SKIP  ufuse.c 에서 고리 크기를 못 읽음")
        return
    line = ", ".join(f"{name} {MAXLEN[name]}/{size[name]}" for name in RINGS)
    check(f"고리 버퍼가 넘치지 않음 (파이썬 최대 길이/C 크기: {line})", all(MAXLEN[n] < size[n] for n in RINGS), True)


# --------------------------------------------------------------------------------------------- C 만
def test_layout(lib):
    print("\n--- 0) struct ufuse_stats 자리 (C 의 sizeof, offsetof 와 ctypes)")
    c = [lib.test_ufuse_layout(i) for i in range(len(Stats._fields_) + 1)]
    want = [ctypes.sizeof(Stats)] + [getattr(Stats, name).offset for name, _ in Stats._fields_]
    check("크기, 칸 15개의 자리", c, want)
    return c == want


def test_before_base(fw):
    print("\n--- 0) 원점 전 (ufuse.h 의 설명대로)")
    fw.lib.ufuse_reset()
    check("to_map 은 (0, 0)", fw.to_map(1.5, -2.0), (0.0, 0.0))
    check("ufuse_add 는 UF_SKIP", fw.lib.ufuse_add(1000, 0.1, 0.2, 1.0, 2.0), 0)
    check("밀림 빠르기 0, 원점 없음, 시작 안 함", (fw.drift_rate(), fw.get()["has_base"], fw.get()["started"]),
          ((0.0, 0.0), False, False))
    check("start 는 못 함", fw.start(1100), None)
    fw.lib.ufuse_set_base(1.0, 2.0, 0.3)
    check("set_base 뒤 yaw0", round(fw.lib.ufuse_yaw0(), 6), round(f32(0.3), 6))


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="backslashreplace")
    lib = build()
    fw = Fw(lib)
    if not test_layout(lib):
        print("\nstruct 자리가 달라 나머지 비교는 뜻이 없음")
        sys.exit(1)
    test_before_base(fw)

    print("\n=== 1) 실제 비행 기록 다시 넣기")
    logs = FLY / "logs"
    for stem, toggles, note in (("n6_goto_20261128_225844_uwb", False, "좋은 비행"),
                                ("n6_goto_20261128_222503_uwb", False, "여러 번, 22:44:57 에 UWB 가 튐"),
                                ("n6_goto_20261128_222503_uwb", True, "기록대로 다시 켬"),
                                ("n6_goto_20261128_184222_uwb", False, "앵커 좌우 뒤집힘")):
        path = logs / f"{stem}.csv"
        if not path.exists():
            print(f"SKIP  {path} 가 없음")
            continue
        events, wall = replay_events(path, toggles)
        name = f"기록 {stem[17:19]}:{stem[19:21]}:{stem[21:23]} ({note})"
        Run(fw, name, wall=wall).play(events).report()

    print("\n=== 2) 만든 비행")
    for seed, t_off, label in ((11, 0, "만든 비행 (씨앗 11)"),
                               (11, (1 << 32) - 40000, "만든 비행 (씨앗 11, C 시각이 40 s 에 uint32 를 넘어감)"),
                               (23, 0, "만든 비행 (씨앗 23)")):
        run = Run(fw, label, t_off).play(synthetic_events(seed))
        run.report()
        synthetic_checks(run)
    Run(fw, "만든 비행: 원 40 s (씨앗 5)").play(circle_events(5)).report()
    run = Run(fw, "만든 비행: 제자리 밀림 3 cm/s 40 s (씨앗 7)").play(creep_events(7))
    run.report()
    check("밀림 3 cm/s 40 s (1.2 m): 둘 다 안전장치 안 걸림 (v3.5: '모두 옮겨 감'은 뺐다, FC 밀림을 끝까지 따라감)",
          (not run.trips, run.py.tripped, fw.get()["tripped"]), (True, "", 0))

    print("\n=== 3) 문턱, 고리 버퍼")
    test_gate(fw)
    print()
    test_rings()

    print(f"\nPASS {len(PASSES)}개, FAIL {len(FAILS)}개")
    print(f"{'모두 통과' if not FAILS else '실패 ' + str(len(FAILS)) + '개: ' + ', '.join(FAILS)}")
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    main()
