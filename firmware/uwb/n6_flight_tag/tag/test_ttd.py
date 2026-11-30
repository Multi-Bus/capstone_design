r"""TT-D-ERG (tagf-v3.7, fcl.h 의 9) 를 PC 에서 시험한다.

    $env:CC = "C:\n6\venv\Scripts\python.exe -m ziglang cc"; C:\n6\venv\Scripts\python.exe -I -X utf8 tag\test_ttd.py [결과 폴더] [시험 ...]
    (컴파일러: CC 환경 변수, 없으면 gcc, 그것도 없으면 python -m ziglang cc. 시험 = core records ops step single multi hover
     review v37b v37b2 timing 가운데 몇 개만, 없으면 모두)

1) 충실도: 시뮬레이터 쪽 검증값 check_vectors_v2.json (4741개) 을 논문 값으로 double, float 둘 다. 기준은 그쪽
   check_vectors.py 의 설명과 같게 double 1e-12, float 1e-4 (그쪽 결과 double 5.7e-14, float 7.3e-5), saturated·binding 은
   모두 같아야. 방 크기 상수 다섯 (실행 중 값) 의 기본값, 바꾸기, 거절.
2) 기록: 4판 관 기록 (frames.h) 의 바이트, CRC, 거절, 받는 칸 고르기, 둘째 조각 고쳐 쓰기, 2판 빈 무늬와 섞이지 않음.
   DLL 두 벌로 상태·관 기록 -> 방송 조각 바이트 -> 받기 -> fcl 까지 (tag_f.c 흉내: fcl_test_shim.c).
3) 명령: op 11~14 와 거절 이유, TT-D-ERG 중 op 3/4/5/6/9, 기다림 5 s, 앵커 1 Poll 끊김, 7) 의 안전 (구역, FC 위치 늦음).
4) op 12 계단 응답 시험: 거절, 명령 경사, J 줄, 끝난 뒤 멈춤.
5) 1대 닫힌 고리 S1 (가상 장애물), FC 두 가지 (11-29 에 잰 0.36 + 0.24 s, test_tgoto 의 0.25 s).
6) 여러 대 (ttd_multisim.py, 기체마다 DLL 하나): S2 정면 바꾸기, S3 엇갈림 (X, 직각), S4 3대 돌려 바꾸기 (+ 가운데 지나기),
   S5 S2 에 한 대 3 s 방송 끊김, S6 시작 프레임 맞추기 (op 13 c), S7 6대 (안전만 판정, 도착은 기록).
7) 시간: 한 걸음 PC 시간 (이웃 0~5 + 장애물 8, 포화 다시 계산) 과 보드 어림.
8) 검토 A (도착 뒤 떠 있기), 9) 검토 B~E.
10) v3.7b 검토 1~10: Poll 끊김에도 날고 있는 이웃을 쥠, 보드 제어와 상관없는 '날고 있음' (상태 3, 관 AIR), 곧은 이동 중 이웃이
   뜨면 멈춤, TT-D-ERG 중 관 없이 나는 이웃이면 p^r 멈춤, 번호 겹침 (거절 14), 옛 이웃, op 1 이 FC 만을 지움, TT-D-ERG 속도 한도,
   (1) 에 fixA 가 서는 틈, p^v 가 선 자리 도착.
11) v3.7b 2차 검토: 상태 기록 [22] 과 받는 쪽 높이 규칙 (v3.7 이전 기록만, RAW_UWB 빼고), 같은 방송 = 같은 프레임, op 1 번호 겹침
   거절, 시험 보드·시동 꺼진 바닥 보드 옆 바꾸기·곧은 op 3, 관 없이 나는 이웃으로 멈춘 동안 도착 안 셈·풀리면 목표로 (op 4 면
   그대로, 조용해지면 10 s), 시작 프레임 벽 조건 R_a + 2 cm. 10) 의 3 에 TGOTO 4194304.
확인할 수 없는 것: 실제 FC (ArduCopter) 의 속도 반응과 가속 앞먹임, 실제 무선 손실 모양, 보드 계산 시간 (어림만).
"""
__test__ = False  # 스크립트로 실행한다. pytest 가 test_* 함수를 모으지 않게 한다.

import ctypes
import json
import math
import struct
import subprocess
import sys
import tempfile
import time
from collections import defaultdict
from pathlib import Path

from pymavlink.generator.mavcrc import x25crc

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ttd_multisim as ms  # noqa: E402

VECTORS = HERE / "check_vectors_v2.json"
TOL_D, TOL_F = 1e-12, 1e-4
NMAX = 64
R_A = 0.25
D_STATE, D_FC, D_ARMED, D_BASE, D_UWB, D_FENCE, D_HEIGHT, D_YAW, D_LANDING, D_SCRIPT, D_VALUE = range(1, 12)
F_ARRIVED, F_TTD, F_TTD_WAIT, F_STEP = 32, 65536, 131072, 262144
PASSES, FAILS, INFO = [], [], []
RESULTS = {}

HELPER = r"""
/* test_ttd.py 가 쓴다: 시간 재기와 크기 */
#include <time.h>
#include "ttderg.h"

double h_bench(const struct ttd_in *in, int reps, int use_float)
{
    struct ttd_out o;
    const clock_t t0 = clock();
    for (int i = 0; i < reps; ++i) {
        (void)(use_float ? ttd_tick_f(in, &o) : ttd_tick_d(in, &o));
    }
    return (double)(clock() - t0) / CLOCKS_PER_SEC / reps;
}

unsigned h_sizeof_in(void) { return (unsigned)sizeof(struct ttd_in); }
unsigned h_sizeof_out(void) { return (unsigned)sizeof(struct ttd_out); }
"""


class TtdIn(ctypes.Structure):
    _fields_ = [('dt', ctypes.c_double), ('a_max', ctypes.c_double), ('lag', ctypes.c_double), ('R_a', ctypes.c_double),
                ('v_max', ctypes.c_double), ('pv', ctypes.c_double * 2), ('pr', ctypes.c_double * 2),
                ('q', ctypes.c_double * 2), ('v', ctypes.c_double * 2), ('a', ctypes.c_double * 2),
                ('wall_lo', ctypes.c_double * 2), ('wall_hi', ctypes.c_double * 2),
                ('wall_mask', ctypes.c_uint32), ('n_held', ctypes.c_uint32), ('held', (ctypes.c_double * 5) * NMAX)]


class TtdOut(ctypes.Structure):
    _fields_ = [('pv_next', ctypes.c_double * 2), ('u', ctypes.c_double * 2), ('delta', ctypes.c_double),
                ('own', ctypes.c_double * 5), ('saturated', ctypes.c_uint32), ('binding', ctypes.c_uint32)]


def check(name, ok, detail=""):
    ok = bool(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f": {detail}" if detail != "" else ""), flush=True)
    (PASSES if ok else FAILS).append(name)


def info(text):
    print(f"INFO  {text}", flush=True)
    INFO.append(text)


def why(m):
    return ms.ack_why(m)


def to_in(d):
    s = TtdIn()
    for k in ("dt", "a_max", "lag", "R_a", "v_max"):
        setattr(s, k, d[k])
    for k in ("pv", "pr", "q", "v", "a", "wall_lo", "wall_hi"):
        getattr(s, k)[:] = d[k]
    s.wall_mask, s.n_held = d["wall_mask"], len(d["held"])
    for k, h in enumerate(d["held"]):
        s.held[k][:] = h
    return s


# ====================================================================== 1) 충실도
def build_core(out):
    helper = out / "ttd_helper.c"
    helper.write_text(HELPER, encoding="utf-8")
    dll = out / ("ttderg_test.dll" if sys.platform == "win32" else "libttderg_test.so")
    subprocess.run(ms.compiler() + ["-O2", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fPIC", "-shared", f"-I{HERE}",
                                    "-o", str(dll), str(HERE / "ttderg.c"), str(helper)], check=True)
    lib = ctypes.CDLL(str(dll))
    lib.ttd_param_get.argtypes = [ctypes.c_uint]
    lib.ttd_param_get.restype = ctypes.c_double
    lib.ttd_param_set.argtypes = [ctypes.c_uint, ctypes.c_double]
    lib.ttd_param_set.restype = ctypes.c_int
    lib.h_bench.argtypes = [ctypes.POINTER(TtdIn), ctypes.c_int, ctypes.c_int]
    lib.h_bench.restype = ctypes.c_double
    lib.ttd_step_clamp_set.argtypes = [ctypes.c_int]
    lib.ttd_step_clamp_set.restype = ctypes.c_int
    lib.ttd_step_clamp_get.restype = ctypes.c_int
    return lib


def params(lib):
    return [round(lib.ttd_param_get(i), 12) for i in range(5)]


def test_core(lib):
    print("\n--- 1) TT-D-ERG 충실도와 방 크기 상수")
    check("struct ttd_in 2720 B, ttd_out 크기 (v2 문서와 같음)", lib.h_sizeof_in() == 2720 and
          lib.h_sizeof_out() == ctypes.sizeof(TtdOut), (lib.h_sizeof_in(), lib.h_sizeof_out()))
    check("기본값 = 시험 방 값 (zeta_a 1.0, delta_a 0.1, s_perp 0.4, s_par 1.0, zeta_w 0.3)",
          params(lib) == [1.0, 0.1, 0.4, 1.0, 0.3], params(lib))
    lib.ttd_param_paper()
    check("ttd_param_paper = 논문 값 (4.0, 0.25, 1.0, 4.0, 1.0)", params(lib) == [4.0, 0.25, 1.0, 4.0, 1.0], params(lib))
    lib.ttd_param_room()
    bad = [(0, 0.1), (0, 0.105), (1, 0.995), (2, 0.0), (3, 0.005), (4, 0.01), (0, math.nan), (0, 10.5), (1, -0.1), (5, 1.0)]
    res = []
    for which, v in bad:
        before = params(lib)
        rc = lib.ttd_param_set(which, v)
        res.append((which, v, rc, params(lib) == before))
    check("ttd_param_set 거절 (zeta_a <= delta_a + 0.01, delta_a >= zeta_a - 0.01, s <= 0.01, zeta_w <= 0.02, NaN, > 10 m, "
          "음수, 없는 번호): -1, 값 그대로", all(rc == -1 and same for _, _, rc, same in res), res)
    ok = lib.ttd_param_set(0, 2.0) == 0 and lib.ttd_param_set(1, 0.5) == 0 and lib.ttd_param_set(4, 0.6) == 0
    check("ttd_param_set 받음 (zeta_a 2.0, delta_a 0.5, zeta_w 0.6)", ok and params(lib) == [2.0, 0.5, 0.4, 1.0, 0.6],
          params(lib))
    check("ttd_param_get 없는 번호 = NaN", math.isnan(lib.ttd_param_get(5)))
    lib.ttd_param_room()

    data = json.load(open(VECTORS, encoding="utf-8"))
    lib.ttd_param_paper()
    check("step_clamp (검토 A) 기본 2 (목표 항 거꾸로 풂), ttd_param_paper/room 이 바꾸지 않음, 3 은 거절 (-1, 그대로)",
          lib.ttd_step_clamp_get() == 2 and lib.ttd_step_clamp_set(3) == -1 and lib.ttd_step_clamp_get() == 2)
    lib.ttd_step_clamp_set(0)              # 검증값은 시뮬레이터 v2 그대로의 식으로 (고침 끔)
    worst = defaultdict(lambda: dict(pv_next=0., u=0., own=0., delta=0., flag=0, n=0, err=0))
    for r in data["records"]:
        s = to_in(r["inp"])
        for fn, key in ((lib.ttd_tick_d, "double"), (lib.ttd_tick_f, "float")):
            o = TtdOut()
            w = worst[(key, r["set"])]
            w["n"] += 1
            if fn(ctypes.byref(s), ctypes.byref(o)) != 0:
                w["err"] += 1
                continue
            w["pv_next"] = max(w["pv_next"], *(abs(o.pv_next[j] - r["out"]["pv_next"][j]) for j in range(2)))
            w["u"] = max(w["u"], *(abs(o.u[j] - r["out"]["u"][j]) for j in range(2)))
            w["own"] = max(w["own"], *(abs(o.own[j] - r["out"]["own"][j]) for j in range(5)))
            if r["out"]["delta"] is not None and math.isfinite(o.delta):
                w["delta"] = max(w["delta"], abs(o.delta - r["out"]["delta"]))
            w["flag"] += int(o.saturated != r["out"]["saturated"] or o.binding != r["out"]["binding"])
    total = sum(w["n"] for (k, _), w in worst.items() if k == "double")
    check("검증값 수 4741 (묶음 A~F)", total == 4741 and len(data["records"]) == 4741, total)
    for key, tol in (("double", TOL_D), ("float", TOL_F)):
        for name in sorted({s for k, s in worst if k == key}):
            w = worst[(key, name)]
            mx = max(w["pv_next"], w["u"], w["own"], w["delta"])
            check(f"{key:6s} 묶음 {name} ({w['n']}개): 최대 차이 <= {tol:g}, saturated·binding 같음, 오류 없음",
                  mx <= tol and w["flag"] == 0 and w["err"] == 0,
                  f"pv_next {w['pv_next']:.1e} u {w['u']:.1e} own {w['own']:.1e} delta {w['delta']:.1e} "
                  f"다름 {w['flag']}")
        RESULTS[f"vectors_{key}"] = max(max(w["pv_next"], w["u"], w["own"], w["delta"])
                                        for (k, _), w in worst.items() if k == key)
    # 실행 중 값이 실제로 쓰이는지: 묶음 C (가상 장애물) 하나를 시험 방 값으로
    rec = next(r for r in data["records"] if r["set"] == "C" and len(r["inp"]["held"]) > 0 and
               abs(r["out"]["pv_next"][0] - r["inp"]["pv"][0]) > 1e-4)
    s = to_in(rec["inp"])
    o1, o2 = TtdOut(), TtdOut()
    lib.ttd_tick_d(ctypes.byref(s), ctypes.byref(o1))
    lib.ttd_param_room()
    lib.ttd_tick_d(ctypes.byref(s), ctypes.byref(o2))
    check("방 크기 상수가 실제로 쓰임: 같은 입력에 시험 방 값이면 결과가 다름, 논문 값으로 되돌리면 검증값 그대로",
          abs(o1.delta - o2.delta) > 1e-6 and abs(o1.delta - rec["out"]["delta"]) < TOL_D,
          f"delta 논문 {o1.delta:.6f} / 시험 방 {o2.delta:.6f} / 검증값 {rec['out']['delta']:.6f}")
    bad = TtdIn()
    bad.dt = 0.0
    o = TtdOut()
    check("dt = 0: ttd_tick_d 가 -1 (출력 안 씀)", lib.ttd_tick_d(ctypes.byref(bad), ctypes.byref(o)) == -1)

    # 검토 A: step_clamp 는 pv_next 만, 그것도 목표 근처 걸음에서만 바꾼다.
    #   2 (v3.7b 검토 fixA): |e + h rho_o| <= ETA + h (e = pv - pr, h = dt delta, rho_o = 이웃·벽 항: v2 의 걸음에서 목표 항을 뺀 것)
    #   1: |er| < h
    def near2(r, o0):
        h = r["inp"]["dt"] * max(o0.delta, 0.0)
        pv, pr = r["inp"]["pv"], r["inp"]["pr"]
        if h <= 0.0:
            return False
        en = math.dist(pr, pv)
        den = max(en, 0.10)
        rho_o = [(o0.pv_next[j] - pv[j]) / h - (pr[j] - pv[j]) / den for j in range(2)]
        w = [pv[j] - pr[j] + h * rho_o[j] for j in range(2)]
        return math.hypot(*w) <= 0.10 + h + 1e-9

    lib.ttd_param_paper()
    for mode, near in ((2, near2), (1, lambda r, o0: math.dist(r["inp"]["pr"], r["inp"]["pv"]) <
                                   r["inp"]["dt"] * max(o0.delta, 0.0) + 1e-12)):
        changed, wrong, other = 0, [], 0
        for r in data["records"]:
            s = to_in(r["inp"])
            o0, o1 = TtdOut(), TtdOut()
            lib.ttd_step_clamp_set(0)
            lib.ttd_tick_d(ctypes.byref(s), ctypes.byref(o0))
            lib.ttd_step_clamp_set(mode)
            lib.ttd_tick_d(ctypes.byref(s), ctypes.byref(o1))
            other += int(any(o0.u[j] != o1.u[j] for j in range(2)) or any(o0.own[j] != o1.own[j] for j in range(5)) or
                         not (o0.delta == o1.delta or (math.isnan(o0.delta) and math.isnan(o1.delta))) or
                         o0.binding != o1.binding or o0.saturated != o1.saturated)
            if any(abs(o0.pv_next[j] - o1.pv_next[j]) > 1e-12 for j in range(2)):
                changed += 1
                if not near(r, o0):
                    wrong.append((r["set"], math.dist(r["inp"]["pr"], r["inp"]["pv"]), o0.delta))
        RESULTS[f"clamp_changed_{mode}"] = changed
        check(f"검토 A step_clamp {mode}: 검증값 4741개 가운데 pv_next 가 바뀐 것은 모두 목표 근처 걸음 "
              f"({'|e + dt delta rho_o| <= ETA + dt delta (v3.7b fixA)' if mode == 2 else '|er| < dt delta'}), "
              f"u·own·delta·binding·saturated 는 모두 같음",
              not wrong and other == 0 and changed > 0, f"바뀐 걸음 {changed}, 조건 밖 {wrong[:3]}, 다른 값이 바뀜 {other}")
    lib.ttd_step_clamp_set(2)
    lib.ttd_param_room()
    # 목표에 있는 기체 (q = p^r, v = a = 0), p^v 1 cm 밖에서: 고침 없으면 p^v 가 p^r 을 건너 뛰며 떤다 (dt delta / ETA 약 4)
    res = {}
    for clamp in (0, 1, 2):
        lib.ttd_step_clamp_set(clamp)
        s = TtdIn()
        s.dt, s.a_max, s.lag, s.R_a, s.v_max = 0.02, 1.0, 0.35, 0.25, 0.5
        s.pr[:] = s.q[:] = [0.3, 0.0]
        s.pv[:] = [0.3, 0.01]
        s.wall_lo[:] = [-1.2, -1.2]
        s.wall_hi[:] = [1.8, 1.2]
        s.wall_mask = 15
        o = TtdOut()
        errs = []
        for _ in range(200):
            lib.ttd_tick_d(ctypes.byref(s), ctypes.byref(o))
            s.pv[:] = list(o.pv_next)
            errs.append(math.dist(o.pv_next, (0.3, 0.0)))
        res[clamp] = max(errs[-50:])
    lib.ttd_step_clamp_set(2)
    check("검토 A: 목표에 선 기체의 p^v (dt 0.02, 시험 방 값, 벽 넷): 고침 없으면 (0) 마지막 1 s 에 p^r 에서 0.1 m 넘게 뜀, "
          "안 B (1) 와 기본 (2) 은 1 mm 안", res[0] > 0.1 and res[1] < 0.001 and res[2] < 0.001,
          f"0: {res[0]:.3f} m, 1: {res[1]:.5f} m, 2: {res[2]:.5f} m")
    # 이웃 항이 있을 때 서는 자리: 연속 식은 p^v - p^r = ETA rho_o. 고정 이웃 하나 (중심 1.2 m) 옆 목표에서 200 걸음
    stand = {}
    for clamp in (1, 2):
        lib.ttd_step_clamp_set(clamp)
        s = TtdIn()
        s.dt, s.a_max, s.lag, s.R_a, s.v_max = 0.02, 1.0, 0.35, 0.25, 0.5
        s.pr[:] = s.q[:] = s.pv[:] = [0.3, 0.0]
        s.held[0][:] = [0.3, 1.2, 0.3, 1.2, 0.0]
        s.n_held = 1
        o = TtdOut()
        for _ in range(200):
            s.q[:] = s.pv[:]               # 기체가 p^v 를 그대로 따라간다고 보고
            lib.ttd_tick_d(ctypes.byref(s), ctypes.byref(o))
            s.pv[:] = list(o.pv_next)
        stand[clamp] = math.dist(o.pv_next, (0.3, 0.0))
    lib.ttd_step_clamp_set(2)
    check("  이웃 항이 있을 때 p^v 가 서는 자리 (이웃 1.2 m 옆 목표): 기본 (2) 은 연속 식처럼 ETA x 이웃 항 근처 (< 0.05 m), "
          "안 B (1) 는 dt delta x 이웃 항 (기본의 1.5 배 넘게 멀리)", stand[2] < 0.05 and stand[1] > 1.5 * stand[2],
          f"안 B {stand[1]:.3f} m, 기본 {stand[2]:.3f} m")
    # v3.7b 검토 9 (fixA): 목표가 장애물의 막는 띠 안 (|rho_o| > 1) 이면 연속 식은 틈 delta_a (0.1 m) 에 선다.
    # 장애물 (0.3, 0) R_o 0.3 (막는 반지름 R_o + R_a = 0.55), 목표 (0.3, 0.53) = 2 cm 안. 기체가 p^v 를 그대로 따라간다고 보고 3000 걸음.
    # v3.7 (|er| <= ETA + h 로 가름) 은 틈 0.082 m 에 섰다 (연속 식에 없는 자리)
    rest = {}
    for clamp in (0, 2):
        for pv0 in ((0.3, 0.75), (0.0, 0.8)):
            lib.ttd_step_clamp_set(clamp)
            s = TtdIn()
            s.dt, s.a_max, s.lag, s.R_a, s.v_max = 0.02, 1.0, 0.35, 0.25, 0.5
            s.pr[:] = [0.3, 0.53]
            s.pv[:] = list(pv0)
            s.wall_lo[:] = [-1.2, -1.2]
            s.wall_hi[:] = [1.8, 1.2]
            s.wall_mask = 15
            s.held[0][:] = [0.3, 0.0, 0.3, 0.0, 0.3 - R_A]     # fcl.c 의 가상 장애물 {c, c, R_o - R_a}
            s.n_held = 1
            o = TtdOut()
            tail = []
            for k in range(3000):
                s.q[:] = s.pv[:]
                lib.ttd_tick_d(ctypes.byref(s), ctypes.byref(o))
                s.pv[:] = list(o.pv_next)
                if k >= 2800:
                    tail.append(tuple(o.pv_next))
            rest[(clamp, pv0)] = (math.dist(tail[-1], (0.3, 0.0)) - 0.55, max(math.dist(t, tail[-1]) for t in tail))
    lib.ttd_step_clamp_set(2)
    check("v3.7b 검토 9 (fixA): 목표가 장애물 막는 띠 2 cm 안 ((0.3, 0.53), 장애물 (0.3, 0) R_o 0.3): p^v 가 서는 틈 = "
          "0.10 +- 0.005 m (연속 식, delta_a), 기본 (2) 과 v2 (0) 같음, 떨림 없음, 두 시작 자리 모두",
          all(abs(g - 0.10) <= 0.005 and amp < 1e-4 for g, amp in rest.values()),
          {f"{c}@{p}": (round(g, 4), round(amp, 6)) for (c, p), (g, amp) in rest.items()})


# ====================================================================== 2) 기록과 바이트 길
def tube_bytes(lib, v, seq=7, flags=1, stamp=1234):
    out = (ctypes.c_uint8 * 32)()
    lib.shim_put_tube((ctypes.c_float * 5)(*v), seq, flags, stamp, out)
    return bytes(out)


def tube_parse(lib, rec):
    v = (ctypes.c_float * 5)()
    meta = (ctypes.c_uint * 3)()
    rc = lib.shim_get_tube(bytes(rec), v, meta)
    return rc, (list(v), list(meta)) if rc == 0 else None


def fix_crc(rec):
    b = bytearray(rec)
    crc = x25crc(bytes(b[:30])).crc
    b[30], b[31] = crc & 0xFF, crc >> 8
    return bytes(b)


def test_records(libs):
    print("\n--- 2) 4판 관 기록 (frames.h), 둘째 조각, 받는 칸, 바이트 길 (DLL 두 벌)")
    lib = libs[0]
    lib.shim_put_tube.argtypes = [ctypes.POINTER(ctypes.c_float), ctypes.c_uint, ctypes.c_uint, ctypes.c_uint,
                                  ctypes.POINTER(ctypes.c_uint8)]
    lib.shim_get_tube.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_uint)]
    lib.shim_rx_slot.argtypes = [ctypes.c_uint, ctypes.c_char_p]
    lib.shim_part1_patch.argtypes = [ctypes.c_uint, ctypes.c_uint, ctypes.c_char_p, ctypes.POINTER(ctypes.c_uint8)]
    v = [0.5, -0.25, 1.75, 0.125, 0.3]
    rec = tube_bytes(lib, v, 200, 0x05, 0xBEEF)
    layout = (rec[0] == 0xA6 and rec[1] == 1 and rec[2:22] == struct.pack("<5f", *v) and rec[22] == 200 and
              rec[23] == 0x05 and rec[24:26] == struct.pack("<H", 0xBEEF) and rec[26:30] == b"\0\0\0\0" and
              rec[30:32] == struct.pack("<H", x25crc(rec[:30]).crc))
    check("관 기록 32 바이트: 0xA6, 판 1, float32 5개 LE, 일련번호, 표시, 만든 때, 0, CRC-16/MCRF4XX (pymavlink x25 와 같음)",
          layout, rec.hex())
    rc, got = tube_parse(lib, rec)
    v32 = list(struct.unpack("<5f", struct.pack("<5f", *v)))
    check("풀기: 값 그대로 (float32 정확), seq 200, flags 5, stamp 0xBEEF", rc == 0 and got[0] == v32 and
          got[1] == [200, 5, 0xBEEF], got)
    cases = {
        "머리 0xA5": (bytes([0xA5]) + rec[1:], 1), "판 2": (rec[:1] + bytes([2]) + rec[2:], 1),
        "한 바이트 깨짐": (rec[:5] + bytes([rec[5] ^ 0x10]) + rec[6:], 2),
        "NaN (CRC 맞춤)": (fix_crc(rec[:2] + struct.pack("<f", math.nan) + rec[6:]), 3),
        "inf (CRC 맞춤)": (fix_crc(rec[:6] + struct.pack("<f", math.inf) + rec[10:]), 3),
        "반지름 -0.1": (fix_crc(rec[:18] + struct.pack("<f", -0.1) + rec[22:]), 3),
        "x 100 m": (fix_crc(rec[:2] + struct.pack("<f", 100.0) + rec[6:]), 3),
    }
    res = {k: tube_parse(lib, b)[0] for k, (b, _) in cases.items()}
    check("거절: 머리·판 1, CRC 2, 값 (NaN, inf, 음수 반지름, |x| >= 100) 3", all(res[k] == want for k, (_, want) in
                                                                         cases.items()), res)
    state = bytes([0xA5, 1]) + bytes(30)
    dummy = bytes((i * 7 + 3 + 1) & 0xFF for i in range(20, 52))
    slots = (lib.shim_rx_slot(1, rec), lib.shim_rx_slot(0, rec), lib.shim_rx_slot(1, state), lib.shim_rx_slot(0, state),
             lib.shim_rx_slot(1, dummy), lib.shim_rx_slot(0, dummy))
    check("받는 칸: 조각 1 + 0xA6 -> 관, 조각 0 -> 상태 (무엇이든), 조각 1 + 0xA5 -> 상태 (3판 펌웨어), 조각 1 + 빈 무늬 -> 없음",
          slots == (2, 1, 1, 1, 0, 1), slots)
    clash = [(s, k) for s in range(65536) for k in range(6) if (140 + s + k) & 0xFF == 0xA6 and (147 + s + k) & 0xFF == 1]
    check("2판 빈 무늬 ([i] = 7i + 일련번호 + 보낸 태그) 는 어느 일련번호·태그에서도 관 기록 머리 (0xA6, 1) 가 아님", not clash,
          f"겹침 {len(clash)}")
    patch = (ctypes.c_uint8 * 37)()
    lib.shim_part1_patch(3, 0x1234, rec, patch)
    pb = bytes(patch)
    check("둘째 조각 고쳐 쓰기 [15..51] 37 바이트: 조각 번호 1, 보낸 태그, 일련번호 LE, 조각 수 2, 관 기록",
          pb[0] == 1 and pb[1] == 3 and pb[2:4] == b"\x34\x12" and pb[4] == 2 and pb[5:] == rec, pb.hex())

    # DLL 두 벌로 바이트 길: 둘 다 날고 (점 이동, TT-D-ERG 아님) 서로의 상태·관을 받는다
    sw = ms.Swarm([(-0.4, -0.3), (0.9, 0.4)], libs=libs[:2], seed=31)
    check("(준비) 2대: UWB, 시작 자리, 이륙, op 2", sw.prepare())
    a, b = sw.drones
    f = sw.frame() + 1
    sw.run(20 - sw.now % 20 + 10)          # 프레임 f 의 제어 계산 뒤
    f0, f1 = a.tx(sw.frame(), 2)
    same_head = f0[:15] == f1[:15] and f0[16:20] == f1[16:20] and f0[52:] == f1[52:]
    check("조각 0 = [20..51] 상태 (0xA5), 조각 1 = 관 (0xA6), 나머지 바이트는 같음 ([15] 조각 번호만 다름)",
          f0[20] == 0xA5 and f1[20] == 0xA6 and f0[15] == 0 and f1[15] == 1 and same_head,
          f"{f0[20]:02X} {f1[20]:02X}")
    r0, r1 = b.rx(f0), b.rx(f1)
    check("받기 (tag_f.c 흉내): 조각 0 -> 보낸 태그 0 의 상태 칸, 조각 1 -> 관 칸", (r0, r1) == (0 * 4 + 1, 0 * 4 + 2),
          (r0, r1))
    sw.run(20)
    t = (ctypes.c_float * 5)()
    rx = ctypes.c_uint32()
    got = b.lib.fcl_tube_get(0, t, ctypes.byref(rx))
    rc, parsed = tube_parse(lib, f1[20:52])
    check("제어 계산 뒤 fcl_tube_get(0) = 보낸 관 (지금 자리 -> 목표, 반지름 0.1, 표시 AIR; 그사이 온 새 관이면 2 cm 안)",
          got and rc == 0 and max(abs(x - y) for x, y in zip(t, parsed[0])) < 0.02 and abs(parsed[0][4] - 0.1) < 1e-6 and
          parsed[1][1] & 0x04, f"{[round(x, 4) for x in t]} 표시 {parsed[1][1] if parsed else None}")
    p = parsed[0] if parsed else [0] * 5
    tx, ty = a.fc.truth_map()
    check("  관의 끝 하나가 보낸 기체의 실제 자리 (UWB 로 맞춘 지도, 0.1 m 안)", math.dist((p[2], p[3]), (tx, ty)) < 0.1,
          f"({p[2]:+.3f}, {p[3]:+.3f}) 실제 ({tx:+.3f}, {ty:+.3f})")
    bad = bytes(f1[:30]) + bytes([f1[30] ^ 1]) + f1[31:]
    before = b.ev("ttd_tube_bad")
    b.lib.fcl_tube(0, bad[20:52], sw.frame(), sw.now)
    b.lib.fcl_tube(1, f1[20:52], sw.frame(), sw.now)
    b.collect()
    ev = b.ev("ttd_tube_bad")
    check("깨진 관 (CRC) 과 내 번호의 관은 버림 (E ttd_tube_bad 이유 2 / 4, 처음 한 번 + 10 s 마다)",
          len(ev) == len(before) + 1 and ev[-1][1] in (2, 4), ev[-2:])
    n0, k0 = a.tx_count, a.tx_tubes
    sw.run(3000)
    m = sw.metrics([(-0.4, -0.3), (0.9, 0.4)])
    check("3 s 동안 방송의 둘째 조각에 늘 관 (날고 UWB 지도)", a.tx_count - n0 >= 90 and
          a.tx_tubes - k0 == a.tx_count - n0 and b.lib.fcl_tube_get(0, t, ctypes.byref(rx)),
          f"보낸 방송 {a.tx_count - n0}, 관 실음 {a.tx_tubes - k0}, 받은 조각 {dict(sw.delivered)}, 잃음 {dict(sw.lost)}")
    info(f"점 이동으로 서 있는 이웃의 관 밖으로 실제 자리가 나간 가장 큰 거리 {m['tube_exc']:+.3f} m (반지름 0.1 m 안이면 음수)")


# ====================================================================== 3) 명령
def one(libs, seed, start=(0.3, 0.0), plant="measured"):
    sw = ms.Swarm([start], libs=libs[:1], seed=seed, plant=plant)
    return sw, sw.drones[0]


def test_ops(libs):
    print("\n--- 3) 명령 op 11~14, TT-D-ERG 중 op 3/4/6/9/13, 기다림, Poll 끊김, 안전")
    sw, d = one(libs, 41)
    sw.run(1500)
    d.config_uwb()
    d.tg(0)
    sw.run(300)
    got = [why(d.tg(11, 0.3, 0.0, 0.3))]
    check("op 11 바닥에서 받음 (E ttd_obs, ttd_obs_r 1)", got[0] == (0, 11, 0) and d.ev("ttd_obs") and
          d.ev("ttd_obs_r")[-1][1:] == (1, 300), (got, d.ev("ttd_obs_r")))
    for k in range(7):
        d.tg(11, -0.5 + 0.1 * k, 0.5, 0.1)
    full = why(d.tg(11, 1.0, 1.0, 0.2))
    check("op 11 8개까지, 9번째 거절 (이유 11 값)", d.ttd_info()["n_obs"] == 8 and full == (2, 11, D_VALUE),
          (d.ttd_info()["n_obs"], full))
    vals = [why(d.tg(11, math.nan, 0, 0.3)), why(d.tg(11, 0, 0, 2.5)), why(d.tg(11, 60.0, 0, 0.3)),
            why(d.tg(11, 0, 0, math.nan))]
    check("op 11 거절: NaN, R_o > 2 m, |x| >= 50 m, R_o NaN (이유 11)", all(v == (2, 11, D_VALUE) for v in vals), vals)
    clr = why(d.tg(11, 0, 0, 0))
    check("op 11 c = 0: 모두 지움 (E ttd_obs_clear a = 8)", clr == (0, 11, 0) and d.ttd_info()["n_obs"] == 0 and
          d.ev("ttd_obs_clear")[-1][1] == 8, (clr, d.ev("ttd_obs_clear")))
    check("바닥에서 op 13 (TT-D-ERG 켬) 거절 (이유 1 상태)", why(d.tg(13, 1, 0, 0)) == (2, 13, D_STATE))
    check("바닥에서 op 12 (계단 시험) 거절 (이유 1 상태)", why(d.tg(12, 0, 0.5, 0.5)) == (2, 12, D_STATE))
    lib = d.lib
    res = [why(d.tg(14, 0, 0.3)), why(d.tg(14, 99, 1.0)), why(d.tg(14, 0, 5.0)), why(d.tg(14, 0, math.nan)),
           why(d.tg(14, 4, 0.05)), why(d.tg(14, 9, 2.0)), why(d.tg(14, 2, 0.9))]
    check("op 14 바닥: R_a 0.3 받음; 없는 번호, R_a 5, NaN, zeta_a 0.05 (< delta_a), t_lead 2.0, v_max 0.9 거절 (이유 11)",
          res[0] == (0, 14, 0) and all(r == (2, 14, D_VALUE) for r in res[1:]), res)
    r20 = why(d.tg(14, 20, 0))
    p20 = [round(lib.ttd_param_get(i), 6) for i in range(5)]
    r21 = why(d.tg(14, 21, 0))
    p21 = [round(lib.ttd_param_get(i), 6) for i in range(5)]
    check("op 14 번호 20 = 논문 값, 21 = 모두 기본값 (시험 방)", r20 == (0, 14, 0) and p20 == [4.0, 0.25, 1.0, 4.0, 1.0] and
          r21 == (0, 14, 0) and p21 == [1.0, 0.1, 0.4, 1.0, 0.3], (p20, p21))
    c = [lib.ttd_step_clamp_get(), why(d.tg(14, 22, 0.5)), why(d.tg(14, 22, 3)), why(d.tg(14, 22, 1)),
         lib.ttd_step_clamp_get(), why(d.tg(14, 22, 0)), lib.ttd_step_clamp_get(), why(d.tg(14, 20, 0)),
         lib.ttd_step_clamp_get(), why(d.tg(14, 21, 0)), lib.ttd_step_clamp_get()]
    check("op 14 번호 22 = step_clamp (검토 A): 기본 2, 0.5·3 거절 (11), 1 받음 -> 1, 0 받음 -> 0, 번호 20 (논문 값) 은 "
          "그대로 0, 번호 21 (기본값) -> 2", c == [2, (2, 14, D_VALUE), (2, 14, D_VALUE), (0, 14, 0), 1, (0, 14, 0), 0,
                                              (0, 14, 0), 0, (0, 14, 0), 2], c)
    check("(준비) 시작 자리, 시동, 1 m 이륙, op 2", sw.prepare())
    f = sw.frame()
    res = [why(d.tg(13, 1, 7, 0)), why(d.tg(13, 1, 0, f - 10)), why(d.tg(13, 1, 0, f + 2000)), why(d.tg(13, 1, -1, 0))]
    check("op 13 거절 (이유 11): b = 7, c 가 지난 프레임, c 가 30 s 넘게 뒤, b = -1", all(r == (2, 13, D_VALUE) for r in res), res)
    d.tg(14, 0, 0.4)
    d.tg(3, 1.45, 0.0)
    sw.run(8000, until=lambda: d.ev("tg_arrived"))
    near_wall = why(d.tg(13, 1, 0, 0))
    check("R_a 0.4 로 바꾸고 x 1.45 (구역 끝 1.8 에서 0.35 < R_a + 0.05): op 13 거절 (이유 6 구역)",
          near_wall == (2, 13, D_FENCE), near_wall)
    d.tg(14, 0, 0.25)
    d.tg(3, 0.3, 0.0)
    sw.run(8000, until=lambda: len(d.ev("tg_arrived")) >= 2)
    d.tg(9, 0)
    off = why(d.tg(13, 1, 0, 0))
    d.tg(9, 1)
    check("op 9 로 UWB 보정을 끈 동안 op 13 거절 (이유 5 UWB: 이웃과 같은 지도가 아님)", off == (2, 13, D_UWB), off)
    d.tg(6)
    sw.run(500)
    fc_only = why(d.tg(2, 1.0))
    r = why(d.tg(13, 1, 0, 0))
    check("FC 만으로 시작한 기체 (op 2 a = 1): op 13 거절 (이유 5)", fc_only == (0, 2, 0) and r == (2, 13, D_UWB),
          (fc_only, r))
    d.tg(6)
    sw.run(4000)
    check("  다시 op 2 (UWB): 받음", why(d.tg(2)) == (0, 2, 0))
    sw.run(500)

    # 켬 -> 다음 프레임에 시작 (b = 0, c = 0)
    t = sw.now
    on = why(d.tg(13, 1, 0, 0))
    again = why(d.tg(13, 1, 0, 0))
    sw.run(100)
    st = d.ev("ttd_start", t)
    check("op 13 (1, 0, 0) 받음 -> 다음 프레임에 E ttd_start; 같은 것을 다시 보내면 받음 (ttd_on 한 번)",
          on == (0, 13, 0) and again == (0, 13, 0) and st and st[0][0] - t <= 40 and len(d.ev("ttd_on", t)) == 1,
          (on, again, st, d.ev("ttd_on", t)))
    res = [why(d.tg(13, 1, 1, 0)), why(d.tg(14, 0, 0.3)), why(d.tg(12, 0, 0.5, 0.5)), why(d.tg(3, 1.3, 0.0)),
           why(d.tg(3, 0.3, 0.7))]
    check("TT-D-ERG 중 거절: 다른 b 의 op 13 (1), op 14 (1), op 12 (1), 목표 x 1.3 / y 0.7 (구역 - (R_a + zeta_w) 밖, 6)",
          res == [(2, 13, D_STATE), (2, 14, D_STATE), (2, 12, D_STATE), (2, 3, D_FENCE), (2, 3, D_FENCE)], res)
    sw.run(1000)
    t0 = sw.now
    sw.run(1000)
    tl = [(ms_, p) for ms_, p in d.tlines if t0 < ms_ <= t0 + 1000]
    frames = [int(p[1]) for _, p in tl]
    check("TT-D-ERG 걸음은 프레임마다 한 번 (1 s 에 T 줄 50, 프레임 번호가 하나씩)", len(tl) == 50 and
          frames == list(range(frames[0], frames[0] + 50)), f"{len(tl)}줄, 프레임 {frames[:3]}..{frames[-1:]}")
    gl = [p for ms_, p in d.glines if t0 < ms_ <= t0 + 1000]
    check("  G 줄도 걸음마다 (T 와 같은 수), T 줄 16칸, n_held 0, 장애물 0", len(gl) == len(tl) and
          all(len(p) == 16 and p[13] == "0" for _, p in tl), f"G {len(gl)}, T 칸 {len(tl[0][1]) if tl else None}")
    goal = (1.2, 0.5)
    t = sw.now
    g = why(d.tg(3, *goal))
    sw.run(15000, until=lambda: d.ev("ttd_arrived", t))
    arr = d.ev("ttd_arrived", t)
    sw.run(800)
    msg = d.ttd_msgs(t)
    last = msg[-1][1] if msg else [math.nan] * 14
    tgo =[m for _, m in d.ble if m.get_type() == "DEBUG_FLOAT_ARRAY" and m.name.rstrip("\x00") == "TGOTO"]
    flags = int(tgo[-1].data[8]) if tgo else 0
    err = math.dist(d.fc.truth_map(), goal)
    check("op 3 (1.2, 0.5) 받음 -> E ttd_arrived, 실제 자리 0.1 m 안, TTD 상태 3 (도착), TGOTO 표시 TTD|ARRIVED",
          g == (0, 3, 0) and arr and err < 0.1 and last[8] == 3.0 and flags & F_TTD and flags & F_ARRIVED,
          f"{(arr[0][0] - t) / 1000 if arr else None} s, 오차 {err:.3f} m, TTD {[round(x, 3) for x in last]}, 표시 {flags}")
    gaps = [b_ - a_ for (a_, _), (b_, _) in zip(msg, msg[1:])]
    # v3.7 검토 E: 2 Hz -> 1 Hz (기대값을 바꿈: 전에는 간격 490~510 ms). v3.7b: 값 12 -> 14
    resid = math.dist((last[0], last[1]), (last[2], last[3]))
    check("노트북으로 TTD 1 Hz (간격 990~1010 ms, 검토 E), 14 값 (76 바이트 <= 96; v3.7b [12] |p^v - p^r| m, [13] 관 없이 "
          "나는 이웃 -1)", gaps and min(gaps) >= 990 and max(gaps) <= 1010 and all(len(v) == 14 for _, v in msg) and
          abs(last[12] - resid) < 0.002 and last[13] == -1.0,
          f"{len(msg)}개, 간격 {min(gaps) if gaps else None}..{max(gaps) if gaps else None}, "
          f"[12] {last[12]:.4f} (기준점-목표 {resid:.4f}), [13] {last[13]}")
    t = sw.now
    h = why(d.tg(4))
    ev = d.ev("ttd_hold", t)
    info_ = d.ttd_info()
    check("TT-D-ERG 중 op 4: p^r = 지금 자리 (E ttd_hold), 계속 돎", h == (0, 4, 0) and ev and info_["mode"] == 2 and
          math.dist((info_["pr_x"], info_["pr_y"]), (ev[0][1] / 1000, ev[0][2] / 1000)) < 0.002, (h, ev, info_["pr_x"]))
    t = sw.now
    off = why(d.tg(13, 0))
    sw.run(600)
    msg = d.ttd_msgs(t)
    check("op 13 끔: E ttd_off, 점 이동으로 그 자리에, 끈 뒤 TTD 한 번 (상태 0), 그 뒤로는 안 보냄",
          off == (0, 13, 0) and d.ttd_info()["mode"] == 0 and msg and msg[-1][1][8] == 0.0 and len(msg) == 1,
          (off, len(msg), d.ev("ttd_off", t)))

    # 기다림 5 s: b = 1 인데 이웃이 없음
    t = sw.now
    on = why(d.tg(13, 1, 1, 0))
    sw.run(300)
    tgo = [m for ms_, m in d.ble if ms_ > t and m.get_type() == "DEBUG_FLOAT_ARRAY" and m.name.rstrip("\x00") == "TGOTO"]
    wait_flag = bool(tgo and int(tgo[-1].data[8]) & F_TTD_WAIT)
    sw.run(5500, until=lambda: d.ev("ttd_wait_timeout", t))
    ev = d.ev("ttd_wait_timeout", t)
    dt = ev[0][0] - t if ev else None
    sw.run(600)
    check("op 13 b = 1, 이웃 없음: 기다림 (TGOTO 표시 131072) -> 5 s 뒤 E ttd_wait_timeout (0, 1), 꺼짐, 날기 그대로",
          on == (0, 13, 0) and wait_flag and ev and 5000 <= dt <= 5100 and ev[0][1:] == (0, 1) and d.ttd_info()["mode"] == 0
          and int(d.ttd_msgs(t)[-1][1][8]) == 0, f"{dt} ms, {ev}")

    # 앵커 1 Poll 끊김
    t = sw.now
    d.tg(13, 1, 0, 0)
    sw.run(1000)
    k = d.sp
    sw.no_frames = True
    t_cut = sw.now
    sw.run(400)
    sp_cut = d.sp - k
    zero_ok = True
    fcmd = d.fc.cmd
    zero_ok = fcmd is not None and abs(fcmd[0]) < 1e-6 and abs(fcmd[1]) < 1e-6
    sw.run(900)
    ev = d.ev("ttd_no_frame", t_cut)
    sw.no_frames = False
    sw.run(500)
    check("Poll 끊김: 100 ms 뒤부터 50 ms 마다 속도 0, 1 s 뒤 E ttd_no_frame (점 이동으로 그 자리에, 상태 1 그대로)",
          zero_ok and 4 <= sp_cut <= 8 and ev and 960 <= ev[0][0] - t_cut <= 1060 and d.ttd_info()["mode"] == 0,
          f"끊긴 0.4 s 동안 명령 {sp_cut}개, 마지막 {fcmd}, no_frame {ev}")

    # op 6 그만, op 5 정밀 착륙
    d.tg(13, 1, 0, 0)
    sw.run(500)
    t = sw.now
    s6 = why(d.tg(6))
    ev = d.ev("ttd_off", t)
    check("TT-D-ERG 중 op 6: 받음, E ttd_off (2 그만), 속도 0 (전과 같음)", s6 == (0, 6, 0) and ev and ev[0][1] == 2, ev)
    sw.run(4000)
    d.tg(2)
    d.tg(13, 1, 0, 0)
    sw.run(1000)
    t = sw.now
    s5 = why(d.tg(5, 1.0))
    ev = d.ev("ttd_off", t)
    de = d.ev("tg_descend", t)
    sw.run(12000, until=lambda: not d.fc.armed)
    check("TT-D-ERG 중 op 5 (a = 1 이어도): E ttd_off (3), 그 자리에 멈추며 정밀 착륙 (tg_descend b = 0), 착지·시동 꺼짐",
          s5 == (0, 5, 0) and ev and ev[0][1] == 3 and de and de[0][2] == 0 and not d.fc.armed, (ev, de, d.fc.armed))

    # 7) 의 안전: 구역 밖, FC 위치 끊김, 모드 바뀜 (TT-D-ERG 중)
    for seed, what in ((42, "fence"), (43, "stale"), (44, "mode")):
        sw, d = one(libs, seed)
        ok = sw.prepare()
        d.tg(13, 1, 0, 0)
        d.tg(3, 1.0, 0.4)
        sw.run(1500)
        t = sw.now
        if what == "fence":
            d.fc.teleport_map(2.0, 0.0)
            sw.run(300)
            ev, off = d.ev("tg_land_fence", t), d.ev("ttd_off", t)
            check("(TT-D-ERG 중) 구역 밖: E tg_land_fence, E ttd_off (1 LAND), FC 가 LAND", ok and ev and off and
                  off[0][1] == 1 and d.fc.mode == ms.LAND, (ev, off, d.fc.mode))
        elif what == "stale":
            d.fc.mute = True
            k = d.sp
            sw.run(600)
            fcmd = d.fc.cmd
            sw.run(700)
            ev, off = d.ev("tg_land_pos", t), d.ev("ttd_off", t)
            # 마지막 위치는 끊기기 0~20 ms 전에 왔다 (FC 위상): 끊긴 때부터 980~1100 ms
            check("(TT-D-ERG 중) FC 위치 끊김: 0.3 s 뒤 속도 0, 1 s 뒤 E tg_land_pos + ttd_off (1)", ok and fcmd and
                  abs(fcmd[0]) < 1e-6 and abs(fcmd[1]) < 1e-6 and ev and 980 <= ev[0][0] - t <= 1100 and off and
                  off[0][1] == 1, (fcmd, ev, off, ev[0][0] - t if ev else None))
        else:
            d.fc.mode = ms.LAND
            sw.run(1100)
            ev, off = d.ev("tg_off_mode", t), d.ev("ttd_off", t)
            check("(TT-D-ERG 중) FC 가 LAND 로 바뀜 (조종기, 킬): E tg_off_mode, E ttd_off (4), 그 뒤 명령 없음",
                  ok and ev and off and off[0][1] == 4 and d.ttd_info()["mode"] == 0, (ev, off))


# ====================================================================== 4) op 12 계단 응답
def test_step(libs):
    print("\n--- 4) op 12 계단 응답 시험 (시뮬레이터 쪽 부탁)")
    sw, d = one(libs, 51)
    check("(준비) 시작 자리, 시동, 1 m 이륙, op 2", sw.prepare())
    res = [why(d.tg(12, 2, 0.5, 0.5)), why(d.tg(12, 0, 1.5, 0.5)), why(d.tg(12, 0, 0.5, 1.0)), why(d.tg(12, 0, 1.0, 0.8)),
           why(d.tg(12, 0, 0.01, 0.5)), why(d.tg(12, 0, math.nan, 0.5))]
    check("거절 (이유 11): 축 2, 가속 1.5, 시간 1.0, 최고 속도 0.8 > 0.5, 가속 0.01, NaN", all(r[:2] == (2, 12) and r[2] == D_VALUE
                                                                                  for r in res), res)
    d.tg(3, 1.2, 0.0)
    sw.run(10000, until=lambda: d.ev("tg_arrived"))
    sw.run(1000)
    fence = why(d.tg(12, 0, 1.0, 0.5))
    check("x 1.2 에서 +x 로 1.0 m/s^2 x 0.5 s (예상 0.25 + 0.15 m -> 1.6 > 1.5): 거절 (이유 6 구역)", fence == (2, 12, D_FENCE),
          fence)
    t = sw.now
    x0 = d.fc.truth_map()[0]
    ok = why(d.tg(12, 0, -0.8, 0.5))
    sw.run(150)
    during = why(d.tg(3, 0.3, 0.0))
    sw.run(3200, until=lambda: d.ev("tg_step_end", t))
    tgo = [m for ms_, m in d.ble if t < ms_ < t + 2500 and m.get_type() == "DEBUG_FLOAT_ARRAY" and
           m.name.rstrip("\x00") == "TGOTO"]
    end = d.ev("tg_step_end", t)
    jl = [(ms_, p) for ms_, p in d.jlines if ms_ >= t]
    bad = []
    for ms_, p in jl:
        tt = (ms_ - t) / 1000.0
        exp = -0.8 * tt if tt < 0.5 else -0.8 * (1.0 - tt) if tt < 1.0 else 0.0
        if abs(int(p[4]) / 1000 - exp) > 0.8 * 0.021 + 0.002 or p[3] != "0":
            bad.append((ms_ - t, p[4], round(exp, 3)))
    peak = min(int(p[4]) for _, p in jl) if jl else 0
    check("op 12 (x, -0.8, 0.5) 받음: 명령 속도가 0 -> -0.4 -> 0 (경사 0.8 m/s^2), 그 뒤 2 s 동안 0 (J 줄 걸음마다)",
          ok == (0, 12, 0) and jl and not bad and -400 <= peak <= -390, f"J {len(jl)}줄, 가장 큰 {peak} mm/s, 틀림 {bad[:3]}")
    check("  J 줄 약 150 (3 s / 20 ms), 13칸, 시험 중 TGOTO 표시 262144, 시험 중 op 3 거절 (이유 1)", 145 <= len(jl) <= 152 and
          all(len(p) == 13 for _, p in jl) and tgo and all(int(m.data[8]) & F_STEP for m in tgo) and
          during == (2, 3, D_STATE), (len(jl), during))
    gl = {ms_: p for ms_, p in d.glines if ms_ >= t}
    same = all(abs(int(gl[ms_][9]) - int(p[4])) <= 1 and abs(int(gl[ms_][10])) <= 1 for ms_, p in jl if ms_ in gl)
    check("  G 줄의 명령 = J 줄의 명령 (다른 축 0, 가속 한도로 자르지 않음)", same and len(gl) >= len(jl))
    moved = end[0][1] / 1000 if end else math.nan
    x1 = d.fc.truth_map()[0]
    check("E tg_step_end 가 3.0 s 쯤 (2c + 2 s), 간 거리 -0.2 m (b c^2) 근처 (FC 늦음·미끄러짐 포함 -0.15 ~ -0.35)",
          end and 2980 <= end[0][2] <= 3060 and -0.35 <= moved <= -0.15, f"{end}, 실제 {x1 - x0:+.3f} m")
    sw.run(3000)
    check("  그 뒤 점 이동으로 그 자리에 멈춤 (상태 1, 0.05 m/s 아래)", math.hypot(*d.fc.truth_map_vel()) < 0.05 and
          d.ttd_info()["mode"] == 0, math.hypot(*d.fc.truth_map_vel()))
    t = sw.now
    d.tg(12, 1, 0.5, 0.5)
    sw.run(300)
    h = why(d.tg(4))
    ev = d.ev("tg_step_abort", t)
    sw.run(300)
    check("시험 중 op 4: 그만두고 그 자리에 (E tg_step_abort), op 3 은 시험 중 거절", h == (0, 4, 0) and ev and
          not d.ev("tg_step_end", t), ev)


# ====================================================================== 5) 1대 닫힌 고리
def test_single(libs):
    print("\n--- 5) 1대 닫힌 고리 S1: (-0.6, 0) -> (1.2, 0), 가상 장애물 R_o 0.3 at (0.3, 0)")
    obs = [(0.3, 0.0, 0.3)]
    for plant, seed in (("measured", 1), ("measured", 2), ("fake", 1)):
        m = ms.scenario([(-0.6, 0.0)], [(1.2, 0.0)], obstacles=obs, seed=seed, plant=plant, libs=libs[:1], need=0)
        RESULTS[f"S1 {plant} {seed}"] = m
        d = m["swarm"].drones[0]
        clr = m["obstacle_clear"][0]
        print(f"      S1 {plant} seed {seed}: {ms.fmt(m)}")
        check(f"S1 ({plant}, seed {seed}): 30 s 안 도착, 장애물 중심 - R_o >= R_a - 0.05, 구역 안, 0.5 m/s 아래, "
              f"실패·LAND 없음", m["prepared"] and m["arrival_s"][0] is not None and m["arrival_s"][0] <= 30 and
              clr >= R_A - 0.05 and m["min_fence"] > 0 and m["vmax"] <= 0.52 and not any(m["fails"]) and
              not any(m["lands"]), f"도착 {m['arrival_s']} s, 장애물 여유 {clr:.3f} (몸 R_a 뺀 것 {clr - R_A:+.3f}), "
              f"구역 {m['min_fence']:.3f}, 최고 {m['vmax']:.2f}")
        t0 = d.ev("ttd_start")[0][0]
        gl = [p for ms_, p in d.glines if ms_ > t0]
        cmds = [(int(p[2]), int(p[9]), int(p[10])) for p in gl]
        jumps = [math.hypot(b[1] - a[1], b[2] - a[2]) / max(1, b[0] - a[0]) for a, b in zip(cmds, cmds[1:])]
        check(f"  S1 ({plant}, {seed}): 명령 속도 <= 0.5 m/s, 명령 변화 <= 1 m/s^2 (+ 반올림), T 줄 = G 줄",
              max(math.hypot(c[1], c[2]) for c in cmds) <= 501 and max(jumps) <= 1.0 + 0.11 and
              len(d.tlines) >= len(gl) - 2, f"최고 {max(math.hypot(c[1], c[2]) for c in cmds):.0f} mm/s, "
              f"변화 {max(jumps):.3f} m/s^2, T {len(d.tlines)} G {len(gl)}")


# ====================================================================== 6) 여러 대
def tri(r=0.74, c=(0.3, 0.0)):
    return [(c[0] + r, c[1]), (c[0] - r / 2, c[1] + r * math.sqrt(3) / 2), (c[0] - r / 2, c[1] - r * math.sqrt(3) / 2)]


def scenes():
    t = tri()
    return {
        "S2 정면 바꾸기": dict(starts=[(-0.6, 0.0), (1.2, 0.0)], goals=[(1.2, 0.0), (-0.6, 0.0)]),
        "S3 X 엇갈림": dict(starts=[(-0.6, -0.6), (-0.6, 0.6)], goals=[(1.2, 0.6), (1.2, -0.6)]),
        "S3 직각 엇갈림": dict(starts=[(-0.6, 0.0), (0.3, -0.6)], goals=[(1.2, 0.0), (0.3, 0.6)]),
        "S4 3대 돌려 바꾸기": dict(starts=t, goals=t[1:] + t[:1]),
        "S4 3대 가운데 지나기": dict(starts=t, goals=[(0.6 - x, -y) for x, y in t]),
        "S5 S2 + 1번 3 s 끊김": dict(starts=[(-0.6, 0.0), (1.2, 0.0)], goals=[(1.2, 0.0), (-0.6, 0.0)],
                                silence=(1, 100 * 20 + 1000, 3000)),
    }


def judge(name, m, n):
    ok = (m["prepared"] and all(a is not None and a <= 30 for a in m["arrival_s"]) and m["min_center"] >= 2 * R_A - 0.05
          and m["min_fence"] > 0 and not any(m["fails"]) and not any(m["lands"]) and len(set(m["start_frames"])) == 1 and
          m["bad"] == 0 and all(a[-1] is not None and a[-1][0] == 0 for a in m["acks"]))
    return ok


def test_multi(libs):
    print("\n--- 6) 여러 대 (기체마다 DLL 하나, K3 무선, 0.5 % 손실, 11-29 FC)")
    for name, kw in scenes().items():
        for plant, seed in (("measured", 1), ("measured", 2), ("fake", 1)):
            m = ms.scenario(libs=libs, seed=seed, plant=plant, **kw)
            RESULTS[f"{name} {plant} {seed}"] = m
            n = len(kw["starts"])
            print(f"      {name} ({plant}, {seed}): {ms.fmt(m)}")
            check(f"{name} ({plant}, seed {seed}): 모두 30 s 안 도착, 중심 거리 >= 2 R_a - 0.05, 구역 안, 같은 프레임 시작, "
                  f"실패·LAND 없음", judge(name, m, n),
                  f"도착 {m['arrival_s']} s, 가장 가까움 {m['min_center']:.3f} m, 구역 {m['min_fence']:.3f}, "
                  f"시작 {m['start_frames']}")
            if "silence" in kw:
                # 끊긴 동안 이웃은 마지막 관을 버리지 않고 쥔다 (시뮬레이터 쪽 규칙): 끊긴 기체는 그 관에서 멀어진다
                check(f"  {name} ({plant}, {seed}): 끊긴 3 s 동안 이웃이 마지막 관을 그대로 쥠 (실제 자리가 그 관에서 "
                      f"0.3 m 넘게 멀어짐 = 나이로 버리지 않음), 그래도 중심 거리 >= 0.45",
                      m["tube_exc_ttd"] > 0.3 and m["min_center"] >= 0.45, f"{m['tube_exc_ttd']:+.3f} m")
            else:
                check(f"  {name} ({plant}, {seed}): 이웃이 쥔 TT-D-ERG 관 밖으로 실제 자리가 0.10 m 넘게 나가지 않음",
                      m["tube_exc_ttd"] <= 0.10, f"{m['tube_exc_ttd']:+.3f} m (점 이동 관 포함 {m['tube_exc']:+.3f})")
    # S6 시작 프레임 맞추기: op 13 을 0.7 s 씩 늦게 보내도 같은 c
    print("      S6: op 13 을 기체마다 0.7 s 씩 늦게, 같은 c (지금 + 150 프레임)")
    sw = ms.Swarm(tri(), libs=libs[:3], seed=61)
    ok = sw.prepare()
    t = sw.now
    acks = sw.ttd_start([p for p in tri()[1:] + tri()[:1]], lead_frames=150, stagger_ms=700)
    c = sw.start_frame
    sw.run(150 * 20 + 1000)
    starts = [d.ev("ttd_start", t) for d in sw.drones]
    late = why(sw.drones[0].tg(13, 1, 2, c))
    check("S6: 셋 모두 E ttd_start 의 프레임 = c (op 13 을 0, 0.7, 1.4 s 에 보냄), 그 전에는 기다림",
          ok and all(s and s[0][1] == c for s in starts) and all(a[-1] == (0, 13, 0) for a in acks if a[0] == "op13"),
          f"c {c}, 시작 {[s[0][1] if s else None for s in starts]}")
    check("S6: 시작한 뒤 같은 b, c 로 다시 보낸 op 13 은 받음 (이미 돎)", late == (0, 13, 0), late)
    sw.run(20000, until=lambda: all(d.ev("ttd_arrived", t) for d in sw.drones))
    m = sw.metrics(tri()[1:] + tri()[:1], since=t)
    check("S6: 모두 도착, 중심 거리 >= 0.45", all(a is not None for a in m["arrival_s"]) and m["min_center"] >= 0.45,
          ms.fmt(m))
    sw = ms.Swarm([(-0.6, 0.0), (1.2, 0.0)], libs=libs[:2], seed=62)
    sw.prepare()
    f = sw.frame()
    r = why(sw.drones[0].tg(13, 1, 1, f - 5))
    check("S6: c 가 이미 지난 op 13 은 거절 (이유 11): 노트북이 새 c 로 모두에게 다시", r == (2, 13, D_VALUE), r)
    t = sw.now
    sw.drones[0].tg(13, 1, 1, f + 100)
    sw.silence(1, t, t + 20000)
    sw.run(6000, until=lambda: sw.drones[0].ev("ttd_wait_timeout", t))
    ev = sw.drones[0].ev("ttd_wait_timeout", t)
    check("S6: 이웃 하나가 안 들림 (b = 1): 5 s 뒤 E ttd_wait_timeout, 시작하지 않음",
          ev and not sw.drones[0].ev("ttd_start", t), ev)
    # S7 6대 (안전만 판정)
    hexa = [(0.3 + 0.75 * math.cos(k * math.pi / 3), 0.64 * math.sin(k * math.pi / 3)) for k in range(6)]
    m = ms.scenario(hexa, hexa[1:] + hexa[:1], libs=libs, seed=1, T_s=45.0)
    RESULTS["S7 6대"] = m
    print(f"      S7 6대 육각형 돌려 바꾸기 (measured, 1): {ms.fmt(m)}")
    check("S7 6대: 부딪힘 없음 (중심 거리 >= 0.45), 구역 안, 실패·LAND 없음, T 줄 건너뜀 없음 (이웃 5)",
          m["min_center"] >= 0.45 and m["min_fence"] > 0 and not any(m["fails"]) and not any(m["lands"]) and
          all(d.ttd_info()["lines_skipped"] == 0 for d in m["swarm"].drones), ms.fmt(m))
    info(f"S7 6대 도착 {m['arrival_s']} (None = 45 s 안에 못 옴, 시험 방에서는 6대가 서로 막힘)")


# ====================================================================== 8) 검토 A: 도착 뒤 떠 있기
def hover_run(libs, starts, goals, seed, clamp, hover_ms=15000):
    """TT-D-ERG 로 가서 도착한 뒤 hover_ms 동안 떠 있기. 기체마다 (흔들림 m, 속도 rms, 벽까지 가장 작은 중심 거리), 도착 s"""
    sw = ms.Swarm(starts, libs=libs[:len(starts)], seed=seed)
    ok = sw.prepare()
    t = sw.now
    acks = sw.ttd_start(goals, params={22: float(clamp)})
    sw.run(2000 + 30000, until=lambda: all(d.ev("ttd_arrived", t) for d in sw.drones))
    ta = sw.now
    arrived = all(d.ev("ttd_arrived", t) for d in sw.drones)
    sw.run(hover_ms)
    f = ms.FENCE
    out = []
    for k, d in enumerate(sw.drones):
        rows = [row[k] for ms_, row in sw.truth if ms_ >= ta + 1000]
        mx, my = sum(r[0] for r in rows) / len(rows), sum(r[1] for r in rows) / len(rows)
        std = math.sqrt(sum((r[0] - mx) ** 2 + (r[1] - my) ** 2 for r in rows) / len(rows))
        vrms = math.sqrt(sum(r[2] ** 2 + r[3] ** 2 for r in rows) / len(rows))
        wall = min(min(r[k][0] - f[0], f[1] - r[k][0], r[k][1] - f[2], f[3] - r[k][1]) for ms_, r in sw.truth if ms_ >= t)
        out.append((std, vrms, wall, math.dist((mx, my), goals[k])))   # 마지막: 떠 있는 동안 평균 자리 - 목표
    arr = [round((d.ev("ttd_arrived", t)[0][0] - d.ev("ttd_start", t)[0][0]) / 1000, 2)
           if d.ev("ttd_arrived", t) and d.ev("ttd_start", t) else None for d in sw.drones]
    acks_ok = all(a[-1] is not None and a[-1][0] == 0 for a in acks)
    lands = sum(len(d.ev("tg_land_fence", t)) + len(d.ev("tg_land_uwb_fence", t)) for d in sw.drones)
    return dict(ok=ok and acks_ok and arrived, rows=out, arr=arr, lands=lands)


def test_hover(libs):
    print("\n--- 8) 검토 A: 도착 뒤 15 s 떠 있기 (11-29 FC), 벽 근처 목표 (벽에서 0.55 m) 와 S4 가운데 지나기, "
          "step_clamp 2 기본 / 1 안 B / 0 v2 (op 14 번호 22)")
    cases = {"1대 (-0.6, 0) -> 모서리 (1.25, 0.65)": ([(-0.6, 0.0)], [(1.25, 0.65)]),
             "3대 -> 벽 근처 셋": (tri(), [(1.25, 0.0), (-0.65, -0.65), (-0.65, 0.65)]),
             "3대 S4 가운데 지나기": (tri(), [(0.6 - x, -y) for x, y in tri()])}
    for name, (starts, goals) in cases.items():
        for clamp in (2, 1, 0):
            for seed in (1, 2):
                m = hover_run(libs, starts, goals, seed, clamp)
                RESULTS[f"hover {name} clamp {clamp} {seed}"] = m
                stds = [r[0] for r in m["rows"]]
                walls = [r[2] for r in m["rows"]]
                offs = [r[3] for r in m["rows"]]
                txt = (f"도착 {m['arr']} s, 흔들림 {[round(s, 3) for s in stds]} m, 속도 rms "
                       f"{[round(r[1], 3) for r in m['rows']]} m/s, 목표에서 {[round(o, 3) for o in offs]} m, "
                       f"벽까지 중심 {[round(w, 3) for w in walls]} m, LAND {m['lands']}")
                good = m["ok"] and max(stds) < 0.04 and min(walls) >= R_A and m["lands"] == 0
                if clamp == 2:
                    check(f"{name} (기본 2, seed {seed}): 도착, 떠 있는 흔들림 < 0.04 m, 중심이 벽에서 R_a 0.25 안쪽, "
                          f"평균 자리가 목표 0.06 m 안", good and max(offs) < 0.06, txt)
                elif clamp == 1:
                    info(f"{name} (안 B, seed {seed}, 판정 {'통과' if good and max(offs) < 0.06 else '걸림'}): {txt}")
                else:
                    check(f"  {name} (0 = 시뮬레이터 v2, seed {seed}): 같은 판정에 걸림 (이 시험이 떨림을 잡는다)",
                          not good, txt)


# ====================================================================== 9) 검토 B~E
def test_review(libs):
    print("\n--- 9) 검토 B (TT-D-ERG 뒤 점 이동 막기), C (op 1 에서 장애물·값 지움), D (op 13 d = 이웃 비트, 관 없이 나는 이웃),"
          " E (TTD 1 Hz)")
    # B: 2대 TT-D-ERG, 0번이 끈 뒤 op 3 (점 이동) -> 이유 13. op 4/6, op 13 은 된다. 1번이 내려앉으면 2 s 뒤 op 3 받음
    sw = ms.Swarm([(-0.6, 0.0), (1.2, 0.0)], libs=libs[:2], seed=71)
    ok = sw.prepare()
    a, b = sw.drones
    acks = sw.ttd_start([(-0.6, 0.0), (1.2, 0.0)], lead_frames=0)
    sw.run(1500)
    t = sw.now
    off = why(a.tg(13, 0))
    sw.run(200)
    g3 = why(a.tg(3, 0.3, 0.5))
    ev = a.ev("tg_goto_nbr", t)
    g12 = why(a.tg(12, 1, 0.3, 0.5))
    h4 = why(a.tg(4))
    check("검토 B: TT-D-ERG 를 끈 뒤 (op 13 a = 0) 날고 있는 이웃 옆에서 op 3 거절 (이유 13), E tg_goto_nbr (이웃 1, 받은 지 ms), "
          "op 12 도 13, op 4 는 받음", ok and all(x[-1] == (0, 13, 0) or x[0] != "op13" for x in acks) and off == (0, 13, 0)
          and g3 == (2, 3, 13) and ev and ev[0][1] == 1 and 0 <= ev[0][2] < 200 and g12 == (2, 12, 13) and h4 == (0, 4, 0),
          (off, g3, ev, g12, h4))
    re = why(a.tg(13, 1, 1, 0))
    sw.run(300)
    g3t = why(a.tg(3, -0.4, 0.0))
    check("  op 13 으로 다시 켜면 op 3 은 TT-D-ERG 목표로 받음", re == (0, 13, 0) and g3t == (0, 3, 0) and a.ev("ttd_start", t),
          (re, g3t))
    sw.run(500)
    a.tg(13, 0)
    b.tg(5)
    tl = sw.now
    sw.run(15000, until=lambda: not b.fc.armed)
    landed = not b.fc.armed
    t1 = sw.now
    sw.run(2100)
    g3b = why(a.tg(3, 0.3, 0.3))
    check("  이웃이 내려앉아 시동이 꺼지고 2 s 뒤: op 3 받음 (바닥의 이웃은 막지 않음)", landed and g3b == (0, 3, 0),
          (landed, (t1 - tl) / 1000, g3b))
    sw.run(300)
    a.tg(6)
    sw.run(500)
    # 1대: 이웃 없음 -> 전과 같음 (test_tgoto 전체가 이 경우)
    sw1, d1 = one(libs, 72)
    sw1.prepare()
    check("  1대 (이웃 없음): op 3 받음 (전과 같음)", why(d1.tg(3, 0.8, 0.3)) == (0, 3, 0))

    # C: probe8 - 가상 장애물과 op 14 값이 착륙 + 새 비행 (op 1) 뒤에 남았다
    sw, d = one(libs, 73, start=(-0.6, 0.0))
    sw.prepare()
    r = [why(d.tg(14, 0, 0.4)), why(d.tg(14, 4, 2.0)), why(d.tg(14, 22, 0)), why(d.tg(11, 0.3, 0.0, 0.3))]
    d.tg(5)
    sw.run(20000, until=lambda: not d.fc.armed)
    sw.run(1500)
    t = sw.now
    h = why(d.tg(1))
    info_ = d.ttd_info()
    ev = d.ev("ttd_reset", t)
    p = [round(d.lib.ttd_param_get(i), 6) for i in range(5)]
    check("검토 C: 1 비행에 R_a 0.4, zeta_a 2.0, step_clamp 0, 장애물 1개 -> 착륙 뒤 op 1: E ttd_reset (장애물 1), 장애물 0, "
          "방 값 기본, step_clamp 2", all(x == (0, 14, 0) for x in r[:3]) and r[3] == (0, 11, 0) and h == (0, 1, 0) and ev and
          ev[0][1] == 1 and info_["n_obs"] == 0 and p == [1.0, 0.1, 0.4, 1.0, 0.3] and d.lib.ttd_step_clamp_get() == 2,
          (r, h, ev, info_["n_obs"], p))
    sw.run(3000, until=lambda: d.ev("tg_home_ok", t))
    d.fc.mode = ms.GUIDED
    d.fc.armed = True
    sw.run(1100)
    d.fc.takeoff(1.0)
    sw.run(6000, until=lambda: d.fc.climb_to is None)
    sw.run(1500)
    d.tg(7, ms.SPEED)
    d.tg(8, *ms.FENCE, ms.MARGIN)
    s2 = why(d.tg(2))
    on = why(d.tg(13, 1, 0, 0))
    g = why(d.tg(3, 1.2, 0.0))      # R_a 0.4 면 벽 1.8 - (0.4 + 0.3) = 1.1 넘어 거절, 0.25 면 1.25 안
    sw.run(1000)
    check("  둘째 비행: R_a 0.25 로 돌아옴 (x 1.2 목표 받음), T 줄 n_held 0 (지난 장애물 없음)", s2 == (0, 2, 0) and on == (0, 13, 0)
          and g == (0, 3, 0) and d.tlines and d.tlines[-1][1][13] == "0", (s2, on, g, d.tlines[-1][1][13] if d.tlines else None))

    # D: probe10 - 1번은 날지만 아무도 못 듣는다, 2번은 들림. 0번 op 13 b = 1
    starts = [(-0.6, 0.0), (0.3, 0.0), (1.4, 0.85)]
    res = {}
    for mask in (0, 0b110):
        sw = ms.Swarm(starts, libs=libs[:3], seed=7)
        sw.silence(1, 0, 10 ** 9)
        sw.prepare()
        sw.run(1500)
        d0 = sw.drones[0]
        t = sw.now
        res[mask] = (why(d0.tg(13, 1, 1, 0, mask)), why(d0.tg(3, 1.2, 0.0)))
        sw.run(6000, until=lambda: d0.ev("ttd_start", t) or d0.ev("ttd_wait_timeout", t))
        res[mask] += (d0.ev("ttd_start", t)[:1], d0.ev("ttd_wait_timeout", t)[:1], d0.ev("ttd_wait_mask", t)[:1],
                      d0.ev("ttd_on_mask", t)[:1])
    r0, r6 = res[0], res[0b110]
    check("검토 D: op 13 d = 0 (전과 같음): 들리는 이웃 (2번) 의 관으로 b = 1 이 차서 시작", r0[0] == (0, 13, 0) and r0[2],
          r0)
    check("  d = 0b110 (1, 2번): 1번의 관이 없어 시작하지 않음 (E ttd_on_mask 6, ttd_wait_mask 2), 5 s 뒤 E ttd_wait_timeout "
          "(b = 2000 + 2)", r6[0] == (0, 13, 0) and not r6[2] and r6[3] and r6[3][0][2] == 2002 and r6[4] and
          r6[4][0][1] == 2 and r6[5] and r6[5][0][1] == 6, r6)
    sw = ms.Swarm(starts[:2], libs=libs[:2], seed=8)
    sw.prepare()
    d0 = sw.drones[0]
    bad = [why(d0.tg(13, 1, 0, 0, v)) for v in (0.5, 64, -1, math.nan)]
    own = why(d0.tg(13, 1, 0, 0, 1))      # 내 번호 비트만 = 0 (수만)
    sw.run(100)
    check("  d 거절 (이유 11): 0.5, 64, -1, NaN. 내 번호 비트 (1) 는 빼고 받음 (= 0, 바로 시작)",
          all(x == (2, 13, D_VALUE) for x in bad) and own == (0, 13, 0) and d0.ev("ttd_start") and not d0.ev("ttd_on_mask"),
          (bad, own))
    d0.tg(13, 0)
    # 관 없이 나는 이웃: 1번의 둘째 조각에 관을 안 싣게 (조각 간격 300 us < 450) -> 상태만 들림 (CONTROL)
    d1 = sw.drones[1]
    d1.tx = lambda frame, slot, frag_10us=60, _d=d1: ms.Drone.tx(_d, frame, slot, 30)
    sw.run(1500)
    t = sw.now
    st = why(d0.tg(13, 1, 0, 0))
    sw.run(6000, until=lambda: d0.ev("ttd_start", t) or d0.ev("ttd_wait_timeout", t))
    ev_n, ev_t = d0.ev("ttd_wait_nbr", t), d0.ev("ttd_wait_timeout", t)
    check("  관을 안 보내는 날고 있는 이웃 (상태는 들림, CONTROL): b = 0 이어도 시작하지 않음 (E ttd_wait_nbr 1), 5 s 뒤 "
          "ttd_wait_timeout (b = 3000 + 1)", st == (0, 13, 0) and not d0.ev("ttd_start", t) and ev_n and ev_n[0][1] == 1 and
          ev_t and ev_t[0][2] == 3001, (st, ev_n, ev_t))

    # E: TTD 1 Hz, 끈 뒤 한 번은 바로
    sw, d = one(libs, 74)
    sw.prepare()
    t = sw.now
    d.tg(13, 1, 0, 0)
    sw.run(5000)
    msg = d.ttd_msgs(t)
    t_off = sw.now
    d.tg(13, 0)
    sw.run(30)
    after = d.ttd_msgs(t_off)
    rate = len([1 for ms_, _ in msg if ms_ >= t + 1000]) / 4.0
    check("검토 E: TTD 1 Hz (켜고 1~5 s: 4개), 끄면 바로 한 번 (30 ms 안, 상태 0)", 0.75 <= rate <= 1.25 and after and
          after[0][0] - t_off <= 30 and after[0][1][8] == 0.0, (rate, [ms_ - t_off for ms_, _ in after]))


# ====================================================================== 7) 시간
def test_timing(lib):
    print("\n--- 7) 한 걸음 시간 (PC) 과 보드 어림")
    lib.ttd_param_room()
    rows = []
    for dt in (0.02, 0.01):
        for n_nbr, n_obs, sat in ((0, 0, False), (2, 0, False), (5, 0, False), (5, 8, False), (5, 8, True)):
            s = TtdIn()
            s.dt, s.a_max, s.lag, s.R_a, s.v_max = dt, 1.0, 0.35, 0.25, 0.5
            s.pv[:] = [-0.5, 0.05] if not sat else [1.2, 0.0]     # 포화: 오차 1.8 m 면 u = 5.4 > a_max
            s.pr[:] = [1.2, 0.0]
            s.q[:] = [-0.6, 0.05]
            s.v[:] = [0.3, 0.0]
            s.wall_lo[:] = [-1.2, -1.2]
            s.wall_hi[:] = [1.8, 1.2]
            s.wall_mask = 15
            m = 0
            for k in range(n_nbr):
                s.held[m][:] = [0.5 + 0.2 * k, 0.6, 0.4 + 0.2 * k, 0.5, 0.05]
                m += 1
            for k in range(n_obs):
                s.held[m][:] = [-0.8 + 0.3 * k, -0.8, -0.8 + 0.3 * k, -0.8, 0.05]
                m += 1
            s.n_held = m
            o = TtdOut()
            lib.ttd_tick_d(ctypes.byref(s), ctypes.byref(o))
            reps = 20000
            t_us = lib.h_bench(ctypes.byref(s), reps, 0) * 1e6
            rows.append((dt, n_nbr, n_obs, bool(o.saturated), t_us))
            print(f"      dt {dt:.2f} 이웃 {n_nbr} 장애물 {n_obs} 포화 {bool(o.saturated)}: {t_us:6.2f} us / 걸음 (PC, double)")
    worst20 = max(r[4] for r in rows if r[0] == 0.02)
    typ20 = [r[4] for r in rows if r[0] == 0.02 and r[1] == 2][0]
    typ10 = [r[4] for r in rows if r[0] == 0.01 and r[1] == 5 and r[2] == 0][0]
    # 시뮬레이터 쪽 1.1 ms 는 10 ms 판 한 프레임 (두 번, 6대 = 이웃 5) 의 보드 어림: 그 비율로
    k_sim = 1100.0 / (2 * typ10)
    RESULTS["timing"] = dict(worst20=worst20, typ20=typ20, typ10=typ10, k_sim=k_sim)
    board_sim = worst20 * k_sim
    board_hi = worst20 * 80.0
    info(f"PC: 20 ms 판 보통 (이웃 2) {typ20:.1f} us, 가장 무거움 (이웃 5 + 장애물 8, 포화) {worst20:.1f} us; "
         f"10 ms 판 보통 {typ10:.1f} us")
    info(f"보드 어림 1: 시뮬레이터 쪽 1.1 ms (10 ms 판 프레임당) 와 같은 비율 x{k_sim:.0f} -> 20 ms 판 가장 무거움 "
         f"{board_sim / 1000:.2f} ms")
    info(f"보드 어림 2: PC x 30 ~ 80 (Cortex-M55 600 MHz, double FPU) -> {worst20 * 30 / 1000:.2f} ~ {board_hi / 1000:.2f} ms")
    check("보드 어림 (두 어림 가운데 큰 것) 이 조용한 구간 (약 9 ms, K3) 의 1/4 (2.2 ms) 안: 프레임마다 돌려도 됨",
          max(board_sim, board_hi) <= 2200.0, f"{max(board_sim, board_hi) / 1000:.2f} ms")


# ====================================================================== 10) v3.7b 검토 1~10
F_FC_ONLY, F_OWN_ID, F_LEGACY, F_TTD_UNHELD, F_NBR_HOLD = 8192, 524288, 1048576, 2097152, 4194304
D_NEIGHBOR, D_OWN_ID = 13, 14


def tgoto_flags(d, since=0):
    """since 뒤 TGOTO 표시 목록 (ms, 표시)"""
    return [(ms_, int(m.data[8])) for ms_, m in d.ble if ms_ >= since and m.get_type() == "DEBUG_FLOAT_ARRAY" and
            m.name.rstrip("\x00") == "TGOTO"]


def records(d):
    """지금 만든 내 상태·관 기록: 상태 표시, 상태 칸, 높이 mm, 관 있음, 관 표시, 관 반지름"""
    st = (ctypes.c_uint8 * 32)()
    tb = (ctypes.c_uint8 * 32)()
    d.lib.fcl_state_record(st, d.now)
    ok = d.lib.fcl_tube_record(tb, d.now)
    return dict(flags=st[2], state=st[3], h=int.from_bytes(bytes(st[16:18]), "little", signed=True), tube=bool(ok),
                tflags=tb[23] if ok else None, r=round(struct.unpack("<f", bytes(tb[18:22]))[0], 4) if ok else None)


def min_center(sw, since, i=0, k=1):
    return min((math.dist(row[i][:2], row[k][:2]) for ms_, row in sw.truth if ms_ >= since), default=9.0)


def prepare_some(sw, fly):
    """sw.prepare 와 같되 fly 에 든 기체만 시동·이륙·op 2 (나머지는 시작 자리를 잡고 바닥에)"""
    sw.run(1500)
    for d in sw.drones:
        d.config_uwb()
        d.tg(0)
    sw.run(300)
    t = sw.now
    for d in sw.drones:
        d.tg(1)
    sw.run(3000, until=lambda: all(d.ev("tg_home_ok", t) for d in sw.drones))
    for k in fly:
        sw.drones[k].fc.armed = True
    sw.run(1100)
    for k in fly:
        sw.drones[k].fc.takeoff(1.0)
    sw.run(6000, until=lambda: all(sw.drones[k].fc.climb_to is None for k in fly))
    sw.run(1500)
    ok = True
    for k in fly:
        d = sw.drones[k]
        ok &= ms.ack_ok(d.tg(7, ms.SPEED)) and ms.ack_ok(d.tg(8, *ms.FENCE, ms.MARGIN)) and ms.ack_ok(d.tg(2))
    sw.run(500)
    return ok


def test_v37b(libs):
    print("\n--- 10) v3.7b 검토 1~10 (날고 있는 이웃 쥐기, 보드 제어와 상관없는 '날고 있음', 곧은 이동 멈춤, 관 없이 나는 이웃, "
          "번호 겹침, 옛 이웃, FC 만 지움, 속도 한도, fixA, p^v 가 선 자리 도착)")
    # ---- 1: 앵커 1 Poll 끊김 동안 (이웃 기록도 안 옴) 날고 있는 이웃을 쥔다 (v3.7 은 2 s 뒤 곧은 op 3 을 받았다)
    sw = ms.Swarm([(-0.6, 0.0), (1.2, 0.0)], libs=libs[:2], seed=3)
    ok = sw.prepare()
    a, b = sw.drones
    sw.ttd_start([(-0.6, 0.0), (1.2, 0.0)], lead_frames=0)
    sw.run(2000)
    t0 = sw.now
    sw.no_frames = True
    res = []
    for at in (1200, 2300, 4000):
        sw.run(t0 + at - sw.now)
        res.append((at, why(a.tg(3, 1.0, 0.0))))
    sw.no_frames = False
    sw.run(1500)
    after = why(a.tg(3, 1.0, 0.0))
    ev = a.ev("tg_goto_nbr", t0)
    check("v3.7b 검토 1: Poll 4 s 끊김 (ttd_no_frame 뒤 점 이동): 끊긴 지 1.2 / 2.3 / 4.0 s 의 곧은 op 3 모두 거절 (이유 13), "
          "E tg_goto_nbr (1, 받은 지 1.2 s 넘음), 다시 들려도 거절 (1번이 날고 있음), 부딪힘 없음",
          ok and all(r == (2, 3, D_NEIGHBOR) for _, r in res) and after == (2, 3, D_NEIGHBOR) and ev and ev[0][1] == 1 and
          ev[0][2] > 1100 and min_center(sw, t0) > 1.0, (res, after, ev[:3], round(min_center(sw, t0), 3)))
    # 내려앉으면 바로 풀림 (새 기록이 바닥), 그 뒤 Poll 이 끊기면 10 s 안에 날던 이웃이라 다시 거절, Poll 이 오면 받음
    a.tg(4)
    b.tg(5)
    sw.run(15000, until=lambda: not b.fc.armed)
    landed = not b.fc.armed
    sw.run(300)
    g_land = why(a.tg(3, 0.0, 0.0))
    a.tg(4)
    sw.run(300)
    sw.no_frames = True
    sw.run(400)
    g_cut = why(a.tg(3, 0.0, 0.3))
    sw.no_frames = False
    sw.run(300)
    g_back = why(a.tg(3, 0.0, 0.3))
    check("  이웃이 내려앉아 시동이 꺼진 뒤 0.3 s: op 3 받음 (바닥이라는 새 기록이 바로 풂, v3.7 은 2 s), 그 뒤 Poll 이 0.4 s "
          "끊긴 동안은 거절 (10 s 안에 날던 이웃, 이유 13), Poll 이 다시 오면 받음",
          landed and g_land == (0, 3, 0) and g_cut == (2, 3, D_NEIGHBOR) and g_back == (0, 3, 0), (landed, g_land, g_cut, g_back))

    # ---- 2: 보드가 제어하지 않아도 떠 있으면 날고 있음 (상태 3, 관 AIR 반지름 0.1). probe_air 의 세 경우
    res = {}
    for case in ("op6", "rc_loiter", "board_land"):
        sw = ms.Swarm([(-0.6, 0.0), (1.2, 0.0)], libs=libs[:2], seed=11)
        ok = sw.prepare()
        a, b = sw.drones
        sw.run(500)
        a.tg(4)
        sw.run(300)
        t = sw.now
        if case == "op6":
            b.tg(6)
            sw.run(2100)
        elif case == "rc_loiter":
            b.fc.mode = 5
            sw.run(2100)
        else:
            b.fc.teleport_map(1.85, 0.0)    # x 구역 (1.8) 밖: 보드가 LAND
            sw.run(1500)                    # FC 가 LAND 로 바뀐 뒤 (보드의 LAND 표시는 지워짐), 아직 0.2 m 위
        rb = records(b)
        r3 = why(a.tg(3, 1.2, 0.0))
        sw.run(3000)
        res[case] = (ok, rb, r3, round(b.fc.alt, 2), round(min_center(sw, t), 3))
    good = all(v[0] and v[2] == (2, 3, D_NEIGHBOR) and v[1]["tube"] and v[1]["tflags"] & 0x04 and
               abs(v[1]["r"] - 0.1) < 1e-6 and v[4] > 0.5 for v in res.values()) and \
        res["op6"][1]["state"] == 3 and res["rc_loiter"][1]["state"] == 3 and res["board_land"][1]["state"] == 3 and \
        not res["op6"][1]["flags"] & 0x04
    check("v3.7b 검토 2: 이웃이 op 6 뒤 떠 있음 / 조종기 LOITER / 보드 LAND 로 내려오는 중: 그 이웃의 상태 칸 3, CONTROL 없음, "
          "관 AIR 반지름 0.1 m -> 곧은 op 3 거절 (이유 13)", good, res)

    # 받는 쪽: 이웃 2 의 기록을 만들어 넣는다 (1대). 날고 있음 = CONTROL, LANDING, 상태 3, 높이 > 200 mm (상태 3 을 모르는 v3.7
    # 보드가 op 6 뒤 떠 있을 때). 마지막 기록이 바닥이면 바로 풂, 날고 있으면 10 s 쥠 (Poll 은 그대로 옴)
    sw, d = one(libs, 77, start=(-0.6, 0.0))
    ok = sw.prepare()
    d.lib.fcl_neighbor.argtypes = [ctypes.c_uint8, ctypes.c_char_p, ctypes.c_uint32, ctypes.c_uint32]
    d.lib.fcl_neighbor.restype = None

    def nrec(flags, state, h, seq):
        v = [800, 300, 0, 0, 800, 300, h]
        r = bytes([0xA5, 1, flags, state]) + b"".join(struct.pack("<h", x) for x in v) + \
            struct.pack("<H", sw.now & 0xFFFF) + bytes([10, seq & 0xFF]) + bytes(8)
        return r + struct.pack("<H", x25crc(r).crc)

    got = []
    for name, fl_, st_, h_ in (("v3.7 높이 1.0 m (CONTROL 없음, 상태 0)", 3, 0, 1000), ("높이 0.15 m", 3, 0, 150),
                               ("LANDING", 0x23, 0, 150), ("상태 3", 3, 3, 150), ("바닥 (높이 10 mm)", 3, 0, 10),
                               ("CONTROL", 7, 1, 150), ("시동 꺼짐 바닥", 3, 0, 10)):
        d.lib.fcl_neighbor(2, nrec(fl_, st_, h_, len(got)), sw.frame(), sw.now)
        sw.run(30)
        got.append((name, why(d.tg(3, -0.6, 0.3 if len(got) % 2 else 0.0))[2]))
        d.tg(4)
    want = [13, 0, 13, 13, 0, 13, 0]
    t = sw.now
    d.lib.fcl_neighbor(2, nrec(7, 1, 1000, 9), sw.frame(), sw.now)
    sw.run(9500)
    l95 = why(d.tg(3, -0.6, 0.0))
    sw.run(1000)
    l105 = why(d.tg(3, -0.6, 0.3))
    check("v3.7b 검토 1, 2 (받는 쪽, 이웃 2 의 기록을 넣음): 높이 1.0 m (v3.7 보드가 op 6 뒤 떠 있음), LANDING, 상태 3, CONTROL "
          "-> 곧은 op 3 거절 13, 높이 0.15 m / 바닥 -> 바로 받음; 날고 있다는 마지막 기록은 9.5 s 뒤에도 거절, 10.5 s 뒤 받음",
          ok and [g for _, g in got] == want and l95 == (2, 3, D_NEIGHBOR) and l105 == (0, 3, 0), (got, l95, l105))

    # ---- 3: 곧은 이동 중 날고 있는 이웃이 나타나면 그 자리에 멈춤 (op 3 / op 12)
    out, nbr_hold = {}, {}
    for what in ("op3", "op12"):
        sw = ms.Swarm([(-0.6, 0.0), (1.2, 0.6)], libs=libs[:2], seed=31)
        ok = prepare_some(sw, [0])
        a, b = sw.drones
        t = sw.now
        g = why(a.tg(3, 1.2, 0.0)) if what == "op3" else why(a.tg(12, 0, 0.8, 0.6))
        sw.run(800)
        b.fc.armed = True                    # 1번이 이륙한다 (0.2 m 를 넘으면 날고 있음)
        sw.run(300)
        b.fc.takeoff(1.0)
        t_up = sw.now
        sw.run(3000)
        ev = a.ev("tg_goto_nbr_hold", t) if what == "op3" else [e for e in a.ev("tg_step_abort", t) if e[1] == 8]
        sw.run(3000)
        x = a.fc.truth_map()
        out[what] = (ok, g, ev[:1], round((ev[0][0] - t_up) / 1000, 2) if ev else None, [round(v, 2) for v in x],
                     round(math.hypot(*a.fc.truth_map_vel()), 3), round(min_center(sw, t), 3))
        # v3.7b 2차 검토: 멈춘 뒤 TGOTO 표시 4194304 (TGF_NBR_HOLD), 다음에 받은 op 4 가 지움
        fl_hold = tgoto_flags(a, ev[0][0] + 300) if ev else []
        g4 = why(a.tg(4))
        sw.run(700)
        fl_after = tgoto_flags(a, sw.now - 400)
        nbr_hold[what] = (bool(fl_hold) and all(f & F_NBR_HOLD for _, f in fl_hold) and g4 == (0, 4, 0) and
                          bool(fl_after) and not any(f & F_NBR_HOLD for _, f in fl_after),
                          fl_hold[-1:], g4, fl_after[-1:])
    o3, o12 = out["op3"], out["op12"]
    check("v3.7b 검토 3: 곧은 op 3 (1.2, 0) 을 받은 뒤 1번이 이륙: 0.2 m 를 넘어 들리면 E tg_goto_nbr_hold (1), 그 자리에 섬 "
          "(x < 0.9, 0.05 m/s 아래)", o3[0] and o3[1] == (0, 3, 0) and o3[2] and o3[2][0][1] == 1 and o3[4][0] < 0.9 and
          o3[5] < 0.05, o3)
    check("  op 12 계단 시험 중 1번이 이륙: E tg_step_abort (8 이웃, 1), 그 자리에 섬", o12[0] and o12[1] == (0, 12, 0) and o12[2]
          and o12[2][0][2] == 1 and o12[5] < 0.05, o12)
    check("  v3.7b 2차 검토: 멈춘 뒤 (op 3, op 12 모두) TGOTO 표시 4194304 (노트북이 받은 목표와 달라짐), 다음 op 4 가 지움",
          all(v[0] for v in nbr_hold.values()), nbr_hold)

    # ---- 4: TT-D-ERG 중 관 없이 나는 이웃이 1 s 넘게: p^r = 지금 자리, E ttd_unheld, 표시 2097152, TTD [13], op 3 거절 13
    sw = ms.Swarm([(-0.6, 0.0), (1.2, 0.0)], libs=libs[:2], seed=41)
    ok = sw.prepare()
    a, b = sw.drones
    sw.ttd_start([(-0.6, 0.0), (1.2, 0.0)], lead_frames=0)
    sw.run(2000)
    orig = b.tx
    b.tx = lambda frame, slot, frag_10us=60, _d=b: ms.Drone.tx(_d, frame, slot, 30)   # 둘째 조각에 관을 안 실음
    t = sw.now
    g0 = why(a.tg(3, 0.3, 0.6))
    sw.run(3500)
    ev = a.ev("ttd_unheld", t)
    info_ = a.ttd_info()
    x = a.fc.truth_map()
    fl = tgoto_flags(a, t + 2400)
    msg = a.ttd_msgs(t + 2400)
    g1 = why(a.tg(3, 0.3, -0.6))
    b.tx = orig
    t1 = sw.now
    sw.run(600)
    fl2 = tgoto_flags(a, t1 + 300)
    g2 = why(a.tg(3, 0.3, -0.6))
    dt_ev = ev[0][0] - t if ev else None
    check("v3.7b 검토 4: TT-D-ERG 중 1번이 관을 안 보냄 (상태는 CONTROL): 약 2 s 뒤 (관 1 s + 1 s) E ttd_unheld (1, 표시), "
          "p^r = 그때 자리 (목표 (0.3, 0.6) 에 못 감), 표시 2097152, TTD [13] = 1, TT-D-ERG op 3 거절 (13)",
          ok and g0 == (0, 3, 0) and ev and ev[0][1] == 1 and 1900 <= dt_ev <= 2300 and
          math.dist((info_["pr_x"], info_["pr_y"]), (0.3, 0.6)) > 0.2 and fl and all(f & F_TTD_UNHELD for _, f in fl) and
          msg and msg[-1][1][13] == 1.0 and g1 == (2, 3, D_NEIGHBOR),
          (g0, ev, dt_ev, round(info_["pr_x"], 3), round(info_["pr_y"], 3), [round(v, 2) for v in x],
           fl[-1:] if fl else None, msg[-1][1][12:] if msg else None, g1))
    check("  관이 다시 오면 표시가 지워지고 op 3 받음", fl2 and not any(f & F_TTD_UNHELD for _, f in fl2) and g2 == (0, 3, 0),
          (fl2[-1:], g2))

    # ---- 5: 내 번호를 쓰는 다른 보드 (1번의 방송을 1번에 다시 넣음): 표시 524288, op 2 / op 13 켬 거절 14, op 4/5/6 받음
    sw = ms.Swarm([(-0.6, 0.0), (1.2, 0.0)], libs=libs[:2], seed=22)
    ok = sw.prepare()
    a, b = sw.drones
    t = sw.now
    for k in range(50):
        f0, f1 = b.tx(sw.frame(), 0)
        b.rx(f0)
        b.rx(f1)
        sw.run(20)
    r = [why(b.tg(13, 1, 0, 0)), why(b.tg(2)), why(b.tg(4)), why(b.tg(13, 0)), why(b.tg(5))]
    sw.run(300)
    r.append(why(b.tg(6)))
    sw.run(500)
    r.append(why(b.tg(2)))
    fl = tgoto_flags(b, t + 200)
    n_ev = len(b.ev("nbr_own_id", t))
    sw.run(10500)
    fl_off = tgoto_flags(b, sw.now - 300)
    r_after = why(b.tg(2))
    check("v3.7b 검토 5: 1번이 내 번호 (1) 의 상태·관을 들음: 표시 524288, E nbr_own_id 한 번, op 13 켬 (2, 13, 14), op 2 "
          "(날 때 2, 2, 14 / op 6 뒤 2, 2, 14), op 4·13 끔·5·6 받음; 10 s 안 들리면 표시 지워지고 op 2 받음",
          ok and r[0] == (2, 13, D_OWN_ID) and r[1] == (2, 2, D_OWN_ID) and r[2] == (0, 4, 0) and r[3] == (0, 13, 0) and
          r[4] == (0, 5, 0) and r[5] == (0, 6, 0) and r[6] == (2, 2, D_OWN_ID) and fl and all(f & F_OWN_ID for _, f in fl)
          and n_ev == 1 and fl_off and not any(f & F_OWN_ID for _, f in fl_off) and r_after == (0, 2, 0),
          (r, n_ev, fl[-1:], fl_off[-1:], r_after))

    # ---- 6: 상태 기록이 없는 옛 이웃 (v3.6 전 펌웨어 = 빈 무늬): 표시 1048576, op 13 시작 안 함 (ttd_wait_legacy, 4000 + 번호),
    #         op 3 은 막지 않음. 한 번만 빈 무늬 (v3.7 보드가 Poll 끊긴 뒤) 는 옛 이웃이 아님
    sw = ms.Swarm([(-0.6, 0.0), (1.2, 0.6)], libs=libs[:2], seed=61)
    a, b = sw.drones
    orig = b.tx

    def tx_v2(frame, slot, frag_10us=60, _d=b):
        f0, f1 = ms.Drone.tx(_d, frame, slot, frag_10us)
        return f0[:20] + b"\x00" + f0[21:], f1[:20] + b"\x00" + f1[21:]

    b.tx = tx_v2                            # 1번은 처음부터 빈 무늬만 (2판 펌웨어 흉내, 검토 p7)
    ok = sw.prepare()
    t = sw.now
    on = why(a.tg(13, 1, 0, 0))
    sw.run(5500, until=lambda: a.ev("ttd_wait_timeout", t) or a.ev("ttd_start", t))
    fl = tgoto_flags(a, t)
    wl, wt, st_ = a.ev("ttd_wait_legacy", t), a.ev("ttd_wait_timeout", t), a.ev("ttd_start", t)
    g3 = why(a.tg(3, -0.6, -0.5))
    b.tx = orig
    t1 = sw.now
    sw.run(400)
    fl2 = tgoto_flags(a, t1 + 150)
    once = {"n": 0}

    def tx_once(frame, slot, frag_10us=60, _d=b):
        f0, f1 = ms.Drone.tx(_d, frame, slot, frag_10us)
        if once["n"] == 0:
            once["n"] = 1
            f0, f1 = f0[:20] + b"\x00" + f0[21:], f1[:20] + b"\x00" + f1[21:]
        return f0, f1

    b.tx = tx_once
    t2 = sw.now
    sw.run(600)
    fl_once = tgoto_flags(a, t2)
    bad_once = [e for e in a.ev("nbr_bad", t2)]
    check("v3.7b 검토 6: 1번이 늘 빈 무늬 (옛 펌웨어): 표시 1048576, op 13 b = 0 받지만 시작 안 함 (E ttd_wait_legacy (1, 1)), "
          "5 s 뒤 ttd_wait_timeout b = 4001, 곧은 op 3 은 받음 (옛 이웃은 막지 않음); 맞는 기록이 오면 표시 지워짐",
          ok and on == (0, 13, 0) and fl and all(f & F_LEGACY for _, f in fl) and wl and wl[0][1:] == (1, 1) and wt and
          wt[0][2] == 4001 and not st_ and g3 == (0, 3, 0) and fl2 and not any(f & F_LEGACY for _, f in fl2),
          (ok, on, wl, wt, st_, g3, fl[-1:], fl2[-1:]))
    check("  빈 무늬 방송 한 번 (Poll 이 끊긴 v3.7 보드): 옛 이웃 표시 없음", once["n"] == 1 and fl_once and
          not any(f & F_LEGACY for _, f in fl_once), (fl_once[-1:], bad_once))

    # ---- 7: op 1 (새 비행) 이 FC 만 (tg.fc_only) 을 지운다: 착륙한 기체가 다시 지도 위 상태·관을 보낸다
    sw, d = one(libs, 75, start=(-0.6, 0.0))
    ok = sw.prepare()
    d.tg(6)
    sw.run(4000)
    fco = why(d.tg(2, 1.0))
    sw.run(1000)
    rf = records(d)
    d.tg(5)
    sw.run(20000, until=lambda: not d.fc.armed)
    sw.run(1500)
    t = sw.now
    d.fc.mode = ms.GUIDED
    h1 = why(d.tg(1))
    sw.run(4000, until=lambda: d.ev("tg_home_ok", t))
    sw.run(600)
    rg = records(d)
    fl = tgoto_flags(d, sw.now - 600)
    check("v3.7b 검토 7: FC 만으로 난 뒤 (상태 VALID 없음, 관 없음) 착륙 + op 1: 다시 VALID|FUSED, 관 있음 (바닥 반지름 0), "
          "TGOTO 표시 FC 만 (8192) 없음", ok and fco == (0, 2, 0) and not rf["flags"] & 1 and not rf["tube"] and h1 == (0, 1, 0)
          and rg["flags"] & 3 == 3 and rg["tube"] and rg["r"] == 0.0 and fl and not fl[-1][1] & F_FC_ONLY, (fco, rf, h1, rg))

    # ---- 8: TT-D-ERG 속도 한도 = min(v_max 0.5, op 7): op 7 = 0.8 이어도 0.5 m/s 넘게 명령하지 않음
    sw = ms.Swarm([(-0.6, 0.0), (1.2, 0.0)], libs=libs[:2], seed=1)
    ok = sw.prepare()
    for d in sw.drones:
        d.tg(7, 0.8)
    sw.run(300)
    t = sw.now
    sw.ttd_start([(1.2, 0.0), (-0.6, 0.0)], lead_frames=0)
    sw.run(20000, until=lambda: all(d.ev("ttd_arrived", t) for d in sw.drones) and sw.now > t + 2000)
    m = sw.metrics([(1.2, 0.0), (-0.6, 0.0)], since=t)
    cmd = max(math.hypot(int(p[9]), int(p[10])) for d in sw.drones for ms_, p in d.glines if ms_ > t)
    check("v3.7b 검토 8: op 7 = 0.8, TT-D-ERG v_max 0.5: 명령 속도 <= 0.5 m/s (+ 반올림), 실제 <= 0.52, 둘 다 도착, 부딪힘 없음",
          ok and cmd <= 501 and m["vmax"] <= 0.52 and all(x is not None for x in m["arrival_s"]) and m["min_center"] >= 0.45,
          f"명령 {cmd:.0f} mm/s, {ms.fmt(m)}")

    # ---- 10: 장애물 옆 목표: p^v 가 p^r 에서 약 0.1 m 떨어져 선다 -> p^v 가 선 자리로 도착 (S1 의 (0.3, +-0.6), 막는 띠 끝 (0.85, 0))
    obs = [(0.3, 0.0, 0.3)]
    for seed in (1, 2):
        sw, d = one(libs, seed, start=(-0.5, 0.0))
        ok = sw.prepare()
        sw.ttd_start([(-0.5, 0.0)], need=0, obstacles=obs)
        sw.run(2200)
        legs = []
        for g in ((0.3, 0.6), (0.3, -0.6), (0.85, 0.0)):
            tl = sw.now
            a3 = why(d.tg(3, *g))
            sw.run(25000, until=lambda: bool(d.ev("ttd_arrived", tl)))
            arr = d.ev("ttd_arrived", tl)
            sw.run(1500)
            msg = d.ttd_msgs(sw.now - 1100)
            ko = min(math.dist(r[0][:2], (0.3, 0.0)) for ms_, r in sw.truth if ms_ >= tl) - 0.3 - R_A
            legs.append((g, a3, round((arr[0][0] - tl) / 1000, 2) if arr else None, arr[0][1:] if arr else None,
                         round(msg[-1][1][12], 3) if msg else None, msg[-1][1][8] if msg else None, round(ko, 3)))
        good = ok and all(L[1] == (0, 3, 0) and L[2] is not None and 50 <= L[3][1] <= 130 and L[4] is not None and
                          abs(L[4] - L[3][1] / 1000) < 0.02 and L[5] == 3.0 and L[6] > -0.05 for L in legs)
        check(f"v3.7b 검토 10 (seed {seed}): 장애물 (0.3, 0) R_o 0.3 옆 목표 (0.3, 0.6), (0.3, -0.6), (0.85, 0) 모두 25 s 안 "
              f"E ttd_arrived (b = |p^v - p^r| 50~130 mm), TTD 상태 3, TTD [12] = 그 값, 막는 띠 (R_o + R_a) 안으로 5 cm 넘게 "
              f"안 들어감", good, legs)
    # 막혀서 기는 것은 도착이 아니다: 둘은 TT-D-ERG 로 정면 바꾸기, 셋째는 점 이동으로 (0.3, -0.75) 에 떠 있음 (곧은 op 3 은 13).
    # 0번이 (-0.3, -0.7) 근처에서 delta 0 근처로 기며 p^v 걸음 < 1 mm (목표 1.7 m 앞): delta > 0.5 일 때만 '섰다'
    for seed in (1, 2):
        sw = ms.Swarm([(-0.6, 0.0), (1.2, 0.0), (0.3, -0.75)], libs=libs[:3], seed=seed)
        ok = sw.prepare()
        t = sw.now
        c = sw.frame() + 100
        for k, g in ((0, (1.2, 0.0)), (1, (-0.6, 0.0))):
            sw.drones[k].tg(13, 1, 2, c)
            sw.drones[k].tg(3, *g)
        cr = why(sw.drones[2].tg(3, 0.3, 0.75))
        sw.run(32000)
        arr = [d.ev("ttd_arrived", t) for d in sw.drones[:2]]
        far = [math.dist(d.fc.truth_map(), g) for d, g in zip(sw.drones[:2], ((1.2, 0.0), (-0.6, 0.0)))]
        good = ok and cr == (2, 3, D_NEIGHBOR) and all(not a or a[0][2] <= 300 for a in arr) and \
            all(not a for a, f in zip(arr, far) if f > 0.5) and min_center(sw, t, 0, 2) > 0.45
        check(f"  (seed {seed}) 셋째가 가운데 아래 떠 있어 막힌 바꾸기: 도착은 |p^v - p^r| <= 0.3 m 일 때만, 목표에서 0.5 m 넘게 "
              f"막혀 기는 기체는 도착이 아님, 셋째의 곧은 op 3 은 거절 13, 부딪힘 없음", good,
              (cr, [a[:1] for a in arr], [round(f, 2) for f in far], round(min_center(sw, t, 0, 2), 3)))


# ====================================================================== 11) v3.7b 2차 검토
class MuteFC(ms.MeasuredFC):
    """FC 가 없는 보드 (보드만 시험 TAGF_BENCH): 아무것도 보내지 않고 움직이지 않는다. alt 는 UWB 거리용 (안테나 1.0 m)"""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.alt = 1.0 - ms.ANT

    def step(self, dt, now):
        pass

    def emit(self, now):
        return []

    def receive(self, m, now):
        pass


def state_rec(flags, state, h, seq, now, ext=0, xy=(800, 300)):
    """3판 상태 기록 32 바이트 (frames.h). ext = [22] (v3.7b 는 UWBF_SX_AIR 1, v3.7 이전은 0)"""
    v = [xy[0], xy[1], 0, 0, xy[0], xy[1], h]
    r = bytes([0xA5, 1, flags, state]) + b"".join(struct.pack("<h", x) for x in v) + \
        struct.pack("<H", now & 0xFFFF) + bytes([10, seq & 0xFF, ext]) + bytes(7)
    return r + struct.pack("<H", x25crc(r).crc)


def tgoto_xy(d):
    """마지막 TGOTO 의 보드 어림 지도 위치 (x, y)"""
    for _, m in reversed(d.ble):
        if m.get_type() == "DEBUG_FLOAT_ARRAY" and m.name.rstrip("\x00") == "TGOTO":
            return float(m.data[0]), float(m.data[1])
    return float("nan"), float("nan")


def prep_mixed(sw, fly, uwb_only=()):
    """fly 기체만 시작 자리·시동·이륙·op 2. uwb_only 는 UWB 설정 + op 0 만 (op 1 없음 = 관 없음, 시동 꺼짐, 바닥)"""
    sw.run(1500)
    for k in list(fly) + list(uwb_only):
        sw.drones[k].config_uwb()
        sw.drones[k].tg(0)
    sw.run(300)
    t = sw.now
    for k in fly:
        sw.drones[k].tg(1)
    sw.run(3000, until=lambda: all(sw.drones[k].ev("tg_home_ok", t) for k in fly))
    for k in fly:
        sw.drones[k].fc.armed = True
    sw.run(1100)
    for k in fly:
        sw.drones[k].fc.takeoff(1.0)
    sw.run(6000, until=lambda: all(sw.drones[k].fc.climb_to is None for k in fly))
    sw.run(1500)
    ok = True
    for k in fly:
        d = sw.drones[k]
        ok &= ms.ack_ok(d.tg(7, ms.SPEED)) and ms.ack_ok(d.tg(8, *ms.FENCE, ms.MARGIN)) and ms.ack_ok(d.tg(2))
    sw.run(500)
    return ok


def unheld_setup(libs, seed):
    """검토 4 와 같은 판: 2대 TT-D-ERG (제자리 목표) 뒤 0번이 (0.3, 0.6) 으로, 1번은 관을 안 보냄 (상태는 CONTROL).
    돌려주는 것: sw, a, b, 1번의 원래 tx, 0번이 멈춘 때 (E ttd_unheld, 없으면 None)"""
    sw = ms.Swarm([(-0.6, 0.0), (1.2, 0.0)], libs=libs[:2], seed=seed)
    ok = sw.prepare()
    a, b = sw.drones
    sw.ttd_start([(-0.6, 0.0), (1.2, 0.0)], lead_frames=0)
    sw.run(2000)
    orig = b.tx
    b.tx = lambda frame, slot, frag_10us=60, _d=b: ms.Drone.tx(_d, frame, slot, 30)   # 둘째 조각에 관을 안 실음
    t = sw.now
    ok = ok and why(a.tg(3, 0.3, 0.6)) == (0, 3, 0)
    sw.run(3000, until=lambda: bool(a.ev("ttd_unheld", t)))
    ev = a.ev("ttd_unheld", t)
    return sw, a, b, orig, (ev[0][0] if ok and ev else None)


def test_v37b2(libs):
    print("\n--- 11) v3.7b 2차 검토 (높이로 보는 '날고 있음' 좁힘 [22] / RAW_UWB, 시험 보드·바닥 보드 옆 바꾸기, 관 없이 나는 "
          "이웃으로 멈춘 동안 도착 안 셈·풀리면 목표로, op 1 번호 겹침, 시작 프레임 벽 이력, 같은 방송 = 같은 프레임)")
    # ---- 1: 내 기록 [22] = 1, 받는 쪽 규칙 (1대, 이웃 2 의 기록을 넣음)
    sw, d = one(libs, 79, start=(-0.6, 0.0))
    ok = sw.prepare()
    d.lib.fcl_neighbor.argtypes = [ctypes.c_uint8, ctypes.c_char_p, ctypes.c_uint32, ctypes.c_uint32]
    d.lib.fcl_neighbor.restype = None
    own = (ctypes.c_uint8 * 32)()
    d.lib.fcl_state_record(own, sw.now)
    check("v3.7b 2차 검토: 내 상태 기록 [22] = 1 (UWBF_SX_AIR), [23..29] = 0, CRC 맞음 (v3.7 받는 쪽도 그대로 받음)",
          own[22] == 1 and bytes(own[23:30]) == bytes(7) and
          struct.unpack("<H", bytes(own[30:32]))[0] == x25crc(bytes(own[:30])).crc, bytes(own).hex())
    cases = (("v3.7b 바닥 (시동 꺼짐) 높이 1.0 m, 상태 0, [22]=1", 3, 0, 1000, 1, 0),
             ("v3.7b 상태 3 높이 0.15 m, [22]=1", 3, 3, 150, 1, 13),
             ("v3.7b CONTROL, [22]=1", 7, 1, 1000, 1, 13),
             ("v3.7b LANDING, [22]=1", 0x23, 0, 300, 1, 13),
             ("시험 보드 VALID|RAW_UWB 높이 1.0 m, [22]=0 (v3.7 판도)", 0x41, 0, 1000, 0, 0),
             ("시험 보드 VALID|RAW_UWB 높이 1.0 m, [22]=1", 0x41, 0, 1000, 1, 0),
             ("v3.7 VALID|FUSED 높이 1.0 m, 상태 0, [22]=0 (op 6 뒤 떠 있음)", 3, 0, 1000, 0, 13),
             ("v3.7 VALID 없음 높이 0.25 m, [22]=0", 0, 0, 250, 0, 13),
             ("v3.7b VALID 없음 (op 1 없음) 높이 0.25 m, 상태 0, [22]=1", 0, 0, 250, 1, 0),
             ("v3.7 바닥 높이 10 mm, [22]=0", 3, 0, 10, 0, 0))
    got = []
    for k, (name, fl_, st_, h_, ext, _) in enumerate(cases):
        d.lib.fcl_neighbor(2, state_rec(fl_, st_, h_, k, sw.now, ext), sw.frame(), sw.now)
        sw.run(30)
        got.append((name, why(d.tg(3, -0.6, 0.3 if k % 2 else 0.0))[2]))
        d.tg(4)
    check("  받는 쪽: 높이 > 200 mm 는 [22] = 0 이고 RAW_UWB 가 아닌 기록만 날고 있음 (거절 13). 시험 보드 (RAW_UWB) 와 "
          "[22] = 1 의 시동 꺼진 기록은 높이와 상관없이 받음, 상태 3·CONTROL·LANDING 은 늘 13",
          ok and [g for _, g in got] == [c[5] for c in cases], got)
    # 같은 방송 = 받은 프레임이 같음: v3.7 이웃 (관에 AIR 없음, 상태는 높이 1.0 m) 의 상태와 관이 1 ms 어긋나 받혀도 둘 다 본다
    d.lib.shim_put_tube.argtypes = [ctypes.POINTER(ctypes.c_float), ctypes.c_uint, ctypes.c_uint, ctypes.c_uint,
                                    ctypes.POINTER(ctypes.c_uint8)]
    sw.run(40)
    f0, t0 = sw.frame(), sw.now
    d.lib.fcl_neighbor(2, state_rec(3, 0, 1000, 50, t0, 0), f0, t0 - 1)
    d.lib.fcl_tube(2, tube_bytes(d.lib, [0.8, 0.3, 0.8, 0.3, 0.0], 51, 0, t0 & 0xFFFF), f0, t0)
    skew = why(d.tg(3, -0.6, 0.3))
    d.tg(4)
    sw.run(40)
    f1, t1 = sw.frame(), sw.now
    d.lib.fcl_tube(2, tube_bytes(d.lib, [0.8, 0.3, 0.8, 0.3, 0.0], 52, 0, t1 & 0xFFFF), f1, t1)
    later = why(d.tg(3, -0.6, 0.0))
    d.tg(4)
    check("  같은 방송 (같은 프레임) 의 상태가 관보다 1 ms 앞서 받힘: 둘 다 봄 -> 곧은 op 3 거절 13 (v3.7b 는 관만 봐 받았다); "
          "다음 프레임의 관만 오면 그 관 (마지막 기록, 날고 있음 아님) 으로 받음",
          skew == (2, 3, D_NEIGHBOR) and later == (0, 3, 0), (skew, later))

    # ---- 2: op 1 도 번호 겹침이면 거절 14 (바닥에서 이륙 순서가 멈춤), 10 s 안 들리면 받음
    sw, d = one(libs, 80, start=(-0.6, 0.0))
    d.lib.fcl_neighbor.argtypes = [ctypes.c_uint8, ctypes.c_char_p, ctypes.c_uint32, ctypes.c_uint32]
    d.lib.fcl_neighbor.restype = None
    sw.run(1500)
    d.config_uwb()
    d.tg(0)
    sw.run(300)
    t = sw.now
    for k in range(5):
        d.lib.fcl_neighbor(d.tag, state_rec(0x41, 0, 1000, k, sw.now, 1), sw.frame(), sw.now)
        sw.run(40)
    r1 = why(d.tg(1))
    sw.run(700)
    fl = tgoto_flags(d, t)
    sw.run(9700)
    r1b = why(d.tg(1))
    sw.run(3000, until=lambda: bool(d.ev("tg_home_ok", t)))
    check("v3.7b 2차 검토: 바닥에서 내 번호 (0) 를 쓰는 다른 보드가 들림 -> op 1 거절 (2, 1, 14), TGOTO 524288; "
          "10 s 안 들리면 op 1 받음, 시작 자리 잡음",
          r1 == (2, 1, D_OWN_ID) and fl and fl[-1][1] & F_OWN_ID and r1b == (0, 1, 0) and bool(d.ev("tg_home_ok", t)),
          (r1, fl[-1:], r1b))

    # ---- 3: 시험 보드 (번호 3, FC 없음, RAW_UWB 높이 1.0 m) + 바닥 보드 (번호 2, op 1 없음, 시동 꺼짐, 거리 센서 0.25 m)
    #         옆에서 2대 TT-D-ERG 바꾸기 (검토 bench2·benchapp2·pGround), 1대 곧은 op 3 (bench1)
    for seed in (1, 2):
        sw = ms.Swarm([(-0.6, 0.0), (1.2, 0.0), (0.3, -0.9), (0.3, 0.9)], libs=libs[:4], seed=seed)
        g, bench = sw.drones[2], sw.drones[3]
        bench.fc = MuteFC((0.3, 0.9), 0.0, bench.rng)
        bench.lib.fcl_bench.argtypes = [ctypes.c_float]
        bench.lib.fcl_bench(1.0)
        sw.silence(3, 0, 10 ** 9)            # 시험 보드는 바꾸기 2 s 뒤에 켜짐
        ok = prep_mixed(sw, [0, 1], uwb_only=[2])
        g.fc.alt = 0.25                      # 바닥 보드의 높이 값 (시동 꺼짐, 놓인 받침 / EKF 밀림)
        sw.run(600)
        t = sw.now
        goals = [(1.2, 0.0), (-0.6, 0.0)]
        c = sw.frame() + 100
        acks = [(why(sw.drones[k].tg(13, 1, 1, c, 1 << (1 - k))), why(sw.drones[k].tg(3, *goals[k]))) for k in (0, 1)]
        sw.run(3000, until=lambda: all(sw.drones[k].ttd_info()["mode"] == 2.0 for k in (0, 1)))
        sw.silence(3, 0, sw.now + 2000)
        sw.run(25000, until=lambda: all(sw.drones[k].ev("ttd_arrived", t) for k in (0, 1)) and sw.now > t + 6000)
        resend = [why(sw.drones[k].tg(3, *goals[k])) for k in (0, 1)]
        far = [round(math.dist(sw.drones[k].fc.truth_map(), goals[k]), 3) for k in (0, 1)]
        bad = {n: [len(sw.drones[k].ev(n, t)) for k in (0, 1)] for n in ("ttd_unheld", "ttd_wait_nbr", "ttd_wait_timeout")}
        heard = [{2, 3} <= {e[1] for e in sw.drones[k].ev("nbr_new", 0)} for k in (0, 1)]   # 두 보드를 들었음
        flg = [f for k in (0, 1) for _, f in tgoto_flags(sw.drones[k], t)]
        good = ok and all(x == ((0, 13, 0), (0, 3, 0)) for x in acks) and all(r == (0, 3, 0) for r in resend) and \
            all(f < 0.15 for f in far) and not any(sum(v) for v in bad.values()) and \
            all(sw.drones[k].ev("ttd_arrived", t) for k in (0, 1)) and not any(f & F_TTD_UNHELD for f in flg) and \
            min_center(sw, t) > 0.45 and all(heard)
        check(f"v3.7b 2차 검토 (seed {seed}): 시험 보드 (RAW_UWB 1.0 m, 바꾸는 중 켜짐) + 시동 꺼진 바닥 보드 (높이 0.25 m, 관 "
              f"없음) 옆 2대 바꾸기: 같이 시작, ttd_unheld / ttd_wait_nbr 없음, 둘 다 도착 (0.15 m 안), op 3 다시 보내도 받음",
              good, (acks, resend, far, bad, round(min_center(sw, t), 3)))
    sw = ms.Swarm([(-0.6, 0.0), (0.3, -0.9), (0.3, 0.9)], libs=libs[:3], seed=3)
    g, bench = sw.drones[1], sw.drones[2]
    bench.fc = MuteFC((0.3, 0.9), 0.0, bench.rng)
    bench.lib.fcl_bench.argtypes = [ctypes.c_float]
    bench.lib.fcl_bench(1.0)
    ok = prep_mixed(sw, [0], uwb_only=[1])
    g.fc.alt = 0.25
    sw.run(1500)
    a = sw.drones[0]
    t = sw.now
    r3 = why(a.tg(3, 0.5, 0.0))
    sw.run(6000, until=lambda: bool(a.ev("tg_arrived", t)))
    check("  1대 + 시험 보드 + 바닥 보드: 곧은 op 3 (0.5, 0) 받음, 멈춤 (tg_goto_nbr_hold) 없이 도착",
          ok and r3 == (0, 3, 0) and bool(a.ev("tg_arrived", t)) and not a.ev("tg_goto_nbr_hold", t),
          (r3, a.ev("tg_arrived", t)[:1], a.ev("tg_goto_nbr_hold", t)[:1]))

    # ---- 4: 관 없이 나는 이웃으로 멈춘 동안 도착을 세지 않고, 관이 다시 오면 멈추기 전 목표로 이어 감
    sw, a, b, orig, t_h = unheld_setup(libs, 41)
    sw.run(3500)
    arr_hold = a.ev("ttd_arrived", t_h) if t_h else ["?"]
    fl_hold = tgoto_flags(a, (t_h or 0) + 100)
    st_hold = [m[8] for _, m in a.ttd_msgs((t_h or 0) + 100)]
    b.tx = orig
    t1 = sw.now
    sw.run(1500, until=lambda: bool(a.ev("ttd_unheld_end", t1)))
    end = a.ev("ttd_unheld_end", t1)
    inf = a.ttd_info()
    sw.run(15000, until=lambda: bool(a.ev("ttd_arrived", t1)))
    arr = a.ev("ttd_arrived", t1)
    far = math.dist(a.fc.truth_map(), (0.3, 0.6))
    check("v3.7b 2차 검토: 관 없이 나는 이웃으로 p^r 을 멈춘 3.5 s 동안 E ttd_arrived 없음, TGOTO 도착 (32) 없음, TTD 상태 2 "
          "(전에는 멈춘 자리에서 도착); 관이 다시 오면 E ttd_unheld_end (1, 11), p^r = (0.3, 0.6) 로 되돌려 도착 (0.15 m 안)",
          t_h is not None and not arr_hold and fl_hold and not any(f & F_ARRIVED for _, f in fl_hold) and st_hold and
          all(s == 2.0 for s in st_hold) and end and end[0][1:] == (1, 11) and
          math.dist((inf["pr_x"], inf["pr_y"]), (0.3, 0.6)) < 0.002 and arr and far < 0.15,
          (t_h, arr_hold[:1], fl_hold[-1:], st_hold[-2:], end[:1], round(inf["pr_x"], 3), round(inf["pr_y"], 3),
           arr[:1], round(far, 3)))
    # 그사이 op 4 를 받았으면 풀려도 되돌리지 않음
    sw, a, b, orig, t_h = unheld_setup(libs, 42)
    sw.run(800)
    a.tg(4)
    hold = a.ttd_info()
    sw.run(800)
    b.tx = orig
    t1 = sw.now
    sw.run(1500, until=lambda: bool(a.ev("ttd_unheld_end", t1)))
    end = a.ev("ttd_unheld_end", t1)
    sw.run(2000)
    inf = a.ttd_info()
    check("  멈춘 동안 op 4: 관이 다시 와도 되돌리지 않음 (E ttd_unheld_end (1, 1), p^r = op 4 자리)",
          t_h is not None and end and end[0][1:] == (1, 1) and
          math.dist((inf["pr_x"], inf["pr_y"]), (hold["pr_x"], hold["pr_y"])) < 0.002,
          (t_h, end[:1], (round(hold["pr_x"], 3), round(hold["pr_y"], 3)), (round(inf["pr_x"], 3), round(inf["pr_y"], 3))))
    # 막던 이웃이 조용해짐 (어디 있는지 모름): 10 s 동안 멈춘 채 (표시, TT-D-ERG op 3 거절 13), 그 뒤 표시만 풂 (되돌리지 않음)
    sw, a, b, orig, t_h = unheld_setup(libs, 43)
    sw.run(500)
    hold = a.ttd_info()
    t_q = sw.now
    sw.silence(1, t_q, t_q + 20000)
    sw.run(6000)
    fl6 = tgoto_flags(a, sw.now - 400)
    g6 = why(a.tg(3, 0.3, -0.6))
    sw.run(5500, until=lambda: bool(a.ev("ttd_unheld_end", t_q)))
    end = a.ev("ttd_unheld_end", t_q)
    t_e = sw.now
    sw.run(2500)
    fl_end = tgoto_flags(a, sw.now - 2000)
    arr_end = a.ev("ttd_arrived", t_e)
    inf = a.ttd_info()
    dt_end = (end[0][0] - t_q) / 1000 if end else None
    g4 = why(a.tg(4))                        # 노트북이 그 자리를 받아들임 -> 다시 도착을 셈
    t4 = sw.now
    sw.run(3000, until=lambda: bool(a.ev("ttd_arrived", t4)))
    arr4 = a.ev("ttd_arrived", t4)
    check("  막던 이웃이 조용해짐: 6 s 뒤에도 표시 2097152, TT-D-ERG op 3 거절 13; 마지막 기록 약 10 s 뒤 E ttd_unheld_end "
          "(1, 3), 표시 풀림, p^r 은 멈춘 자리 그대로, 그 뒤 2.5 s 도착 없음 (TGOTO 32 없음); op 4 뒤에는 도착",
          t_h is not None and fl6 and all(f & F_TTD_UNHELD for _, f in fl6) and g6 == (2, 3, D_NEIGHBOR) and end and
          end[0][1:] == (1, 3) and 9.4 <= dt_end <= 10.6 and fl_end and not any(f & F_TTD_UNHELD for _, f in fl_end) and
          not any(f & F_ARRIVED for _, f in fl_end) and not arr_end and g4 == (0, 4, 0) and bool(arr4) and
          math.dist((inf["pr_x"], inf["pr_y"]), (hold["pr_x"], hold["pr_y"])) < 0.002,
          (t_h, fl6[-1:], g6, end[:1], dt_end, fl_end[-1:], arr_end[:1], g4, arr4[:1]))

    # ---- 5: 시작 프레임의 벽 조건 R_a + 2 cm (op 13 은 R_a + 5 cm): 기다리는 동안 경계 쪽으로 밀린 기체도 시작
    res = {}
    for name, clear in (("벽까지 0.285 m 로 밀림 (R_a + 3.5 cm)", 0.285), ("벽까지 0.255 m 로 밀림 (R_a + 0.5 cm)", 0.255)):
        sw, d = one(libs, 81, start=(0.3, 0.875))
        ok = sw.prepare()
        sw.run(1500)
        t = sw.now
        on = why(d.tg(13, 1, 0, sw.frame() + 60))
        y_est0 = tgoto_xy(d)[1]
        sw.run(1050)
        x, y = d.fc.truth_map()
        y_est = tgoto_xy(d)[1]
        d.fc.teleport_map(x, y + (1.2 - clear) - y_est)   # 시작 프레임 약 0.15 s 전에 벽 쪽으로 (흔들림 흉내, 보드 어림 기준)
        sw.run(1500)
        res[name] = (ok, round(1.2 - y_est0, 3), on, d.ev("ttd_start", t)[:1], d.ev("ttd_fail", t)[:1])
    r1, r2 = res.values()
    check("v3.7b 2차 검토: op 13 은 벽까지 0.30 m 넘을 때 받고, 시작 프레임에는 R_a + 2 cm: 2.5 cm 밀려도 시작 (전에는 "
          "ttd_fail 3); 5 cm 밀리면 E ttd_fail (3, 100000 + y mm)",
          r1[0] and r1[2] == (0, 13, 0) and r1[3] and not r1[4] and r2[0] and r2[2] == (0, 13, 0) and not r2[3] and r2[4] and
          r2[4][0][1] == 3 and 100900 <= r2[4][0][2] <= 101000, res)


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(tempfile.mkdtemp(prefix="ttd_"))
    out.mkdir(parents=True, exist_ok=True)
    only = set(sys.argv[2:])               # 시험 몇 개만 (예: v37b core). 없으면 모두
    t0 = time.perf_counter()
    core = build_core(out)
    dll = ms.build(out)
    libs = ms.load(dll, 6, out)
    for name, fn, arg in (("core", test_core, core), ("records", test_records, libs), ("ops", test_ops, libs),
                          ("step", test_step, libs), ("single", test_single, libs), ("multi", test_multi, libs),
                          ("hover", test_hover, libs), ("review", test_review, libs), ("v37b", test_v37b, libs),
                          ("v37b2", test_v37b2, libs), ("timing", test_timing, core)):
        if not only or name in only:
            fn(arg)
    print(f"\n통과 {len(PASSES)}, 실패 {len(FAILS)}" + (": " + " / ".join(FAILS) if FAILS else " (모두 통과)") +
          f"  ({time.perf_counter() - t0:.0f} s)")
    print(f"결과 폴더: {out}")
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    main()
