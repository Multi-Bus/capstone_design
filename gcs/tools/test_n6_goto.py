"""n6_goto.py 시험 (화면 없이, 가짜 FC = SimLink). 실제 시간으로 돈다 (몇 분).
python -I test_n6_goto.py [log_dir]

확인하는 것
  A. GUID_TIMEOUT 3 s: 최고 속도 0.3 으로 묶임, 경고음 4번(FC 부저 명령), 이륙 중에는 속도 명령 안 보냄,
     시동 자리가 (0,0), 찍은 점 (1.0, 0.5) 에 도착, FC 좌표(기수 30° 돌아 있음)로도 맞는 자리, 기수 방향 그대로,
     높이 그대로, 지도 가장자리 밖 점은 무시, 위치 값이 끊기면 속도 0 → 3 s 뒤 LAND → 착지 후 시동 꺼짐.
  B. GUID_TIMEOUT 0.5 s: 0.8 m/s 까지 씀, 먼 점 도착, 기체가 지도 밖으로 밀리면 LAND,
     같은 원점으로 다시 이륙하려는데 지금 자리가 지도 밖이면 시동을 걸지 않음.
  C. 경고음 중 킬: 시동이 걸리지 않음. C2: 이륙 끝에 높이 값이 2 s 넘게 안 옴 → 작업이 죽지 않고 (TypeError 없음) LAND 까지.
     C3: 비행 중 뜻밖의 오류 → '■ 오류' 기록 + LAND (떠 있는 채 남지 않음).
  D~F. UWB 보정 (노트북 제어), 태그가 UWB 를 안 보냄, 앵커 좌우가 뒤집힘.
  G. 태그 제어 (실제 태그 펌웨어 코드를 zig 로 만든 DLL, SimTagLink, 명령 판 3): 인사(op 0), UWB 설정 한 번만,
     구역·속도·UWB, 시작 자리(op 1, 두 번째 op 9 없음), 이륙 중 0.6 m 아래에서 시작(op 2 + 높이) → 태그가 4 s 안에
     1.0 m 의 5 cm 안까지 올림, 두 점 (FC 밀림) 에서 실제 자리 0.12 m 안, 속도(op 7)·UWB 끔/켬(op 9), 멈춤(op 4),
     정밀 착륙(op 5) 닿은 자리 0.15 m 안, 상태 표시가 정상, 두 번째 이륙 뒤 킬(op 6 + LAND).
  H. 태그 DLL 이지만 op 0 에 답이 없음 (v3.3 처럼, 0.5 s 마다 8번 물음) → 노트북 제어로 날고 내림. --laptop-control 은 묻지도 않음.
  I. G 와 같은 태그 DLL 에서 태그 → 노트북 메시지를 하나씩 45 % 버림 (11-29 BLE: 답 ACK, 상태 TGOTO 도):
     연결, 시작 자리, 이륙 중 op 2, 두 점, 정밀 착륙이 모두 됨. 답이 빠진 명령은 상태의 echo 로 확인 (기록에 나옴).
  J. 이웃 태그 (태그 v3.6 의 DEBUG_FLOAT_ARRAY "NBR"): 받아서 저장·지도에 그림, 3 s 지나면 흐리게, 10 s 면 지움.
     끝에: 앵커 A2 거리가 안 오면 이륙 전 UWB 확인이 'A2 거리가 안 옴'으로 멈춤 (시작 자리를 시도하지 않음).
  K. TT-D-ERG (태그 v3.7, 명령 판 4. 그 소스로 만든 DLL 을 따로 부름): 시험 방 (x -1.2~1.8, y -1.2~1.2), GUID_TIMEOUT 0.5 s,
     --ttd, --obstacle=0.3,0,0.3. 바닥에서 op 11, 이륙한 뒤 op 13 → TT-D-ERG 돎, 다섯 점 (장애물 건너편 둘) 마다 20 s 안 도착,
     실제 중심이 장애물 중심에 R_o + R_a - 3 cm (0.52 m) 보다 가까이 가지 않음, 구역 안, 착륙·시동 꺼짐.
     K2: 장애물 안쪽·벽 0.55 m 밖 점은 set_target 이 거름, 날면서 오른쪽 클릭 장애물(op 11)·모두 지움, 지운 뒤에는 곧장 감.
         날고 있는 기체 위에는 장애물을 안 놓음. 켜기 전 (op 13 은 1.5 s 뒤) 에 장애물을 지나가는 점은 거름.
     K3: GUID_TIMEOUT 3 s (판 4 태그): 이륙 중에는 op 2 를 안 보냄, FC 이륙이 끝난 뒤 op 2 (높이 0), FC 가 아직 오르는
         중(vz)이라 까닭 7 로 거절되면 0.3 s 마다 다시. 이륙 누를 때 기수 값이 잠깐 늦어도 3 s 기다렸다가 이륙.
     K 는 그 밖에: 태그 enum tg_deny 와 노트북 까닭 글 (TGD_NBR_TTD 13 = 이웃 TT-D-ERG), 도착마다 5 s 제자리 흔들림 < 5 cm,
         날면서 앵커 1 프레임 1.4 s 끊김 → 태그가 TT-D-ERG 를 끔 (ttd_no_frame) → 노트북은 경고만 (다시 켜지 않음),
         꺼진 채 장애물을 지나가는 점은 거름, 체크를 다시 켜면 op 13, 내린 뒤 다시 이륙해도 장애물 (op 1 → op 11).
     K4: 인사(op 0)의 답(ACK)이 빠져 상태 echo 로만 받으면 판 번호(4)를 읽으려고 다시 물음. 끝내 답이 없으면 판 3 + 경고.
         op 13 의 d (param5) = 관을 받아야 할 이웃 번호 비트. 비행 없이: 켜기 전에 체크를 끄면 안 켬, op 13 이 가는 동안
         새로 찍은 점을 켠 뒤 다시 보냄, 장애물 안에서는 안 켬, 기준점 3 s 멈춤 경고, --ttd 흉내의 태그 소스 (판 4).
         K4b: 바닥 자리가 장애물의 피하는 거리 + 5 cm 안 (0, 0) 이면 이륙하지 않음.
     태그 소스: 세 번째 인자, 없으면 환경 변수 N6_TAG_SRC, 없으면 C:\\n6\\tagv3_stage39\\tag
python -I test_n6_goto.py <log_dir> abcdefghijk [태그 소스]   (두 번째 인자로 고를 수 있음. 기본 전부)
"""
__test__ = False  # 스크립트로 실행한다. pytest 가 test_* 함수를 모으지 않게 한다.

import asyncio
import ctypes
import math
import os
import re
import shutil
import sys
import tempfile
import time
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import n6_goto as g  # noqa: E402

FAILS = []
N_CHECKS = [0]


def check(ok, what):
    N_CHECKS[0] += 1
    print(("  ok   " if ok else "  FAIL ") + what)
    if not ok:
        FAILS.append(what)


async def until(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        await asyncio.sleep(0.05)
    return cond()


async def make(log_dir, guid_timeout, speed, uwb=False, tag_uwb=None, tag="", link_cls=None, extra_argv=(),
               ready_timeout=15, **sim_kw):
    """uwb: 노트북이 UWB 보정을 씀 (앵커 좌표 읽음). tag_uwb: 가짜 태그가 UWB 를 보냄 (기본 uwb 와 같게)
    link_cls: 기본 g.SimLink (파이썬 태그 흉내), g.SimTagLink 면 실제 태그 펌웨어 DLL"""
    argv = ["--sim", "--log-dir", str(log_dir), "--speed", str(speed), "--room", "4x5", "--origin", "2,2.5"] + \
        ([] if uwb else ["--no-uwb"]) + (["--uwb-optional"] if uwb and tag_uwb is False else []) + list(extra_argv)
    args = g.parse_args(argv)
    name = f"test_{guid_timeout}{tag}"
    con = g.GuiConsole(Path(log_dir) / f"{name}.log")
    sim = (link_cls or g.SimLink)(con, guid_timeout=guid_timeout, uwb=uwb if tag_uwb is None else tag_uwb, **sim_kw)
    ctl = g.N6Goto(args, con, sim, Path(log_dir) / f"{name}_trace.csv")
    ctl.start_tasks()
    ready = await until(lambda: ctl.fs_checked and ctl.guid_timeout is not None and not ctl.flight_preconditions(),
                        ready_timeout)
    check(ready, f"연결, 페일세이프·GUID_TIMEOUT 읽음, 이륙 조건 OK (GUID_TIMEOUT {guid_timeout})"
                 + ("" if ready else f": {ctl.flight_preconditions()}"))
    return ctl, sim, con


def collapse(seq):
    """이어서 같은 값은 하나로 (다시 보낸 명령)"""
    out = []
    for v in seq:
        if not out or out[-1] != v:
            out.append(v)
    return out


def tag_event_args(sim, name):
    """태그 E 줄 name 의 (a, b) 들"""
    out = []
    for ln in sim.tag_events:
        p = ln.split(",")
        if len(p) >= 5 and p[2] == name:
            out.append((int(p[3]), int(p[4])))
    return out


async def watch_climb(sim, alt, out):
    """노트북이 op 2 를 보낸 때·그때 실제 높이, 그 뒤 실제 높이가 alt 의 5 cm 안에 처음 든 때"""
    while True:
        log = [e for e in sim.tg_op_log if e[0] == g.TG_START]
        if log and "t2" not in out:
            out["t2"], out["h2"] = log[0][1], log[0][2]
        if "t2" in out and abs(-sim.d - alt) < 0.05:
            out["dt"] = time.monotonic() - out["t2"]
            return
        await asyncio.sleep(0.02)


def expected_ned(sim_start, yaw_deg, f, r):
    y = math.radians(yaw_deg)
    return sim_start[0] + f * math.cos(y) - r * math.sin(y), sim_start[1] + f * math.sin(y) + r * math.cos(y)


async def scenario_a(log_dir):
    print("A. GUID_TIMEOUT 3 s")
    ctl, sim, con = await make(log_dir, 3.0, 0.8)
    check(abs(ctl.speed_limit() - 0.3) < 1e-9, "최고 속도 한도 0.3 m/s 로 묶임")
    t0 = time.monotonic()
    ctl.start_flight(0.8)
    armed_at = None
    while time.monotonic() - t0 < 20 and not ctl.flying:
        if sim.armed and armed_at is None:
            armed_at = time.monotonic() - t0
        await asyncio.sleep(0.05)
    check(ctl.flying, "이륙 끝나고 비행 단계")
    check(armed_at is not None and armed_at >= 2.9, f"시동은 경고음 3번 뒤 (시작 뒤 {armed_at} s)")
    check(sim.tunes == 4, f"FC 부저 명령 4번 (삐 삐 삐 피~): {sim.tunes}")
    check(sim.cmd_during_takeoff == 0, "이륙하는 동안 속도 명령 없음")
    st = ctl.gui_state()
    check(math.hypot(st[0], st[1]) < 0.05, f"시동 자리 = (0,0): ({st[0]:+.3f}, {st[1]:+.3f})")
    await until(lambda: abs(-sim.d - 0.8) < 0.03, 3)
    check(abs(-sim.d - 0.8) < 0.05, f"높이 0.8 m: {-sim.d:.2f}")
    ctl.set_target(1.0, 0.5)
    ok = await until(lambda: ctl.arrived, 15)
    st = ctl.gui_state()
    check(ok and math.hypot(st[0] - 1.0, st[1] - 0.5) < 0.1, f"(1.0, 0.5) 도착: ({st[0]:+.3f}, {st[1]:+.3f})")
    en, ee = expected_ned((3.0, -1.0), 30.0, 1.0, 0.5)
    check(math.hypot(sim.n - en, sim.e - ee) < 0.1,
          f"FC 좌표로도 맞음: N {sim.n:.3f} E {sim.e:.3f} (기대 {en:.3f}, {ee:.3f})")
    check(sim.max_cmd_speed <= 0.3 + 1e-6, f"명령 속도 최대 {sim.max_cmd_speed:.3f} <= 0.3")
    check(all(abs(y - math.radians(30)) < 1e-6 for y in ctl.sent_yaws), "보낸 기수 방향이 모두 원점 때 방향(30°)")
    check(abs(math.degrees(sim.yaw) - 30) < 1.0, f"기체 기수 그대로: {math.degrees(sim.yaw):.1f}°")
    check(abs(-sim.d - 0.8) < 0.05, f"높이 그대로: {-sim.d:.2f}")
    before = ctl.target
    ctl.set_target(2.4, 0.0)
    check(ctl.target == before, "가장자리 0.3 m 밖 점(2.4, 0)은 무시")
    sim.mute_position = True
    t_mute = time.monotonic()
    ok = await until(lambda: math.hypot(*ctl.cmd) < 0.01 and not ctl.arrived or math.hypot(*ctl.cmd) < 0.01, 3)
    check(ok, "위치 값이 끊기면 속도 명령 0")
    ok = await until(lambda: sim.mode == g.MODE_LAND, 6)
    check(ok and 2.8 <= time.monotonic() - t_mute <= 5.0, f"위치 값 끊김 {time.monotonic() - t_mute:.1f} s 뒤 LAND")
    ok = await until(lambda: not sim.armed, 6)
    check(ok, "착지 후 시동 꺼짐")
    sim.mute_position = False
    await ctl.shutdown()


async def scenario_b(log_dir):
    print("B. GUID_TIMEOUT 0.5 s")
    ctl, sim, con = await make(log_dir, 0.5, 0.8)
    check(abs(ctl.speed_limit() - 0.8) < 1e-9, "최고 속도 한도 0.8 m/s")
    ctl.start_flight(1.0)
    ok = await until(lambda: ctl.flying, 20)
    check(ok, "이륙")
    ctl.set_target(-2.0, 1.5)
    ok = await until(lambda: ctl.arrived, 15)
    st = ctl.gui_state()
    check(ok and math.hypot(st[0] + 2.0, st[1] - 1.5) < 0.1, f"(-2.0, 1.5) 도착: ({st[0]:+.3f}, {st[1]:+.3f})")
    check(0.7 <= sim.max_cmd_speed <= 0.8 + 1e-6, f"명령 속도 최대 {sim.max_cmd_speed:.3f} (0.7~0.8)")
    check(abs(-sim.d - 1.0) < 0.05, f"높이 1.0 m 그대로: {-sim.d:.2f}")
    sim.e += 3.0                                 # 바람에 확 밀린 것처럼
    ok = await until(lambda: sim.mode == g.MODE_LAND, 3)
    check(ok, "지도 밖으로 나가면 LAND")
    ok = await until(lambda: not sim.armed and ctl._test_task.done(), 8)
    check(ok, "착지, 시동 꺼짐")
    home = ctl.home
    ctl.start_flight(0.8)
    await asyncio.sleep(2.0)
    check(ctl.home == home, "두 번째 이륙은 같은 원점")
    check(not sim.armed and ctl._test_task.done(), "지금 자리가 지도 밖이라 시동 안 함")
    await ctl.shutdown()


class MuteHeightLink(g.SimLink):
    """이륙해 0.85 m 를 넘기면 높이 0.92 m 인 FC 위치·거리 센서를 한 번 보내고, 그 뒤 mute_s 동안 둘 다 보내지 않는다
    (태그 모드의 1 Hz 높이 값이 BLE 로 2 s 넘게 빠진 것처럼. 0.92 m 는 '목표 - 3 cm' 아래라 둘째 기다림이 3 s 를 다 씀)"""

    def __init__(self, *a, mute_s: float = 4.5, **kw):
        super().__init__(*a, **kw)
        self.mute_s, self.mute_from = mute_s, None

    def _emit(self, k):
        if k not in ("lpn", "rf"):
            return super()._emit(k)
        now = time.monotonic()
        if self.mute_from is None:
            if self.armed and -self.d >= 0.85:
                self.mute_from = now
                d, self.d = self.d, -0.92
                try:
                    super()._emit("lpn")
                    super()._emit("rf")
                finally:
                    self.d = d
                return None
            return super()._emit(k)
        if now - self.mute_from < self.mute_s:
            return None
        return super()._emit(k)


async def scenario_c(log_dir):
    print("C. 경고음 중 킬")
    ctl, sim, con = await make(log_dir, 3.0, 0.5)
    ctl.start_flight(0.8)
    await until(lambda: ctl._phase == "경고음", 5)
    await asyncio.sleep(1.2)
    ctl.kill()
    armed = await until(lambda: sim.armed, 4)
    check(not armed, "킬 뒤 시동 안 걸림")
    check(ctl._test_task.done(), "비행 작업 끝남")
    await ctl.shutdown()
    # 검토 11-29: 이륙 끝에 높이 값 (거리 센서·FC 위치) 이 2 s 넘게 안 오면 climbed() = None 을 :.2f 로 써서 TypeError →
    # 비행 작업이 말없이 죽고 기체는 GUIDED 로 떠 있었다 (LAND 도, 제어도 없음)
    print("C2. 이륙 끝에 높이 값이 2 s 넘게 안 옴 (BLE): 작업이 죽지 않고, 위치도 끊겼으니 LAND")
    ctl, sim, con = await make(log_dir, 0.5, 0.5, tag="_hmute", link_cls=MuteHeightLink)
    ctl.start_flight(1.0)
    ok = await until(lambda: ctl._test_task is not None and ctl._test_task.done(), 25)
    exc = ctl._test_task.exception() if ok and not ctl._test_task.cancelled() else None
    text = log_text(con)
    check(ok and exc is None and "높이 값이 2 s 넘게 안 옴" in text and "■ 위치 값이" in text,
          f"높이 값 없음을 글로 쓰고 (TypeError 없음: {exc!r}), 위치 끊김으로 LAND 순서까지 감")
    check(await until(lambda: sim.mode == g.MODE_LAND, 3) and await until(lambda: not sim.armed, 15),
          f"FC 가 LAND → 착지, 시동 꺼짐 ({g.mode_name(sim.mode)}, 시동 {sim.armed})")
    await ctl.shutdown()
    print("C3. 비행 중 뜻밖의 오류 (일부러 RuntimeError): 기록 + LAND (떠 있는 채 남지 않음)")
    ctl, sim, con = await make(log_dir, 0.5, 0.5, tag="_boom")

    async def boom():
        await asyncio.sleep(0.5)
        raise RuntimeError("시험: 일부러 낸 오류")
    ctl._control_loop = boom
    ctl.start_flight(1.0)
    ok = await until(lambda: ctl._test_task is not None and ctl._test_task.done(), 25)
    exc = ctl._test_task.exception() if ok and not ctl._test_task.cancelled() else None
    text = log_text(con)
    check(ok and exc is None and "■ 오류: RuntimeError" in text and "시동 상태라 LAND 전송" in text,
          f"뜻밖의 오류를 잡아 기록하고 LAND 를 보냄 (작업 예외 {exc!r})")
    check(await until(lambda: sim.mode == g.MODE_LAND, 3) and await until(lambda: not sim.armed, 15),
          f"FC 가 LAND → 착지, 시동 꺼짐 ({g.mode_name(sim.mode)}, 시동 {sim.armed})")
    await ctl.shutdown()


async def hold_stats(sim, target, seconds):
    """seconds 동안 실제 기체 자리(지도)와 목표의 거리: (평균, 최대)"""
    errs = []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        x, y = sim.room_truth()
        errs.append(math.hypot(x - target[0], y - target[1]))
        await asyncio.sleep(0.1)
    return sum(errs) / len(errs), max(errs)


async def scenario_d(log_dir):
    # 밀림 1.2 cm/s: 11-28 실제 비행(시작 뒤 최대 0.45 m / 약 2분, 약 0.4 cm/s)의 3배. 3.6 cm/s 로 하면 한 비행에서
    # 보정이 모두 1 m 넘게 옮겨 가 '모두 옮겨 감' 안전장치(UwbFusion.TRIP_TOTAL_M)가 걸린다 (그것은 test_ufuse 가 시험)
    print("D. UWB 로 제자리 유지 (첫 비행 시험과 같은 순서). FC 위치가 1.2 cm/s 로 밀림, 기체를 4° 돌려 놓음, 시작 (0.3, -0.2)")
    ctl, sim, con = await make(log_dir, 0.5, 0.8, uwb=True, tag="_uwb", drift=(0.01, -0.0066), room_start=(0.3, -0.2),
                               place_err_deg=4.0, uwb_noise_m=0.03, outlier_p=0.03)
    check(await until(lambda: ctl.uwb_cfg_ok, 5), "태그에 앵커 좌표 4개 보냄, 모두 받음")
    check(sorted(sim.uwb_cfg) == [0, 1, 2, 3] and abs(sim.uwb_cfg[0][0] - 0.045) < 1e-6,
          f"태그가 받은 설정: 앵커 1~3 + 안테나 0.045 ({sim.uwb_cfg.get(0)})")
    ctl.start_flight(1.0)
    check(await until(lambda: ctl.flying, 20), "1 m 이륙")
    f = ctl.fusion
    check(f.b0 is not None and math.hypot(f.b0[0] - 0.3, f.b0[1] + 0.2) < 0.08,
          f"바닥에서 UWB 로 시작 자리를 잡음: {f.b0}")
    t0 = ctl.target
    check(math.hypot(t0[0] - 0.3, t0[1] + 0.2) < 0.08, f"목표 = 시작 자리 (지도 좌표): ({t0[0]:+.2f}, {t0[1]:+.2f})")
    mean, worst = await hold_stats(sim, t0, 25)
    drift = math.hypot(*sim.drift_off)
    check(worst < 0.15 and mean < 0.07, f"25 s 제자리: 실제 오차 평균 {100 * mean:.1f} cm, 최대 {100 * worst:.1f} cm "
                                        f"(그동안 FC 추정은 {100 * drift:.0f} cm 밀림)")
    check(f.n_rej >= 1 and sim.uwb_outliers >= 1, f"튀는 UWB 를 버림: 버림 {f.n_rej}, 넣은 이상값 {sim.uwb_outliers}")
    ctl.set_target(1.5, 1.0)
    check(await until(lambda: ctl.arrived, 15), "(1.5, 1.0) 도착 (추정)")
    mean, worst = await hold_stats(sim, (1.5, 1.0), 12)
    check(worst < 0.15, f"도착 뒤 12 s: 실제 오차 평균 {100 * mean:.1f} cm, 최대 {100 * worst:.1f} cm")
    one = math.degrees(f.delta)
    ctl.set_target(-1.0, -1.0)                     # 방향은 움직여야 배운다: 한 번 더 (다른 방향)
    await until(lambda: ctl.arrived, 15)
    ctl.set_target(1.5, 1.0)
    await until(lambda: ctl.arrived, 15)
    await asyncio.sleep(3)
    check(abs(math.degrees(f.delta) - 4.0) < 2.0,
          f"놓은 방향 오차 4° 를 찾음: 한 번 움직인 뒤 {one:+.1f}°, 세 번 뒤 {math.degrees(f.delta):+.1f}°")
    ctl.set_uwb_use(False)
    _, worst_off = await hold_stats(sim, (1.5, 1.0), 15)
    x, y = sim.room_truth()
    off_err = math.hypot(x - 1.5, y - 1.0)
    check(off_err > 0.09, f"UWB 보정 끄고 15 s: 실제로 {100 * off_err:.0f} cm 밀림 (FC 는 제자리라고 생각)")
    ctl.set_uwb_use(True)
    await asyncio.sleep(8)
    mean, worst = await hold_stats(sim, (1.5, 1.0), 6)
    check(worst < 0.15, f"다시 켜고 8 s 뒤: 실제 오차 평균 {100 * mean:.1f} cm, 최대 {100 * worst:.1f} cm")
    ctl.land()
    lowest_guided = [10.0]

    async def watch_descent():
        while sim.armed:
            if sim.mode == g.MODE_GUIDED:
                lowest_guided[0] = min(lowest_guided[0], -sim.d)
            await asyncio.sleep(0.05)
    watcher = asyncio.get_running_loop().create_task(watch_descent())
    check(await until(lambda: not sim.armed, 20), "착륙, 시동 꺼짐")
    await watcher
    x, y = sim.room_truth()
    check(lowest_guided[0] < 0.3, f"정밀 착륙: GUIDED 로 {lowest_guided[0]:.2f} m 까지 자리 잡고 내려온 뒤 LAND")
    check(math.hypot(x - 1.5, y - 1.0) < 0.15, f"닿은 자리가 목표에서 {100 * math.hypot(x - 1.5, y - 1.0):.0f} cm "
                                               f"(FC 는 그동안 {100 * math.hypot(*sim.drift_off):.0f} cm 밀림)")
    await ctl.shutdown()
    uwb_csv = Path(log_dir) / "test_0.5_uwb_uwb.csv"
    check(uwb_csv.exists() and uwb_csv.stat().st_size > 1000, f"UWB 기록 파일: {uwb_csv.name}")


async def scenario_e(log_dir):
    print("E. 태그가 UWB 를 안 보냄 (v3.2 태그): FC 위치만으로 날고, 경고")
    ctl, sim, con = await make(log_dir, 0.5, 0.5, uwb=True, tag_uwb=False, tag="_notag")
    ctl.start_flight(1.0)
    check(await until(lambda: ctl.flying, 25), "이륙 (UWB 없이)")
    st = ctl.gui_state()
    check(st is not None and math.hypot(st[0], st[1]) < 0.05, f"시작 자리 = (0, 0) 으로 봄: {st[:2] if st else None}")
    ctl.set_target(0.8, 0.0)
    check(await until(lambda: ctl.arrived, 12), "FC 위치만으로 (0.8, 0) 도착")
    ctl.land()
    check(await until(lambda: not sim.armed, 15), "착륙")
    await ctl.shutdown()


async def scenario_f(log_dir):
    print("F. 앵커 좌표의 좌우가 뒤집힘 (11-28 3호기 3번째 비행): 보정이 스스로 꺼지고 기체를 끌고 가지 않음")
    ctl, sim, con = await make(log_dir, 0.5, 0.5, uwb=True, tag="_mirror", drift=(0.005, 0.0), room_start=(0.3, -0.2),
                               place_err_deg=0.0, outlier_p=0.0, mirror_y=True)
    ctl.start_flight(1.0)
    check(await until(lambda: ctl.flying, 20), "이륙")
    start_true = sim.room_truth()
    g0 = ctl.gui_state()
    ctl.set_target(g0[0] + 0.3, g0[1] + 0.6)               # 화면에서 오른쪽 앞으로 0.67 m
    tripped = await until(lambda: bool(ctl.fusion.tripped), 12)
    check(tripped, f"보정이 스스로 꺼짐: {ctl.fusion.tripped}")
    await until(lambda: ctl.arrived, 10)
    x, y = sim.room_truth()
    moved = math.hypot(x - start_true[0], y - start_true[1])
    check(moved < 0.9, f"실제로 움직인 거리 {moved:.2f} m (명령 0.67 m, 끌려가지 않음)")
    ctl.uwb_realign()
    check(not ctl.s.armed or "날고 있는 중" in "".join(list(con.q.queue)[-3:]), "비행 중 'UWB 다시 맞춤'은 막힘")
    ctl.land()
    check(await until(lambda: not sim.armed, 15), "착륙")
    await ctl.shutdown()


def log_text(con):
    return Path(con.log_path).read_text(encoding="utf-8")


async def track_tag(ctl, out):
    """비행하는 동안 태그 상태의 표시(flags)를 모두 OR 하고 상태를 모은다"""
    while True:
        st = ctl.tg
        if st is not None and ctl.flying:
            out["flags"] |= st.flags
            out["states"].add(st.state)
            out["n"] += 1
        await asyncio.sleep(0.05)


async def true_speed(sim, seconds):
    """seconds 동안 실제 기체가 움직인 거리 / 시간 (m/s)"""
    x0, y0 = sim.room_truth()
    await asyncio.sleep(seconds)
    x1, y1 = sim.room_truth()
    return math.hypot(x1 - x0, y1 - y0) / seconds


async def scenario_g(log_dir):
    print("G. 태그 제어 (실제 태그 펌웨어 DLL). FC 위치가 1.2 cm/s 로 밀림, 기체를 4° 돌려 놓음, 시작 (0.3, -0.2)")
    ctl, sim, con = await make(log_dir, 0.5, 0.8, uwb=True, tag="_tagdll", link_cls=g.SimTagLink,
                               drift=(0.01, -0.0066), room_start=(0.3, -0.2), place_err_deg=4.0, uwb_noise_m=0.03,
                               outlier_p=0.03)
    print(f"     DLL: {sim.dll_path}")
    check(ctl.tag_mode and ctl.tag_protocol == 3 and "태그가 점 이동 제어를 맡음 (v3.5, 명령 판 3)" in log_text(con),
          f"op 0 에 태그가 답함 → 태그 제어, 명령 판 3 ({ctl.tag_protocol})")
    check(ctl.uwb_cfg_ok and sorted(sim.uwb_cfg) == [0, 1, 2, 3], "태그 펌웨어가 앵커 좌표 4개를 받음 (ACK)")
    n_cfg = sim.tag_event_names().count("uwb_cfg")
    check(n_cfg == 4, f"연결 때 UWB 설정은 한 번만 (태그 E 줄 uwb_cfg {n_cfg}개, 4개여야. 11-29 전에는 두 번 갔음)")
    flags = {"flags": 0, "states": set(), "n": 0}
    watcher = asyncio.get_running_loop().create_task(track_tag(ctl, flags))
    climb: dict = {}
    climb_w = asyncio.get_running_loop().create_task(watch_climb(sim, 1.0, climb))
    ctl.start_flight(1.0)
    check(await until(lambda: ctl.flying, 25), "1 m 이륙, 태그가 제어 시작")
    ops = collapse(op for op in sim.tg_ops if op != g.TG_HELLO)
    check(ops[:6] == [g.TG_FENCE, g.TG_SPEED, g.TG_UWB_USE, g.TG_HOME, g.TG_START, g.TG_GOTO],
          f"보낸 차례: 구역 8, 속도 7, UWB 9, 시작 자리 1, 시작 2 (판 2 부터 두 번째 9 없음), 이륙한 자리 3: {ops[:6]}")
    toks = [e[3] for e in sim.tg_op_log if e[4] == 0]
    check(toks and toks[0] >= 1 and all(b > a for a, b in zip(toks, toks[1:])),
          f"명령마다 새 번호 (param7 token, 1 부터 늘어남): {toks[:8]}")
    check("h2" in climb and climb["h2"] < 0.6,
          f"이륙 중 실제 높이 {climb.get('h2', float('nan')):.2f} m 에서 시작(op 2) 보냄 (0.6 m 아래, 예전에는 0.97 m 를 기다림)")
    alt_ev = tag_event_args(sim, "tg_alt")
    check(bool(alt_ev) and alt_ev[0][0] == 1000 and alt_ev[0][1] >= 300,
          f"op 2 에 오를 높이 1.0 m (태그 E tg_alt {alt_ev[:1]}: 높이 mm, 받을 때 태그 높이 mm >= 300)")
    check(sim.first_tag_cmd_h is not None and sim.first_tag_cmd_h >= 0.3 and sim.cmd_src[250] == 0,
          f"이륙 중 노트북 속도 명령 없음, 태그의 첫 속도 명령은 op 2 뒤 (그때 높이 {sim.first_tag_cmd_h})")
    await until(lambda: "dt" in climb, 6)
    check(climb.get("dt", 99.0) <= 4.0,
          f"태그가 1.0 m 까지 올림: op 2 뒤 {climb.get('dt', float('nan')):.1f} s 에 실제 높이가 5 cm 안 (4 s 안)")
    climb_w.cancel()
    ev = sim.tag_event_names()
    check(all(e in ev for e in ("tg_mode", "tg_home", "tg_home_ok", "tg_start", "tg_alt")),
          f"태그 E 줄: tg_mode, tg_home, tg_home_ok, tg_start, tg_alt ({ev})")
    await until(lambda: ctl.tg.state == g.TGS_FLY and ctl._tg_gate == 0, 2)
    st = ctl.tg
    want = g.TGF_BASE | g.TGF_STARTED | g.TGF_FENCE
    check(st is not None and st.state == g.TGS_FLY and st.flags & want == want and not st.flags & g.TGF_HOME_FAIL,
          f"태그 상태: 제어 중, 표시 BASE|STARTED|FENCE ({st.flags if st else None})")
    b0 = ctl.tg_b0
    check(b0 is not None and math.hypot(b0[0] - 0.3, b0[1] + 0.2) < 0.08, f"태그가 바닥에서 UWB 로 시작 자리를 잡음: {b0}")
    check(abs(st.speed - 0.8) < 1e-3, f"태그의 최고 속도 = 노트북 한도 0.8: {st.speed:.3f}")
    check((g.TAG_SYSID, 32, 20000.0) in sim.interval_reqs, "태그가 FC 위치를 50 Hz 로 요청함")
    t0 = ctl.target
    check(math.hypot(t0[0] - 0.3, t0[1] + 0.2) < 0.08 and "tg_goto" in sim.tag_event_names(),
          f"목표 = 이륙한 자리 (노트북 제어와 같게, op 3): ({t0[0]:+.2f}, {t0[1]:+.2f})")
    await asyncio.sleep(3.0)                       # 이륙하는 동안 밀린 만큼 되돌아오는 시간
    mean, worst = await hold_stats(sim, t0, 5)
    # (태그는 거리 센서로 3 cm 안이면 그대로 둠, 가짜 거리 센서는 실제 + 2 cm -> 실제 0.95~1.01 m)
    check(abs(-sim.d - 1.0) <= 0.06, f"높이를 태그가 지킴: 실제 {-sim.d:.2f} m")
    check(sim.cmd_src[g.TAG_SYSID] > 100 and sim.cmd_src[250] == 0,
          f"속도 명령은 태그만 보냄 (태그 {sim.cmd_src[g.TAG_SYSID]}, 노트북 {sim.cmd_src[250]})")
    check(sim.tag_cmd_frames == {1} and all(abs(y - math.radians(30)) < 1e-3 for y in sim.tag_cmd_yaws),
          f"태그 명령: frame 1 (LOCAL_NED), 기수 = 시작 때 30° ({sim.tag_cmd_frames}, {sorted(sim.tag_cmd_yaws)[:3]})")
    check(worst < 0.12, f"5 s 제자리: 실제 오차 평균 {100 * mean:.1f} cm, 최대 {100 * worst:.1f} cm")
    for pt in ((1.5, 1.0), (-1.0, -1.0)):
        ctl.set_target(*pt)
        check(not ctl.arrived, f"({pt[0]}, {pt[1]}) 을 찍자 도착 표시가 꺼짐 (태그 답 전의 옛 상태를 안 믿음)")
        ok = await until(lambda: ctl.arrived, 15)
        x, y = sim.room_truth()
        check(ok and math.hypot(ctl.target[0] - pt[0], ctl.target[1] - pt[1]) < 1e-3,
              f"({pt[0]}, {pt[1]}) 도착 (태그 표시), 지금 실제 ({x:+.3f}, {y:+.3f})")
        mean, worst = await hold_stats(sim, pt, 6)
        check(worst < 0.12, f"도착 뒤 6 s: 실제 오차 평균 {100 * mean:.1f} cm, 최대 {100 * worst:.1f} cm "
                            f"(FC 추정은 지금까지 {100 * math.hypot(*sim.drift_off):.0f} cm 밀림)")
    check(sim.cmd_speed_src.get(g.TAG_SYSID, 0.0) <= 0.8 + 1e-3,
          f"태그 명령 속도 최대 {sim.cmd_speed_src.get(g.TAG_SYSID, 0.0):.3f} <= 0.8")
    ctl.set_speed(0.4)
    check(await until(lambda: abs(ctl.tg.speed - 0.4) < 1e-3, 3), "슬라이더 0.4 → 태그의 최고 속도 0.4 (op 7)")
    ctl.set_speed(0.8)
    check(await until(lambda: abs(ctl.tg.speed - 0.8) < 1e-3, 3), "슬라이더 0.8 → 태그 0.8")
    ctl.set_uwb_use(False)
    check(await until(lambda: bool(ctl.tg.flags & g.TGF_FROZEN), 2), "UWB 보정 끔 → 태그 표시 FROZEN (op 9)")
    ctl.set_uwb_use(True)
    check(await until(lambda: not ctl.tg.flags & g.TGF_FROZEN, 2), "UWB 보정 켬 → FROZEN 꺼짐")
    # 멈춤: 먼 점으로 가는 도중 Esc
    ctl.set_target(1.5, 1.0)
    await until(lambda: math.hypot(ctl.tg.vx, ctl.tg.vy) > 0.5, 5)
    ctl.hold()
    await asyncio.sleep(1.0)
    hold_t = ctl.target
    check(math.hypot(hold_t[0] - 1.5, hold_t[1] - 1.0) > 0.3 and "tg_hold" in sim.tag_event_names(),
          f"멈춤 (op 4): 태그가 정한 자리 ({hold_t[0]:+.2f}, {hold_t[1]:+.2f}), (1.5, 1.0) 까지 가지 않음")
    check(await until(lambda: ctl.arrived, 8), "멈춘 자리에 도착 표시")
    sp = await true_speed(sim, 2.0)
    mean, worst = await hold_stats(sim, hold_t, 3)
    check(sp < 0.06 and worst < 0.12, f"멈춘 뒤 실제 속도 {100 * sp:.1f} cm/s, 자리 오차 최대 {100 * worst:.1f} cm")
    # 정밀 착륙: 태그가 자리를 잡은 채 내려와 0.2 m 에서 LAND
    lowest_guided = [10.0]

    async def watch_descent():
        while sim.armed:
            if sim.mode == g.MODE_GUIDED:
                lowest_guided[0] = min(lowest_guided[0], -sim.d)
            await asyncio.sleep(0.02)
    w2 = asyncio.get_running_loop().create_task(watch_descent())
    land_t = ctl.target
    ctl.land()
    check(await until(lambda: not sim.armed, 20), "착륙, 시동 꺼짐")
    await w2
    ev = sim.tag_event_names()
    lands = [m for m in sim.mode_cmds if m[1] == g.MODE_LAND]
    check("tg_descend" in ev and "tg_handoff" in ev and g.TG_DESCEND in sim.tg_ops,
          "착륙 버튼 → op 5, 태그 E 줄 tg_descend, tg_handoff")
    check(bool(lands) and lands[0][0] == g.TAG_SYSID and lands[0][2] < 0.25,
          f"첫 LAND 는 태그가 보냄, 그때 높이 {lands[0][2] if lands else float('nan'):.2f} m (sysid {lands[0][0] if lands else None})")
    check(lowest_guided[0] < 0.3, f"정밀 착륙: GUIDED 로 {lowest_guided[0]:.2f} m 까지 자리 잡고 내려온 뒤 LAND")
    x, y = sim.room_truth()
    err = math.hypot(x - land_t[0], y - land_t[1])
    check(err < 0.15, f"닿은 자리가 목표 ({land_t[0]:+.2f}, {land_t[1]:+.2f}) 에서 {100 * err:.1f} cm "
                      f"(FC 는 그동안 {100 * math.hypot(*sim.drift_off):.0f} cm 밀림)")
    check(await until(lambda: "=== 착지, 시동 꺼짐 ===" in log_text(con), 3), "노트북 기록: 착지, 시동 꺼짐")
    bad = flags["flags"] & (g.TGF_POS_STALE | g.TGF_TRIPS | g.TGF_HOME_FAIL | g.TGF_UWB_STALE | g.TGF_GCS_SP)
    check(flags["n"] > 50 and not bad and flags["states"] <= {g.TGS_FLY, g.TGS_DESCEND, g.TGS_OFF},
          f"비행 중 태그 표시 정상 (POS_STALE/TRIP/HOME_FAIL/UWB_STALE/GCS_SP 없음): OR {flags['flags']}, "
          f"상태 {sorted(flags['states'])}, "
          f"{flags['n']}번 봄")
    check(await until(lambda: ctl.tg.state == g.TGS_OFF, 2), "착지 뒤 태그 상태 꺼짐")
    trace = Path(log_dir) / "test_0.5_tagdll_trace.csv"
    rows = trace.read_text(encoding="utf-8").splitlines() if trace.exists() else []
    check(len(rows) > 40 and rows[0].endswith("tag_state,tag_flags,innov"), f"trace 기록 (태그 상태로): {len(rows)} 줄")
    # 두 번째 이륙: 시작 자리를 다시 잡고, 킬 = op 6 + LAND
    ctl.start_flight(1.0)
    check(await until(lambda: ctl.flying, 25), "두 번째 이륙 (태그가 시작 자리를 다시 잡음)")
    check(sim.tag_event_names().count("tg_home_ok") == 2, "시작 자리 두 번 잡음 (tg_home_ok 2개)")
    await asyncio.sleep(2.0)
    ctl.kill()
    check(await until(lambda: sim.mode == g.MODE_LAND, 2), "킬 → LAND")
    # 태그 판 2 는 op 6 뒤 FC 가 GUIDED 인 동안 속도 0 을 보낸다. 모드가 바뀐 것은 다음 HEARTBEAT(1 Hz)로 안다
    await asyncio.sleep(1.3)
    n1 = sim.cmd_src[g.TAG_SYSID]
    await asyncio.sleep(1.0)
    check(sim.cmd_src[g.TAG_SYSID] == n1 and g.TG_STOP in sim.tg_ops and "tg_stop" in sim.tag_event_names(),
          "킬 → 태그 그만 (op 6, tg_stop), 그 뒤 태그 명령 없음")
    check(await until(lambda: not sim.armed, 15), "킬 뒤 착지, 시동 꺼짐")
    watcher.cancel()
    await ctl.shutdown()


async def scenario_h(log_dir):
    print("H. 태그 DLL 이지만 op 0 에 답이 없음 (v3.3 처럼) → 노트북 제어로 날기. --laptop-control 은 묻지도 않음")
    ctl, sim, con = await make(log_dir, 0.5, 0.5, uwb=True, tag="_tagmute", link_cls=g.SimTagLink, mute_hello=True,
                               drift=(0.01, -0.005), room_start=(0.3, -0.2), place_err_deg=2.0, outlier_p=0.0)
    # 11-29: 인사는 판을 모르므로 판 3 처럼 0.5 s 마다 8번 (BLE 로 답이 잘 빠짐. 예전 1 s 마다 3번)
    check(not ctl.tag_mode and sim.tg_ops.count(g.TG_HELLO) == g.TG_TRIES3 and "노트북이 제어" in log_text(con),
          f"op 0 을 0.5 s 마다 {g.TG_TRIES3}번 물었고 답이 없어 노트북 제어 (보낸 op {sim.tg_ops})")
    ctl.start_flight(1.0)
    check(await until(lambda: ctl.flying, 25), "이륙 (노트북 제어)")
    check(set(sim.tg_ops) == {g.TG_HELLO}, "태그에 점 이동 명령을 보내지 않음")
    f = ctl.fusion
    check(f.b0 is not None and math.hypot(f.b0[0] - 0.3, f.b0[1] + 0.2) < 0.08,
          f"노트북이 태그 펌웨어의 UWBPOS 로 시작 자리를 잡음: {f.b0}")
    ctl.set_target(0.8, 0.5)
    check(await until(lambda: ctl.arrived, 15), "(0.8, 0.5) 도착 (추정)")
    mean, worst = await hold_stats(sim, (0.8, 0.5), 5)
    check(worst < 0.15, f"도착 뒤 5 s: 실제 오차 평균 {100 * mean:.1f} cm, 최대 {100 * worst:.1f} cm")
    check(sim.cmd_src[250] > 20 and sim.cmd_src[g.TAG_SYSID] == 0,
          f"속도 명령은 노트북만 (태그를 지나 FC 로 {sim.cmd_src[250]}개, 태그 자기 명령 {sim.cmd_src[g.TAG_SYSID]}개)")
    ctl.land()
    check(await until(lambda: not sim.armed, 20), "착륙, 시동 꺼짐")
    x, y = sim.room_truth()
    check(math.hypot(x - 0.8, y - 0.5) < 0.15, f"닿은 자리가 목표에서 {100 * math.hypot(x - 0.8, y - 0.5):.0f} cm")
    await ctl.shutdown()
    ctl, sim, con = await make(log_dir, 0.5, 0.5, uwb=True, tag="_laptopctl", link_cls=g.SimTagLink,
                               extra_argv=["--laptop-control"])
    check(not ctl.tag_mode and g.TG_HELLO not in sim.tg_ops and "--laptop-control" in log_text(con),
          "--laptop-control: 태그에 묻지 않고 노트북 제어")
    await ctl.shutdown()


async def scenario_i(log_dir):
    print("I. 태그 → 노트북 메시지를 하나씩 45 % 버림 (11-29 BLE: 답 ACK·상태 TGOTO 도). 연결부터 정밀 착륙까지")
    ctl, sim, con = await make(log_dir, 0.5, 0.8, uwb=True, tag="_loss45", link_cls=g.SimTagLink, ready_timeout=60,
                               drift=(0.01, -0.0066), room_start=(0.3, -0.2), place_err_deg=4.0, uwb_noise_m=0.03,
                               outlier_p=0.0, drop_p=0.45)
    check(ctl.tag_mode and ctl.tag_protocol == 3, f"태그 제어, 명령 판 3 ({ctl.tag_protocol})")
    check(ctl.uwb_cfg_ok, "태그가 앵커 좌표를 받음 (답이 빠지면 다시 보내서)")
    climb: dict = {}
    climb_w = asyncio.get_running_loop().create_task(watch_climb(sim, 1.0, climb))
    ctl.start_flight(1.0)
    check(await until(lambda: ctl.flying, 45), "시작 자리, 이륙, 태그가 제어 시작")
    check("h2" in climb and climb["h2"] < 0.8,
          f"이륙 중 실제 높이 {climb.get('h2', float('nan')):.2f} m 에서 시작(op 2) 보냄 (0.8 m 아래)")
    await until(lambda: "dt" in climb, 8)
    check(climb.get("dt", 99.0) <= 6.0, f"태그가 1.0 m 까지 올림: op 2 뒤 {climb.get('dt', float('nan')):.1f} s")
    climb_w.cancel()
    for pt in ((1.2, 0.8), (-0.8, -0.6)):
        ctl.set_target(*pt)
        ok = await until(lambda: ctl.arrived and math.hypot(ctl.target[0] - pt[0], ctl.target[1] - pt[1]) < 1e-3, 25)
        await asyncio.sleep(1.0)
        x, y = sim.room_truth()
        check(ok and math.hypot(x - pt[0], y - pt[1]) < 0.15,
              f"({pt[0]}, {pt[1]}) 도착 (태그 표시), 실제 ({x:+.3f}, {y:+.3f}), 높이 {-sim.d:.2f} m")
    for v in (0.5, 0.8):                                  # 명령 몇 개 더 (op 7): 답이 빠져도 상태로 확인
        ctl.set_speed(v)
        check(await until(lambda: ctl.tg is not None and abs(ctl.tg.speed - v) < 1e-3, 8),
              f"슬라이더 {v} → 태그의 최고 속도 {ctl.tg.speed if ctl.tg else None}")
    land_t = ctl.target
    ctl.land()
    check(await until(lambda: not sim.armed, 40), "정밀 착륙, 시동 꺼짐")
    x, y = sim.room_truth()
    err = math.hypot(x - land_t[0], y - land_t[1])
    check(err < 0.15, f"닿은 자리가 목표에서 {100 * err:.1f} cm")
    lands = [m for m in sim.mode_cmds if m[1] == g.MODE_LAND]
    check(bool(lands) and lands[0][0] == g.TAG_SYSID and lands[0][2] < 0.25,
          f"첫 LAND 는 태그가 바닥 근처에서 보냄 (높이 {lands[0][2] if lands else float('nan'):.2f} m)")
    check(await until(lambda: "=== 착지, 시동 꺼짐 ===" in log_text(con), 10), "노트북 기록: 착지, 시동 꺼짐")
    text = log_text(con)
    n_echo = text.count("태그 상태(echo)로 확인")
    n_retry = text.count("번째 보냄에 답")
    check(n_echo >= 1, f"답(ACK)이 빠진 명령을 태그 상태 echo 로 확인: {n_echo}번, 다시 보내 답 {n_retry}번, "
                       f"답 빠짐 누적 {ctl.tag_acks_lost}번 / 명령 {ctl.tag_cmds}개")
    nd, npass = sum(sim.dropped.values()), sum(sim.passed.values())
    check(sim.dropped["COMMAND_ACK"] > 0 and sim.dropped["TGOTO"] > 0 and 0.36 < nd / max(1, nd + npass) < 0.54,
          f"태그 → 노트북에서 버린 메시지 {nd}/{nd + npass} ({100 * nd / max(1, nd + npass):.0f} %): "
          f"ACK {sim.dropped['COMMAND_ACK']}, TGOTO {sim.dropped['TGOTO']}, 위치 {sim.dropped['LOCAL_POSITION_NED']}")
    bad = [ln for ln in text.splitlines() if "■" in ln]
    check(not bad, f"중단·실패 줄(■) 없음 {bad[:2]}")
    await ctl.shutdown()


def make_app(ctl, con):
    """화면(App)을 숨긴 창으로 만든다 (그리기 시험용). 못 만들면 (None, None)"""
    try:
        import tkinter as tk
        root = tk.Tk()
        root.withdraw()
        return g.App(root, ctl, asyncio.get_running_loop(), ctl.a, con), root
    except Exception as e:  # noqa: BLE001  (화면이 없는 곳)
        print(f"     (화면을 못 만듦: {e!r} — 저장한 값만 봄)")
        return None, None


def nbr_ovals(app, nid):
    """지도에 그린 이웃 nid 의 원: [(outline 색, dash)]"""
    app.draw_dynamic()
    cv = app.cv
    return [(cv.itemcget(i, "outline"), cv.itemcget(i, "dash")) for i in cv.find_withtag(f"nbr{nid}")
            if cv.type(i) == "oval"]


async def scenario_j(log_dir):
    print("J. 이웃 태그 (v3.6 NBR, 가짜 이웃 1 이 (1.0, -0.5) 에 떠 있음): 저장·그림, 3 s 뒤 흐리게, 10 s 뒤 지움")
    ctl, sim, con = await make(log_dir, 0.5, 0.5, uwb=True, tag="_nbr", link_cls=g.SimTagLink, neighbors=[(1.0, -0.5)])
    ok = await until(lambda: 1 in ctl.nbrs, 5)
    nb = ctl.nbrs.get(1)
    check(ok and abs(nb.x - 1.0) < 1e-4 and abs(nb.y + 0.5) < 1e-4 and abs(nb.h - 1.0) < 1e-4
          and nb.state == g.TGS_FLY and nb.flags & 7 == 7 and 0.0 < nb.age < 0.5,
          f"NBR 받아 저장: 번호 1, x/y/높이/상태/표시/나이 ({nb.x if nb else None}, {nb.y if nb else None}, "
          f"{nb.h if nb else None}, {nb.state if nb else None}, {nb.flags if nb else None}, {nb.age if nb else None})")
    check(list(ctl.nbrs) == [1] and log_text(con).count("이웃 태그 1 보임") == 1, "처음 보일 때 한 번 기록")
    view = ctl.neighbor_view(time.monotonic())
    check(len(view) == 1 and view[0][0] == 1 and not view[0][5] and view[0][6] == "T1", f"화면용: 흐리지 않음 {view}")
    ctl._on_nbr(ctl.tag_id if ctl.tag_id is not None else 0, [0.0] * 10, time.monotonic())
    ctl._on_nbr(9, [0.0] * 10, time.monotonic())
    check(list(ctl.nbrs) == [1], f"내 번호({ctl.tag_id})·틀린 번호(9) 는 이웃으로 안 받음")
    app, root = make_app(ctl, con)
    if app is not None:
        ov = nbr_ovals(app, 1)
        check(len(ov) == 1 and ov[0][0] == g.NBR_COLORS[1] and not ov[0][1], f"지도에 이웃 1 을 그 색으로 그림: {ov}")
    sim.nbr_on = False
    await asyncio.sleep(0.5)                                  # 길에 남은 것까지 받고
    nb = ctl.nbrs[1]
    t_rec = nb.t - nb.age                                     # 그 기록을 만든 때 (받은 때 - 나이)
    ok = await until(lambda: (ctl.neighbor_view(time.monotonic()) or [(0,) * 6])[0][5], 5)
    dt = time.monotonic() - t_rec
    check(ok and 2.9 <= dt <= 3.5, f"기록이 3 s 넘게 묵자 흐리게: {dt:.2f} s")
    if app is not None:
        ov = nbr_ovals(app, 1)
        check(len(ov) == 1 and ov[0][0] == g.fade_color(g.NBR_COLORS[1]) and ov[0][1],
              f"지도에 옅은 색·점선 원: {ov}")
    ok = await until(lambda: 1 not in ctl.nbrs, 10)
    dt = time.monotonic() - t_rec
    check(ok and 9.9 <= dt <= 10.8 and log_text(con).count("이웃 태그 1 안 보임") == 1,
          f"10 s 넘게 소식이 없자 지움 ({dt:.2f} s), 한 번 기록")
    if app is not None:
        check(not nbr_ovals(app, 1) and not ctl.neighbor_view(time.monotonic()), "지도에서도 지움")
        root.destroy()
    sim.nbr_on = True
    check(await until(lambda: 1 in ctl.nbrs, 3) and log_text(con).count("이웃 태그 1 보임") == 2,
          "다시 오면 다시 보임 (한 번 더 기록)")
    # 이륙 전 UWB 확인 (11-29: A2 가 처음 100 s 안 와서 시작 자리가 '모르는 까닭'으로 두 번 실패)
    sim.uwb_valid = 5
    await asyncio.sleep(5.0)                          # 앞의 정상 UWB 가 확인 구간(4 s) 밖으로
    ops0 = len(sim.tg_ops)
    ctl.start_flight(1.0)
    check(await until(lambda: ctl._test_task is not None and ctl._test_task.done(), 15), "A2 가 안 오면 이륙 작업이 끝남")
    text = log_text(con)
    check("이륙 전 UWB 확인" in text and "A2 거리가 안 옴" in text and g.TG_HOME not in sim.tg_ops[ops0:]
          and not sim.armed, f"이륙 전 UWB 확인이 'A2 거리가 안 옴'으로 멈춤, 시작 자리(op 1)·시동 안 함 "
                             f"(보낸 op {sim.tg_ops[ops0:]})")
    await ctl.shutdown()


# ---------------- K: TT-D-ERG (태그 v3.7, 명령 판 4) ----------------
TAG_SRC_K_DEFAULT = Path(r"C:\n6\tagv3_stage39\tag")
K_ROOM = ["--room", "2.4x3", "--origin", "1.2,1.2"]     # 시험 방 (앵커 좌표): x -1.2~1.8, y -1.2~1.2
K_OBS = (0.3, 0.0, 0.3)                                 # 방 가운데 가상 장애물 x, y, R_o
K_SIM = dict(drift=(0.005, -0.003), room_start=(-0.6, -0.5), place_err_deg=2.0, uwb_noise_m=0.03, outlier_p=0.0)
_K_LIB: dict = {}


def tag_src_k() -> Path:
    """K 의 태그 소스 (v3.7): 세 번째 인자, 없으면 환경 변수 N6_TAG_SRC, 없으면 C:\\n6\\tagv3_stage39\\tag"""
    if len(sys.argv) > 3:
        return Path(sys.argv[3])
    return Path(os.environ.get("N6_TAG_SRC") or TAG_SRC_K_DEFAULT)


def k_lib(log_dir):
    """K 의 태그 DLL: 그 소스로 log_dir/tagdll_k 에 만들고 다른 이름(fcl_tag_k.dll)으로 복사해 부른다.
    G~J 가 쓰는 지금 판 DLL(n6_goto.load_tag_dll, 한 프로그램에 하나)과 전역 변수가 섞이지 않게"""
    if "lib" not in _K_LIB:
        out = Path(log_dir) / "tagdll_k"
        dll = g.build_tag_dll(tag_src_k(), out)
        k = out / "fcl_tag_k.dll"
        shutil.copyfile(dll, k)
        lib = ctypes.CDLL(str(k))
        lib.fcl_uwb_ranges.argtypes = [ctypes.c_uint32, ctypes.POINTER(ctypes.c_int32), ctypes.c_uint8, ctypes.c_uint32]
        lib.fcl_uwb_ranges.restype = None
        for fn in (lib.shim_take_fc, lib.shim_take_ble, lib.fcl_take_line):
            fn.restype = ctypes.c_uint
        _K_LIB.update(lib=lib, dll=k)
    return _K_LIB["lib"]


class SettleTagLink(g.SimTagLink):
    """FC 이륙(takeoff)이 끝난 뒤 settle_s 동안 FC 위치의 vz 를 -0.35 m/s (아직 오르는 중) 로 보고한다.
    실제 FC 는 목표 높이 가까이에서 천천히 멈추고 EKF vz 도 늦다 → 태그는 높이 0 인 op 2 를 까닭 7 로 거절해야 한다"""

    def __init__(self, *a, settle_s: float = 2.5, **kw):
        super().__init__(*a, **kw)
        self.settle_s = settle_s
        self.settle_from: float = 0.0
        self.settle_until: float = 0.0

    def _step(self, dt, now):
        climbing = self.climb_to is not None
        super()._step(dt, now)
        if climbing and self.climb_to is None and self.armed:
            self.settle_from, self.settle_until = time.monotonic(), now + self.settle_s

    def _emit(self, k):
        if k == "lpn" and self._sim_now < self.settle_until:
            vd, self.vd = self.vd, -0.35
            try:
                super()._emit(k)
            finally:
                self.vd = vd
            return
        super()._emit(k)


class HelloAckDropLink(g.SimTagLink):
    """태그 → 노트북에서 인사(op 0)의 답(COMMAND_ACK) 을 처음 drop_hello_acks 개 버린다 (상태 TGOTO 의 echo 는 그대로)"""

    def __init__(self, *a, drop_hello_acks: int = 2, **kw):
        super().__init__(*a, **kw)
        self.drop_hello_acks = drop_hello_acks
        self.hello_acks_dropped = 0
        self._k4_rx = g.mavlink2.MAVLink(None, srcSystem=g.TAG_SYSID, srcComponent=g.TAG_COMPID)
        self._k4_rx.robust_parsing = True

    def _to_laptop_add(self, data: bytes) -> None:
        keep = bytearray()
        for m in self._k4_rx.parse_buffer(data) or []:
            if (m.get_type() == "COMMAND_ACK" and m.command == g.CMD_TGOTO and int(m.result_param2) & 0xFF == g.TG_HELLO
                    and self.hello_acks_dropped < self.drop_hello_acks):
                self.hello_acks_dropped += 1
                continue
            keep += m.get_msgbuf()
        if keep:
            super()._to_laptop_add(bytes(keep))


def deny_ops(sim):
    """태그 E 줄 tg_deny 의 (op, 까닭) 들"""
    return tag_event_args(sim, "tg_deny")


def tag_events_named(sim):
    """태그 E 줄: [(이름, a, b)] 차례대로"""
    out = []
    for ln in sim.tag_events:
        p = ln.split(",")
        if len(p) >= 5:
            out.append((p[2], int(p[3]), int(p[4])))
    return out


class _PauseLib:
    """태그 DLL 을 감싼다: link.pause_until 까지 shim_control (앵커 1 프레임 = TT-D-ERG 걸음을 맡김) 을 부르지 않는다"""

    def __init__(self, lib, link):
        self._lib, self._link = lib, link

    def __getattr__(self, name):
        f = getattr(self._lib, name)
        if name != "shim_control":
            return f
        link = self._link

        def control(*a):
            if link._sim_now < link.pause_until:
                link.paused_frames += 1
                return None
            return f(*a)
        return control


class FramePauseLink(g.SimTagLink):
    """앵커 1 의 Poll(프레임)이 pause_until 까지 끊긴 것처럼 (태그는 TT-D-ERG 걸음이 1 s 없으면 E ttd_no_frame 으로 끈다)"""

    def __init__(self, *a, lib=None, **kw):
        self.pause_until = 0.0
        self.paused_frames = 0
        super().__init__(*a, lib=_PauseLib(lib, self), **kw)


async def hover_stats(sim, target, seconds):
    """seconds 동안 실제 자리: (목표와의 거리 평균, 최대, 위치 표준편차 = sqrt(var x + var y))"""
    xs, ys = [], []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        x, y = sim.room_truth()
        xs.append(x)
        ys.append(y)
        await asyncio.sleep(0.1)
    n = len(xs)
    errs = [math.hypot(x - target[0], y - target[1]) for x, y in zip(xs, ys)]
    mx, my = sum(xs) / n, sum(ys) / n
    sd = math.sqrt(sum((x - mx) ** 2 + (y - my) ** 2 for x, y in zip(xs, ys)) / n)
    return sum(errs) / n, max(errs), sd


async def k_hover(sim, pt, why=" (TT-D-ERG 그대로 돎)"):
    """도착 뒤 5 s 그대로: 오차 15 cm 안, 흔들림 (실제 위치 표준편차) 5 cm 아래.
    11-29 실물: TT-D-ERG 기준점이 목표에서 ±0.15 m 씩 뛰어 제자리 표준편차 0.11 m (ttderg_impl.inc 의 걸음 자르기로 고침)"""
    mean, worst, sd = await hover_stats(sim, pt, 5.0)
    check(worst < 0.15, f"    도착 뒤 5 s{why}: 실제 오차 평균 {100 * mean:.1f} cm, 최대 {100 * worst:.1f} cm")
    check(sd < 0.05, f"    도착 뒤 5 s 흔들림 (실제 위치 표준편차) {100 * sd:.1f} cm < 5 cm (기준점 떨림 고침의 확인)")


def check_deny_table(src: Path, ctl=None) -> None:
    """노트북의 거절 까닭 표 (TG_DENY_TEXT, TGD_*) 가 태그 소스의 enum tg_deny 와 맞는지 (번호가 밀리면 엉뚱한 한국어 설명).
    v3.7 마지막 판의 새 까닭 (이웃이 TT-D-ERG 로 나는 중 → TT-D-ERG 가 아닌 op 3 거절) 은 이름에 NBR / NEIGH / TTD / TUBE /
    PEER 가 있으면 그 번호가 노트북 TGD_NBR_TTD 와 같아야 한다. 13 번 이후 까닭이 있는데 그런 이름이 없으면 사람이 확인"""
    deny, proto = tag_source_consts(src)
    missing = sorted(v for v in deny.values() if v and v not in g.TG_DENY_TEXT)
    new = {n: v for n, v in deny.items() if v > 12}
    nbr = {n: v for n, v in new.items() if re.search(r"NBR|NEIGH|TTD|TUBE|PEER", n)}
    ok = (proto == 4 and deny.get("TGD_HEIGHT") == g.TGD_HEIGHT and deny.get("TGD_NONE") == 0 and not missing
          and all(v == g.TGD_NBR_TTD for v in nbr.values()) and (not new or bool(nbr)))
    note = (f"새 까닭 {new}" if new else f"이 태그 소스에는 아직 13 번 이후 까닭이 없음 (노트북은 {g.TGD_NBR_TTD} 으로 준비)")
    check(ok, f"태그 소스: TG_PROTOCOL {proto}, enum tg_deny {len(deny)}개 — 노트북 설명이 없는 번호 {missing}, "
              f"TGD_HEIGHT {deny.get('TGD_HEIGHT')} (노트북 {g.TGD_HEIGHT}), {note}, 노트북 TGD_NBR_TTD {g.TGD_NBR_TTD}")
    if ctl is not None:
        key = (g.CMD_TGOTO, g.TG_GOTO)
        old = ctl._tag_why.get(key)
        ctl._tag_why[key] = g.TGD_NBR_TTD
        txt = ctl.tag_deny_text(g.TG_GOTO)
        if old is None:
            ctl._tag_why.pop(key, None)
        else:
            ctl._tag_why[key] = old
        # 태그 fcl.c ttd_air_neighbor: 이웃이 태그 제어 중 (날기·내려오기, TT-D-ERG 가 아니어도) → '날고 있음' (검토 11-29)
        check("옆 기체가 날고 있음" in txt and "TT-D-ERG 로 나는 중" not in txt and "다시 체크" in txt,
              f"op 3 거절 까닭 {g.TGD_NBR_TTD} 의 한국어 글 (이웃이 태그 제어 중, 켜는 길): {txt}")


def tag_source_consts(src: Path):
    """태그 소스 fcl.c 의 enum tg_deny (이름 -> 번호) 와 TG_PROTOCOL"""
    text = (Path(src) / "fcl.c").read_text(encoding="utf-8", errors="replace")
    m = re.search(r"enum\s+tg_deny\s*\{(.*?)\};", text, re.S)
    body = re.sub(r"/\*.*?\*/", "", m.group(1), flags=re.S) if m else ""
    deny = {k: int(v) for k, v in re.findall(r"(TGD_[A-Z0-9_]+)\s*=\s*(\d+)", body)}
    p = re.search(r"TG_PROTOCOL\s*=\s*(\d+)", text)
    return deny, int(p.group(1)) if p else None


async def k_watch(ctl, sim, out):
    """K: 20 ms 마다 실제 자리(sim truth)·태그가 본 자리와 장애물 중심의 거리 (장애물이 있는 동안), 구역 벽까지 거리"""
    fmin, fmax, rmin, rmax = ctl.bounds
    ox, oy, _r = K_OBS
    while True:
        if sim.armed and -sim.d > 0.05:
            x, y = sim.room_truth()
            out["wall"] = min(out["wall"], x - fmin, fmax - x, y - rmin, rmax - y)
            if out["obs_on"]:
                d = math.hypot(x - ox, y - oy)
                if d < out["min_true"]:
                    out["min_true"], out["min_at"] = d, (round(x, 3), round(y, 3))
                st = ctl.tg
                if st is not None and time.monotonic() - st.t < 0.5:
                    out["min_est"] = min(out["min_est"], math.hypot(st.x - ox, st.y - oy))
            if out.get("leg") is not None:
                out["leg"] = min(out["leg"], math.hypot(x - ox, y - oy))
        tt = ctl.ttd
        if tt is not None:
            out["ttd_states"].add(tt.state)
            if tt.state in (2, 3):
                out["bind"][tt.binding] = out["bind"].get(tt.binding, 0) + 1
        st = ctl.tg
        if st is not None and ctl.flying:
            out["flags"] |= st.flags
        await asyncio.sleep(0.02)


async def scenario_k(log_dir):
    src = tag_src_k()
    print(f"K. TT-D-ERG (태그 소스 {src}): 시험 방, 가운데 장애물 {K_OBS}, GUID_TIMEOUT 0.5 s, --ttd")
    lib = k_lib(log_dir)
    print(f"     DLL: {_K_LIB['dll']}")
    ox, oy, orad = K_OBS
    ctl, sim, con = await make(log_dir, 0.5, 0.5, uwb=True, tag="_ttd", link_cls=FramePauseLink, lib=lib,
                               extra_argv=K_ROOM + ["--ttd", f"--obstacle={ox},{oy},{orad}"], **K_SIM)
    check_deny_table(src, ctl)
    check(ctl.tag_mode and ctl.tag_protocol == 4 and ctl.ttd_supported()
          and "태그가 점 이동 제어를 맡음 (v3.7 (TT-D-ERG), 명령 판 4)" in log_text(con),
          f"op 0 의 답: 명령 판 4 (v3.7 TT-D-ERG) ({ctl.tag_protocol})")
    check(all(abs(a - b) < 1e-9 for a, b in zip(ctl.bounds, (-1.2, 1.8, -1.2, 1.2))) and ctl.obstacles == [K_OBS],
          f"구역 {ctl.bounds}, 장애물 {ctl.obstacles}")
    w = {"obs_on": True, "min_true": 9.0, "min_at": None, "min_est": 9.0, "wall": 9.0, "ttd_states": set(), "bind": {},
         "flags": 0, "leg": None}
    watcher = asyncio.get_running_loop().create_task(k_watch(ctl, sim, w))
    ctl.start_flight(1.0)
    check(await until(lambda: ctl.flying, 30), "1 m 이륙, 태그가 제어 시작")
    goals = [(-0.5, 0.0), (1.1, 0.0), (-0.5, 0.0), (0.3, 0.6), (0.3, -0.6)]
    # 켜기 전 (op 13 은 1.5 s 뒤): 곧장 가면 장애물 (0.3, 0) 을 지나가는 점 (1.1, 0) 은 거름 (검토 11-29: 곧장 가다 장애물 안에
    # 들어가 켠 뒤 TT-D-ERG 가 그 자리에서 멈춤)
    n3, n_log = sim.tg_ops.count(g.TG_GOTO), len(log_text(con))
    pre13 = g.TG_TTD not in sim.tg_ops
    ctl.set_target(1.1, 0.0)
    await asyncio.sleep(0.2)
    new = log_text(con)[n_log:]
    check(pre13 and "TT-D-ERG 가 아직 안 켜져서" in new and "가상 장애물 (+0.30, +0.00) 을 지나감" in new
          and sim.tg_ops.count(g.TG_GOTO) == n3 and g.TG_TTD not in sim.tg_ops,
          "켜기 전에 장애물을 지나가는 점 (1.1, 0) 은 거름 (op 3 안 보냄): "
          + " / ".join(ln.split("  ", 1)[-1] for ln in new.strip().splitlines()[:1]))
    # 첫 점은 '비행 중'이 되자마자 찍는다 (TT-D-ERG 를 켜기 전: 사람이 바로 누르는 경우). 켠 뒤에도 그 점으로 가야 한다
    t_first, p_first = time.monotonic(), sim.room_truth()
    ctl.set_target(*goals[0])
    ev = sim.tag_event_names()
    obs_ev = tag_event_args(sim, "ttd_obs")
    check("ttd_obs_clear" in ev and obs_ev[:1] == [(300, 0)] and tag_event_args(sim, "ttd_obs_r")[:1] == [(1, 300)]
          and ev.index("ttd_obs") < ev.index("tg_start"),
          f"이륙 전 (시작 자리 뒤) op 11: 지우고 장애물 (0.3, 0, 0.3) 하나 ({obs_ev}, {tag_event_args(sim, 'ttd_obs_r')})")
    ok = await until(lambda: ctl.ttd is not None and ctl.ttd.state in (2, 3) and ctl.tg is not None
                     and bool(ctl.tg.flags & g.TGF_TTD_ON), 8)
    text = log_text(con)
    check(ok and "ttd_on" in sim.tag_event_names() and "ttd_start" in sim.tag_event_names() and "TT-D-ERG 켬" in text,
          f"이륙한 뒤 op 13 → TT-D-ERG 돎 (TTD 상태 {ctl.ttd.state if ctl.ttd else None}, 표시 TTD_ON, 태그 E ttd_on·ttd_start)")
    check(ctl.ttd is not None and ctl.ttd.n_obs == 1 and ctl.ttd.n_held == 1,
          f"TTD 상태: 장애물 {ctl.ttd.n_obs if ctl.ttd else None}개, 쥔 관 {ctl.ttd.n_held if ctl.ttd else None}개")
    i_on = sim.tg_ops.index(g.TG_TTD) if g.TG_TTD in sim.tg_ops else -1
    i_start = len(sim.tg_ops) - 1 - sim.tg_ops[::-1].index(g.TG_START) if g.TG_START in sim.tg_ops else 99
    check(i_on > i_start, f"op 13 은 op 2 뒤 (보낸 차례 {i_start} → {i_on})")
    for k, pt in enumerate(goals):
        if k == 0:                     # 켜기 전에 찍은 점: 다시 찍지 않고 기다림
            t0, p0 = t_first, p_first
        else:
            t0, p0 = time.monotonic(), sim.room_truth()
            ctl.set_target(*pt)
        ok = await until(lambda: ctl.arrived and math.hypot(ctl.target[0] - pt[0], ctl.target[1] - pt[1]) < 1e-3,
                         20 - (time.monotonic() - t0))
        dt = time.monotonic() - t0
        x, y = sim.room_truth()
        tt = ctl.ttd
        check(ok and math.hypot(x - pt[0], y - pt[1]) < 0.15,
              f"({pt[0]:+.1f}, {pt[1]:+.1f}){' (TT-D-ERG 켜기 전에 찍음)' if k == 0 else ''} 도착 {dt:.1f} s (20 s 안), "
              f"출발 ({p0[0]:+.2f}, {p0[1]:+.2f}) → 실제 "
              f"({x:+.3f}, {y:+.3f}), TTD 상태 {tt.state if tt else None}, 지금까지 장애물 중심에서 가장 가까이 "
              f"{w['min_true']:.3f} m (실제) / {w['min_est']:.3f} m (태그)")
        await k_hover(sim, pt)
    keep = orad + g.TTD_R_A - 0.03
    check(w["min_true"] >= keep,
          f"실제 중심이 장애물 중심에 {keep:.2f} m 보다 가까이 안 감: 가장 가까이 {w['min_true']:.3f} m ({w['min_at']}), "
          f"태그가 본 자리로는 {w['min_est']:.3f} m")
    p13 = [p for p in sim.tg_op_params if p[0] == g.TG_TTD]
    check(bool(p13) and all(p[3] == 0.0 and p[4] == 0.0 for p in p13),
          f"op 13 의 c (시작 프레임, param4) = 0, d (이웃 번호 비트, param5) = 0 (1대): {[p[1:] for p in p13]}")
    # 날면서 태그가 TT-D-ERG 를 끔 (앵커 1 프레임이 1.4 s 끊김 → E ttd_no_frame): 노트북은 경고만, 다시 켜지 않음
    print("K1b. 날면서 태그가 TT-D-ERG 를 끔 (앵커 1 프레임 1.4 s 끊김): 경고, 다시 켜지 않음, 체크를 다시 켜면 op 13")
    n13 = sim.tg_ops.count(g.TG_TTD)
    sim.pause_until = sim._sim_now + 1.4
    ok = await until(lambda: bool(ctl.ttd_dropped), 5)
    text = log_text(con)
    check(ok and "ttd_no_frame" in sim.tag_event_names() and "태그가 날면서 TT-D-ERG 를 껐음" in text
          and "자동으로 다시 켜지 않음" in text and ctl.ttd_drop_ui and sim.paused_frames > 50,
          f"태그 E ttd_no_frame → 노트북 경고 한 번 (까닭: {ctl.ttd_dropped}), 화면 체크 끄기 표시 {ctl.ttd_drop_ui}, "
          f"건너뛴 프레임 {sim.paused_frames}")
    ok = await until(lambda: ctl.ttd_view(time.monotonic()) is None or ctl.ttd_view(time.monotonic()).state == 0, 3)
    check(ok, "화면용 TT-D-ERG 상태도 꺼짐 (TTD 의 '끈 뒤 한 번' 또는 더 새 TGOTO 표시로)")
    await asyncio.sleep(3.0)
    check(sim.tg_ops.count(g.TG_TTD) == n13 and not ctl.ttd_active() and text.count("태그가 날면서 TT-D-ERG 를 껐음") == 1,
          f"3 s 지나도 노트북이 op 13 을 다시 보내지 않음 (op 13 {n13} → {sim.tg_ops.count(g.TG_TTD)}번)")
    n3, n_log = sim.tg_ops.count(g.TG_GOTO), len(log_text(con))
    ctl.set_target(0.3, 0.6)                       # 곧장 가면 장애물 (0.3, 0) 을 지나감
    await asyncio.sleep(0.5)
    new = log_text(con)[n_log:]
    check("TT-D-ERG 가 꺼진 채라" in new and "가상 장애물 (+0.30, +0.00) 을 지나감" in new
          and sim.tg_ops.count(g.TG_GOTO) == n3,
          "TT-D-ERG 가 꺼진 채 장애물을 지나가는 점 (0.3, 0.6) 은 노트북이 거름 (op 3 안 보냄): "
          + " / ".join(ln.split("  ", 1)[-1] for ln in new.strip().splitlines()[:2]))
    n_log = len(log_text(con))
    ctl.set_target(-0.5, -0.6)                     # 장애물에서 0.6 m 떨어진 곧은 길: 경고하고 곧장 감
    ok = await until(lambda: ctl.arrived and math.hypot(ctl.target[0] + 0.5, ctl.target[1] + 0.6) < 1e-3, 15)
    new = log_text(con)[n_log:]
    check(ok and "⚠ TT-D-ERG 가 꺼진 채" in new and "곧장 감" in new and not ctl.ttd_active()
          and sim.tg_ops.count(g.TG_GOTO) == n3 + 1,
          "TT-D-ERG 가 꺼진 채 (-0.5, -0.6) 은 한국어 경고 뒤 곧장 가서 도착 (점 이동)")
    ctl.set_ttd(False)                             # 화면: 체크를 끄고 다시 켬 (꺼짐 뒤 화면이 체크를 끈 것과 같음)
    ctl.set_ttd(True)
    ok = await until(lambda: ctl.tg is not None and bool(ctl.tg.flags & g.TGF_TTD_ON) and ctl.ttd is not None
                     and ctl.ttd.state in (2, 3), 8)
    check(ok and sim.tg_ops.count(g.TG_TTD) == n13 + 2 and not ctl.ttd_dropped and ctl.ttd_req,
          f"체크를 다시 켜면 op 13 (끔, 켬) → TT-D-ERG 다시 돎 (op 13 {sim.tg_ops.count(g.TG_TTD) - n13}번 더)")
    pt = (0.3, -0.6)
    t0 = time.monotonic()
    ctl.set_target(*pt)
    ok = await until(lambda: ctl.arrived and math.hypot(ctl.target[0] - pt[0], ctl.target[1] - pt[1]) < 1e-3, 20)
    x, y = sim.room_truth()
    check(ok and math.hypot(x - pt[0], y - pt[1]) < 0.15,
          f"다시 켠 뒤 (0.3, -0.6) 도착 {time.monotonic() - t0:.1f} s, 실제 ({x:+.3f}, {y:+.3f})")
    await k_hover(sim, pt)
    # K2: set_target 의 거름 (태그에 보내지도 않음)
    print("K2. 장애물 안쪽·벽 가까운 점 거름, 날면서 장애물 놓기·지우기")
    n3 = sim.tg_ops.count(g.TG_GOTO)
    n_log = len(log_text(con))
    last = goals[-1]
    for pt in ((0.3, 0.1), (0.75, 0.2), (1.4, 0.0), (0.0, -0.8), (0.0, 0.85)):
        ctl.set_target(*pt)
    await asyncio.sleep(0.6)
    new = log_text(con)[n_log:]
    check(new.count("무시: 가상 장애물 (+0.30, +0.00) 안쪽") == 2 and new.count("무시: TT-D-ERG 목표는 벽에서 0.55 m 안쪽만") == 3
          and sim.tg_ops.count(g.TG_GOTO) == n3
          and math.hypot(ctl.target[0] - last[0], ctl.target[1] - last[1]) < 1e-3,
          "장애물 안쪽 (0.3, 0.1)·(0.75, 0.2), 벽 0.55 m 밖 (1.4, 0)·(0, -0.8)·(0, 0.85) 는 무시 (한국어 기록, op 3 안 보냄): "
          + " / ".join(ln.split("  ", 1)[-1] for ln in new.strip().splitlines()[:5]))
    n11 = sim.tg_ops.count(g.TG_OBSTACLE)
    # 날고 있는 기체 위에는 장애물을 안 놓음 (그 자리가 피하는 거리 안이면 TT-D-ERG 가 못 움직임. 검토 11-29)
    x0, y0 = ctl.tg.x, ctl.tg.y
    n_log = len(log_text(con))
    ctl.add_obstacle(round(x0 + 0.2, 2), round(y0, 2), 0.2)
    await asyncio.sleep(0.3)
    new = log_text(con)[n_log:]
    check("안 놓음: 드론의 지금 자리" in new and ctl.obstacles == [K_OBS] and sim.tg_ops.count(g.TG_OBSTACLE) == n11,
          f"날고 있는 기체 ({x0:+.2f}, {y0:+.2f}) 위 0.2 m 의 장애물은 안 놓음 (op 11 안 보냄): "
          + " / ".join(ln.split("  ", 1)[-1] for ln in new.strip().splitlines()[:1]))
    ctl.add_obstacle(-0.6, 0.6, 0.2)
    ok = await until(lambda: ctl.ttd is not None and ctl.ttd.n_obs == 2, 5)      # "TTD" 는 1 Hz
    check(ok and (-600, 600) in tag_event_args(sim, "ttd_obs") and sim.tg_ops.count(g.TG_OBSTACLE) == n11 + 1
          and not [d for d in deny_ops(sim) if d[0] == g.TG_OBSTACLE] and ctl.tg.flags & g.TGF_TTD_ON,
          f"날면서 오른쪽 클릭 장애물 (-0.6, 0.6, 0.2) → op 11 받음, 태그 장애물 {ctl.ttd.n_obs if ctl.ttd else None}개, TT-D-ERG 그대로")
    n_log = len(log_text(con))
    ctl.set_target(-0.6, 0.45)
    await asyncio.sleep(0.3)
    check("무시: 가상 장애물 (-0.60, +0.60) 안쪽" in log_text(con)[n_log:], "새 장애물 안쪽 점 (-0.6, 0.45) 도 거름")
    n_clear = sim.tag_event_names().count("ttd_obs_clear")
    w["obs_on"] = False
    ctl.clear_obstacles()
    ok = await until(lambda: ctl.ttd is not None and ctl.ttd.n_obs == 0, 5)
    check(ok and not ctl.obstacles and sim.tag_event_names().count("ttd_obs_clear") == n_clear + 1,
          f"Shift+오른쪽 클릭 = 모두 지움 → op 11 (반지름 0) 받음, 태그 장애물 {ctl.ttd.n_obs if ctl.ttd else None}개")
    w["leg"] = 9.0
    ctl.set_target(0.3, 0.6)
    ok = await until(lambda: ctl.arrived and math.hypot(ctl.target[0] - 0.3, ctl.target[1] - 0.6) < 1e-3, 20)
    check(ok and w["leg"] < 0.15, f"지운 뒤 (0.3, -0.6) → (0.3, 0.6) 은 옛 장애물 자리를 곧장 지나감 "
                                  f"(중심에서 가장 가까이 {w['leg']:.3f} m)")
    w["leg"] = None
    n11 = sim.tg_ops.count(g.TG_OBSTACLE)
    ctl.add_obstacle(*K_OBS)                       # 다음 이륙에도 남는지 (태그는 op 1 에서 지우고 노트북이 다시 보냄)
    ok = await until(lambda: ctl.ttd is not None and ctl.ttd.n_obs == 1, 5)
    check(ok and ctl.obstacles == [K_OBS] and sim.tg_ops.count(g.TG_OBSTACLE) == n11 + 1,
          f"착륙 전 장애물 (0.3, 0, 0.3) 다시 놓음 (op 11), 태그 장애물 {ctl.ttd.n_obs if ctl.ttd else None}개")
    # 다음 이륙 자리는 장애물의 피하는 거리 + 5 cm (0.60 m) 밖이어야 한다 (이륙 전 확인, 검토 11-29): (0.3, 0.6) 은 꼭 그 끝이라
    # (-0.5, 0) 으로 옮긴 뒤 내림 (가는 길은 장애물 옆을 지나감: TT-D-ERG 가 피함)
    ctl.set_target(-0.5, 0.0)
    ok = await until(lambda: ctl.arrived and math.hypot(ctl.target[0] + 0.5, ctl.target[1]) < 1e-3, 20)
    x, y = sim.room_truth()
    check(ok and math.hypot(x + 0.5, y) < 0.15 and math.hypot(x - K_OBS[0], y - K_OBS[1]) > 0.6,
          f"착륙 전 (-0.5, 0) 으로 (다음 이륙 자리가 장애물에서 0.60 m 넘게), 실제 ({x:+.3f}, {y:+.3f})")
    min_first = w["min_true"]
    n_down = log_text(con).count("=== 착지, 시동 꺼짐 ===")
    ctl.land()
    check(await until(lambda: not sim.armed, 25), "착륙, 시동 꺼짐")
    check(await until(lambda: log_text(con).count("=== 착지, 시동 꺼짐 ===") > n_down and ctl._test_task.done(), 8),
          "노트북 기록: 착지, 시동 꺼짐 (비행 작업 끝남)")
    offs = tag_event_args(sim, "ttd_off")
    check(await until(lambda: ctl.ttd is not None and ctl.ttd.state == 0, 5) and offs and offs[-1][0] == 3,
          f"착륙(op 5) 이 TT-D-ERG 를 끔 (태그 E ttd_off {offs}, TTD 상태 {ctl.ttd.state if ctl.ttd else None})")
    # 두 번째 이륙: op 1 을 받은 뒤 op 11 을 다시 보냄 → 장애물이 그대로 있고 TT-D-ERG 가 피함
    print("K1c. 내린 뒤 다시 이륙: op 1 → op 11 다시 보냄 (v3.7 마지막 판 태그는 op 1 에서 장애물을 지움), 장애물을 피함")
    i_ops = len(sim.tg_ops)
    i_ev = len(sim.tag_events)
    ready = await until(lambda: not ctl.flying and not ctl.flight_preconditions(), 10)
    ctl.start_flight(1.0)
    check(ready and await until(lambda: ctl.flying and ctl._phase == "비행", 30),
          f"두 번째 이륙, 태그가 제어 시작 ({'' if ready else ctl.flight_preconditions()})")
    ops2 = sim.tg_ops[i_ops:]
    ev2 = tag_events_named(sim)[i_ev:]
    names2 = [e[0] for e in ev2]
    i_h = names2.index("tg_home") if "tg_home" in names2 else 99
    i_s = names2.index("tg_start") if "tg_start" in names2 else -1
    obs2 = [(a, b) for n, a, b in ev2[i_h:i_s] if n == "ttd_obs"] if i_h < i_s else []
    j_h = ops2.index(g.TG_HOME) if g.TG_HOME in ops2 else 99
    j_o = [j for j, op in enumerate(ops2) if op == g.TG_OBSTACLE]
    check(obs2 == [(300, 0)] and j_o and min(j_o) > j_h,
          f"op 1 (시작 자리) 을 받은 뒤 op 11 (지우기 + 장애물 하나) → 태그 E tg_home 과 tg_start 사이 ttd_obs {obs2}, "
          f"노트북이 보낸 차례 op 1 {j_h} → op 11 {j_o}")
    ok = await until(lambda: ctl.ttd is not None and ctl.ttd.state in (2, 3) and ctl.ttd.n_obs == 1 and ctl.tg is not None
                     and bool(ctl.tg.flags & g.TGF_TTD_ON), 10)
    check(ok, f"두 번째 비행도 TT-D-ERG 돎, 태그 장애물 {ctl.ttd.n_obs if ctl.ttd else None}개")
    w["obs_on"], w["min_true"], w["min_at"] = True, 9.0, None
    pt = (0.3, -0.6)
    t0, p0 = time.monotonic(), sim.room_truth()
    ctl.set_target(*pt)
    ok = await until(lambda: ctl.arrived and math.hypot(ctl.target[0] - pt[0], ctl.target[1] - pt[1]) < 1e-3, 20)
    x, y = sim.room_truth()
    check(ok and math.hypot(x - pt[0], y - pt[1]) < 0.15 and w["min_true"] >= keep,
          f"({p0[0]:+.2f}, {p0[1]:+.2f}) → (0.3, -0.6) 장애물 건너편 도착 {time.monotonic() - t0:.1f} s, "
          f"장애물 중심에서 가장 가까이 {w['min_true']:.3f} m (>= {keep:.2f}, {w['min_at']})")
    await k_hover(sim, pt)
    n_down = log_text(con).count("=== 착지, 시동 꺼짐 ===")
    ctl.land()
    check(await until(lambda: not sim.armed, 25)
          and await until(lambda: log_text(con).count("=== 착지, 시동 꺼짐 ===") > n_down, 8), "두 번째 착륙, 시동 꺼짐")
    watcher.cancel()
    text = log_text(con)
    ev = sim.tag_event_names()
    bad_ev = [e for e in ev if e in ("ttd_fail", "ttd_no_frame", "ttd_wait_timeout", "ttd_frozen", "tg_orphan_land",
                                     "tg_handoff_time") or (e.startswith("tg_land") and e != "tg_land_ok")]
    check(bad_ev == ["ttd_no_frame"],
          f"태그 E 줄에 ttd_fail / ttd_frozen / 안전장치 LAND (tg_land_*) 없음, ttd_no_frame 은 일부러 낸 한 번만 {bad_ev}")
    denied = [d for d in deny_ops(sim) if d[0] in (g.TG_OBSTACLE, g.TG_TTD, g.TG_GOTO)]
    check(not denied and "(op 11)을" not in text and "(op 13)을" not in text,
          f"op 11·13·3 거절 없음 (태그 tg_deny {deny_ops(sim)}), 첫 비행 장애물 중심에서 가장 가까이 {min_first:.3f} m")
    check(w["wall"] > 0.0, f"구역 안: 실제 중심이 벽에서 가장 가까이 {w['wall']:.3f} m")
    bad = [ln for ln in text.splitlines() if "■" in ln]
    check(not bad, f"중단·실패 줄(■) 없음 {bad[:2]}")
    trips = w["flags"] & (g.TGF_POS_STALE | g.TGF_TRIPS | g.TGF_UWB_STALE | g.TGF_GCS_SP | g.TGF_ALT_BAD)
    check(not trips, f"비행 중 태그 표시 정상 (POS_STALE/TRIP/UWB_STALE/GCS_SP/ALT_BAD 없음): OR {w['flags']}")
    print(f"     TTD 상태 {sorted(w['ttd_states'])}, binding 횟수 {dict(sorted(w['bind'].items()))} "
          f"(0 가속 한도, 1 관 1, 2 이웃·장애물, 3 벽, 4 속도)")
    await ctl.shutdown()
    await scenario_k3(log_dir, lib)
    await scenario_k4(log_dir, lib)


async def scenario_k3(log_dir, lib):
    print("K3. GUID_TIMEOUT 3 s, 판 4 태그: 이륙 중에는 높이를 태그에 안 맡김 (예전 순서). FC 이륙이 끝난 뒤 op 2 (높이 0), "
          "FC vz 가 아직 오르는 중이라 까닭 7 로 거절되면 다시")
    ctl, sim, con = await make(log_dir, 3.0, 0.5, uwb=True, tag="_ttd_guid3", link_cls=SettleTagLink, lib=lib,
                               extra_argv=K_ROOM, settle_s=2.5, **K_SIM)
    check(ctl.tag_mode and ctl.tag_protocol == 4 and abs(ctl.speed_limit() - 0.3) < 1e-9,
          f"명령 판 {ctl.tag_protocol}, GUID_TIMEOUT {ctl.guid_timeout} → 최고 속도 {ctl.speed_limit()}")
    # 이륙 누를 때 1 Hz ATTITUDE 하나가 BLE 로 빠짐 (값은 곧 다시 옴): 3 s 기다렸다가 이륙해야 한다 (검토 11-29: 기다림 작업 자신의
    # '이미 시험 중' 때문에 늘 '이륙 못 함' 이었다)
    ctl.yaw_t = time.monotonic() - 10.0
    why = ctl.flight_preconditions()
    check(ctl._stale_only(why) and not ctl.blocking_preconditions(),
          f"기수 값만 늦음 → 화면은 막지 않음 (기다렸다가 이륙): {why}")
    n_log = len(log_text(con))
    ctl.start_flight(1.0)
    check(await until(lambda: ctl.flying, 30), "이륙, 태그가 제어 시작")
    new = log_text(con)[n_log:]
    check("기다렸다가 이륙" in new and "이륙 못 함" not in new and "이미 시험 중" not in new and sim.armed,
          "값이 잠깐 늦은 채 이륙을 누름 → 값이 다시 오자 그대로 이륙 (기다림 작업이 스스로를 막지 않음)")
    text = log_text(con)
    check("GUID_TIMEOUT 3 s (> 1 s) → 이륙 중에는 높이를 태그에 맡기지 않음" in text, "기록: 이륙 중에는 높이를 태그에 안 맡김")
    starts = [(e, p) for e, p in zip(sim.tg_op_log, sim.tg_op_params) if e[0] == g.TG_START]
    check(bool(starts) and all(p[2] == 0.0 for _e, p in starts),
          f"op 2 는 모두 오를 높이 없이 (param3 = 0): {[p[2] for _e, p in starts]}")
    check(bool(starts) and sim.settle_from > 0 and starts[0][0][1] >= sim.settle_from and starts[0][0][2] >= 0.9,
          f"첫 op 2 는 FC 이륙이 끝난 뒤 (끝나고 {starts[0][0][1] - sim.settle_from if starts else float('nan'):.2f} s, "
          f"그때 실제 높이 {starts[0][0][2] if starts else float('nan'):.2f} m)")
    den = [d for d in deny_ops(sim) if d[0] == g.TG_START]
    check(bool(den) and all(d[1] == g.TGD_HEIGHT for d in den) and "아직 오르는 중이거나 낮음" in text,
          f"FC 가 아직 오르는 중 (vz -0.35) 이라 까닭 7 로 {len(den)}번 거절 → 0.3 s 마다 다시 ({den})")
    ev = sim.tag_event_names()
    check(ev.count("tg_start") == 1 and "tg_alt" not in ev, "op 2 를 한 번 받음, 태그 높이 지키기 없음 (E tg_alt 없음)")
    check(sim.tag_cmd_during_takeoff == 0 and sim.cmd_during_takeoff == 0,
          f"FC 이륙하는 동안 속도 명령 없음 (태그 {sim.tag_cmd_during_takeoff}, 모두 {sim.cmd_during_takeoff})")
    await asyncio.sleep(2.0)
    check(abs(-sim.d - 1.0) < 0.06, f"높이 {-sim.d:.2f} m (FC 가 지킴)")
    ctl.set_target(-0.2, -0.5)
    ok = await until(lambda: ctl.arrived and math.hypot(ctl.target[0] + 0.2, ctl.target[1] + 0.5) < 1e-3, 15)
    x, y = sim.room_truth()
    check(ok and math.hypot(x + 0.2, y + 0.5) < 0.15 and sim.cmd_speed_src.get(g.TAG_SYSID, 0.0) <= 0.3 + 1e-3,
          f"(-0.2, -0.5) 도착, 실제 ({x:+.3f}, {y:+.3f}), 태그 명령 최고 {sim.cmd_speed_src.get(g.TAG_SYSID, 0.0):.3f} m/s")
    ctl.land()
    check(await until(lambda: not sim.armed, 25), "착륙, 시동 꺼짐")
    check(await until(lambda: "=== 착지, 시동 꺼짐 ===" in log_text(con), 5), "노트북 기록: 착지, 시동 꺼짐")
    bad = [ln for ln in log_text(con).splitlines() if "■" in ln]
    check(not bad, f"중단·실패 줄(■) 없음 {bad[:2]}")
    await ctl.shutdown()


async def scenario_k4(log_dir, lib):
    print("K4. 인사(op 0)의 답(ACK)이 빠지고 상태 echo 로만 받음: 판 번호(4)를 읽으려고 다시 물음")
    ctl, sim, con = await make(log_dir, 0.5, 0.5, uwb=True, tag="_hello_ack2", link_cls=HelloAckDropLink, lib=lib,
                               extra_argv=K_ROOM, drop_hello_acks=2, **K_SIM)
    n0 = sim.tg_ops.count(g.TG_HELLO)
    check(ctl.tag_mode and ctl.tag_protocol == 4 and ctl.ttd_supported() and sim.hello_acks_dropped == 2
          and "v3.7 (TT-D-ERG)" in log_text(con) and "판 번호를 모름" not in log_text(con),
          f"답 2개를 버려도 다시 물어 판 {ctl.tag_protocol} (버린 답 {sim.hello_acks_dropped}, 보낸 인사 {n0}번)")
    # op 13 의 d = 이웃 태그 번호 비트 (n6_swarm 용): 보내는 값만 본다 (태그에는 안 보냄)
    sent = []

    async def fake_op(op, *params, what, retries=None, **_kw):
        sent.append((op, tuple(params)))
        return None
    real_op = ctl._tag_op
    ctl._tag_op = fake_op
    try:
        await ctl._ttd_switch(True, need_mask=0b100111)
        await ctl._ttd_switch(True)
        await ctl._ttd_switch(False, need_mask=0b10)
    finally:
        ctl._tag_op = real_op
    me = ctl.tag_id if ctl.tag_id is not None else 99
    m = 0b100111 & ~(1 << me) if me < 6 else 0b100111
    want = [(g.TG_TTD, (1.0, float(bin(m).count("1")), 0.0, float(m))), (g.TG_TTD, (1.0, 0.0, 0.0, 0.0)),
            (g.TG_TTD, (0.0, 0.0, 0.0, 0.0))]
    check(sent == want, f"op 13 의 d (param5) = 이웃 번호 비트 (내 번호 {ctl.tag_id} 빼고), b = 그 수, 끌 때·기본은 0: {sent}")
    await k4_units(ctl, con)
    await ctl.shutdown()
    ctl, sim, con = await make(log_dir, 0.5, 0.5, uwb=True, tag="_hello_noack", link_cls=HelloAckDropLink, lib=lib,
                               extra_argv=K_ROOM, drop_hello_acks=10 ** 6, ready_timeout=25, **K_SIM)
    text = log_text(con)
    check(ctl.tag_mode and ctl.tag_protocol == 3 and not ctl.ttd_supported() and "판 번호를 모름 → 판 3 으로 봄" in text,
          f"답이 끝내 없으면 태그 모드 + 판 3 으로 보고 경고 (판 {ctl.tag_protocol}, 버린 답 {sim.hello_acks_dropped}, "
          f"보낸 인사 {sim.tg_ops.count(g.TG_HELLO)}번)")
    await ctl.shutdown()
    # 검토 11-29: 시작 자리 (0, 0) 이 장애물 (0.3, 0, 0.3) 의 피하는 거리 0.55 m 안 → TT-D-ERG 가 처음부터 못 움직였다
    print("K4b. 바닥 자리가 가상 장애물의 피하는 거리 안 (0, 0) 이면 --ttd 로 이륙하지 않음")
    ctl, sim, con = await make(log_dir, 0.5, 0.5, uwb=True, tag="_keepout", link_cls=g.SimTagLink, lib=lib,
                               extra_argv=K_ROOM + ["--ttd", "--obstacle=0.3,0,0.3"], **dict(K_SIM, room_start=(0.0, 0.0)))
    ctl.start_flight(1.0)
    ok = await until(lambda: ctl._test_task is not None and ctl._test_task.done(), 25)
    text = log_text(con)
    check(ok and "피하는 거리 0.55 m (+0.05) 안" in text and "이륙하지 않음" in text and not sim.armed
          and g.TG_START not in sim.tg_ops,
          f"장애물의 피하는 거리 안에서는 시동·이륙하지 않음 (시동 {sim.armed}, 보낸 op {collapse(sim.tg_ops)[-4:]}): "
          + next((ln.split("  ", 1)[-1] for ln in text.splitlines() if "피하는 거리" in ln), "?"))
    await ctl.shutdown()


async def k4_units(ctl, con):
    """K4: 비행 없이 (가짜 _tag_op / _ttd_switch) 고친 것들을 본다 (검토 11-29 의 작은 것들)"""
    loop = asyncio.get_running_loop()
    saved = (ctl.flying, ctl._tg_follow, ctl.ttd_req, ctl._ttd_want, list(ctl.obstacles))
    # (가) 이륙한 자리에 서고 1.5 s 안에 사람이 'TT-D-ERG 로 피하기' 체크를 끄면 켜지 않음
    calls = []

    async def fake_switch(on, *a, **kw):
        calls.append(on)
        return g.ACCEPTED
    ctl._ttd_switch = fake_switch
    ctl.flying, ctl.ttd_req = True, True
    try:
        t = loop.create_task(ctl._ttd_auto_on(0.3))
        ctl.set_ttd(False)
        await t
        await asyncio.sleep(0.05)
    finally:
        del ctl._ttd_switch
    check(calls == [False], f"켜기 전에 체크를 끄면 op 13 켬을 보내지 않음 (끔만): {calls}")
    # (나) op 13 이 가는 동안 새로 찍은 점: 켠 뒤 다시 보내는 것은 그 새 점 (옛 점이 아님)
    sent = []

    async def slow_op(op, *params, what, retries=None, **_kw):
        sent.append((op, tuple(round(p, 3) for p in params)))
        if op == g.TG_TTD:
            await asyncio.sleep(0.3)
        return g.ACCEPTED
    ctl._tag_op = slow_op
    ctl.flying, ctl._tg_follow, ctl.ttd_req, ctl._ttd_want, ctl.obstacles = True, True, True, False, []
    n_log = len(log_text(con))
    try:
        ctl.set_target(-0.3, -0.4)
        await asyncio.sleep(0.05)
        t = loop.create_task(ctl._ttd_switch(True))
        await asyncio.sleep(0.1)
        ctl.set_target(0.6, 0.4)
        await t
        await asyncio.sleep(0.1)
    finally:
        del ctl._tag_op
    goals = [p[:2] for op, p in sent if op == g.TG_GOTO]
    new = log_text(con)[n_log:]
    check(goals == [(-0.3, -0.4), (0.6, 0.4), (0.6, 0.4)] and "켜는 동안 새로 찍은 것" in new,
          f"op 13 이 가는 동안 고쳐 찍은 (0.6, 0.4) 를 켠 뒤 다시 보냄 (보낸 op 3 {goals})")
    # (다) 날면서 켤 때 지금 자리가 장애물의 피하는 거리 안이면 op 13 을 보내지 않고 경고 (켜면 못 움직임)
    sent.clear()
    ctl.obstacles = [(0.3, 0.0, 0.3)]
    ctl.tag_status_view = lambda: types.SimpleNamespace(x=0.35, y=0.1)
    ctl._tag_op = slow_op
    n_log = len(log_text(con))
    try:
        res = await ctl._ttd_switch(True)
    finally:
        del ctl.tag_status_view
        del ctl._tag_op
    new = log_text(con)[n_log:]
    check(res is None and not sent and "TT-D-ERG 를 켜지 않음" in new and ctl.ttd_dropped and ctl.ttd_drop_ui,
          f"장애물 (0.3, 0, 0.3) 안 (0.35, 0.1) 에서는 켜지 않음 (op 13 안 보냄, 체크 끔 {ctl.ttd_drop_ui}): "
          + " / ".join(ln.split("  ", 1)[-1] for ln in new.strip().splitlines()[:1]))
    # (라) TT-D-ERG 기준점이 3 s 넘게 멈춤 (delta <= 0, 태그는 SD 에만 E ttd_frozen) → 노트북 경고 한 번
    n_log = len(log_text(con))
    t0 = time.monotonic()
    for i in range(5):
        ctl._check_ttd_stuck(g.TtdStatus(t0 + 1.2 * i, [0.3, 0.1, 1.1, 0.0, 0.0, 2, 1, -0.23, 2]))
    ctl._check_ttd_stuck(g.TtdStatus(t0 + 7.0, [0.3, 0.1, 1.1, 0.0, 0.4, 2, 1, 0.2, 2]))
    new = log_text(con)[n_log:]
    check(new.count("기준점이 3 s 넘게 안 움직임") == 1 and ctl._ttd_stuck_t is None,
          "TT-D-ERG 기준점이 3 s 넘게 멈추면 경고 한 번 (다시 움직이면 풀림)")
    # (마) --sim-tag-dll --ttd/--obstacle 이고 --tag-src 가 없으면 비행할 펌웨어 (판 4) 로 흉내 (기본 소스가 판 3 이면)
    old3 = (g.tag_src_protocol(g.TAG_SRC_DIR) or 0) < 4
    src, note = g.sim_tag_src(g.parse_args(["--sim", "--sim-tag-dll", "--ttd", "--obstacle=0.3,0,0.3"]))
    src2, note2 = g.sim_tag_src(g.parse_args(["--sim", "--sim-tag-dll"]))
    src3, _ = g.sim_tag_src(g.parse_args(["--sim", "--sim-tag-dll", "--ttd", "--tag-src", r"C:\n6\elsewhere"]))
    check(src == (g.TAG_SRC_V37 if old3 else g.TAG_SRC_DIR) and (bool(note) == old3) and src2 == g.TAG_SRC_DIR
          and not note2 and src3 == Path(r"C:\n6\elsewhere") and g.tag_src_protocol(g.TAG_SRC_V37) == 4,
          f"--sim-tag-dll --ttd 의 태그 소스: {src} ({note or '그대로'}), --ttd 없으면 {src2}, --tag-src 주면 {src3}")
    ctl.flying, ctl._tg_follow, ctl.ttd_req, ctl._ttd_want, obs = saved
    ctl.obstacles[:] = obs
    ctl.ttd_dropped, ctl.ttd_drop_ui, ctl._last_goal, ctl._return_spot = "", False, None, None


async def main():
    log_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(tempfile.mkdtemp(prefix="n6goto_"))
    log_dir.mkdir(parents=True, exist_ok=True)
    g.winsound = None                            # 시험 중 노트북 소리 끔
    only = sys.argv[2] if len(sys.argv) > 2 else "abcdefghijk"
    for key, sc in (("a", scenario_a), ("b", scenario_b), ("c", scenario_c), ("d", scenario_d), ("e", scenario_e),
                    ("f", scenario_f), ("g", scenario_g), ("h", scenario_h), ("i", scenario_i), ("j", scenario_j),
                    ("k", scenario_k)):
        if key in only:
            await sc(log_dir)
    print(f"\n기록: {log_dir}")
    print(f"확인 {N_CHECKS[0]}개 중 통과 {N_CHECKS[0] - len(FAILS)}개, 실패 {len(FAILS)}개")
    print("모두 통과" if not FAILS else f"실패 {len(FAILS)}개: {FAILS}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
