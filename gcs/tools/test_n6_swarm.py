r"""n6_swarm.py 시험 (화면 없이, --sim: 드론마다 태그 펌웨어 v3.7 DLL 복사본 + 가짜 FC + UWB 무선 흉내). 실제 시간 (몇 분).
python -I test_n6_swarm.py [log_dir] [uabcdefgh] [태그 소스 폴더, 기본 C:\n6\tagv3_stage39\tag]
  U = '맞은편으로' 짝 고르기 (시뮬레이션 없이, 몇 초), H = 6대 육각형 '맞은편으로' (11-29 새 방, 몇 분)

드론: 2대 = 3호기 + 5호기 (--drones 3,5: 태그 2, 4), 3대 = 3, 5, 6호기 (태그 2, 4, 5). 11-29 고른 기체.
확인하는 것 (모두: '모두 이륙' = 경고음 한 번 (FC 부저 드론마다 4번), 1 s 간격 시동. TT-D-ERG 는 모두 떠서 이륙한 자리에 선 뒤
  같이 켬 (op 13 b = N-1, 같은 c, d = 다른 드론 태그 비트), 모든 태그가 같은 프레임 c 에 시작, 이웃 관을 받음)
  모두: 모든 시동이 확인된 뒤 첫 이륙 (1 s 간격), 둘째 드론부터의 '이륙한 자리로' 거절 (태그 까닭 13) 은 ⚠ 없이, TT-D-ERG 를
     같이 켠 뒤 그 자리로.
  A. 5호기가 이륙하며 벽 쪽으로 0.15 m 밀림 → TT-D-ERG 를 켠 뒤 이륙한 자리로 되돌아감. 그다음
     2대 정면 바꾸기 ('자리 바꾸기' 단추 길): 목표를 같은 100 ms 안에 보냄, 둘 다 30 s 안 도착, 실제 중심 거리 >= 0.45 m,
     구역 안, 0.55 m/s 아래. 목표 거절: 벽 규칙 (0.55 m) 밖, 다른 드론 목표에서 0.7 m 안. 화면(지도·표)에 드론마다 색과 번호.
     '제자리로' 로 돌아옴. 모두 착륙, 경고 없음.
  B. 3대 돌려 바꾸기 ('돌아 바꾸기'): 드론 i → 드론 i+1 의 이륙한 자리. 셋 다 30 s 안, 중심 거리 >= 0.45 m, 구역 안.
  C. 가운데 가상 장애물 (--obstacle 0.3,0,0.3: 태그가 op 1 에서 지우므로 op 1 뒤에 다시 보냄) + 오른쪽 클릭 길로 하나 더
     (드론 위에는 안 놓임) + 2대 바꾸기: 장애물 여유 (중심 - R_o) >= R_a - 0.05, 30 s 안 도착, 중심 거리 >= 0.45 m. 지우기.
     날면서 놓은 장애물의 op 11 을 한 태그가 못 받으면 큰 경고 + 모두 멈춤.
  D. 킬 (모두, 스페이스 길): 경고음 중이면 아무도 시동하지 않음 (다시 이륙할 수 있음). 움직이는 중에는 모든 FC 가
     0.2 s 안에 LAND, 태그 그만(op 6), 착지, 경고 없음. D2: 5호기 FC 가 시동 거부 → 아무도 뜨지 않음 (3호기는 바닥에서
     시동 꺼짐). D3: 3호기가 오르는 중 Esc → 5호기는 뜨지 않음, 3호기는 날기 시작하면 멈춤, TT-D-ERG 안 켬.
  E. 날다가 3호기의 BLE 가 끊김: 다른 드론은 바로 멈춤 (op 4), 큰 경고 + 기록, 경고 중 목표 거절, 자동 착륙 안 함 (10 s),
     끊긴 드론은 FC 가 스스로 LAND. 중심 거리 >= 0.45 m.
  F. 두 대를 0.7 m 떨어뜨려 놓으면 '모두 이륙' 거절 (1.0 m 규칙, 까닭 기록, 시작 자리(op 1)·시동 없음). 벽에서 0.45 m
     안쪽이 아닌 자리 (x 1.40) 도 거절. 태그 번호가 k-1 이 아니거나 겹치면 거절. 지켜보기 오류 → 큰 경고, 나머지는 계속.
  G. 날다가 3호기의 TT-D-ERG 가 꺼짐 (태그가 그만둔 것처럼 op 13 a = 0 을 바로 보냄): 모든 드론 멈춤 (op 4), 큰 경고,
     스스로 다시 켜지 않음 (8 s), 목표 거절, 모두 떠 있음. 사람이 '경고 지움' → 'TT-D-ERG 다시 켜기 (모두)': 모두 끄고 새 c 로
     같이 다시 시작, '제자리로' 도착. 드론 기록의 '다시 켜는 길' 글은 n6_swarm 의 단추 (체크가 아님).
  U. '맞은편으로 (짝수)' (opposite_pairs, Swarm.scenario 를 가짜 드론으로): 육각형 (반지름 1.5 / 1.8) 짝 1↔6, 2↔3, 4↔5,
     목표 = 짝의 이륙한 자리, 12 cm 흔들림은 받음, 원 위에 마주 보지 않으면·비뚤어진 네모·가운데 드론·5대 (홀수) 는 거절
     (목표 안 보냄), 2대는 자리 바꾸기와 같음, '돌아 바꾸기' 그대로.
  H. 6대 (1~6호기) 육각형 반지름 HEX_R (1.5 m), 11-29 새 방 (--room 6x5 --origin 3,2.5, 앵커 1129): '맞은편으로' 다음
     '제자리로'. 90 s 안 도착, 실제 중심 거리 >= 0.5 m, 관 겹침 없음, 경고 없음. 숫자는 RESULT 에.
"""
__test__ = False  # 스크립트로 실행한다. pytest 가 test_* 함수를 모으지 않게 한다.

import asyncio
import math
import re
import sys
import tempfile
import time
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import n6_goto as g  # noqa: E402
import n6_swarm as s  # noqa: E402

TAG_SRC = s.TAG_SRC_V37
FENCE = (-1.2, 1.8, -1.2, 1.2)
PAIR, TRIO = [3, 5], [3, 5, 6]
FAILS = []
N_CHECKS = [0]


def check(ok, what):
    N_CHECKS[0] += 1
    print(("  ok   " if ok else "  FAIL ") + what, flush=True)
    if not ok:
        FAILS.append(what)


async def until(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        await asyncio.sleep(0.05)
    return cond()


def log_text(con):
    return Path(con.log_path).read_text(encoding="utf-8")


def tag_event_args(link, name):
    """태그 E 줄 name 의 (a, b) 들"""
    out = []
    for ln in link.tag_events:
        p = ln.split(",")
        if len(p) >= 5 and p[2] == name:
            out.append((int(p[3]), int(p[4])))
    return out


class Truth:
    """가짜 FC 의 실제 자리를 50 ms 마다: 드론 사이 가장 가까운 중심 거리, 구역 여유, 장애물 여유 (중심 - R_o), 최고 속도"""

    def __init__(self, sw, obstacles=(), fence=None):
        self.links = [m.link for m in sw.members]
        self.ks = [m.k for m in sw.members]
        self.fence = fence or FENCE
        self.obs = list(obstacles)
        self.min_center, self.pair = 9.0, None
        self.min_fence = 9.0
        self.obs_clear = [9.0] * len(self.obs)
        self.vmax = 0.0
        self.task = asyncio.get_running_loop().create_task(self._run())

    async def _run(self):
        while True:
            pts = [L.room_truth() for L in self.links]
            for i, (x, y) in enumerate(pts):
                L = self.links[i]
                fe = self.fence
                self.min_fence = min(self.min_fence, x - fe[0], fe[1] - x, y - fe[2], fe[3] - y)
                self.vmax = max(self.vmax, math.hypot(L.vn, L.ve))
                for j, (ox, oy, ro) in enumerate(self.obs):
                    self.obs_clear[j] = min(self.obs_clear[j], math.hypot(x - ox, y - oy) - ro)
                for k in range(i + 1, len(pts)):
                    d = math.hypot(x - pts[k][0], y - pts[k][1])
                    if d < self.min_center:
                        self.min_center, self.pair = d, (self.ks[i], self.ks[k])
            await asyncio.sleep(0.05)

    def stop(self):
        self.task.cancel()


async def make(log_dir, name, drones, starts=None, extra=(), ready=None):
    argv = ["--drones", ",".join(str(k) for k in drones), "--sim", "--log-dir", str(log_dir), "--tag-src", str(TAG_SRC),
            "--alt", "1.0", "--speed", "0.5"]
    if starts:
        argv.append("--sim-start=" + ";".join(f"{x:g},{y:g}" for x, y in starts))
    args = s.parse_args(argv + list(extra))
    con = s.SwarmConsole(Path(log_dir) / f"{name}.log")
    sw = await s.build_swarm(args, con, name)
    cond = ready or (lambda: not sw.takeoff_check())
    ok = await until(cond, 45)
    check(ok, f"연결, 태그 판 4 (TT-D-ERG), 앵커 셋, 바닥 자리 → 이륙 조건 OK (드론 {drones})"
              + ("" if ok else f": {sw.takeoff_check()}"))
    return sw, con, ok


def first_after(log, op, t):
    return next((e[1] for e in log if e[0] == op and e[1] >= t), None)


def push_room(link, dx, dy):
    """가짜 FC 의 실제 자리를 지도 좌표로 (dx, dy) 만큼 옮김 (바람에 밀린 것처럼: FC 추정도 같이 옮겨 감)"""
    dq = g.rot(-link.room_rot, dx, dy)
    dn, de = g.rot(link.yaw_fc0, *dq)
    link.n += dn
    link.e += de


async def fly_all(sw, con, push=None, push_out=None):
    """모두 이륙 → 모두 날고 TT-D-ERG 가 돎. 경고음 한 번, 1 s 간격 시동, 모두 시동된 뒤 1 s 간격 이륙, TT-D-ERG 는 모두 뜬 뒤
    같이 (같은 c). push = (드론 순번, m): 그 드론이 막 뜬 뒤 (0.05 m) 0.3 s 동안 +x (벽 쪽) 로 그만큼 밀림 (태그가 op 2 로 자리를
    잡기 전 = 이륙 밀림). push_out 에 밀린 뒤 이륙한 자리에서의 거리를 넣음"""
    n = len(sw.members)
    arm_t, lift_t = {}, {}

    async def watch():
        while True:
            for m in sw.members:
                if m.link.armed and m.k not in arm_t:
                    arm_t[m.k] = time.monotonic()
                if m.link.armed and -m.link.d > 0.03 and m.k not in lift_t:
                    lift_t[m.k] = time.monotonic()
            await asyncio.sleep(0.01)

    async def pusher(idx, dist):
        L = sw.members[idx].link
        while not (L.armed and -L.d > 0.05):
            await asyncio.sleep(0.005)
        for _ in range(15):
            push_room(L, dist / 15, 0.0)
            await asyncio.sleep(0.02)
        sp = sw.members[idx].ctl.takeoff_spot
        x, y = L.room_truth()
        if push_out is not None and sp is not None:
            push_out["off"] = math.hypot(x - sp[0], y - sp[1])
    w = asyncio.get_running_loop().create_task(watch())
    p = asyncio.get_running_loop().create_task(pusher(*push)) if push else None
    t0 = time.monotonic()
    n_log = len(log_text(con))
    beeps0 = log_text(con).count("모두 준비됨 → 경고음 한 번")
    ev0 = [len(m.link.tag_events) for m in sw.members]
    started = sw.takeoff_all(1.0)
    check(started, "'모두 이륙' 받음")
    ok = started and await until(lambda: all(m.ctl.flying and s.ttd_running(m.ctl) for m in sw.members), 50)
    w.cancel()
    if p is not None:
        p.cancel()
    check(ok, f"모두 날고 TT-D-ERG 가 돎 ({time.monotonic() - t0:.1f} s): "
              + ", ".join(f"드론 {m.k} {m.ctl._phase or '-'} {s.ttd_running(m.ctl)}" for m in sw.members))
    if not ok:
        return False
    ts = [arm_t.get(m.k) for m in sw.members]
    gaps = [round(b - a, 2) for a, b in zip(ts, ts[1:])] if all(ts) else None
    go = sw.gate.go_t if sw.gate is not None else None
    first = round(ts[0] - go, 2) if ts[0] and go else None
    check(gaps is not None and all(0.8 <= x <= 1.4 for x in gaps) and first is not None and 0.0 <= first <= 0.6,
          f"피~ 뒤 {first} s 에 첫 시동, 그 뒤 차례로 1 s 간격: {gaps}")
    # 검토 11-29: 둘째 드론이 시동을 못 해도 첫 드론이 혼자 뜨지 않게, 모든 시동이 확인된 뒤에 첫 이륙
    ls = [lift_t.get(m.k) for m in sw.members]
    lgaps = [round(b - a, 2) for a, b in zip(ls, ls[1:])] if all(ls) else None
    check(all(ls) and all(ts) and min(ls) > max(ts) and lgaps is not None and all(0.7 <= x <= 1.5 for x in lgaps),
          f"모두 시동된 뒤 첫 이륙 (마지막 시동 뒤 {round(min(ls) - max(ts), 2) if all(ls) and all(ts) else None} s), "
          f"그 뒤 1 s 간격 이륙: {lgaps}")
    text = log_text(con)[n_log:]
    nbr = [m.k for m in sw.members if "tg_goto_nbr" in m.link.tag_event_names()]
    back = [m.k for m in sw.members if f"드론 {m.k}: TT-D-ERG 를 켰음 → 이륙한 자리" in text]
    check("이륙한 자리로(op 3)을 거부" not in text and "옆 드론이 날고 있어 지금은 곧장 못 감" in text
          and back == [m.k for m in sw.members[1:]] and all(m.ctl._return_spot is None for m in sw.members),
          f"둘째 드론부터의 '이륙한 자리로' 거절 (태그 까닭 13, 이웃 {nbr}) 은 ⚠ 없이 한 줄, TT-D-ERG 를 같이 켠 뒤 그 자리로: {back}")
    tunes = [m.link.tunes for m in sw.members]
    text = log_text(con)
    check(all(t == 4 for t in tunes) and text.count("모두 준비됨 → 경고음 한 번") == beeps0 + 1,
          f"경고음은 한 번: FC 부저 명령 드론마다 4번 (삐 삐 삐 피~) {tunes}")
    # TT-D-ERG 는 모두 떠서 이륙한 자리(op 3)에 선 뒤에 같이: 섞어 날지 않음
    t3 = [first_after(m.link.tg_op_log, g.TG_GOTO, first_after(m.link.tg_op_log, g.TG_START, t0) or t0)
          for m in sw.members]
    t13 = [first_after(m.link.tg_op_log, g.TG_TTD, t0) for m in sw.members]
    check(all(t3) and all(t13) and min(t13) > max(t3) and max(t13) - min(t13) <= 0.1,
          f"op 13 은 모든 드론이 이륙한 자리(op 3)에 선 뒤 같은 100 ms 안에: 마지막 op 3 뒤 "
          f"{[round(t - max(t3), 2) for t in t13] if all(t3) and all(t13) else None} s")
    sent = [m.ctl.ttd_sent for m in sw.members]
    want = [(n - 1, sw.ttd_c, sum(1 << o.tag for o in sw.members if o is not m)) for m in sw.members]
    check(sent == want, f"op 13: b = {n - 1}, 같은 c, d = 다른 드론 태그 비트: {sent}")
    on = [tag_event_args(m.link, "ttd_on")[-1:] for m in sw.members]
    st = [[a for a in tag_event_args(m.link, "ttd_start")][-1:] for m in sw.members]
    check(all(o and o[0] == (n - 1, sw.ttd_c) for o in on) and all(x and x[0][0] == sw.ttd_c and x[0][1] >= n - 1 for x in st),
          f"모든 태그가 프레임 c = {sw.ttd_c} 에 시작 (E ttd_on {on}, ttd_start {st})")
    late = [tag_event_args(m.link, "ttd_late") for m in sw.members]
    check(not any(late) and not any("ttd_wait_timeout" in ln for m, k in zip(sw.members, ev0)
                                    for ln in m.link.tag_events[k:]), f"늦은 시작·기다림 끝 없음 {late}")
    ok = await until(lambda: all(m.ctl.ttd is not None and m.ctl.ttd.tubes >= n - 1 for m in sw.members), 6)
    check(ok, f"드론마다 이웃 관 {n - 1}개 이상을 1 s 안에 받음 (UWB 무선, 조각 1): "
              f"{[m.ctl.ttd.tubes if m.ctl.ttd else None for m in sw.members]}, 관 방송 {dict(sw.radio.tube_tx)}")
    ok = await until(lambda: all(abs(-m.link.d - 1.0) < 0.06 for m in sw.members), 10)
    check(ok, f"모두 1.0 m: {[round(-m.link.d, 2) for m in sw.members]}")
    spots = [m.ctl.takeoff_spot for m in sw.members]
    errs = [math.hypot(p[0] - st_[0], p[1] - st_[1]) if p else 9.0 for p, st_ in zip(spots, sw.a.sim_starts)]
    check(max(errs) < 0.10, f"이륙한 자리 = 놓은 자리 (UWB, 10 cm 안): {[f'{e:.3f}' for e in errs]}")
    return True


def goto_times(sw, t_cmd):
    """t_cmd 뒤 드론마다 처음 보낸 목표(op 3)의 때"""
    out = []
    for m in sw.members:
        ts = [e[1] for e in m.link.tg_op_log if e[0] == g.TG_GOTO and e[1] >= t_cmd and e[4] == 0]
        out.append(ts[0] if ts else None)
    return out


async def arrive(sw, goals, timeout):
    """드론마다 도착 (태그 표시 + 목표가 그것 + 실제 자리 15 cm 안) 한 때 (목표 보낸 뒤 s)"""
    t0 = time.monotonic()
    done = {}
    while time.monotonic() - t0 < timeout and len(done) < len(goals):
        for m, gl in zip(sw.members, goals):
            if m.k in done:
                continue
            x, y = m.link.room_truth()
            if (m.ctl.arrived and math.hypot(m.ctl.target[0] - gl[0], m.ctl.target[1] - gl[1]) < 0.01
                    and math.hypot(x - gl[0], y - gl[1]) < 0.15):
                done[m.k] = round(time.monotonic() - t0, 1)
        await asyncio.sleep(0.05)
    return done


async def run_scene(sw, kind, goals, label, truth, timeout=30, min_center=0.45):
    t_cmd = time.monotonic()
    check(sw.scenario(kind), f"'{s.SCENARIO_NAME[kind]}' 단추 길 (Swarm.scenario) 받음")
    await asyncio.sleep(0.6)
    ts = goto_times(sw, t_cmd)
    spread = (max(ts) - min(ts)) if all(t is not None for t in ts) else None
    check(spread is not None and spread <= 0.1,
          f"목표(op 3)를 모든 드론에 같은 100 ms 안에 보냄: 차이 {None if spread is None else round(1000 * spread)} ms")
    done = await arrive(sw, goals, timeout)
    check(len(done) == len(goals),
          f"{label}: 모두 {timeout:g} s 안 도착 {done} (목표 {[(round(a, 2), round(b, 2)) for a, b in goals]})")
    check(truth.min_center >= min_center,
          f"{label}: 실제 중심 거리 가장 가까움 {truth.min_center:.3f} m (드론 {truth.pair}) >= {min_center:g}")
    check(truth.min_fence > 0.0, f"{label}: 구역 안 (중심의 구역 여유 가장 작음 {truth.min_fence:.3f} m)")
    return done


async def land(sw, con):
    sw.land_all()
    ok = await until(lambda: all(not m.link.armed for m in sw.members), 35)
    check(ok, f"모두 착륙 (op 5), 시동 꺼짐: {[m.link.armed for m in sw.members]}")
    check(await until(lambda: "=== 모든 드론 착지" in log_text(con), 5), "기록: === 모든 드론 착지 ===")


def gui_check(sw, con):
    try:
        import tkinter as tk
        root = tk.Tk()
        root.withdraw()
        app = s.SwarmApp(root, sw, asyncio.get_running_loop(), sw.a, con)
    except Exception as e:  # noqa: BLE001  (화면이 없는 곳)
        print(f"     (화면을 못 만듦: {e!r} — 건너뜀)")
        return
    try:
        app.draw_dynamic()
        app._update_status()
        cv = app.cv
        good = []
        for m in sw.members:
            items = cv.find_withtag(f"d{m.k}")
            cols = {cv.itemcget(i, "outline") for i in items if cv.type(i) == "oval"}
            texts = {cv.itemcget(i, "text") for i in items if cv.type(i) == "text"}
            good.append(m.color in cols and str(m.k) in texts)
        check(all(good), f"지도: 드론마다 자기 색 원 + 번호 + 목표 ({good})")
        rows = [app.rows[i][0][6].get() for i in range(len(sw.members))]
        check(all(r.startswith(("피하며 감", "도착")) for r in rows) and app.gap_var.get().startswith("가장 가까운 두 대: 드론"),
              f"표: TT-D-ERG 상태 {rows}, {app.gap_var.get()}")
    finally:
        root.destroy()


async def scenario_a(log_dir):
    print("A. 2대 (3호기 태그 2, 5호기 태그 4) 정면 바꾸기 (-0.6, 0) <-> (1.2, 0)", flush=True)
    sw, con, ok = await make(log_dir, "swap2", PAIR)
    try:
        # 둘째 드론 (5호기, 벽에서 0.6 m) 이 이륙하며 벽 쪽으로 0.15 m 밀림: 곧장 되돌아가지 못하지만 (까닭 13) TT-D-ERG 는
        # 켜지고 (지금 자리가 벽에서 0.30 m 넘게), 켠 뒤 이륙한 자리로 되돌아감 (검토 11-29: 밀린 채 남았음)
        pushed = {}
        if not ok or not await fly_all(sw, con, push=(1, 0.15), push_out=pushed):
            return
        m5 = sw.members[1]
        home5 = sw._clamp(m5, m5.ctl.takeoff_spot)
        ok = await until(lambda: math.hypot(m5.link.room_truth()[0] - home5[0], m5.link.room_truth()[1] - home5[1]) < 0.08
                         and m5.ctl.arrived, 12)
        x5, y5 = m5.link.room_truth()
        check(ok and pushed.get("off", 0.0) > 0.10,
              f"드론 {m5.k}: 이륙하며 {pushed.get('off', float('nan')):.2f} m 밀림 → TT-D-ERG 를 켠 뒤 이륙한 자리 "
              f"({home5[0]:+.2f}, {home5[1]:+.2f}) 로 되돌아감 (실제 ({x5:+.3f}, {y5:+.3f}))")
        truth = Truth(sw)
        sp = [m.ctl.takeoff_spot for m in sw.members]
        # 목표 규칙: 벽에서 0.55 m (x 1.25 까지), 다른 드론의 목표에서 0.7 m
        n_goto = [sum(1 for e in m.link.tg_op_log if e[0] == g.TG_GOTO) for m in sw.members]
        check(not sw.goal(0, 1.40, 0.0) and "벽에서 0.55 m 안쪽이 아님" in log_text(con), "x 1.40 목표 거절 (벽 규칙 0.55 m)")
        o = sw.members[1].ctl.target
        check(not sw.goal(0, o[0] - 0.6, o[1]) and "0.7 m 넘게 떨어져야" in log_text(con),
              f"다른 드론 목표에서 0.6 m 인 목표 거절 (0.7 m 규칙)")
        check(n_goto == [sum(1 for e in m.link.tg_op_log if e[0] == g.TG_GOTO) for m in sw.members],
              "거절한 목표는 태그에 보내지 않음")
        goals = [sw._clamp(sw.members[0], sp[1]), sw._clamp(sw.members[1], sp[0])]
        await run_scene(sw, "swap", goals, "자리 바꾸기", truth)
        check(truth.vmax <= 0.55, f"실제 최고 속도 {truth.vmax:.2f} m/s <= 0.55")
        gui_check(sw, con)
        await run_scene(sw, "home", [sw._clamp(m, p) for m, p in zip(sw.members, sp)], "제자리로", truth)
        truth.stop()
        check(not sw.alarm and "⚠⚠⚠" not in log_text(con), "경고 없음")
        await land(sw, con)
    finally:
        await sw.shutdown()


async def scenario_b(log_dir):
    print("B. 3대 (3, 5, 6호기) 돌려 바꾸기 (세모)", flush=True)
    sw, con, ok = await make(log_dir, "cycle3", TRIO)
    try:
        if not ok or not await fly_all(sw, con):
            return
        truth = Truth(sw)
        sp = [m.ctl.takeoff_spot for m in sw.members]
        goals = [sw._clamp(m, sp[(i + 1) % 3]) for i, m in enumerate(sw.members)]
        check(not sw.scenario("swap"), "'자리 바꾸기 (2대)' 는 3대일 때 거절")
        await run_scene(sw, "cycle", goals, "돌아 바꾸기", truth)
        truth.stop()
        check(not sw.alarm, "경고 없음")
        await land(sw, con)
    finally:
        await sw.shutdown()


async def scenario_c(log_dir):
    print("C. 가운데 가상 장애물 (--obstacle 0.3,0,0.3) + 오른쪽 클릭 하나 더 + 2대 바꾸기", flush=True)
    sw, con, ok = await make(log_dir, "obs2", PAIR, extra=["--obstacle=0.3,0,0.3"])
    try:
        if not ok or not await fly_all(sw, con):
            return
        order = []
        for m in sw.members:
            names = m.link.tag_event_names()
            home = max(i for i, nm in enumerate(names) if nm == "tg_home")
            order.append("ttd_obs" in names[home:] and "ttd_obs_clear" in names[home:])
        check(all(order), f"장애물을 시작 자리(op 1) 뒤에 다시 보냄 (지우고 넣음, 태그 E 줄 tg_home 뒤 ttd_obs_clear·ttd_obs) {order}")
        ok = await until(lambda: all(m.ctl.ttd is not None and m.ctl.ttd.n_obs == 1 for m in sw.members), 6)
        check(ok, f"모든 태그에 장애물 1개 (TTD 상태 {[m.ctl.ttd.n_obs if m.ctl.ttd else None for m in sw.members]})")
        sp = [m.ctl.takeoff_spot for m in sw.members]
        check(not sw.add_obstacle(sp[0][0] + 0.1, sp[0][1], 0.3), "드론 위에는 장애물을 안 놓음")
        extra = (1.4, 0.8, 0.1)                      # 길에서 먼 곳 (가운데 장애물 옆 틈을 막지 않게)
        check(sw.add_obstacle(*extra), f"오른쪽 클릭 길 (Swarm.add_obstacle): 장애물 하나 더 {extra}")
        ok = await until(lambda: all(m.ctl.ttd is not None and m.ctl.ttd.n_obs == 2 for m in sw.members), 6)
        check(ok and all(m.ctl.obstacles == [(0.3, 0.0, 0.3), extra] for m in sw.members),
              f"모든 태그가 장애물 둘을 받음 (op 11, TTD 상태의 장애물 수 {[m.ctl.ttd.n_obs if m.ctl.ttd else None for m in sw.members]})")
        truth = Truth(sw, obstacles=[(0.3, 0.0, 0.3), extra])
        goals = [sw._clamp(sw.members[0], sp[1]), sw._clamp(sw.members[1], sp[0])]
        await run_scene(sw, "swap", goals, "장애물 + 자리 바꾸기", truth)
        check(min(truth.obs_clear) >= g.TTD_R_A - 0.05,
              f"장애물 여유 (중심 - R_o) 가장 작음 {[round(c, 3) for c in truth.obs_clear]} m >= R_a - 0.05 = {g.TTD_R_A - 0.05:.2f}")
        truth.stop()
        sw.clear_obstacles()
        ok = await until(lambda: all(m.ctl.ttd is not None and m.ctl.ttd.n_obs == 0 for m in sw.members), 6)
        check(ok, "Shift+오른쪽 길: 모든 태그에서 장애물 지움")
        # 검토 11-29: 날면서 놓은 장애물의 op 11 을 한 태그가 못 받으면 그 드론만 모른 채 곧장 지나갔다 (경고 없음)
        b = sw.members[1]
        real = b.ctl._tag_op

        async def lose11(op, *params, **kw):
            if op == g.TG_OBSTACLE:
                return None                          # 답이 8번 다 빠진 것처럼
            return await real(op, *params, **kw)
        b.ctl._tag_op = lose11
        t_add = time.monotonic()
        try:
            check(sw.add_obstacle(-0.8, 0.8, 0.1), "날면서 장애물 하나 더 (-0.8, 0.8, 0.1) — 드론 5 의 태그는 op 11 을 못 받음")
            ok = await until(lambda: bool(sw.alarm), 3)
        finally:
            del b.ctl._tag_op
        holds = [[round(e[1] - t_add, 2) for e in m.link.tg_op_log if e[0] == g.TG_HOLD and e[1] >= t_add]
                 for m in sw.members]
        check(ok and "op 11" in sw.alarm and f"드론 {b.k}" in sw.alarm and "모든 드론" in sw.alarm
              and all(h for h in holds), f"op 11 을 한 태그가 못 받으면 큰 경고 + 모두 멈춤 (op 4 {holds}): {sw.alarm}")
        sw.clear_alarm()
        await land(sw, con)
    finally:
        await sw.shutdown()


async def scenario_d(log_dir):
    print("D. 킬 (모두): 경고음 중이면 아무도 시동하지 않음, 움직이는 중이면 0.2 s 안에 모든 FC 가 LAND", flush=True)
    sw, con, ok = await make(log_dir, "kill2", PAIR)
    try:
        if not ok:
            return
        check(sw.takeoff_all(1.0), "'모두 이륙' 받음 (경고음 중에 킬 할 것)")
        ok = await until(lambda: sw.gate is not None and len(sw.gate.ready) == 2, 20)
        await asyncio.sleep(1.2)                     # 삐 · 삐 사이
        check(ok and sw.gate.go_t is None, "모두 준비됨, 경고음 중")
        sw.kill_all()
        await asyncio.sleep(4.0)
        check(not any(m.link.armed for m in sw.members) and not any(s.task_running(m.ctl) for m in sw.members)
              and all(m.link.tunes < 4 for m in sw.members),
              f"경고음 중 킬: 아무도 시동하지 않음, 이륙 순서 끝남 (FC 부저 {[m.link.tunes for m in sw.members]}번)")
        check(await until(lambda: not sw.group() and not sw.takeoff_check(), 15), "다시 '모두 이륙' 할 수 있음")
        for m in sw.members:
            m.link.tunes = 0
        if not await fly_all(sw, con):
            return
        sw.scenario("swap")
        await until(lambda: all(math.hypot(m.link.vn, m.link.ve) > 0.2 for m in sw.members), 4)
        t_kill = time.monotonic()
        land_t = {}

        async def watch():
            while len(land_t) < len(sw.members):
                for m in sw.members:
                    if m.link.mode == g.MODE_LAND and m.k not in land_t:
                        land_t[m.k] = time.monotonic() - t_kill
                await asyncio.sleep(0.002)
        w = asyncio.get_running_loop().create_task(watch())
        sw.kill_all()
        await until(lambda: len(land_t) == len(sw.members), 1.0)
        w.cancel()
        check(len(land_t) == len(sw.members) and max(land_t.values()) <= 0.2,
              f"모든 FC 가 LAND: 킬 뒤 {[round(v, 3) for v in land_t.values()]} s (0.2 s 안)")
        await asyncio.sleep(1.0)
        check(all(g.TG_STOP in m.link.tg_ops for m in sw.members), "모든 태그에 그만 (op 6)")
        ok = await until(lambda: all(not m.link.armed for m in sw.members), 15)
        check(ok, "모두 착지, 시동 꺼짐")
        check(not sw.alarm, "킬은 사람이 누른 것: 경고 없음")
        await scenario_d_arm_and_esc(sw, con)
    finally:
        await sw.shutdown()


async def scenario_d_arm_and_esc(sw, con):
    """D2: 둘째 드론의 시동 거부 → 아무도 뜨지 않음. D3: 첫 드론이 오르는 중 Esc → 둘째는 뜨지 않음, 첫 드론은 멈춤, TT-D-ERG 안 켬"""
    a, b = sw.members
    hmax, armed_seen = {}, set()

    async def watch():
        while True:
            for m in sw.members:
                hmax[m.k] = max(hmax.get(m.k, 0.0), -m.link.d)
                if m.link.armed:
                    armed_seen.add(m.k)
            await asyncio.sleep(0.01)
    # 검토 11-29: 둘째 드론이 시동을 못 하면 (처음 켠 뒤 Gyros inconsistent 등) 첫 드론만 떠 있었다
    print("D2. 둘째 드론 (5호기) 의 시동 거부: 아무도 뜨지 않음 (시동한 3호기는 바닥에서 LAND = 시동 끔)", flush=True)
    check(await until(lambda: not sw.group() and not sw.takeoff_check(), 20), f"다시 '모두 이륙' 할 수 있음 {sw.takeoff_check()}")
    orig = b.link._from_gcs

    def deny_arm(msg):
        if (msg.get_type() == "COMMAND_LONG" and msg.command == g.mavlink2.MAV_CMD_COMPONENT_ARM_DISARM
                and msg.param1 == 1):
            b.link._ack(msg.command, False)
            return
        orig(msg)
    b.link._from_gcs = deny_arm
    n_log = len(log_text(con))
    n13 = [m.link.tg_ops.count(g.TG_TTD) for m in sw.members]
    w = asyncio.get_running_loop().create_task(watch())
    try:
        check(sw.takeoff_all(1.0), "'모두 이륙' 받음 (5호기 FC 는 시동을 거부함)")
        ok = await until(lambda: sw.gate is not None and bool(sw.gate.failed) and not any(m.link.armed for m in sw.members)
                         and not any(s.task_running(m.ctl) for m in sw.members), 25)
    finally:
        w.cancel()
        del b.link._from_gcs
    text = log_text(con)[n_log:]
    check(ok and a.k in armed_seen and b.k not in armed_seen and max(hmax.values()) < 0.05 and "시동 거부" in text
          and "모두 이륙 그만" in text and n13 == [m.link.tg_ops.count(g.TG_TTD) for m in sw.members],
          f"시동 거부: 3호기는 시동했지만 뜨지 않고 시동 꺼짐, 5호기 시동 없음, 가장 높이 {max(hmax.values()):.2f} m, "
          f"TT-D-ERG 안 켬 (시동 본 드론 {sorted(armed_seen)})")
    sw.clear_alarm()
    # 검토 11-29: 이륙 중 Esc 가 '날고 있는 드론 없음' 만 쓰고, 나머지는 그대로 시동·이륙, TT-D-ERG 도 켰다
    print("D3. 3호기가 오르는 중 Esc (모두 멈춤): 5호기는 뜨지 않음, 3호기는 날기 시작하면 멈춤, TT-D-ERG 안 켬", flush=True)
    check(await until(lambda: not sw.group() and not sw.takeoff_check(), 20), f"다시 '모두 이륙' 할 수 있음 {sw.takeoff_check()}")
    hmax.clear()
    armed_seen.clear()
    n_log = len(log_text(con))
    n13 = [m.link.tg_ops.count(g.TG_TTD) for m in sw.members]
    w = asyncio.get_running_loop().create_task(watch())
    try:
        check(sw.takeoff_all(1.0), "'모두 이륙' 받음 (오르는 중에 Esc 할 것)")
        ok = await until(lambda: -a.link.d > 0.2, 30)
        t_esc = time.monotonic()
        sw.hold_all()
        ok2 = await until(lambda: a.ctl.flying, 10)
        await asyncio.sleep(4.0)
    finally:
        w.cancel()
    text = log_text(con)[n_log:]
    holds = [round(e[1] - t_esc, 2) for e in a.link.tg_op_log if e[0] == g.TG_HOLD and e[1] >= t_esc]
    sp = math.hypot(a.link.vn, a.link.ve)
    check(ok and ok2 and hmax.get(b.k, 0.0) < 0.05 and not b.link.armed and bool(holds) and sp < 0.1
          and n13 == [m.link.tg_ops.count(g.TG_TTD) for m in sw.members] and sw.ttd_task is None
          and "모두 이륙 그만: 모두 멈춤" in text and ("오르는 중인 드론 [3]" in text or "드론 [3] 그 자리 멈춤" in text)
          and not sw.alarm,
          f"Esc: 5호기 뜨지 않음 (가장 높이 {hmax.get(b.k, 0.0):.2f} m, 시동 {b.link.armed}), 3호기는 날기 시작하면 멈춤 "
          f"(op 4 {holds} s, 속도 {sp:.2f} m/s), TT-D-ERG 안 켬, 경고 없음 {sw.alarm!r}")
    sw.land_all()
    check(await until(lambda: all(not m.link.armed for m in sw.members), 30), "'모두 착륙' 으로 3호기 착륙, 시동 꺼짐")


async def scenario_e(log_dir):
    print("E. 날다가 3호기의 BLE 가 끊김 → 다른 드론은 멈춤, 경고, 자동 착륙 안 함", flush=True)
    sw, con, ok = await make(log_dir, "drop2", PAIR)
    try:
        if not ok or not await fly_all(sw, con):
            return
        truth = Truth(sw)
        a, b = sw.members
        sw.scenario("swap")
        await asyncio.sleep(2.5)
        t_drop = time.monotonic()
        a.link.drop()
        ok = await until(lambda: bool(sw.alarm), 1.5)
        check(ok and f"드론 {a.k}" in sw.alarm, f"큰 경고 ({time.monotonic() - t_drop:.2f} s): {sw.alarm}")
        holds = [e[1] - t_drop for e in b.link.tg_op_log if e[0] == g.TG_HOLD and e[1] >= t_drop]
        check(bool(holds) and holds[0] <= 1.5, f"드론 {b.k} 에 멈춤 (op 4): 끊긴 뒤 {round(holds[0], 2) if holds else None} s")
        text = log_text(con)
        check(f"⚠⚠⚠ ⚠ 드론 {a.k}" in text and f"드론 {b.k}: 그 자리 멈춤 (op 4)" in text, "기록에 경고와 멈춤")
        check(not sw.goal(1, 0.3, 0.4) and "경고가 떠 있음" in log_text(con), "경고 중 목표 거절")
        ok = await until(lambda: a.link.mode == g.MODE_LAND, 6)
        check(ok and time.monotonic() - t_drop >= 2.5, f"끊긴 드론 {a.k} 은 FC 가 스스로 LAND (GCS 페일세이프, "
                                                       f"{time.monotonic() - t_drop:.1f} s)")
        await asyncio.sleep(max(0.0, t_drop + 10.0 - time.monotonic()))
        sp = math.hypot(b.link.vn, b.link.ve)
        check(b.link.armed and b.link.mode == g.MODE_GUIDED and b.ctl.flying and sp < 0.1,
              f"드론 {b.k} 는 10 s 뒤에도 떠서 멈춰 있음 (자동 착륙 안 함): 시동 {b.link.armed}, "
              f"{g.mode_name(b.link.mode)}, 속도 {sp:.2f} m/s, 높이 {-b.link.d:.2f} m")
        check(await until(lambda: not a.link.armed, 10), f"드론 {a.k} 착지, 시동 꺼짐")
        truth.stop()
        check(truth.min_center >= 0.45, f"실제 중심 거리 가장 가까움 {truth.min_center:.3f} m >= 0.45")
        sw.clear_alarm()
        sw.land_all()
        check(await until(lambda: not b.link.armed, 30), f"'모두 착륙' 으로 드론 {b.k} 착륙")
    finally:
        await sw.shutdown()


async def scenario_f(log_dir):
    print("F. 두 대를 0.7 m 떨어뜨려 놓음 → '모두 이륙' 거절 (1.0 m 규칙). 벽에서 0.45 m 안쪽이 아닌 자리도 거절. "
          "태그 번호 확인, 지켜보기 오류", flush=True)
    # 검토 11-29: 바닥 자리끼리 0.6 → 1.0 m (목표 규칙 0.7 m + 이륙 밀림 2 x 0.15 m), 벽에서 0.30 → 0.45 m (op 13 규칙 0.30 m +
    # 이륙 밀림 0.15 m: 둘째 드론부터는 곧장 되돌아가지 못함). x 1.40 (벽에서 0.40 m) 은 예전 규칙으로는 받았던 자리
    for name, starts, pat, what in (
            ("close2", [(0.0, 0.0), (0.7, 0.0)], r"드론 3 과 5 가 (\d\.\d\d) m 떨어짐 — 1 m 넘게",
             "드론 3 과 5 가 0.7 m 떨어짐 — 1 m 넘게"),
            ("wall2", [(-0.6, 0.0), (1.40, 0.0)], r"드론 5: 바닥 자리 \(x \+(1\.\d\d), y [-+]0\.\d\d\) 가 벽에서 0\.45 m 안쪽이 아님",
             "드론 5 바닥 자리 x 1.40 (벽에서 0.40 m) — 0.45 m 안쪽이 아님")):
        holder = {}

        def only_one():
            why = holder["sw"].takeoff_check() if "sw" in holder else ["?"]
            return len(why) == 1 and re.search(pat, why[0]) is not None
        args = s.parse_args(["--drones", "3,5", "--sim", "--log-dir", str(log_dir), "--tag-src", str(TAG_SRC),
                             "--sim-start=" + ";".join(f"{x:g},{y:g}" for x, y in starts)])
        con = s.SwarmConsole(Path(log_dir) / f"{name}.log")
        sw = await s.build_swarm(args, con, name)
        holder["sw"] = sw
        try:
            ok = await until(only_one, 45)
            check(ok, f"{name}: 다른 조건은 다 되고 하나만 걸림: {sw.takeoff_check()}")
            ops0 = [len(m.link.tg_ops) for m in sw.members]
            check(not sw.takeoff_all(1.0), f"{name}: '모두 이륙' 거절")
            await asyncio.sleep(2.0)
            text = log_text(con)
            found = re.search(pat, text)
            check("모두 이륙 못 함" in text and found is not None, f"{name}: 기록 '{what}' ({found.group(0) if found else '?'})")
            new_ops = [m.link.tg_ops[n:] for m, n in zip(sw.members, ops0)]
            check(all(g.TG_HOME not in o for o in new_ops) and not any(m.link.armed for m in sw.members)
                  and not any(s.task_running(m.ctl) for m in sw.members),
                  f"{name}: 시작 자리(op 1)·시동·이륙 순서 없음 (보낸 op {new_ops})")
            if name == "close2":
                await f_tag_id_and_watch_error(sw, con)
        finally:
            await sw.shutdown()


async def f_tag_id_and_watch_error(sw, con):
    """검토 11-29: 태그 번호가 k-1 이 아닌 / 겹치는 보드는 '모두 이륙' 거절. 지켜보기 한 부분의 오류는 다른 부분을 막지 않고 큰 경고"""
    a, b = sw.members
    old = b.ctl.tag_id
    b.ctl.tag_id = a.tag                              # 5호기에 3호기와 같은 번호 (2) 의 태그가 올라감
    why = sw.takeoff_check()
    b.ctl.tag_id = old
    check(any(f"드론 {b.k}: 태그 번호 {a.tag} — {b.tag} 이어야" in w for w in why)
          and any(f"태그 번호가 같음 ({a.tag})" in w for w in why),
          f"태그 번호가 k-1 이 아니거나 겹치면 거절: {[w for w in why if '태그 번호' in w]}")
    n_log = len(log_text(con))
    last = [m.last_uwb_t for m in sw.members]

    def boom(_now):
        raise ZeroDivisionError("시험")
    sw._watch_distance = boom
    try:
        await asyncio.sleep(2.5)
    finally:
        del sw._watch_distance
    text = log_text(con)[n_log:]
    check(sw.alarm.startswith("⚠ 지켜보기 오류") and "지켜보기 오류 (드론 사이 거리: ZeroDivisionError" in text
          and all(m.last_uwb_t != t for m, t in zip(sw.members, last)),
          f"지켜보기 한 부분 오류 → 큰 경고 + 기록, 드론마다의 지켜보기는 계속 (UWB 받음): {sw.alarm[:40]}")
    sw.clear_alarm()
    await asyncio.sleep(0.5)
    check(not sw.alarm, "오류가 그치면 '경고 지움' 뒤 다시 뜨지 않음")


async def scenario_g(log_dir):
    print("G. 날다가 3호기의 TT-D-ERG 가 꺼짐 → 모든 드론 멈춤, 경고, 다시 켜지 않음", flush=True)
    sw, con, ok = await make(log_dir, "ttdoff2", PAIR)
    try:
        if not ok or not await fly_all(sw, con):
            return
        truth = Truth(sw)
        a, b = sw.members
        sw.scenario("swap")
        await asyncio.sleep(2.0)
        n13 = [sum(1 for e in m.link.tg_op_log if e[0] == g.TG_TTD) for m in sw.members]
        t_off = time.monotonic()
        n_log = len(log_text(con))
        res = await a.ctl.tag_command(g.CMD_TGOTO, g.TG_TTD, 0.0)    # 태그가 스스로 그만둔 것처럼 (노트북 Swarm 을 거치지 않음)
        check(res == g.ACCEPTED, "3호기 태그의 TT-D-ERG 끔 (op 13 a = 0, 시험용으로 바로)")
        ok = await until(lambda: bool(sw.alarm), 2.0)
        check(ok and f"드론 {a.k}" in sw.alarm and "TT-D-ERG 가 꺼짐" in sw.alarm and "모든 드론" in sw.alarm,
              f"큰 경고 ({time.monotonic() - t_off:.2f} s): {sw.alarm}")
        # 검토 11-29: n6_goto 의 글이 n6_swarm 에 없는 'TT-D-ERG 로 피하기' 체크를 다시 하라고 했다
        ok = await until(lambda: "태그가 날면서 TT-D-ERG 를 껐음" in log_text(con)[n_log:], 3.0)
        new = log_text(con)[n_log:]
        check(ok and "'경고 지움' 뒤 'TT-D-ERG 다시 켜기 (모두)'" in new and "다시 체크" not in new,
              "드론 기록의 '다시 켜는 길' 은 n6_swarm 의 단추 ('경고 지움' 뒤 'TT-D-ERG 다시 켜기 (모두)'), 체크가 아님")
        holds = [[round(e[1] - t_off, 2) for e in m.link.tg_op_log if e[0] == g.TG_HOLD and e[1] >= t_off]
                 for m in sw.members]
        check(all(h and h[0] <= 2.0 for h in holds), f"모든 드론에 멈춤 (op 4): {holds} s")
        check(not sw.goal(1, 0.3, 0.4) and not sw.scenario("home"), "경고 중 목표·장면 거절")
        await asyncio.sleep(8.0)
        n13b = [sum(1 for e in m.link.tg_op_log if e[0] == g.TG_TTD) for m in sw.members]
        check(n13b == [n13[0] + 1, n13[1]] and not s.ttd_running(a.ctl),
              f"TT-D-ERG 를 다시 켜지 않음 (op 13 수 {n13} → {n13b}, 3호기 TT-D-ERG 꺼진 채)")
        sp = [math.hypot(m.link.vn, m.link.ve) for m in sw.members]
        check(all(m.link.armed and m.link.mode == g.MODE_GUIDED and m.ctl.flying for m in sw.members) and max(sp) < 0.1,
              f"8 s 뒤 모두 떠서 멈춰 있음 (자동 착륙 안 함): 속도 {[round(v, 2) for v in sp]} m/s")
        check(not sw.ttd_restart(), "경고를 지우기 전에는 'TT-D-ERG 다시 켜기' 거절")
        sw.clear_alarm()
        c0 = sw.ttd_c
        check(sw.ttd_restart(), "'경고 지움' 뒤 'TT-D-ERG 다시 켜기 (모두)' 받음 (사람이 누름)")
        ok = await until(lambda: all(s.ttd_running(m.ctl) for m in sw.members), 15)
        st = [tag_event_args(m.link, "ttd_start")[-1:] for m in sw.members]
        check(ok and sw.ttd_c != c0 and all(x and x[0][0] == sw.ttd_c for x in st) and not sw.alarm,
              f"모두 끄고 새 프레임 c = {sw.ttd_c} (전 {c0}) 에 같이 다시 시작 (ttd_start {st}), 경고 없음")
        sp = [m.ctl.takeoff_spot for m in sw.members]
        done = await run_scene(sw, "home", [sw._clamp(m, p) for m, p in zip(sw.members, sp)], "다시 켠 뒤 제자리로", truth)
        truth.stop()
        check(truth.min_center >= 0.45, f"실제 중심 거리 가장 가까움 {truth.min_center:.3f} m >= 0.45")
        await land(sw, con)
    finally:
        await sw.shutdown()


# ---------------- 맞은편으로 (6대 육각형, 11-29 새 방) ----------------
SIX = [1, 2, 3, 4, 5, 6]
ROOM6 = ["--room", "6x5", "--origin", "3,2.5"]          # 11-29 새 방: x -2.5 ~ 2.5, y -3 ~ 3
# 실험\10_새방_6대\앵커좌표_1129.csv 와 같은 값 (시험이 그 폴더에 기대지 않게 여기 적음)
ANCHORS_1129 = (("A1", 2.225, -4.754, 2.45), ("A2", -0.624, 4.985, 2.48), ("A3", -4.083, -0.607, 2.50))
# 11-29 놓을 자리 (A 가운데 육각형, 모두 +x 를 봄): 드론 k 의 각도 (+x 에서 +y 쪽으로).
# 자리 1 (0,-r) 3호기 | 2 (+,-) 1호기 | 3 (+,+) 5호기 | 4 (0,+r) 2호기 | 5 (-,+) 6호기 | 6 (-,-) 4호기
HEX_DEG = {1: -30.0, 2: 90.0, 3: -90.0, 4: -150.0, 5: 30.0, 6: 150.0}
HEX_PAIRS = {1: 6, 6: 1, 2: 3, 3: 2, 4: 5, 5: 4}        # 맞은편 (자리 1<->4, 2<->5, 3<->6)
HEX_R = 1.5                                              # 육각형 반지름 m (시험 H)
RESULT = {}                                              # 시험 H 의 숫자 (밖에서 부를 때)


def hex_starts(r, drones=SIX):
    return [(round(r * math.cos(math.radians(HEX_DEG[k])), 3), round(r * math.sin(math.radians(HEX_DEG[k])), 3))
            for k in drones]


def write_anchors_1129(log_dir):
    p = Path(log_dir) / "anchors_1129.csv"
    p.write_text("# 11-29 새 방 (시험용 복사)\nname,x_m,y_m,z_m\n"
                 + "".join(f"{n},{x},{y},{z}\n" for n, x, y, z in ANCHORS_1129), encoding="utf-8")
    return p


class _Con:
    def __init__(self):
        self.lines = []

    def event(self, msg):
        self.lines.append(msg)


class _Ctl:
    """Swarm.scenario 가 보는 것만 있는 가짜 N6Goto (모두 날고 TT-D-ERG 가 돎)"""
    in_room = g.N6Goto.in_room

    def __init__(self, spot, bounds):
        self.flying, self._land_request, self._phase = True, False, "피하며 감"
        self.s = types.SimpleNamespace(armed=True)
        self.tag_mode = True
        self.tg = types.SimpleNamespace(t=time.monotonic() + 3600.0, flags=g.TGF_TTD_ON)
        self.takeoff_spot, self.bounds, self.margin = spot, bounds, 0.3
        self.obstacles, self.target, self.sent = [], None, []

    def set_target(self, f, r):
        self.target = (f, r)
        self.sent.append((f, r))


def _fake_swarm(spots, ks, bounds):
    con = _Con()
    members = [types.SimpleNamespace(k=k, tag=k - 1, ctl=_Ctl(p, bounds)) for k, p in zip(ks, spots)]
    return s.Swarm(types.SimpleNamespace(), con, members), con


def opposite_units(log_dir):
    """U. '맞은편으로' 짝 (화면·시뮬레이션 없이): 육각형 짝, 놓은 자리 흔들림, 거절 (짝이 안 맞음, 홀수, 가운데), 목표 = 짝의 이륙한 자리"""
    print("U. '맞은편으로 (짝수)' 짝 고르기 (시뮬레이션 없이)", flush=True)
    a = s.parse_args(["--drones", ",".join(map(str, SIX))] + ROOM6 + ["--anchors", str(write_anchors_1129(log_dir))])
    bounds = tuple(a.bounds)
    check(bounds == (-2.5, 2.5, -3.0, 3.0), f"--room 6x5 --origin 3,2.5 → 지도 x -2.5~2.5, y -3~3: {bounds}")
    for r in (1.5, 1.8):
        sp = hex_starts(r)
        partner, why = s.opposite_pairs(sp, SIX)
        got = {SIX[i]: SIX[j] for i, j in enumerate(partner)} if partner else None
        check(got == HEX_PAIRS and not why, f"육각형 반지름 {r:g}: 짝 {got} (1↔6, 2↔3, 4↔5 = 자리 1↔4, 2↔5, 3↔6)")
        sw, con = _fake_swarm(sp, SIX, bounds)
        ok = sw.scenario("opposite")
        sent = {m.k: m.ctl.sent for m in sw.members}
        want = {k: [sp[SIX.index(HEX_PAIRS[k])]] for k in SIX}
        check(ok and sent == want and any("짝 드론 1 ↔ 6" in ln for ln in con.lines),
              f"육각형 반지름 {r:g}: Swarm.scenario('opposite') 목표 = 짝의 이륙한 자리 그대로 {sent}")
    # 손으로 놓은 흔들림 (12 cm 안) 은 받음
    jit = [(0.10, -0.05), (-0.08, 0.09), (0.0, 0.12), (-0.11, -0.03), (0.06, 0.07), (-0.04, -0.10)]
    sp = [(x + dx, y + dy) for (x, y), (dx, dy) in zip(hex_starts(1.5), jit)]
    partner, why = s.opposite_pairs(sp, SIX)
    check(partner is not None and {SIX[i]: SIX[j] for i, j in enumerate(partner)} == HEX_PAIRS,
          f"놓은 자리가 12 cm 안에서 흔들려도 같은 짝 ({why or '받음'})")
    # 짝이 안 맞는 자리: 5호기를 원 위 30° → 0° 로 (맞은편 점에서 0.78 m)
    sp = hex_starts(1.5)
    sp[SIX.index(5)] = (1.5, 0.0)
    partner, why = s.opposite_pairs(sp, SIX)
    check(partner is None and ("0.35 m 안이어야" in why or "짝이 서로 맞지 않음" in why), f"원 위에 마주 보지 않으면 거절: {why}")
    sw, con = _fake_swarm(sp, SIX, bounds)
    check(not sw.scenario("opposite") and not any(m.ctl.sent for m in sw.members)
          and any(ln.startswith("맞은편으로 못 함") for ln in con.lines),
          f"Swarm.scenario: 거절, 목표 안 보냄 ({con.lines[-1] if con.lines else '-'})")
    # 비뚤어진 네 자리 (짝이 서로 안 맞음): 드론 3 의 맞은편은 드론 1 인데 드론 1 의 맞은편은 드론 2
    sp4 = [(-0.8, 1.0), (-1.0, -0.1), (-1.0, -0.6), (0.6, 1.0)]
    partner, why = s.opposite_pairs(sp4, [1, 2, 3, 4])
    check(partner is None and "짝이 서로 맞지 않음" in why, f"비뚤어진 네 자리 거절: {why}")
    # 가운데에 너무 가까운 드론
    partner, why = s.opposite_pairs([(0.0, 0.1), (1.2, 0.0), (-1.2, 0.0), (0.0, 1.5)], [1, 2, 3, 4])
    check(partner is None and "너무 가까워" in why, f"가운데에 있는 드론은 짝 없음: {why}")
    # 홀수 (5대)
    five = [(round(1.5 * math.cos(math.radians(72 * i)), 3), round(1.5 * math.sin(math.radians(72 * i)), 3)) for i in range(5)]
    partner, why = s.opposite_pairs(five, [1, 2, 3, 4, 5])
    check(partner is None and "짝수" in why, f"5대 (홀수) 거절: {why}")
    sw, con = _fake_swarm(five, [1, 2, 3, 4, 5], bounds)
    check(not sw.scenario("opposite") and not any(m.ctl.sent for m in sw.members)
          and any("짝수 대일 때만 (지금 5대)" in ln for ln in con.lines), f"Swarm.scenario 5대 거절: {con.lines[-1:]}")
    # 2대 = 자리 바꾸기와 같음, 돌아 바꾸기 길은 그대로
    sw, con = _fake_swarm([(-0.6, 0.0), (1.2, 0.0)], [3, 5], bounds)
    check(sw.scenario("opposite") and [m.ctl.sent for m in sw.members] == [[(1.2, 0.0)], [(-0.6, 0.0)]],
          "2대: 맞은편 = 서로의 이륙한 자리")
    sp = hex_starts(1.5)
    sw, con = _fake_swarm(sp, SIX, bounds)
    check(sw.scenario("cycle") and [m.ctl.sent[0] for m in sw.members] == [sp[(i + 1) % 6] for i in range(6)],
          "'돌아 바꾸기' 는 그대로 (드론 i → 드론 i+1 의 자리)")


def _pt_seg(p, a, b):
    abx, aby = b[0] - a[0], b[1] - a[1]
    L2 = abx * abx + aby * aby
    t = 0.0 if L2 < 1e-18 else max(0.0, min(1.0, ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / L2))
    return math.hypot(p[0] - a[0] - t * abx, p[1] - a[1] - t * aby)


def _seg_seg(a0, a1, b0, b1):
    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    d1, d2, d3, d4 = cross(b0, b1, a0), cross(b0, b1, a1), cross(a0, a1, b0), cross(a0, a1, b1)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)) and d1 and d2 and d3 and d4:
        return 0.0
    return min(_pt_seg(a0, b0, b1), _pt_seg(a1, b0, b1), _pt_seg(b0, a0, a1), _pt_seg(b1, a0, a1))


class TubeWatch:
    """50 ms 마다 (모두 TT-D-ERG 가 돌 때): 태그 DLL 이 쥔 이웃 관 (fcl_tube_get, 300 ms 안에 받은 것) 으로
    두 드론의 관 틈 = 선분 거리 - 두 관 반지름 - 2 R_a (음수 = 겹침), 실제 자리가 이웃이 쥔 자기 관 밖으로 나간 가장 큰 거리,
    태그가 알린 가장 작은 틈 (TTD, 중심 - 2 R_a)"""

    def __init__(self, sw):
        import ctypes
        self.ct = ctypes
        self.sw = sw
        self.min_gap, self.gap_pair, self.samples, self.overlaps = 9.0, None, 0, 0
        self.exc = -9.0
        self.tag_gap = 99.0
        self._f5 = (ctypes.c_float * 5)()
        self._u = ctypes.c_uint32()
        self.task = asyncio.get_running_loop().create_task(self._run())

    def _tube(self, holder, tag, now_ms):
        if not holder.link.lib.fcl_tube_get(tag, self._f5, self.ct.byref(self._u)):
            return None
        if now_ms - int(self._u.value) > 300:
            return None
        return list(self._f5)

    async def _run(self):
        ms = self.sw.members
        rd = self.sw.radio
        while True:
            now = time.monotonic()
            if all(s.ttd_running(m.ctl, now) for m in ms):
                now_ms = rd.ms0 + rd.k * rd.STEP_MS
                for i, a in enumerate(ms):
                    for b in ms[i + 1:]:
                        ta, tb = self._tube(b, a.tag, now_ms), self._tube(a, b.tag, now_ms)
                        if ta is None or tb is None:
                            continue
                        gap = _seg_seg(ta[:2], ta[2:4], tb[:2], tb[2:4]) - ta[4] - tb[4] - 2 * g.TTD_R_A
                        self.samples += 1
                        self.overlaps += gap < 0
                        if gap < self.min_gap:
                            self.min_gap, self.gap_pair = gap, (a.k, b.k)
                for r in ms:
                    for d in ms:
                        if d is r:
                            continue
                        t = self._tube(r, d.tag, now_ms)
                        if t is not None:
                            self.exc = max(self.exc, _pt_seg(d.link.room_truth(), t[:2], t[2:4]) - t[4])
                    tv = r.ctl.ttd
                    if tv is not None and now - tv.t < 1.5 and tv.gap < self.tag_gap:
                        self.tag_gap = tv.gap
            await asyncio.sleep(0.05)

    def stop(self):
        self.task.cancel()


async def scenario_h(log_dir):
    r = HEX_R
    print(f"H. 6대 육각형 (반지름 {r:g} m, 11-29 새 방 --room 6x5 --origin 3,2.5, 앵커 1129): '맞은편으로' 다음 '제자리로'",
          flush=True)
    csv = write_anchors_1129(log_dir)
    sw, con, ok = await make(log_dir, f"opp6_r{int(round(100 * r))}", SIX, starts=hex_starts(r),
                             extra=ROOM6 + ["--anchors", str(csv), "--max-time", "280"])
    RESULT.clear()
    RESULT.update(r=r, log=str(con.log_path))
    try:
        if not ok or not await fly_all(sw, con):
            RESULT["fail"] = "이륙 못 함"
            return
        fence = tuple(sw.a.bounds)
        sp = [m.ctl.takeoff_spot for m in sw.members]
        check(not sw.scenario("swap"), "'자리 바꾸기 (2대)' 는 6대일 때 거절")
        ks = [m.k for m in sw.members]
        partner, why = s.opposite_pairs(sp, ks)
        check(partner is not None and {ks[i]: ks[j] for i, j in enumerate(partner)} == HEX_PAIRS,
              f"이륙한 자리 (UWB) 로 고른 짝 = 1↔6, 2↔3, 4↔5 ({why or 'OK'})")
        ev0 = [len(m.link.tag_events) for m in sw.members]
        for kind, label in (("opposite", "맞은편으로"), ("home", "제자리로")):
            if kind == "opposite":
                goals = [sw._clamp(m, sp[ks.index(HEX_PAIRS[m.k])]) for m in sw.members]
            else:
                goals = [sw._clamp(m, p) for m, p in zip(sw.members, sp)]
            truth, tubes = Truth(sw, fence=fence), TubeWatch(sw)
            done = await run_scene(sw, kind, goals, label, truth, timeout=90, min_center=0.5)
            truth.stop()
            tubes.stop()
            RESULT[kind] = dict(arrive={k: round(v + 0.6, 1) for k, v in done.items()}, n_arrived=len(done),
                                all_s=round(max(done.values()) + 0.6, 1) if len(done) == len(goals) else None,
                                min_center=round(truth.min_center, 3), pair=truth.pair, min_fence=round(truth.min_fence, 3),
                                vmax=round(truth.vmax, 2), tube_gap=round(tubes.min_gap, 3), tube_pair=tubes.gap_pair,
                                tube_overlap=f"{tubes.overlaps}/{tubes.samples}", tube_exc=round(tubes.exc, 3),
                                tag_gap=round(tubes.tag_gap, 3))
            print(f"     {label}: {RESULT[kind]}", flush=True)
            check(tubes.samples > 0 and tubes.overlaps == 0,
                  f"{label}: 관 겹침 없음 ({tubes.overlaps}/{tubes.samples}, 가장 작은 관 틈 {tubes.min_gap:.3f} m {tubes.gap_pair})")
            await asyncio.sleep(1.0)
        names = {}
        for m, k0 in zip(sw.members, ev0):
            for ln in m.link.tag_events[k0:]:
                p = ln.split(",")
                if len(p) > 2 and p[2] in ("ttd_frozen", "ttd_fail", "ttd_off", "ttd_unheld", "tg_land_fence", "tg_land_pos",
                                           "tg_land_uwb_fence", "ttd_wait_timeout"):
                    names.setdefault(m.k, []).append(p[2])
        text = log_text(con)
        RESULT.update(tag_events=names, alarm=sw.alarm, warn3="⚠⚠⚠" in text, stuck=text.count("멈춘 채"))
        print(f"     태그 E 줄 (멈춤·실패 등): {names}, 경고 {sw.alarm!r}", flush=True)
        check(not sw.alarm and "⚠⚠⚠" not in text, "경고 없음")
        await land(sw, con)
    finally:
        await sw.shutdown()


async def main():
    global TAG_SRC
    log_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(tempfile.mkdtemp(prefix="n6swarm_"))
    log_dir.mkdir(parents=True, exist_ok=True)
    only = sys.argv[2] if len(sys.argv) > 2 else "uabcdefgh"
    if len(sys.argv) > 3:
        TAG_SRC = Path(sys.argv[3])
    g.winsound = None                            # 시험 중 노트북 소리 끔
    print(f"태그 소스 {TAG_SRC}", flush=True)
    if "u" in only:
        opposite_units(log_dir)
    for key, sc in (("a", scenario_a), ("b", scenario_b), ("c", scenario_c), ("d", scenario_d), ("e", scenario_e),
                    ("f", scenario_f), ("g", scenario_g), ("h", scenario_h)):
        if key in only:
            await sc(log_dir)
    print(f"\n기록: {log_dir}")
    print(f"확인 {N_CHECKS[0]}개 중 통과 {N_CHECKS[0] - len(FAILS)}개, 실패 {len(FAILS)}개")
    print("모두 통과" if not FAILS else f"실패 {len(FAILS)}개: {FAILS}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
