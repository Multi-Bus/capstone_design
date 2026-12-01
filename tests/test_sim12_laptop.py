"""sim12 Task 5: 노트북 계층 (laptop.py, engine.py 연결). 실행: python -m pytest -q tests/test_sim12_laptop.py"""
import math
import os
import random
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gcs.sim12 import metrics  # noqa: E402
from gcs.sim12.engine import Sim12  # noqa: E402
from gcs.sim12.run import run_one  # noqa: E402
from gcs.sim12.laptop import MARGIN, FormationLaptop, goal_area, is_inside  # noqa: E402
from gcs.sim12.world import World, load_scenario, map_to_user  # noqa: E402

SCENARIO = ROOT / "gcs" / "sim12" / "scenarios" / "single_obstacles.json"
VMAX_STEP = 0.5 * 1.0 + 1e-6   # vmax * t_look


@pytest.fixture(scope="module")
def dll_dir(tmp_path_factory):
    return tmp_path_factory.mktemp("sim12_laptop")


def scenario_sim(out_dir):
    sc = load_scenario(SCENARIO)
    world = World(s=sc["s"], inset=sc["inset"], obstacles=sc["obstacles"])
    f = sc["formations"][0]
    sim = Sim12(world, n_formations=1, seed=1, loss=sc["loss"], uwb_profile=sc["uwb_profile"],
                cross=sc["cross"], out_dir=out_dir, start_centers=[f["start_center"]])
    assert sim.prepare()
    return sim, sc


def run_until_arrived(sim, T_s):
    for _ in range(int(T_s / sim.dt)):
        sim.step()
        if all(lp.arrived for lp in sim.laptops):
            return True
    return False


def test_astar_goes_around_wall(dll_dir):
    sim, sc = scenario_sim(dll_dir)
    assert sim.goto(0, *sc["formations"][0]["goal"]) is None
    assert len(sim.laptops[0].path_user) >= 3          # 돌아감
    run_until_arrived(sim, T_s=sc["T_s"])
    m = metrics.compute(sim, sim.goals_user)
    assert sum(a is not None for a in m["arrival_s"]) == 6
    assert all(a > 20 for a in m["arrival_s"])         # 시동 호버 도착 (~0.5 s) 이 아니라 목표 도착
    assert m["arrived"] and m["contacts"] == 0 and m["obstacle_clear_min"] > 0


@pytest.mark.skipif(os.environ.get("SIM12_SLOW") != "1", reason="느린 시험: SIM12_SLOW=1 로 켠다 (약 1 분)")
def test_wall_scenario_five_seeds(dll_dir):
    sc = load_scenario(SCENARIO)
    for seed in range(1, 6):
        r = run_one(sc, seed, True, 0.005, dll_dir)
        assert r["arrived"] and r["contacts"] == 0, f"seed {seed}: {r['arrival_s']} 접촉 {r['contacts']}"


def test_arrival_counts_from_goto_not_start_hover(dll_dir):
    sim = Sim12(World(), n_formations=1, out_dir=dll_dir, start_centers=[(0.0, 0.0)])
    assert sim.prepare()
    assert metrics.compute(sim, sim.goals_user)["arrived"] is None      # goto 를 보낸 적 없음
    assert sim.goto(0, 0.0, 7.0) is None
    for _ in range(int(6 / sim.dt)):                    # 7 m 는 6 s 에 못 간다
        sim.step()
    m = metrics.compute(sim, sim.goals_user)
    assert m["arrived"] is False and all(a is None for a in m["arrival_s"])


def test_goal_near_fence_refused_slots_stay_inside(dll_dir):
    sim = Sim12(World(), n_formations=1, out_dir=dll_dir, start_centers=[(0.0, 0.0)])
    assert sim.prepare()
    gx0, gx1, gy0, gy1 = goal_area(sim.world, sim.laptops[0].slots)
    assert sim.goto(0, gx1 + 0.1, 0.0) is not None      # 슬롯 하나는 벽 안이지만 중심이 띠 안
    assert sim.goto(0, gx1 - 0.05, 0.0) is None
    path = sim.laptops[0].path_user
    assert all(gx0 <= x <= gx1 and gy0 <= y <= gy1 for x, y in path)


def test_goal_inside_obstacle_refused(dll_dir):
    sim, _ = scenario_sim(dll_dir)
    ox, oy, _ = sim.world.obstacles[0]
    assert sim.goto(0, ox, oy) is not None             # 장애물 한가운데
    assert sim.goals_user is None                      # 실패하면 목표가 바뀌지 않는다


def test_rejected_goal_is_resent_inside(dll_dir, monkeypatch):
    sim = Sim12(World(), n_formations=1, out_dir=dll_dir, start_centers=[(0.0, 0.0)])
    assert sim.prepare()
    lp, d0 = sim.laptops[0], sim.sw.drones[0]
    real_tg = d0.tg
    sent = []

    def tg(op, a=0.0, b=0.0, *rest, **kw):
        if op != 3:
            return real_tg(op, a, b, *rest, **kw)
        sent.append((a, b))
        if len(sent) == 1:                              # 첫 목표는 펌웨어가 거절한다고 가정
            return SimpleNamespace(result=13, result_param2=0)
        return real_tg(op, a, b, *rest, **kw)

    monkeypatch.setattr(d0, "tg", tg)
    assert sim.goto(0, 2.0, 1.0) is None
    for _ in range(40):                                 # 800 ms
        sim.step()
    assert len(lp.rejects) >= 1
    assert len(sent) >= 2                               # 멈추지 않고 다시 보냄
    assert all(is_inside(sim.world, map_to_user(q), MARGIN) for q in sent)


def test_stale_position_goal_bounded(dll_dir):
    sim = Sim12(World(), n_formations=1, out_dir=dll_dir, start_centers=[(0.0, 0.0)])
    assert sim.prepare()
    lp = sim.laptops[0]
    lp.ble_loss = 1.0                                   # 위치를 전혀 못 받음
    assert sim.goto(0, 2.0, 0.0) is None
    for _ in range(100):                                # 2 s
        sim.step()
    log = [g for g in lp.goal_log if not g[2]]
    assert len(log) >= 5
    for (_, prev, _), (_, cur, _) in zip(log, log[1:]):
        for p, q in zip(prev, cur):
            assert ((q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2) ** 0.5 <= VMAX_STEP


def test_formation_error_small_in_open_space(dll_dir):
    sim = Sim12(World(), n_formations=1, out_dir=dll_dir, start_centers=[(0.8, -0.2)])
    assert sim.prepare()
    t0 = sim.sw.now
    assert sim.goto(0, 0.8, 7.4) is None                # 직진 7.6 m (목표 구역 높이 때문에 이보다 멀리는 못 감)
    for _ in range(int(60 / sim.dt)):
        sim.step()
        if all(lp.arrived for lp in sim.laptops):
            break
    m = metrics.compute(sim, sim.goals_user, since_ms=t0)
    assert m["formation_err_mean"] < 0.3


def test_recovery_s_synthetic_series():
    series = [(0, 0.5), (1, 0.2), (2, 0.4), (3, 0.4), (4, 0.1), (5, 0.5), (6, 0.5), (7, 0.2)]
    assert metrics.recovery_s(series) == pytest.approx(2.0)   # 2 s 이상 올라 있던 가장 긴 구간
    assert metrics.recovery_s([(0, 0.5), (1, 0.6)]) == 0.0      # 한 번도 내려가지 않음


def test_final_goal_sent_once(dll_dir):
    sim = Sim12(World(), n_formations=1, out_dir=dll_dir, start_centers=[(0.0, 0.0)])
    assert sim.prepare()
    lp, d0 = sim.laptops[0], sim.sw.drones[0]
    real_tg = d0.tg
    sends = []

    def tg(op, a=0.0, b=0.0, *rest, **kw):
        if op == 3:
            sends.append((a, b))
        return real_tg(op, a, b, *rest, **kw)

    d0.tg = tg
    assert sim.goto(0, 0.0, 0.5) is None
    for _ in range(int(60 / sim.dt)):                    # 최대 60 s 안에 고정 목표가 나와야 한다
        sim.step()
        if lp.goal_log and lp.goal_log[-1][2]:
            break
    assert lp.goal_log[-1][2], "고정 목표가 나오지 않았다"
    sends.clear()
    for _ in range(int(2.0 / sim.dt)):                   # 2 s 동안 op 3 을 더 보내면 안 된다
        sim.step()
    assert sends == []


class FakeDrone:
    """TGOTO 를 직접 넣는 가짜 드론: op 3 목표를 sent 에 모은다."""
    def __init__(self):
        self.ble, self.now, self.sent = [], 0, []

    def tg(self, op, a=0.0, b=0.0, *rest, **kw):
        if op == 3:
            self.sent.append((self.now, (b, a)))               # 지도 (x, y) -> 사용자 (y, x)
        return SimpleNamespace(result=0, result_param2=0)

    def say(self, p_user, v_user=(0.0, 0.0)):
        m = SimpleNamespace(get_type=lambda: "DEBUG_FLOAT_ARRAY", name="TGOTO",
                            data=[p_user[1], p_user[0], v_user[1], v_user[0]])
        self.ble.append((self.now, m))


def test_deadlock_escape_rotates_right_then_returns():
    world = World()
    drones = [FakeDrone(), FakeDrone()]
    slots = [(0.0, 0.0), (1.0, 0.0)]
    start = [(0.0, 0.0), (1.0, 0.0)]
    lp = FormationLaptop(drones, slots, world, random.Random(1), start, ble_loss=0.0)
    goals = [(0.0, 3.0), (1.0, 3.0)]                        # 둘 다 +y 로 3 m, 제자리에 멈춰 있다
    assert lp.goto_each(goals) is None
    log = []
    for k in range(1, 201):                                 # 5 Hz
        ms = k * 200
        for d in drones:
            d.now = ms
            d.say(start[drones.index(d)])
        lp.tick(ms)
        log.append((ms, drones[0].sent[-1][1]))
        if ms >= 7000:
            break
    esc = [e for e in lp.escapes if e[1] == 0]
    assert len(esc) == 1 and 3000 <= esc[0][0] <= 3600       # 3 s 멈춘 뒤 한 번
    t0 = esc[0][0]
    g = dict(log)[t0]
    ang = math.degrees(math.atan2(g[1] - 0.0, g[0] - 0.0))
    assert ang == pytest.approx(30.0, abs=1.0)              # +y (90 도) 에서 오른쪽 60 도 = 30 도 (+x 쪽)
    assert math.hypot(*g) == pytest.approx(0.5, abs=0.02)    # vmax * t_look
    assert dict(log)[t0 + 2400] == pytest.approx(goals[0])   # 2 s 지나면 원래 목표
    n_sends = len(drones[0].sent)
    assert n_sends < 25                                      # 멈춘 3 s 와 풀린 뒤에는 매 틱 보내지 않는다


def test_deadlock_off_never_escapes():
    drones = [FakeDrone()]
    lp = FormationLaptop(drones, [(0.0, 0.0)], World(), random.Random(1), [(0.0, 0.0)], ble_loss=0.0, deadlock=False)
    assert lp.goto_each([(0.0, 3.0)]) is None
    for k in range(1, 100):
        drones[0].now = k * 200
        drones[0].say((0.0, 0.0))
        lp.tick(k * 200)
    assert lp.escapes == []
    assert all(g == (0.0, 3.0) for _, g in drones[0].sent)
