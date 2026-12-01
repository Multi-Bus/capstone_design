"""sim12 Task 6: 배치 실행 (run.py), 드론마다 고정 목표 (goto_each). 실행: python -m pytest -q tests/test_sim12_run.py"""
import csv
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gcs.sim12.engine import Sim12  # noqa: E402
from gcs.sim12.run import run_one  # noqa: E402
from gcs.sim12.world import World, load_scenario  # noqa: E402

REPLAY = ROOT / "gcs" / "sim12" / "scenarios" / "replay6.json"


@pytest.fixture(scope="module")
def build_dir(tmp_path_factory):
    return tmp_path_factory.mktemp("sim12_run")


def test_same_seed_same_row(build_dir):
    sc = load_scenario(REPLAY)
    sc["T_s"] = 15
    a = run_one(sc, 3, True, 0.005, build_dir)
    b = run_one(sc, 3, True, 0.005, build_dir)
    assert a == b


def test_cli_writes_rows(tmp_path):
    subprocess.run([sys.executable, "-m", "gcs.sim12.run", str(REPLAY), "--seeds", "1-2",
                    "--out", str(tmp_path), "--T-s", "15"], check=True, cwd=ROOT)
    rows = list(csv.DictReader(open(tmp_path / "runs.csv", encoding="utf-8")))
    assert len(rows) == 2
    assert {"contacts", "formation_err_max", "seed", "plant_sha"} <= set(rows[0])
    assert (tmp_path / "summary.md").exists()
    assert sorted(x.name for x in tmp_path.iterdir()) == ["runs.csv", "summary.md"]   # DLL 복사본은 --out 에 남지 않는다


def test_goto_each_rejects_goal_outside_fence(build_dir):
    sim = Sim12(World(), n_formations=1, out_dir=build_dir, start_centers=[(0.0, 0.0)])
    assert sim.prepare()
    goals = [(0.0, 0.0)] * 5 + [(100.0, 0.0)]
    assert sim.goto_each(0, goals) is not None
    assert sim.goals_user is None


def test_add_obstacle_rejected_over_fixed_goal(build_dir):
    sim = Sim12(World(), n_formations=1, out_dir=build_dir, start_centers=[(0.0, 0.0)])
    assert sim.prepare()
    goals = [(0.0, 4.2), (1.0, 4.2), (-1.0, 4.2), (0.0, 5.0), (1.0, 5.0), (-1.0, 5.0)]
    assert sim.goto_each(0, goals) is None
    assert "고정 목표" in sim.add_obstacle(0.0, 4.6, 0.3)   # 고정 목표 (0, 4.2) 가 장애물 + 0.55 m 안
    assert sim.world.obstacles == []
    assert sim.add_obstacle(3.0, 8.0, 0.3) is None          # 먼 곳은 된다


def test_keep_s_trims_old_records_but_flight_continues(build_dir):
    sim = Sim12(World(), n_formations=1, out_dir=build_dir, start_centers=[(0.0, 0.0)], keep_s=3.0)
    assert sim.prepare()
    assert sim.goto(0, 0.0, 5.0) is None
    for _ in range(int(14 / sim.dt)):
        sim.step()
    now = sim.sw.now
    d0 = sim.sw.drones[0]
    assert sim.sw.truth[0][0] >= now - 4100 and d0.tlines[0][0] >= now - 4100 and d0.ble[0][0] >= now - 4100
    assert max(sim.truth_user(), key=lambda t: t[1])[1] > 3.0         # 노트북이 계속 목표를 보내서 갔다
    full = Sim12(World(), n_formations=1, out_dir=build_dir, start_centers=[(0.0, 0.0)])
    assert full.keep_s is None


def test_two_formations_legs_are_independent(build_dir):
    """같은 시각에 편대 둘에게 목표를 보내도 앞 편대의 구간이 바로 닫히지 않는다 (제자리 목표라 곧 도착)."""
    sc = load_scenario(ROOT / "gcs" / "sim12" / "scenarios" / "cross.json")
    sc["T_s"] = 25
    sc["script"] = [{"t_s": 1.0, "formation": f, "goal": fm["start_center"]} for f, fm in enumerate(sc["formations"])]
    r = run_one(sc, 1, True, 0.005, build_dir)
    assert (r["legs"], r["legs_done"]) == (2, 2)
