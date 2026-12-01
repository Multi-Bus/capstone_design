"""sim12 Task 4: 엔진 골격과 지표 (engine.py, metrics.py). 실행: python -m pytest -q tests/test_sim12_engine.py"""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gcs.sim12 import metrics  # noqa: E402
from gcs.sim12.engine import Sim12  # noqa: E402
from gcs.sim12.world import World  # noqa: E402


@pytest.fixture(scope="module")
def dll_dir(tmp_path_factory):
    return tmp_path_factory.mktemp("sim12_engine")


def test_count_events_counts_entries_once():
    dists = [1.0, 0.15, 0.1, 0.15, 1.0, 0.1, 1.0]
    assert metrics.count_events(dists, 0.20) == 2


def test_six_hover_safe(dll_dir):
    sim = Sim12(World(), out_dir=dll_dir)
    assert sim.prepare([(0.0, 0.0)])
    for _ in range(500):                       # 10 s
        sim.step()
    m = metrics.compute(sim, goals_user=None)
    assert m["contacts"] == 0
    assert m["min_center_intra"] > 1.0


def test_state_has_dashboard_keys(dll_dir):
    sim = Sim12(World(), out_dir=dll_dir)
    assert sim.prepare([(0.0, 0.0)])
    sim.step()
    s = sim.state()
    assert len(s["drones"]) == 6
    d = s["drones"][0]
    for key in ("id", "x", "y", "z", "phase", "formation_id", "roll", "pitch", "avoiding"):
        assert key in d
    assert len(s["anchors"]) == 3
    assert len(s["fence"]) == 4
    ga = s["goal_area"][0]                              # 편대 중심 목표 구역 = 구역을 (슬롯 반경 + 0.55) 줄인 것
    assert len(s["goal_area"]) == 1 and ga[0] > s["fence"][0] + 2.7 and ga[1] < s["fence"][1] - 2.7
    for key in ("mode", "t", "obstacles", "goals", "paths", "tubes", "min_pair", "cross", "speed_factor"):
        assert key in s


def test_event_secs_lengths():
    from gcs.sim12.metrics import event_secs
    assert event_secs([1, 0.1, 0.1, 1, 0.1], 0.5, dt=0.02) == [0.04, 0.02]
