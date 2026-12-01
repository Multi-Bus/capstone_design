"""sim12 Task 3: 흔들림 FC 와 UWB 오차 (plant.py, uwb.py). 실행: python -m pytest -q tests/test_sim12_plant.py"""
import math
import random
import statistics
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gcs.sim12._tag import tm  # noqa: E402
from gcs.sim12.plant import AR1, JitterFC, load_plant, make_fc_factory  # noqa: E402
from gcs.sim12.uwb import UwbModel, make_ranger  # noqa: E402

PARAMS = ROOT / "gcs" / "sim12" / "params" / "plant_20261201.json"


def autocorr(xs, lag):
    m = statistics.fmean(xs)
    d = [x - m for x in xs]
    return sum(d[i] * d[i + lag] for i in range(len(d) - lag)) / sum(x * x for x in d)


def _fc(seed=1):
    p = load_plant(PARAMS)
    fc = JitterFC((0.0, 0.0), 0.0, random.Random(seed), p, drift=(0.0, 0.0), fc_start=(0.0, 0.0))
    fc.armed = True
    fc.takeoff(1.0)
    return fc, p


def test_ar1_stats():
    a = AR1(0.04, 0.5, random.Random(1))
    xs = [a.step(0.001) for _ in range(400_000)]
    assert statistics.pstdev(xs) == pytest.approx(0.04, rel=0.1)
    assert autocorr(xs, lag=500) == pytest.approx(math.exp(-1), abs=0.1)


def test_jitter_fc_hover_sigma():
    fc, p = _fc()
    for t in range(1, 6000):                      # 이륙 1 m
        fc.step(0.001, t)
    alt, ns = [], []
    for t in range(6000, 66000):                  # 60 s 호버, 10 ms 마다 기록
        fc.step(0.001, t)
        if t % 10 == 0:
            alt.append(fc.alt)
            ns.append(fc.n)                       # 참 위치 (흔들림이 참 위치에도 들어감)
    assert statistics.fmean(alt) == pytest.approx(1.0, abs=0.02)
    assert statistics.pstdev(alt) == pytest.approx(p["alt_sigma"], rel=0.25)
    assert statistics.pstdev(ns) == pytest.approx(p["pos_sigma"], rel=0.25)


def test_no_position_jitter_on_ground():
    p = load_plant(PARAMS)
    fc = JitterFC((0.0, 0.0), 0.0, random.Random(1), p, drift=(0.0, 0.0), fc_start=(0.0, 0.0))
    fc.armed = True                               # 시동만 걸고 아직 안 떴다
    for t in range(1, 3001):
        fc.step(0.001, t)
    assert (fc.n, fc.e) == (0.0, 0.0)


def test_tilt_follows_accel():
    fc, p = _fc()
    for t in range(1, 8001):                      # 호버 8 s
        fc.step(0.001, t)
    peak = 0.0
    for t in range(8001, 11001):                  # 명령 vx 0.5 를 3 s
        fc.cmd = (0.5, 0.0, 0.0, t)
        fc.step(0.001, t)
        peak = max(peak, abs(fc.tilt()[1]))
    after = []
    for t in range(11001, 41001):                 # 명령 0, 30 s
        fc.cmd = (0.0, 0.0, 0.0, t)
        fc.step(0.001, t)
        if t > 16000:                             # 멈춘 뒤 5 s 가 지나 가속이 없어진 뒤
            after.append(abs(fc.tilt()[1]))
    assert peak > 3 * p["tilt_sigma_deg"]
    assert statistics.fmean(after) < p["tilt_sigma_deg"]


def test_laser_profile_bias():
    m = UwbModel("laser_20261124", random.Random(1))
    xs = [m.range_mm(2, 5000) - 5000 for _ in range(5000)]
    assert statistics.mean(xs) == pytest.approx(-170, abs=5)


def test_two_drone_swarm_prepares(tmp_path):
    libs = tm.load(tm.build(tmp_path), 2, tmp_path)
    sw = tm.Swarm([(-0.6, 0.0), (1.2, 0.0)], libs=libs, fc_factory=make_fc_factory(load_plant(PARAMS)),
                  ranger=make_ranger(UwbModel("flight_20261201", random.Random(1))))
    assert sw.prepare() is True
