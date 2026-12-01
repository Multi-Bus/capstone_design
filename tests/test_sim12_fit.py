"""sim12 Task 8: 실측 맞춤 함수 시험 (fit_plant.py). 실행: python -m pytest -q tests/test_sim12_fit.py"""
import math
import random
import statistics
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gcs.sim12.fit_plant import fit_ar1, fit_response  # noqa: E402
from gcs.sim12.plant import AR1  # noqa: E402


def synth_step(dead_ms, tau, accel_max, noise, dt=0.01, total=20.0, seed=3):
    """계단 명령(0.5 m/s, 3 s 마다 0 과 번갈아) → 1차 지연 + 가속 한도 + 죽은 시간 모델의 측정값 (20 Hz, 잡음 포함)"""
    rng = random.Random(seed)
    n = int(total / dt)
    cmd = [(i * dt, 0.5 if (i * dt) % 6.0 < 3.0 else 0.0) for i in range(n)]
    v, out = 0.0, []
    dead = dead_ms / 1000.0
    for i in range(n):
        t = i * dt
        src = 0.0
        for j in range(i, -1, -1):          # 죽은 시간 전 명령
            if cmd[j][0] <= t - dead:
                src = cmd[j][1]
                break
        acc = max(-accel_max, min(accel_max, (src - v) / tau))
        v += acc * dt
        if i % 5 == 0:
            out.append((t, v + rng.gauss(0, noise)))
    return cmd, out


def autocorr(xs, lag):
    m = statistics.fmean(xs)
    d = [x - m for x in xs]
    return sum(d[i] * d[i + lag] for i in range(len(d) - lag)) / sum(x * x for x in d)


def test_fit_response_recovers_known_plant():
    cmd, meas = synth_step(dead_ms=360, tau=0.24, accel_max=2.5, noise=0.01)
    r = fit_response(cmd, meas)
    assert r["dead_ms"] == pytest.approx(360, abs=40) and r["tau"] == pytest.approx(0.24, abs=0.05)


def test_fit_ar1_recovers_sigma_tau():
    a = AR1(0.03, 0.4, random.Random(2))
    xs = [a.step(0.02) for _ in range(30_000)]                  # 50 Hz, 10 min
    r = fit_ar1(xs, 0.02)
    assert r["sigma"] == pytest.approx(0.03, rel=0.1)
    assert r["tau_c"] == pytest.approx(0.4, rel=0.15)
