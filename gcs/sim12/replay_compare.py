"""12-01 실제 비행 (060527) 과 sim12 replay6 비교: 장면을 누른 순간 드론마다 이전 목표에서 얼마나 남았는가 (m).

python -m gcs.sim12.replay_compare --logs <12-01 swarm6_cycle logs 폴더> --seeds 1-10 [--real-gaps]
실제: *_trace.csv 의 dist 열 (태그가 아는 목표까지 거리), 누른 시각은 n6_swarm_20261201_060527.log 의 "장면" 줄.
시뮬: 같은 순간의 참 위치와 이전 구간 목표의 거리. --real-gaps 면 실제 누른 간격을 그대로 쓴다 (기본은 장면 파일의 6.5 s).
"""
import argparse
import csv
import math
import re
import statistics
import tempfile
from pathlib import Path

from . import metrics
from .engine import Sim12
from .fit_plant import wall_s
from .run import PLANT, _apply, _centers, _script  # noqa: F401
from .world import World, load_scenario

RUN = "n6_swarm_20261201_060527"
SCENARIO = Path(__file__).resolve().parent / "scenarios" / "replay6.json"


def real_presses(logs):
    out = []
    for line in open(Path(logs) / f"{RUN}.log", encoding="utf-8"):
        m = re.match(r"\d{4}-\d\d-\d\d (\d\d:\d\d:\d\d\.\d+) \[모두\] 장면 '(돌아 바꾸기|제자리로)'", line)
        if m:
            out.append((wall_s(m.group(1)), m.group(2)))
    return out


def real_dists(logs, presses):
    """누른 순간마다 드론 1~6 의 trace dist (직전 행, 2 s 안만)"""
    rows = {}
    for d in range(1, 7):
        rows[d] = [(wall_s(r["wall"]), float(r["dist"])) for r in csv.DictReader(
            open(Path(logs) / f"{RUN}_d{d}_trace.csv", encoding="utf-8")) if r["dist"]]
    out = []
    for t, _ in presses:
        row = []
        for d in range(1, 7):
            prev = [x for x in rows[d] if x[0] <= t and t - x[0] <= 2.0]
            row.append(prev[-1][1] if prev else None)
        out.append(row)
    return out


def sim_run(seed, gaps=None, build_dir=None):
    """replay6 를 돌려 누른 순간마다 (이전 구간 목표까지 참 거리 6개) 와 편대 사이 최소 중심 거리를 돌려준다."""
    sc = load_scenario(SCENARIO)
    if gaps:                                          # 실제 간격으로 t_s 를 다시 놓는다 (첫 장면은 그대로)
        t = sc["script"][0]["t_s"]
        for i, it in enumerate(sc["script"]):
            if i:
                t += gaps[i - 1]
            it["t_s"] = round(t, 3)
    world = World(s=sc["s"], inset=sc.get("inset", 1.0), obstacles=sc["obstacles"], fence_user=sc.get("fence_user"))
    sim = Sim12(world, n_formations=1, seed=seed, loss=sc["loss"], uwb_profile=sc["uwb_profile"], cross=sc["cross"],
                out_dir=build_dir or tempfile.mkdtemp(prefix="sim12_cmp_"), start_centers=_centers(sc))
    assert sim.prepare()
    t0 = sim.sw.now
    pending, prev_goals, dists = _script(sc), None, []
    for _ in range(int(round(sc["T_s"] / sim.dt))):
        while pending and (sim.sw.now - t0) / 1000 >= pending[0]["t_s"] - 1e-9:
            item = pending.pop(0)
            tr = sim.truth_user()
            dists.append([math.dist((q[0], q[1]), g) for q, g in zip(tr, prev_goals)] if prev_goals else [0.0] * 6)
            _apply(sim, item)
            prev_goals = [tuple(q) for q in item["goals"]]
        sim.step()
    m = metrics.compute(sim, sim.goals_user, since_ms=t0)
    return dists, m["min_center_intra"]


def parse_seeds(text):
    a, _, b = text.partition("-")
    return list(range(int(a), int(b or a) + 1))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--logs", required=True)
    ap.add_argument("--seeds", default="1-10")
    ap.add_argument("--real-gaps", action="store_true")
    a = ap.parse_args(argv)
    presses = real_presses(a.logs)
    real = real_dists(a.logs, presses)
    gaps = [presses[i + 1][0] - presses[i][0] for i in range(len(presses) - 1)] if a.real_gaps else None
    print("누른 간격 (s):", [round(presses[i + 1][0] - presses[i][0], 2) for i in range(len(presses) - 1)])
    runs = [sim_run(s, gaps) for s in parse_seeds(a.seeds)]
    print("장면 | 실제 남은 거리 (m, 드론 1~6) | 시뮬 평균 (10 시드)")
    for k in range(len(presses)):
        sim_mean = [statistics.fmean(r[0][k][d] for r in runs) for d in range(6)]
        print(k + 1, presses[k][1], [None if v is None else round(v, 2) for v in real[k]], [round(v, 2) for v in sim_mean])
    print("시뮬 편대 안 최소 중심 거리 (시드별):", [round(r[1], 2) for r in runs])
    return 0


if __name__ == "__main__":
    main()
