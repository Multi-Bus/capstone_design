"""배치 실행 (sim12 Task 6): 장면 하나를 시드 x 교차 x 손실 조건으로 돌려 runs.csv 와 summary.md 를 쓴다.

사용: python -m gcs.sim12.run <scenario.json> --seeds 1-10 --out <dir> [--cross on|off|both] [--loss 0,0.005] [--T-s 60] [--work-dir <dir>]
--out 에는 runs.csv 와 summary.md 만 쓴다. DLL 빌드와 실행별 기체 복사본은 --work-dir (기본: 임시 폴더) 에 둔다.

장면의 script 는 sim 시간 t_s (시동 완료 시점부터) 에 한 번씩 실행한다. goals 가 있으면 드론마다 고정 목표 (goto_each),
goal 이 있으면 편대 중심 목표 (goto). script 가 없으면 formations 의 goal 을 0 s 에 보낸다.
결과 행의 legs / legs_done 은 각 항목이 받아들여진 뒤 그 구간 안에 모든 드론이 도착했는지 센 값이다.
"""
import argparse
import csv
import hashlib
import math
import sys
import tempfile
from pathlib import Path

from . import metrics
from .engine import PER_FORMATION, Sim12
from .world import World, load_scenario

REACH_M = 0.3   # 구간 끝에 모든 드론이 이 안이면 "근접" (노트북 reach 와 같다)
PLANT = Path(__file__).resolve().parent / "params" / "plant_20261201.json"
SUMMARY_COLS = [("contacts", "접촉"), ("safety_violations", "안전거리 위반"), ("min_center_intra", "편대 안 최소 거리"),
                ("min_center_inter", "편대 사이 최소 거리"), ("formation_err_max", "편대 오차 최대")]


def _centers(sc):
    if "start_centers" in sc:
        return [tuple(c) for c in sc["start_centers"]]
    return [tuple(f["start_center"]) for f in sc["formations"]]


def _script(sc):
    if sc.get("script"):
        items = list(sc["script"])
    else:
        items = [{"t_s": 0.0, "formation": i, "goal": f["goal"]} for i, f in enumerate(sc.get("formations", []))]
    return sorted(items, key=lambda it: it["t_s"])


def _apply(sim, item):
    f = item.get("formation", 0)
    if "goals" in item:
        return sim.goto_each(f, [tuple(q) for q in item["goals"]])
    x, y = item["goal"]
    return sim.goto(f, x, y)


def _near(sim, f, goals):
    """편대 f 드론 모두의 참 위치가 목표에서 REACH_M 안인가 (펌웨어 도착 플래그와 별개)."""
    truth = sim.truth_user()[f * PER_FORMATION:(f + 1) * PER_FORMATION]
    return all(math.dist((t[0], t[1]), g) < REACH_M for t, g in zip(truth, goals))


def _close(sim, leg, stop):
    leg["stop"] = stop
    leg["near"] = bool(leg["ok"]) and _near(sim, leg["f"], leg["goals"])


def run_one(sc, seed, cross, loss, work_dir, deadlock=None):
    """장면 dict 하나를 돌려 결과 dict 를 돌려준다 (벽시계 시간은 쓰지 않는다)."""
    world = World(s=sc["s"], inset=sc.get("inset", 1.0), obstacles=sc["obstacles"], fence_user=sc.get("fence_user"))
    centers = _centers(sc)
    sim = Sim12(world, n_formations=len(centers), seed=seed, loss=loss, uwb_profile=sc["uwb_profile"],
                cross=cross, out_dir=work_dir, start_centers=centers,
                deadlock=sc.get("deadlock", True) if deadlock is None else deadlock)
    if not sim.prepare():
        raise RuntimeError(f"시동 실패 (seed {seed}, cross {cross}, loss {loss})")
    t0 = sim.sw.now
    if sc.get("silence"):      # 드론 한 대가 방송을 멈춘다 (시각은 시동 완료 시점 기준)
        z = sc["silence"]
        sim.sw.silence(z["tag"], t0 + z["t_s"] * 1000, t0 + (z["t_s"] + z["dur_s"]) * 1000)
    pending = _script(sc)
    legs = []                 # 항목 하나 = 구간 하나: start/stop (ms), ok (받아들여짐), goals, near
    refused = 0
    for _ in range(int(round(sc["T_s"] / sim.dt))):
        while pending and (sim.sw.now - t0) / 1000 >= pending[0]["t_s"] - 1e-9:
            item = pending.pop(0)
            why = _apply(sim, item)
            refused += why is not None
            f = item.get("formation", 0)
            for leg in legs:                      # 같은 편대의 앞 구간만 닫는다 (다른 편대의 구간은 계속)
                if leg["f"] == f and leg["stop"] is None:
                    _close(sim, leg, sim.sw.now)
            goals = [tuple(q) for q in item["goals"]] if "goals" in item else (
                sim.laptops[f].finals_user if why is None else None)
            legs.append({"start": sim.sw.now, "ok": why is None, "goals": goals, "stop": None, "near": False,
                         "f": f})
        sim.step()
    for leg in legs:
        if leg["stop"] is None:
            _close(sim, leg, sim.sw.now)
    for _ in pending:
        legs.append({"start": None, "ok": False, "goals": None, "stop": None, "near": False, "f": 0})
    legs_done = 0
    for leg in legs:
        if leg["ok"] and all(a is not None for a in sim.laptops[leg["f"]].arrivals(leg["start"], leg["stop"])):
            legs_done += 1

    m = metrics.compute(sim, sim.goals_user, since_ms=t0)
    row = {"scenario": sc["name"], "seed": seed, "cross": cross, "loss": loss, "s": sc["s"],
           "uwb_profile": sc["uwb_profile"],
           "plant_sha": hashlib.sha256(PLANT.read_bytes()).hexdigest()[:12],
           "legs": len(legs), "legs_done": legs_done, "legs_near": sum(leg["near"] for leg in legs),
           "refused": refused}
    row.update(m)
    return row


def _fmt(v):
    if v is None:
        return ""
    if isinstance(v, float):
        return round(v, 4)
    if isinstance(v, list):
        return ";".join(str(_fmt(x)) for x in v)
    return v


def write_csv(rows, path):
    cols = list(rows[0].keys())
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for r in rows:
            w.writerow({k: _fmt(v) for k, v in r.items()})


def _stat(vals, worst):
    vals = [v for v in vals if v is not None]
    if not vals:
        return "-"
    return f"{sum(vals) / len(vals):.3f} / {worst(vals):.3f}"


def _failures(r):
    why = []
    if r["legs_done"] < r["legs"]:
        why.append(f"도착 {r['legs_done']}/{r['legs']}")
    if r["contacts"] > 0:
        why.append(f"접촉 {r['contacts']}")
    if r["deadlock"]:
        why.append("교착")
    return why


def write_summary(rows, path, sc):
    lines = [f"# {sc['name']} 배치 결과", "", f"- 시험 시간 T_s = {sc['T_s']} s, 장면 s = {sc['s']}, UWB = {sc['uwb_profile']}",
             f"- 실행 수 = {len(rows)}. 칸은 평균 / 최악 (최소 거리는 최소가 최악)",
             "- 구간 도착 = 펌웨어 ttd_arrived 가 구간 안에 모두 찍힘. 구간 근접 = 구간 끝에 모든 드론이 참 위치로 0.3 m 안",
             "- 편대 오차는 목표가 편대 모양이 아닐 때 (돌아 바꾸기) 의미가 없다", "",
             "| 교차 | 손실 | 실행 | 구간 도착 | 구간 근접 | " + " | ".join(name for _, name in SUMMARY_COLS) + " |",
             "|---|---|---|---|---|" + "---|" * len(SUMMARY_COLS)]
    groups = {}
    for r in rows:
        groups.setdefault((r["cross"], r["loss"]), []).append(r)
    for (cross, loss), rs in groups.items():
        cells = []
        for key, _ in SUMMARY_COLS:
            worst = min if key.startswith("min_") else max
            cells.append(_stat([r[key] for r in rs], worst))
        legs = sum(r["legs"] for r in rs)
        lines.append(f"| {'on' if cross else 'off'} | {loss} | {len(rs)} | {sum(r['legs_done'] for r in rs)}/{legs} | "
                     f"{sum(r['legs_near'] for r in rs)}/{legs} | " + " | ".join(cells) + " |")
    failed = [(r, _failures(r)) for r in rows if _failures(r)]
    lines += ["", "## 실패한 실행", ""]
    lines += [f"- seed {r['seed']}, 교차 {'on' if r['cross'] else 'off'}, 손실 {r['loss']}: {', '.join(w)}"
              for r, w in failed] or ["없음"]
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")


def parse_seeds(text):
    if "-" in text:
        a, b = text.split("-")
        return list(range(int(a), int(b) + 1))
    return [int(text)]


def main(argv=None):
    ap = argparse.ArgumentParser(description="sim12 배치 실행")
    ap.add_argument("scenario")
    ap.add_argument("--seeds", default="1-1", help="예: 1-10 또는 3")
    ap.add_argument("--out", required=True)
    ap.add_argument("--cross", choices=["on", "off", "both"], help="기본은 장면 값")
    ap.add_argument("--loss", help="쉼표로 나열, 예: 0,0.005,0.05,0.2. 기본은 장면 값")
    ap.add_argument("--work-dir", help="DLL 빌드와 실행별 복사본 폴더 (기본: 임시 폴더). 한 번 실행하는 동안 DLL 은 한 번만 빌드한다")
    ap.add_argument("--deadlock", choices=["on", "off"], help="시뮬레이션 노트북의 교착 풀기. 기본은 장면 값 (없으면 on)")
    ap.add_argument("--T-s", type=float, dest="T_s", help="시험 시간 덮어쓰기 (초)")
    a = ap.parse_args(argv)

    sc = load_scenario(a.scenario)
    if a.T_s is not None:
        sc["T_s"] = a.T_s
    crosses = {"on": [True], "off": [False], "both": [True, False]}[a.cross] if a.cross else [sc["cross"]]
    losses = [float(x) for x in a.loss.split(",")] if a.loss else [sc["loss"]]
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    work = Path(a.work_dir) if a.work_dir else Path(tempfile.mkdtemp(prefix="sim12_run_"))
    work.mkdir(parents=True, exist_ok=True)
    rows = []
    for cross in crosses:
        for loss in losses:
            for seed in parse_seeds(a.seeds):
                rows.append(run_one(sc, seed, cross, loss, work, None if not a.deadlock else a.deadlock == "on"))
                print(f"seed {seed} cross {cross} loss {loss}: legs {rows[-1]['legs_done']}/{rows[-1]['legs']}", flush=True)
    write_csv(rows, out / "runs.csv")
    write_summary(rows, out / "summary.md", sc)
    print(out / "runs.csv")
    return 0


if __name__ == "__main__":
    sys.exit(main())
