"""실측 로그로 흔들림 값 맞추기와 검증 (sim12 Task 8).

python -m gcs.sim12.fit_plant --fit <12-01 060527 로그 폴더> --check <검증 폴더> --sd <SD 기록 폴더> --out <json>

- fit_response(cmd, meas): 명령 → 측정 속도의 죽은 시간 + 1차 지연 + 가속 한도를 격자 탐색으로 맞춘다.
  명령 기록이 있을 때만 쓴다 (12-01 trace 의 cmd_vx 는 태그 제어 중 비어 있다).
- fit_ar1(series, dt): 평균을 뺀 뒤 표준편차 = sigma, 1칸 자기상관 = exp(-dt/tau_c) 로 tau_c.
- 호버 구간: 무장, 높이가 구간 중앙값 ±0.15 m, 수평 속도(또는 목표 거리) 작음, 2 s 이상 이어짐.
"""
import argparse
import bisect
import csv
import json
import math
import statistics
from pathlib import Path

import numpy as np

HOVER_BAND_M = 0.15
HOVER_MIN_S = 2.0
HOVER_V_MAX = 0.05
HOVER_D_MAX = 0.15


# ---------- 응답 맞춤 (명령 열이 있을 때) ----------

def fit_response(cmd, meas, dt=0.01):
    """cmd: [(t, v)] 명령 (바뀔 때 적음), meas: [(t, v)] 측정 속도.
    모델: 목표 = 명령(t - dead), v' = clamp((목표 - v) / tau, ±accel_max). 격자: dead 0~600 ms (20 ms), tau 0.05~0.60 (0.01 s), accel 1.0~4.0 (0.25)."""
    ct = np.array([c[0] for c in cmd], float)
    cv = np.array([c[1] for c in cmd], float)
    mt = np.array([m[0] for m in meas], float)
    mv = np.array([m[1] for m in meas], float)
    grid = np.arange(mt[0], mt[-1] + 1e-9, dt)
    dead = np.arange(0, 601, 20) / 1000.0
    taus = np.arange(0.05, 0.6001, 0.01)
    accs = np.arange(1.0, 4.0001, 0.25)
    idx = np.searchsorted(ct, grid[None, :] - dead[:, None], side="right") - 1
    tgt = np.where(idx >= 0, cv[np.clip(idx, 0, len(cv) - 1)], 0.0)          # (nD, nG)
    k_meas = np.rint((mt - mt[0]) / dt).astype(int)
    at = {}
    for k, val in zip(k_meas, mv):
        if 0 <= k < len(grid):
            at.setdefault(int(k), []).append(val)
    TAU = taus[None, :, None]
    ACC = accs[None, None, :]
    v = np.zeros((len(dead), len(taus), len(accs)))
    sse = np.zeros_like(v)
    n = 0
    for i in range(len(grid)):
        acc = np.clip((tgt[:, i][:, None, None] - v) / TAU, -ACC, ACC)
        v = v + acc * dt
        for val in at.get(i, ()):
            sse += (v - val) ** 2
            n += 1
    rmse = np.sqrt(sse / max(n, 1))
    j = np.unravel_index(int(np.argmin(rmse)), rmse.shape)
    return {"dead_ms": int(round(dead[j[0]] * 1000)), "tau": float(taus[j[1]]),
            "accel_max": float(accs[j[2]]), "rmse": float(rmse[j])}


# ---------- 흔들림 AR(1) ----------

def fit_ar1(series, dt, max_lag_s=1.0):
    """평균을 뺀 계열: sigma = 표준편차. 자기상관 ρ(k) 의 로그를 k 에 대해 직선 맞춤 (ρ > 0.05 인 k 만),
    기울기 = ln φ → tau_c = -dt / 기울기. 백색 잡음이 섞여도 기울기는 그대로 남는다 (1칸 추정은 낮게 나온다)."""
    x = np.asarray(series, float)
    x = x - x.mean()
    sigma = float(x.std())
    c0 = float(np.dot(x, x))
    kmax = max(2, min(int(max_lag_s / dt), len(x) // 4))
    ks = np.arange(1, kmax + 1)
    rho = np.array([np.dot(x[:-k], x[k:]) / c0 for k in ks])
    use = rho > 0.2
    if use.sum() < 2:
        return {"sigma": sigma, "tau_c": float("nan")}
    slope = np.polyfit(ks[use] * dt, np.log(rho[use]), 1)[0]
    return {"sigma": sigma, "tau_c": float(-1.0 / slope)}


# ---------- 로그 읽기 ----------

def wall_s(text):
    """'06:06:11.228' -> 초 (하루 안)"""
    h, m, s = text.split(":")
    return int(h) * 3600 + int(m) * 60 + float(s)


def _f(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return float("nan")


def _runs(t, ok, min_s, max_gap=1.0):
    """ok 가 이어진 구간 (인덱스 목록)으로, 시간 길이가 min_s 이상인 것만. 표본 사이가 max_gap 초 넘게 비면 끊는다."""
    out, cur = [], []
    for i, good in enumerate(ok):
        if good and cur and t[i] - t[cur[-1]] > max_gap:
            if t[cur[-1]] - t[cur[0]] >= min_s:
                out.append(cur)
            cur = []
        if good:
            cur.append(i)
        else:
            if cur and t[cur[-1]] - t[cur[0]] >= min_s:
                out.append(cur)
            cur = []
    if cur and t[cur[-1]] - t[cur[0]] >= min_s:
        out.append(cur)
    return out


def _uwb_height_at(uwb_path):
    """UWB 줄의 (wall 초, 높이 m) 목록. trace 가 그 뒤로도 높이를 찍는 구간(착륙 뒤 등)을 거르는 데 쓴다."""
    out = []
    for r in csv.DictReader(open(uwb_path, newline="", encoding="utf-8")):
        out.append((wall_s(r["wall"]), _f(r["height"])))
    out.sort()
    return out


def _flying_at(uwb, t, tol=1.0):
    """t 에 가장 가까운 UWB 줄의 높이가 0.5 m 넘는지 (tol 초 안)"""
    k = bisect.bisect_left(uwb, (t,))
    best = None
    for j in (k - 1, k):
        if 0 <= j < len(uwb) and (best is None or abs(uwb[j][0] - t) < abs(uwb[best][0] - t)):
            best = j
    return best is not None and abs(uwb[best][0] - t) <= tol and uwb[best][1] > 0.5


def trace_hover(path, uwb_path):
    """12-01 trace (약 4~5 Hz): 비행 = GUIDED 이고 높이 > 0.5 m. 호버 = 목표 거리 < 0.15 m 와 높이 ±0.15 m.
    반환: 구간마다 {"t": [...], "h": [...], "x": [...], "y": [...], "w0", "w1"} (wall 초)"""
    rows = list(csv.DictReader(open(path, newline="", encoding="utf-8")))
    uwb = _uwb_height_at(uwb_path)
    fl = [r for r in rows if r["mode"] == "GUIDED" and _f(r["height"]) > 0.5
          and _flying_at(uwb, wall_s(r["wall"]))]
    if not fl:
        return []
    med = statistics.median(_f(r["height"]) for r in fl)
    t = [wall_s(r["wall"]) for r in fl]
    h = [_f(r["height"]) for r in fl]
    ok = [abs(hh - med) <= HOVER_BAND_M and _f(r["dist"]) < HOVER_D_MAX for hh, r in zip(h, fl)]
    segs = []
    for run in _runs(t, ok, HOVER_MIN_S):
        segs.append({"t": [t[i] for i in run], "h": [h[i] for i in run],
                     "x": [_f(fl[i]["x"]) for i in run], "y": [_f(fl[i]["y"]) for i in run],
                     "w0": t[run[0]], "w1": t[run[-1]]})
    return segs


def att_in(path, w0, w1):
    """att.csv 에서 wall 시각이 [w0, w1] 안인 roll, pitch (deg)"""
    out = []
    for r in csv.DictReader(open(path, newline="", encoding="utf-8")):
        if r["time"] and w0 <= wall_s(r["time"]) <= w1:
            out.append((_f(r["roll_deg"]), _f(r["pitch_deg"])))
    return out


def sd_hover(path):
    """11-30 SD 기록 (C 줄, 프레임 1 = 20 ms, 50 Hz). 무장 + GUIDED(모드 4) + 위치 있음 + |v| < 0.05 m/s.
    반환: 구간마다 {"t", "h", "x", "y", "roll", "pitch"} (초 단위는 프레임 × 0.02)"""
    rows = []
    with open(path, "rb") as fh:
        for raw in fh:
            if not raw.startswith(b"C,"):
                continue
            f = raw.decode("ascii", "replace").strip().split(",")
            if len(f) < 20 or not f[1].isdigit() or f[2] == "" or f[8] == "":
                continue
            if f[13] == "4" and f[14] == "1":
                rows.append(f)
    segs = []
    sessions, cur = [], []
    for f in rows:                                   # 프레임 간격 10 이상이면 다른 비행
        if cur and int(f[1]) - int(cur[-1][1]) > 10:
            sessions.append(cur)
            cur = []
        cur.append(f)
    if cur:
        sessions.append(cur)
    for s in sessions:
        h = [-int(f[4]) / 1000.0 for f in s]
        med = statistics.median(h)
        t = [int(f[1]) * 0.02 for f in s]
        ok = [abs(hh - med) <= HOVER_BAND_M and abs(int(f[5])) < 1000 * HOVER_V_MAX and abs(int(f[6])) < 1000 * HOVER_V_MAX
              for hh, f in zip(h, s)]
        for run in _runs(t, ok, HOVER_MIN_S, max_gap=0.025):
            segs.append({"t": [t[i] for i in run], "h": [h[i] for i in run],
                         "x": [int(s[i][2]) / 1000.0 for i in run], "y": [int(s[i][3]) / 1000.0 for i in run],
                         "roll": [int(s[i][8]) / 100.0 for i in run], "pitch": [int(s[i][9]) / 100.0 for i in run]})
    return segs


def pooled_sigma(groups):
    """여러 구간: 구간마다 평균을 빼고 모은 표준편차"""
    ss, n = 0.0, 0
    for g in groups:
        g = [v for v in g if v == v]
        if len(g) < 2:
            continue
        m = statistics.fmean(g)
        ss += sum((v - m) ** 2 for v in g)
        n += len(g) - 1
    return math.sqrt(ss / n) if n else float("nan")


def tau_from_segments(segs, key, dt=0.02, min_len=HOVER_MIN_S):
    """구간마다 AR(1) 맞춤 → 상관 시간의 중앙값과 표준편차 합산"""
    taus = []
    for s in segs:
        if s["t"][-1] - s["t"][0] < min_len:
            continue
        x = s[key]
        taus.append(fit_ar1(x, dt)["tau_c"])
    return statistics.median(taus) if taus else float("nan"), len(taus)


# ---------- 검증: 호버 흔들림 시뮬 ----------

def sim_hover_sigma(params, seconds=60.0, seed=1, chunk_s=3.0):
    """JitterFC 를 1.0 m 에서 호버시키고 위치, 높이, roll, pitch 의 표준편차 (시뮬).
    실측 SD 호버 구간 (2~3 s, 구간 평균을 뺌) 과 같은 방식으로 재려고 50 Hz 로 뽑아 chunk_s 짜리로 나눠 구간 평균을 빼고 모은다."""
    import random
    from .plant import JitterFC
    fc = JitterFC((0.0, 0.0), 0.0, random.Random(seed), params, drift=(0.0, 0.0), fc_start=(0.0, 0.0))
    fc.armed = True
    fc.takeoff(1.0)
    for t in range(1, 6000):
        fc.step(0.001, t)
    cols = {"pos": [], "alt": [], "roll": [], "pitch": []}
    for t in range(6000, 6000 + int(seconds * 1000)):
        fc.step(0.001, t)
        if t % 20 == 0:
            r, p = fc.tilt()
            cols["pos"].append((fc.n, fc.e))
            cols["alt"].append(fc.alt)
            cols["roll"].append(r)
            cols["pitch"].append(p)
    m = int(chunk_s / 0.02)
    chunks = lambda x: [x[i:i + m] for i in range(0, len(x) - m + 1, m)]
    return {"pos": pooled_sigma(chunks([q[0] for q in cols["pos"]]) + chunks([q[1] for q in cols["pos"]])),
            "alt": pooled_sigma(chunks(cols["alt"])),
            "roll": pooled_sigma(chunks(cols["roll"])), "pitch": pooled_sigma(chunks(cols["pitch"]))}


# ---------- CLI ----------

SD_TAU_FILES = ["drone3_boot_line1256415.raw.log", "tag2_run5.raw.log"]
SD_CHECK_FILE = "tag2_run6.raw.log"
RESPONSE_KEYS = ("dead_ms", "tau", "accel_max", "creep")


def fit_folder(folder):
    """12-01 로그 폴더 (드론 1~6): 호버 구간마다 높이, roll, pitch, 위치 값 (구간 안 평균을 뺄 묶음)"""
    folder = Path(folder)
    h_g, tilt_g, xy_g, segs, resid, bad, total = [], [], [], [], [], 0, 0
    for d in range(1, 7):
        uwb_p = folder / f"n6_swarm_20261201_060527_d{d}_uwb.csv"
        for s in trace_hover(folder / f"n6_swarm_20261201_060527_d{d}_trace.csv", uwb_p):
            segs.append(s)
            h_g.append(s["h"])
            xy_g += [s["x"], s["y"]]
            att = att_in(folder / f"n6_swarm_20261201_060527_d{d}_att.csv", s["w0"], s["w1"])
            tilt_g += [[a for a, _ in att], [b for _, b in att]]
        for r in csv.DictReader(open(folder / f"n6_swarm_20261201_060527_d{d}_uwb.csv", newline="", encoding="utf-8")):
            total += 1
            if r["result"] == "tag" and r["status"] == "0":
                resid.append(_f(r["residual"]))
            else:
                bad += 1
    return {
        "alt_sigma_obs": pooled_sigma(h_g),
        "tilt_sigma_obs": pooled_sigma(tilt_g),
        "pos_sigma_obs": pooled_sigma(xy_g),
        "uwb_resid_med_m": statistics.median(resid) if resid else float("nan"),
        "poll_loss": bad / total if total else float("nan"),
        "n_segments": len(segs),
        "seg_seconds": [round(s["t"][-1] - s["t"][0], 1) for s in segs],
    }


def new_values(sd, taus, tilt_tau, cur):
    """맞춘 값 (출처 포함). 응답 값(죽은 시간, tau, 가속 한도, creep)은 11-29 값을 그대로 둔다."""
    new = {k: dict(v) for k, v in cur.items()}
    src = f"11-30 SD 50 Hz 호버 ({'·'.join(SD_TAU_FILES)}, 구간 평균을 뺀 표준편차)"
    new["pos_sigma"] = {"value": round(sd["pos"], 3), "source": "실측에서 계산 (" + src + " 위치 x, y)"}
    new["alt_sigma"] = {"value": round(sd["alt"], 4), "source": "실측에서 계산 (" + src + " 높이)"}
    new["tilt_sigma_deg"] = {"value": round(sd["tilt"], 2), "source": "실측에서 계산 (" + src + " roll·pitch 제곱평균)"}
    new["pos_tau"] = {"value": round((taus["x"] + taus["y"]) / 2, 3), "source": "실측에서 계산 (" + src + ")"}
    new["alt_tau"] = {"value": round(taus["h"], 3), "source": "실측에서 계산 (" + src + ")"}
    new["tilt_tau"] = {"value": round(tilt_tau, 3), "source": "실측에서 계산 (" + src + ")"}
    for k in RESPONSE_KEYS:
        new[k]["source"] = "11-29 실측에서 계산 값 유지 (명령 기록이 없어 다시 맞추지 못함)"
    return new


def sd_sigmas(segs):
    """SD 호버 구간 묶음의 위치(x, y), 높이, 기울기(roll·pitch 제곱평균) 표준편차"""
    roll, pitch = pooled_sigma([s["roll"] for s in segs]), pooled_sigma([s["pitch"] for s in segs])
    return {"pos": pooled_sigma([s["x"] for s in segs] + [s["y"] for s in segs]),
            "alt": pooled_sigma([s["h"] for s in segs]), "roll": roll, "pitch": pitch,
            "tilt": math.sqrt((roll ** 2 + pitch ** 2) / 2), "n_segments": len(segs)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fit", required=True, help="12-01 060527 로그 폴더")
    ap.add_argument("--check", required=True, help="검증 로그 폴더 (051558: 비행 기록 없음)")
    ap.add_argument("--sd", required=True, help="11-30 SD 기록 폴더 (results/2026-11-30_drone3)")
    ap.add_argument("--plant", default=str(Path(__file__).parent / "params" / "plant_20261201.json"))
    ap.add_argument("--out", default="", help="맞춘 값 JSON 을 쓸 곳 (비우면 화면에만)")
    a = ap.parse_args(argv)
    cur = json.loads(Path(a.plant).read_text(encoding="utf-8"))

    fit = fit_folder(a.fit)
    sd = Path(a.sd)
    tau_segs = []
    for name in SD_TAU_FILES:
        tau_segs += sd_hover(sd / name)
    taus, tau_n = {}, {}
    for key in ("h", "roll", "pitch", "x", "y"):
        taus[key], tau_n[key] = tau_from_segments(tau_segs, key)
    tilt_tau = statistics.median([taus["roll"], taus["pitch"]])

    sdf = sd_sigmas(tau_segs)
    real = sd_sigmas(sd_hover(sd / SD_CHECK_FILE))

    new = new_values(sdf, taus, tilt_tau, cur)
    sim = sim_hover_sigma(cur_values(new))
    ratio = {k: sim[k] / real[k] for k in ("pos", "alt", "roll", "pitch")}
    n_fl = 0
    for d in range(1, 7):
        p = Path(a.check) / f"n6_swarm_20261201_051558_d{d}_uwb.csv"
        if p.exists():
            n_fl += sum(1 for r in csv.DictReader(open(p, newline="", encoding="utf-8")) if _f(r["height"]) > 0.5)

    out = {
        "upper_bound_12_01_incl_control_and_uwb": {k: v for k, v in fit.items() if k != "seg_seconds"},
        "sd_fit": sdf,
        "seg_seconds": fit["seg_seconds"],
        "sd_tau": {**taus, **{k + "_n": v for k, v in tau_n.items()}, "tilt_tau_median": tilt_tau},
        "sd_check_real": real,
        "sim_check_with_new_params": sim,
        "sigma_ratio_sim_over_real": ratio,
        "check_flight_points_above_0p5m_051558": n_fl,
        "new": cur_values(new),
    }
    print(json.dumps(out, ensure_ascii=False, indent=1))
    if a.out:
        Path(a.out).write_text(json.dumps(new, ensure_ascii=False, indent=2), encoding="utf-8")
    return out


def cur_values(cur):
    return {k: v["value"] for k, v in cur.items()}


if __name__ == "__main__":
    main()
