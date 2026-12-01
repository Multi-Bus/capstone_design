"""sim12 지표 (Task 4): 참 위치(Swarm.truth, 20 ms 마다)를 사용자 좌표로 바꿔서 계산한다."""
import math

from .world import SLOTS_A_USER, SLOTS_B_USER, map_to_user

CONTACT_M = 0.20   # 접촉 (가정)
SAFETY_M = 0.50    # 안전거리 위반
DEADLOCK_V = 0.05  # 교착 판정 속도 (m/s)
FERR_OK_M = 0.3    # 편대 오차가 이 값 아래면 제자리 (회복 판정)


def recovery_s(series, thr=FERR_OK_M):
    """series: [(s, 평균 편대 오차)]. 처음 thr 아래로 내려간 뒤 thr 이상으로 머문 가장 긴 시간 (s). 한 번도 내려가지 않으면 0."""
    best, start, seen = 0.0, None, False
    for t, e in series:
        if e < thr:
            seen = True
            if start is not None:
                best = max(best, t - start)
                start = None
        elif seen and start is None:
            start = t
    if start is not None:
        best = max(best, series[-1][0] - start)
    return best


def count_events(dists, thr):
    """거리 열에서 thr 아래로 들어간 횟수 (들어간 뒤 나올 때까지 한 번)"""
    n, below = 0, False
    for d in dists:
        if d < thr and not below:
            n += 1
        below = d < thr
    return n


def event_secs(dists, thr, dt=0.02):
    """thr 아래로 들어간 구간마다 길이 (s). 참 위치는 20 ms 마다 기록된다."""
    out, n = [], 0
    for d in dists:
        if d < thr:
            n += 1
        elif n:
            out.append(n * dt)
            n = 0
    if n:
        out.append(n * dt)
    return out


def compute(sim, goals_user=None, since_ms=0):
    sw, world = sim.sw, sim.world
    n = sim.n
    pair_series = {}                  # (i, j) -> 거리 열
    intra, inter = [], []
    ferr = []
    ferr_series = {f: [] for f in range(sim.nf)}
    avoid_n = total_n = 0
    obs_clear = []
    fence_clear = []
    xmin, xmax, ymin, ymax = world.fence_user
    for ms, row in sw.truth:
        if ms < since_ms:
            continue
        pts = [map_to_user(r[:2]) for r in row]
        for i in range(n):
            x, y = pts[i]
            fence_clear.append(min(x - xmin, xmax - x, y - ymin, ymax - y))
            for ox, oy, r in world.obstacles:
                obs_clear.append(math.dist((x, y), (ox, oy)) - r)
        for i in range(n):
            for j in range(i + 1, n):
                dd = math.dist(pts[i], pts[j])
                pair_series.setdefault((i, j), []).append(dd)
                same = sim.formation_of(i) == sim.formation_of(j)
                (intra if same else inter).append(dd)
        for f in range(sim.nf):
            idx = [i for i in range(n) if sim.formation_of(i) == f]
            cx = sum(pts[i][0] for i in idx) / len(idx)
            cy = sum(pts[i][1] for i in idx) / len(idx)
            slots = SLOTS_A_USER if f == 0 else SLOTS_B_USER
            errs = []
            for i in idx:
                s = slots[i - f * len(idx)]
                errs.append(math.dist(pts[i], (cx + s[0], cy + s[1])))
            ferr.extend(errs)
            ferr_series[f].append((ms / 1000, sum(errs) / len(errs)))
    contacts = sum(count_events(v, CONTACT_M) for v in pair_series.values())
    safety = sum(count_events(v, SAFETY_M) for v in pair_series.values())
    secs = [x for v in pair_series.values() for x in event_secs(v, SAFETY_M)]

    arrival = [None] * n          # 마지막 goto 부터 도착까지 (s)
    issued = []                   # goto 를 보낸 편대의 도착 여부
    for f, lp in enumerate(sim.laptops):
        if lp.goal_user is None and lp.fixed is None:
            continue
        arr = lp.arrivals()
        for k, ms in enumerate(arr):
            if ms is not None:
                arrival[f * len(lp.drones) + k] = round((ms - lp.goto_ms) / 1000, 2)
        issued.append(lp.arrived)
    arrived = all(issued) if issued else None
    for d in sw.drones:
        for ms, p in d.tlines:
            if ms >= since_ms:
                total_n += 1
                avoid_n += int(p[12]) in (1, 2)

    last = sw.truth[-1][1] if sw.truth else []
    speed_end = max((math.hypot(r[2], r[3]) for r in last), default=0.0)
    final_err = None
    if goals_user is not None and last:
        final_err = max(math.dist(map_to_user(last[i][:2]), goals_user[i]) for i in range(n))

    return {
        "arrived": arrived,
        "arrival_s": arrival,
        "min_center_intra": min(intra) if intra else None,
        "min_center_inter": min(inter) if inter else None,
        "contacts": contacts,
        "safety_violations": safety,
        "safety_total_s": round(sum(secs), 2),      # 0.50 m 아래였던 시간 합 (모든 쌍)
        "safety_longest_s": round(max(secs, default=0.0), 2),
        "deadlock": arrived is False and speed_end < DEADLOCK_V,
        "formation_err_mean": sum(ferr) / len(ferr) if ferr else None,
        "formation_err_max": max(ferr) if ferr else None,
        "recovery_s": max((recovery_s(v) for v in ferr_series.values()), default=0.0),
        "final_err_max": final_err,
        "escapes": sum(len(lp.escapes) for lp in sim.laptops),
        "avoid_pct": round(100 * avoid_n / total_n, 1) if total_n else 0.0,
        "tube_exc": sw.tube_exc,
        "obstacle_clear_min": min(obs_clear) if obs_clear else None,
        "fence_clear_min": min(fence_clear) if fence_clear else None,
    }
