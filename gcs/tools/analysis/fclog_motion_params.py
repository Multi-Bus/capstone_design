"""움직임 값을 이미 있는 FC 로그에서 뽑는다 (비행을 더 하지 않고).
python -I fclog_motion_params.py <log.bin> [<log.bin> ...]

1) 비행 제어기가 스스로 지키는 한도 (PARM): GUIDED 속도 제어의 속도·가속도·저크, 기울기 한도
2) 수평 속도 고리의 지연: PSCN/PSCE 의 '원하는 속도'(DVN, DVE, 위치 오차를 고치려고 제어기가 낸 속도)와 실제 속도(VN, VE).
   (a) 서로 상관이 가장 큰 시간 차, (b) 1차 지연 모형 v' = (dv - v)/tau 로 맞춘 tau. 63 % 도달 시간 = tau
   공중에 있는 동안(CTUN.ThO > 0.15 이고 거리 센서 높이 0.5 m 이상)만 쓴다
3) 수직: 이륙 중 원하는 상승률(CTUN.DCRt)과 실제(CRt)의 상관 지연과 tau
4) 공중에서의 가속도 크기(PSC AN, AE), 속도 크기, 원하는 속도와 실제 속도의 차이(속도 추종 오차) 분포
"""
import math
import statistics as st
import sys

from pymavlink import mavutil

LIMIT_PARAMS = ("WPNAV_SPEED", "WPNAV_ACCEL", "WPNAV_SPEED_UP", "WPNAV_SPEED_DN", "WPNAV_ACCEL_Z", "PSC_JERK_XY",
                "PSC_JERK_Z", "PSC_VELXY_P", "PSC_VELXY_I", "PSC_VELXY_D", "PSC_POSXY_P", "ANGLE_MAX", "GUID_TIMEOUT",
                "GUID_OPTIONS", "LOIT_SPEED", "LOIT_ACC_MAX", "PILOT_SPEED_UP", "PILOT_TKOFF_ALT", "ATC_ACCEL_R_MAX",
                "ATC_ACCEL_P_MAX", "MOT_THST_HOVER", "LAND_SPD_MS")


def corr_lag(t, a, b, max_lag_s=1.0, step_s=0.02):
    """b 가 a 보다 얼마나 늦는지: 같은 시각 격자로 맞춘 뒤 상관이 가장 큰 지연(s)"""
    if len(t) < 50:
        return float("nan"), float("nan")
    t0, t1 = t[0], t[-1]
    grid = [t0 + k * step_s for k in range(int((t1 - t0) / step_s))]

    def resample(v):
        out, j = [], 0
        for g in grid:
            while j + 1 < len(t) and t[j + 1] <= g:
                j += 1
            out.append(v[j])
        return out
    A, Bv = resample(a), resample(b)
    ma, mb = st.fmean(A), st.fmean(Bv)
    A = [x - ma for x in A]
    Bv = [x - mb for x in Bv]
    best = (-2.0, 0.0)
    for k in range(0, int(max_lag_s / step_s) + 1):
        n = len(A) - k
        if n < 50:
            break
        num = sum(A[i] * Bv[i + k] for i in range(n))
        den = math.sqrt(sum(A[i] ** 2 for i in range(n)) * sum(Bv[i + k] ** 2 for i in range(n))) or 1e-12
        c = num / den
        if c > best[0]:
            best = (c, k * step_s)
    return best[1], best[0]


def fit_tau(t, dv, v):
    """v(k+1) = v(k) + dt/tau (dv(k) - v(k)) 를 최소제곱으로 맞춘 tau (s)"""
    num = den = 0.0
    for k in range(len(t) - 1):
        dt = t[k + 1] - t[k]
        if not 0.0 < dt < 0.2:
            continue
        x = (dv[k] - v[k]) * dt
        y = v[k + 1] - v[k]
        num += x * x
        den += x * y
    return num / den if den > 0 else float("nan")


def analyze(path):
    m = mavutil.mavlink_connection(path, dialect="ardupilotmega")
    parm, psn, pse, ctun, rf = {}, [], [], [], []
    while True:
        r = m.recv_match(type=["PARM", "PSCN", "PSCE", "CTUN", "RFND"], blocking=False)
        if r is None:
            break
        k = r.get_type()
        if k == "PARM":
            parm[r.Name] = r.Value
            continue
        t = r.TimeUS / 1e6
        if k == "PSCN":
            psn.append((t, r.DVN, r.VN, r.AN))
        elif k == "PSCE":
            pse.append((t, r.DVE, r.VE, r.AE))
        elif k == "CTUN":
            ctun.append((t, r.ThO, r.DCRt, r.CRt, r.Alt))
        elif k == "RFND":
            rf.append((t, r.Dist))
    print(f"\n===== {path}")
    print("한도 (PARM): " + ", ".join(f"{k} {parm[k]:g}" for k in LIMIT_PARAMS if k in parm))

    def airborne(t):
        # 가장 가까운 CTUN 과 RFND 로 판단
        lo, hi = 0, len(ctun) - 1
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if ctun[mid][0] <= t:
                lo = mid
            else:
                hi = mid - 1
        c = ctun[lo] if ctun else None
        lo, hi = 0, len(rf) - 1
        while rf and lo < hi:
            mid = (lo + hi + 1) // 2
            if rf[mid][0] <= t:
                lo = mid
            else:
                hi = mid - 1
        h = rf[lo][1] if rf else 0.0
        return c is not None and c[1] > 0.15 and h >= 0.5

    for name, rows in (("북(N)", psn), ("동(E)", pse)):
        air = [x for x in rows if airborne(x[0])]
        if len(air) < 100:
            print(f"수평 {name}: 공중(높이 0.5 m 이상) 자료가 모자람 ({len(air)}개)")
            continue
        t = [x[0] for x in air]
        dv = [x[1] for x in air]
        v = [x[2] for x in air]
        a = [x[3] for x in air]
        lag, c = corr_lag(t, dv, v)
        tau = fit_tau(t, dv, v)
        err = [vi - di for vi, di in zip(v, dv)]
        print(f"수평 {name}: 공중 {t[-1] - t[0]:.0f} s 중 {len(air)}개 | 원하는 속도 -> 실제 속도 상관 지연 {lag:.2f} s "
              f"(상관 {c:.2f}), 1차 지연 tau {tau:.2f} s | 속도 크기 최대 {max(abs(x) for x in v):.2f} m/s, "
              f"추종 오차 std {st.pstdev(err):.3f} m/s | 가속도 |a| 99% {sorted(abs(x) for x in a)[int(0.99 * len(a))]:.2f} "
              f"최대 {max(abs(x) for x in a):.2f} m/s²")
    # 이륙: 원하는 상승률이 0.1 m/s 넘게 오른 뒤의 구간
    up = [x for x in ctun if x[2] > 0.1 and x[1] > 0.1]
    if len(up) > 30:
        t = [x[0] for x in up]
        lag, c = corr_lag(t, [x[2] for x in up], [x[3] for x in up], max_lag_s=1.5)
        tau = fit_tau(t, [x[2] for x in up], [x[3] for x in up])
        print(f"수직(상승 중 {len(up)}개): 원하는 상승률 -> 실제 상관 지연 {lag:.2f} s (상관 {c:.2f}), 1차 지연 tau {tau:.2f} s, "
              f"원하는 상승률 최대 {max(x[2] for x in up):.2f} m/s, 실제 최대 {max(x[3] for x in up):.2f} m/s")


for p in sys.argv[1:]:
    analyze(p)
