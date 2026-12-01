"""UWB 거리 오차: 앵커별 편향 + 가우스 잡음. ttd_multisim 의 ranger(k, true_mm, rng) 자리에 make_ranger 로 넣는다.

rng 인자는 무시한다. 잡음은 UwbModel 이 받은 rng 로 뽑는다.
"""

PROFILES = {
    # 편향은 실측 기준이 없어 0. σ 47 mm = 12-01 060527 태그 결과 (status 0) 위치 잔차 중앙값 0.047 m 를 거리 잡음으로 근사.
    # poll_loss 0.022 = 12-01 060527 UWB 줄 2,484개 중 결과 skip 또는 status ≠ 0 인 비율 (약 2.2%).
    "flight_20261201": {"bias_mm": {1: 0, 2: 0, 3: 0}, "sigma_mm": {1: 47, 2: 47, 3: 47}, "poll_loss": 0.022},
    # 11-24 실측: 앵커별 편향 A1 -73, A2 -170, A3 +20 mm, σ 19, 15, 13 mm
    "laser_20261124": {"bias_mm": {1: -73, 2: -170, 3: 20}, "sigma_mm": {1: 19, 2: 15, 3: 13}},
}


class UwbModel:
    def __init__(self, profile, rng):
        self.p = PROFILES[profile]
        self.rng = rng
        self.poll_loss = self.p.get("poll_loss", 0.0)   # 폴 한 번이 빠질 비율 (Swarm 의 poll_loss 로 넘긴다)

    def range_mm(self, anchor_k, true_mm):
        p = self.p
        return int(round(true_mm + p["bias_mm"][anchor_k] + self.rng.gauss(0, p["sigma_mm"][anchor_k])))


def make_ranger(model):
    return lambda k, true_mm, rng: model.range_mm(k, true_mm)
