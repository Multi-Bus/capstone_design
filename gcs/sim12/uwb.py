"""UWB 거리 오차: 앵커별 편향 + 가우스 잡음. ttd_multisim 의 ranger(k, true_mm, rng) 자리에 make_ranger 로 넣는다.

rng 인자는 무시한다. 잡음은 UwbModel 이 받은 rng 로 뽑는다.
"""

PROFILES = {
    # 편향 없음, σ 30 mm 는 가정. Task 8 이 12-01 비행 잔차로 맞춘다.
    "flight_20261201": {"bias_mm": {1: 0, 2: 0, 3: 0}, "sigma_mm": {1: 30, 2: 30, 3: 30}},
    # 11-24 실측: 앵커별 편향 A1 -73, A2 -170, A3 +20 mm, σ 19, 15, 13 mm
    "laser_20261124": {"bias_mm": {1: -73, 2: -170, 3: 20}, "sigma_mm": {1: 19, 2: 15, 3: 13}},
}


class UwbModel:
    def __init__(self, profile, rng):
        self.p = PROFILES[profile]
        self.rng = rng

    def range_mm(self, anchor_k, true_mm):
        p = self.p
        return int(round(true_mm + p["bias_mm"][anchor_k] + self.rng.gauss(0, p["sigma_mm"][anchor_k])))


def make_ranger(model):
    return lambda k, true_mm, rng: model.range_mm(k, true_mm)
