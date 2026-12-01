"""시험장: 좌표 변환, 앵커 확대, 비행 구역 직사각형, 정지 장애물 검사, 장면 JSON 읽기.

좌표: 사용자 (x, y), 원점 O = 앵커 삼각형 안의 바닥 점. 태그 지도 (앞, 오른쪽) = (사용자 y, 사용자 x).
"""
import json
import math
from pathlib import Path

from ._tag import tm

ANCHORS_USER = {1: (3.263, 4.648, 2.48), 2: (-3.409, 3.300, 2.40), 3: (0.879, -6.710, 2.50)}  # anchors_20261201d.csv (실측)
_SLOTS_A_RAW = [(1.5, 0.7), (1.5, -1.1), (0.6, -2.47), (-0.6, -1.27), (-1.5, 0.7), (0.0, 1.7)]  # 드론 1~6 자리
_CX = sum(x for x, _ in _SLOTS_A_RAW) / 6
_CY = sum(y for _, y in _SLOTS_A_RAW) / 6
SLOTS_A_USER = [(x - _CX, y - _CY) for x, y in _SLOTS_A_RAW]  # 6대 중심 기준
SLOTS_B_USER = [(-x, y) for x, y in SLOTS_A_USER]  # 편대 B: x -> -x 거울

R_A = tm.ROOM_PARAMS[0]  # TT-D-ERG 기본 R_a = 0.25 m
CLEAR = 0.5  # 장애물 가장자리와 기체 중심 사이 여유 (가정)
OBS_MAX = 8
OBS_R_MAX = 2.0
COORD_MAX = 32.0  # 방송 좌표 한계 (int16 mm)


def user_to_map(p):
    return (p[1], p[0]) + tuple(p[2:])


def map_to_user(q):
    return (q[1], q[0]) + tuple(q[2:])


def scale_anchors(s):
    out = {k: (s * x, s * y, z) for k, (x, y, z) in ANCHORS_USER.items()}
    for k, (x, y, _) in out.items():
        if abs(x) > COORD_MAX or abs(y) > COORD_MAX:
            raise ValueError(f"앵커 {k} 좌표가 ±32 m 를 넘습니다 (s={s})")
    return out


def _inset_halfplanes(tri, inset):
    """삼각형 변에서 inset 안쪽에 있는 점의 조건 nx*x + ny*y >= t 를 세 개 만든다."""
    gx = sum(p[0] for p in tri) / 3
    gy = sum(p[1] for p in tri) / 3
    out = []
    for i in range(3):
        (x1, y1), (x2, y2) = tri[i], tri[(i + 1) % 3]
        ex, ey = x2 - x1, y2 - y1
        length = math.hypot(ex, ey)
        nx, ny = -ey / length, ex / length
        if nx * (gx - x1) + ny * (gy - y1) < 0:
            nx, ny = -nx, -ny
        out.append((nx, ny, nx * x1 + ny * y1 + inset))
    return out


def _y_range(x, halfplanes):
    """세로선 x 위에서 조건을 만족하는 y 구간 (닫힌 구간, 없으면 None)."""
    lo, hi = -math.inf, math.inf
    for nx, ny, t in halfplanes:
        r = t - nx * x
        if ny > 1e-12:
            lo = max(lo, r / ny)
        elif ny < -1e-12:
            hi = min(hi, r / ny)
        elif nx * x < t:
            return None
    return lo, hi


def max_rect_in_triangle(tri, inset, step=0.1):
    """삼각형 안쪽(변에서 inset 이상)에 들어가는 축 정렬 직사각형 중 넓이가 가장 큰 것 (xmin, xmax, ymin, ymax)."""
    hps = _inset_halfplanes(tri, inset)
    xs = [x for x, _ in tri]
    grid = [round(k * step, 6) for k in range(math.ceil(min(xs) / step), math.floor(max(xs) / step) + 1)]
    best, best_area = None, -1.0
    for i, x0 in enumerate(grid):
        r0 = _y_range(x0, hps)
        if r0 is None:
            continue
        for x1 in grid[i + 1:]:
            r1 = _y_range(x1, hps)
            if r1 is None:
                continue
            lo, hi = max(r0[0], r1[0]), min(r0[1], r1[1])
            ymin = math.ceil(lo / step - 1e-9) * step
            ymax = math.floor(hi / step + 1e-9) * step
            if ymax <= ymin:
                continue
            a = (x1 - x0) * (ymax - ymin)
            if a > best_area:
                best, best_area = (x0, x1, round(ymin, 6), round(ymax, 6)), a
    return best


def default_centers(world, n):
    xmin, xmax, ymin, ymax = world.fence_user
    cx, cy, h = (xmin + xmax) / 2, (ymin + ymax) / 2, ymax - ymin
    if n == 1:
        return [(cx, cy)]
    if n == 2:                       # 두 편대는 긴 쪽(y)으로 나란히: 가로로 두면 바깥 기체가 벽에서 0.55 m 안쪽에 선다
        return [(cx, cy - h / 4), (cx, cy + h / 4)]
    raise ValueError("편대는 1 또는 2개")


class World:
    def __init__(self, s=3.0, inset=1.0, obstacles=(), fence_user=None):
        self.s = s
        self.inset = inset
        self.anchors_user = scale_anchors(s)
        self.anchors_map = {k: user_to_map(v) for k, v in self.anchors_user.items()}
        if fence_user is None:
            fence_user = max_rect_in_triangle([(x, y) for x, y, _ in self.anchors_user.values()], inset)
        self.fence_user = tuple(fence_user)
        xmin, xmax, ymin, ymax = self.fence_user
        self.fence_map = (ymin, ymax, xmin, xmax)
        self.obstacles = []  # (x, y, r) 사용자 좌표
        for x, y, r in obstacles:
            why = self.add_obstacle(x, y, r)
            if why:
                raise ValueError(why)

    def check_obstacle(self, x, y, r, occupied=()):
        """거부 이유 문자열, 통과하면 None. occupied = 출발 자리와 기체 위치 (사용자 좌표)."""
        if len(self.obstacles) >= OBS_MAX:
            return "장애물은 8개까지입니다"
        if not 0 < r <= OBS_R_MAX:
            return "장애물 반지름은 2 m 이하여야 합니다"
        xmin, xmax, ymin, ymax = self.fence_user
        if x - r < xmin or x + r > xmax or y - r < ymin or y + r > ymax:
            return "장애물이 비행 구역 밖입니다"
        for ox, oy, orr in self.obstacles:
            if math.hypot(x - ox, y - oy) < r + orr:
                return "다른 장애물과 겹칩니다"
        for px, py in occupied:
            if math.hypot(x - px, y - py) - r < R_A + CLEAR:
                return "기체나 출발 자리와 너무 가깝습니다"
        return None

    def add_obstacle(self, x, y, r, occupied=()):
        why = self.check_obstacle(x, y, r, occupied)
        if why is None:
            self.obstacles.append((x, y, r))
        return why


def load_scenario(path):
    d = json.loads(Path(path).read_text(encoding="utf-8"))
    d["obstacles"] = [(o["x"], o["y"], o["r"]) for o in d["obstacles"]]
    d["formations"] = [{"start_center": tuple(f["start_center"]), "goal": tuple(f["goal"])}
                       for f in d.get("formations", [])]
    return d
