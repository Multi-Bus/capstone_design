"""sim12 Task 2: 시험장 (좌표 변환, 앵커 확대, 비행 구역, 장애물 검사, 장면 읽기). 실행: python -m pytest -q tests/test_sim12_world.py"""
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gcs.sim12.world import (SLOTS_A_USER, World, default_centers, load_scenario,  # noqa: E402
                             map_to_user, scale_anchors, user_to_map)

SCENARIO = ROOT / "gcs" / "sim12" / "scenarios" / "single_obstacles.json"


def rect_corners(rect):
    xmin, xmax, ymin, ymax = rect
    return [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]


def area(rect):
    xmin, xmax, ymin, ymax = rect
    return (xmax - xmin) * (ymax - ymin)


def _seg_dist(p, a, b):
    (px, py), (ax, ay), (bx, by) = p, a, b
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def dist_to_triangle_edges(p, anchors_user):
    pts = [(x, y) for x, y, _ in anchors_user.values()]
    return min(_seg_dist(p, pts[i], pts[(i + 1) % 3]) for i in range(3))


def _inside_triangle(p, anchors_user):
    pts = [(x, y) for x, y, _ in anchors_user.values()]
    signs = []
    for i in range(3):
        (ax, ay), (bx, by) = pts[i], pts[(i + 1) % 3]
        signs.append((bx - ax) * (p[1] - ay) - (by - ay) * (p[0] - ax))
    return all(s >= 0 for s in signs) or all(s <= 0 for s in signs)


def test_roundtrip():
    assert map_to_user(user_to_map((1.0, 2.0))) == (1.0, 2.0)
    assert user_to_map((1.0, 2.0)) == (2.0, 1.0)
    assert map_to_user(user_to_map((1.0, 2.0, 2.4))) == (1.0, 2.0, 2.4)


def test_scale_keeps_angle_and_height():
    a = scale_anchors(3.0)
    assert a[1] == pytest.approx((9.789, 13.944, 2.48), abs=1e-3)
    assert a[3] == pytest.approx((2.637, -20.13, 2.50), abs=1e-3)


def test_scale_too_large_rejected():
    with pytest.raises(ValueError):
        scale_anchors(5.0)  # A3 y = -33.55 m


def test_rect_inside_triangle_with_inset():
    w = World(s=3.0, inset=1.0)
    for corner in rect_corners(w.fence_user):
        assert _inside_triangle(corner, w.anchors_user)
        assert dist_to_triangle_edges(corner, w.anchors_user) >= 1.0 - 0.1
    assert area(w.fence_user) > 100.0


def test_fence_map_order():
    w = World()
    xmin, xmax, ymin, ymax = w.fence_user
    assert w.fence_map == (ymin, ymax, xmin, xmax)


def test_obstacle_on_drone_rejected():
    w = World()
    cx, cy = default_centers(w, 1)[0]
    reason = w.check_obstacle(cx, cy, 0.5, occupied=[(cx + 0.2, cy)])
    assert reason is not None and "가깝습니다" in reason


def test_obstacle_outside_fence_rejected():
    w = World()
    xmin, xmax, ymin, ymax = w.fence_user
    assert "구역 밖" in w.check_obstacle(xmax + 1.0, ymin, 0.5)


def test_obstacle_limit_eight():
    w = World()
    cx, cy = default_centers(w, 1)[0]
    pts = [(cx + 2.0 * i, cy + 2.0 * j, 0.3) for i in (-1, 0, 1) for j in (-1, 0, 1)]
    for x, y, r in pts[:8]:
        assert w.add_obstacle(x, y, r) is None
    assert w.check_obstacle(*pts[8]) == "장애물은 8개까지입니다"


def test_single_obstacles_scene_is_valid():
    sc = load_scenario(SCENARIO)
    w = World(s=sc["s"], inset=sc["inset"])
    assert len(sc["obstacles"]) == 8
    f = sc["formations"][0]
    sx, sy = f["start_center"]
    gx, gy = f["goal"]
    starts = [(sx + dx, sy + dy) for dx, dy in SLOTS_A_USER]
    xmin, xmax, ymin, ymax = w.fence_user
    for px, py in starts + [(gx, gy)]:
        assert xmin <= px <= xmax and ymin <= py <= ymax
    for x, y, r in sc["obstacles"]:
        assert w.check_obstacle(x, y, r, occupied=starts) is None
        w.add_obstacle(x, y, r, occupied=starts)
    # 벽: 출발 중심과 목표를 잇는 선에서 편대 반폭 1.75 m 안에 걸리는 장애물이 3개 이상
    blocking = [o for o in sc["obstacles"] if _seg_dist((o[0], o[1]), (sx, sy), (gx, gy)) < o[2] + 1.75]
    assert len(blocking) >= 3
    # 노트북 격자 (편대 반경 + 0.5 m 부풀림) 에서 우회 경로가 있어야 한다
    from swarm.path_planning import plan
    from gcs.sim12.laptop import _grid, goal_area
    infl = max(math.hypot(*s) for s in SLOTS_A_USER) + 0.5
    xmin, _, ymin, _ = w.fence_user
    band = goal_area(w, SLOTS_A_USER)[0] - xmin        # 중심 띠: 가장 먼 슬롯 반경 + 0.55 m
    assert band == pytest.approx(max(math.hypot(*s) for s in SLOTS_A_USER) + 0.55)
    path = plan(_grid(w, 0.2, infl, band), 0.2, (sx - xmin, sy - ymin), (gx - xmin, gy - ymin))
    assert path is not None
    gx0, gx1, gy0, gy1 = goal_area(w, SLOTS_A_USER)
    assert all(gx0 - 1e-6 <= px + xmin <= gx1 + 1e-6 and gy0 - 1e-6 <= py + ymin <= gy1 + 1e-6 for px, py in path)
