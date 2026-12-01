"""sim12 Task 1: ttd_multisim 확장 (묶음, 장애물 상한 매크로). 실행: python -m pytest -q tests/test_sim12_multisim.py"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "firmware" / "uwb" / "n6_flight_tag" / "tag"))
import ttd_multisim as tm  # noqa: E402

# 기둥 9개: 간격 0.3 m, 반지름 5 cm (서로 겹치지 않음, 기체 두 대에서 0.9 m 떨어짐)
OBS = [(-1.0 + 0.3 * i, 0.9, 0.05) for i in range(9)]


def test_obs_max_16_accepts_nine_obstacles(tmp_path):
    dll = tm.build(tmp_path / "d16", extra=["-DTTD_OBS_MAX_CFG=16"])
    sw = tm.Swarm([(-0.6, 0.0), (1.2, 0.0)], libs=tm.load(dll, 2, tmp_path / "d16"))
    assert sw.prepare()
    acks = [sw.drones[0].tg(11, x, y, r) for x, y, r in OBS]
    assert all(tm.ack_ok(a) for a in acks)


def test_default_build_still_limits_eight(tmp_path):   # 실기 값 (기본 8) 그대로
    dll = tm.build(tmp_path / "d8")
    sw = tm.Swarm([(-0.6, 0.0), (1.2, 0.0)], libs=tm.load(dll, 2, tmp_path / "d8"))
    assert sw.prepare()
    acks = [sw.drones[0].tg(11, x, y, r) for x, y, r in OBS]
    assert all(tm.ack_ok(a) for a in acks[:8])
    assert not tm.ack_ok(acks[8])


def test_groups_without_cross_do_not_deliver(tmp_path):
    dll = tm.build(tmp_path / "d")
    starts = [(-1.0, -0.5), (-0.5, -0.5), (0.5, 0.5), (1.0, 0.5)]
    sw = tm.Swarm(starts, libs=tm.load(dll, 4, tmp_path / "d"), groups=[[0, 1], [2, 3]], cross=False)
    sw.run(3000)
    assert sw.delivered_between(0, 2) == 0 and sw.delivered_between(0, 1) > 0
