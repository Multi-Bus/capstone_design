"""sim12 Task 10: 12태그 빌드 확인 (UWBF_TAGS=12). 실행: python -m pytest -q tests/test_sim12_tags12.py"""
import ctypes
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gcs.sim12 import metrics  # noqa: E402
from gcs.sim12.engine import Sim12  # noqa: E402
from gcs.sim12.world import World, default_centers  # noqa: E402
from gcs.sim12._tag import tm  # noqa: E402

EXTRA = ["-DTTD_OBS_MAX_CFG=16"]


@pytest.fixture(scope="module")
def dll_dir(tmp_path_factory):
    return tmp_path_factory.mktemp("sim12_tags12")


def test_six_same_with_tags12(dll_dir):
    m = {}
    for tags in (6, 12):
        d = dll_dir / f"t{tags}"
        dll = tm.build(d, extra=[f"-DUWBF_TAGS={tags}"] + EXTRA)
        libs = tm.load(dll, 2, d)
        m[tags] = tm.scenario([(-0.6, 0.0), (1.2, 0.0)], [(1.2, 0.0), (-0.6, 0.0)], libs=libs, out_dir=d)
    for tags in (6, 12):
        assert all(a is not None for a in m[tags]["arrival_s"]), (tags, m[tags]["arrival_s"])
    assert m[6]["min_center"] == pytest.approx(m[12]["min_center"], abs=0.02)


def test_twelve_head_on(dll_dir):
    world = World()
    sim = Sim12(world, n_formations=2, out_dir=dll_dir, cross=True)
    assert sim.prepare()
    c0, c1 = default_centers(world, 2)
    assert sim.goto(0, *c1) is None
    assert sim.goto(1, *c0) is None
    deadline = time.monotonic() + 150
    for i in range(7500):                      # 150 s sim
        sim.step()
        if i % 250 == 249 and metrics.compute(sim, goals_user=None)["arrived"]:
            break
    m = metrics.compute(sim, goals_user=None)
    print("12 head-on:", {k: m[k] for k in ("arrived", "arrival_s", "min_center_inter", "contacts",
                                            "safety_violations")}, "tube_exc_ttd", sim.sw.tube_exc_ttd)
    assert m["arrived"] is True
    assert m["contacts"] == 0
    # 허용치는 test_ttd.py:777 과 같은 0.10 m (이웃이 쥔 TT-D-ERG 관 밖으로 실제 자리가 나간 거리)
    assert sim.sw.tube_exc_ttd <= 0.10
    assert time.monotonic() < deadline


def test_cross_off_masks_only_own(dll_dir):
    sim = Sim12(World(), n_formations=2, out_dir=dll_dir, cross=False)
    assert sim.prepare()
    for _ in range(250):                       # 5 s 비행
        sim.step()
    lib = sim.sw.drones[0].lib
    f5 = (ctypes.c_float * 5)()
    u32 = ctypes.c_uint32()
    other = [bool(lib.fcl_tube_get(k, f5, ctypes.byref(u32))) for k in range(6, 12)]
    own = [bool(lib.fcl_tube_get(k, f5, ctypes.byref(u32))) for k in range(1, 6)]
    assert not any(other)
    assert any(own)
