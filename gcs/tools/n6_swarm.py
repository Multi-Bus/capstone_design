#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""
n6_swarm.py — 드론 여러 대 (2~3대, 6대까지): 지도 하나에서 드론마다 점을 찍는다. 모두 TT-D-ERG 로 서로와 가상 장애물을 피한다.

드론마다 n6_goto.py 의 N6Goto 를 하나씩 (BLE 링크 하나, 기록 파일 따로) 만들어 한 asyncio 스레드에서 돌린다.
연결, UWB 설정, 인사(op 0), 시작 자리(op 1), 시동, 이륙, op 2, 목표(op 3), 멈춤(op 4), 정밀 착륙(op 5), 킬(LAND + op 6),
TT-D-ERG(op 11 장애물, op 13 켬), 명령 번호(echo) 확인은 모두 n6_goto 그대로다. 이 프로그램은 여러 대를 묶는 일만 한다.
  * 드론 k: BLE 이름 N6-DRONE-k, 태그 번호 k-1. 기본 --drones 3,5,6 (3호기 태그 2, 5호기 태그 4, 6호기 태그 5; 2대면 3,5).
    태그 tagf-v3.7 (명령 판 4, TT-D-ERG) 이어야 이륙한다.
  * 모두 TT-D-ERG 를 쓴다. TT-D-ERG 를 켠 드론과 안 켠 드론을 섞어 날리지 않는다 (태그 v3.7: 이웃이 TT-D-ERG 로 날면
    점 이동 op 3 을 거절). 그래서 n6_goto 가 드론마다 따로 켜는 것은 막고, 모두 떠서 이륙한 자리에 선 뒤 이 프로그램이 같이 켠다:
    op 13 a = 1, b = 이웃 수 (N-1), c = 시작 프레임 (TGOTO time_usec / 20000 + 150, 모두 같은 c), d = 기다릴 이웃 태그 비트
    (비트 k = 태그 k, 예: 3대면 태그 2 는 (1<<4)|(1<<5)).
  * 가상 장애물은 모든 드론에 같은 것을 넣는다 (드론마다 op 11). 태그는 op 1 (시작 자리) 에서 장애물과 op 14 값을 지우므로
    n6_goto 가 op 1 뒤에 다시 보낸다 (n6_goto 와 같은 차례).
  * n6_goto.py 에서 여기가 바꾸는 자리: N6Goto._countdown (경고음 자리, '같이 듣는 경고음'), _before_takeoff (시동 뒤
    모두 시동될 때까지), ttd_on_hint (다시 켜는 단추 글), _return_later_text, SimTagLink 의 lib (드론마다 따로 부른 태그 DLL).

모두 이륙 ('모두 이륙' 단추)
  * 거절: 연결 안 됨, 이륙 조건(n6_goto 와 같음), 태그 판 4 아님, 태그 번호가 k-1 이 아니거나 겹침, 앵커 셋을 다 쓴 정상
    UWB 위치가 최근 4 s 에 없음, 바닥 자리(UWB)를 모름, 두 대가 1.0 m 안 (목표 규칙 0.7 m + 이륙 밀림 2 x 0.15 m),
    벽에서 0.45 m (태그 op 13 규칙 R_a + 5 cm = 0.30 m + 이륙 밀림 0.15 m) 안쪽이 아님, 장애물의 피하는 거리 + 5 cm 안.
  * 드론마다 N6Goto 의 이륙 순서 (GUIDED → 시작 자리 → 장애물 → 경고음 → 시동 → 이륙 → 0.4 m 에서 op 2 → 이륙한 자리).
    경고음 자리에서 모두 준비될 때까지 기다렸다가 경고음을 한 번만 (삐 · 삐 · 삐 · 피~: 노트북 + 모든 FC 부저),
    피~ 와 함께 첫 드론, 그 뒤 1 s 마다 다음 드론이 시동. 모든 드론의 시동이 확인되면 (5 s 안) 첫 드론부터 1 s 마다 이륙.
    하나라도 준비·시동 못 하면 아무도 뜨지 않는다 (시동한 드론은 바닥에서 LAND = 시동 끔).
  * 둘째 드론부터는 이륙한 자리로 되돌아가기(op 3)를 태그가 까닭 13 (옆 드론이 날고 있음) 으로 거절한다 (바라는 것):
    TT-D-ERG 를 같이 켠 뒤 그 자리로 되돌아간다 (TT-D-ERG 목표).
  * 모두 날면 1.5 s 뒤 TT-D-ERG 를 같이 켠다 (위). 하나라도 거절하면 경고 + 모두 멈춤.
  * 이륙한 자리를 드론마다 기억한다 (장면 단추의 목표, 벽에서 0.55 m 안쪽으로 당겨서).
  * 이륙 중에 Esc (모두 멈춤): 아직 뜨지 않은 드론은 뜨지 않고, 오르는 드론은 날기 시작하면 그 자리 멈춤, TT-D-ERG 안 켬.

화면 (지도 하나: 구역, 찍히는 곳 점선, 보라 점선 = TT-D-ERG 목표 규칙, 장애물 + R_a 점선, 드론마다 색과 번호)
  숫자 1..N = 드론 고름 (표의 줄을 눌러도). 왼쪽 클릭 = 고른 드론의 목표. 오른쪽 클릭 = 가상 장애물 (모든 드론),
  Shift+오른쪽 = 장애물 모두 지움. Esc = 모두 그 자리 멈춤 (op 4). 스페이스 = 킬: 모든 드론에 바로 LAND (서로 상관없이).
  '모두 착륙' = 모두 op 5 (그 자리 정밀 착륙).
  장면: '자리 바꾸기 (2대)' = 서로의 이륙한 자리로, '돌아 바꾸기 (3대)' = 드론 i 는 드론 i+1 의 이륙한 자리로 (끝은 처음으로),
        '맞은편으로 (짝수)' = 가운데 (모든 이륙한 자리의 평균) 를 지나 맞은편 드론의 이륙한 자리로 (짝이 서로 맞고, 뒤집은 점과
        짝 자리가 0.35 m 안일 때만: 원 위에 마주 보게 놓기. 예: 6대 육각형 반지름 1.5 m),
        '제자리로' = 자기 이륙한 자리로. 목표는 모든 드론에 같은 100 ms 안에 보낸다 (한 번에). 모두 날고 TT-D-ERG 가 돌 때만.
  목표 거절: 경고 중, 날지 않음, 날고 있는 드론 가운데 TT-D-ERG 가 안 도는 것이 있음, 벽에서 0.55 m 안쪽이 아님
  (x -0.65~1.25, y -0.65~0.65), 다른 드론의 목표에서 0.7 m (2 R_a + 0.2) 안, 장애물 안.

안전 (이 프로그램)
  * 한 드론이라도 BLE 가 3 s 넘게 끊기거나 태그 상태가 3 s 넘게 안 오거나, 날다가 누르지 않았는데 내려오거나(LAND, 스스로
    정밀 착륙) 비행이 멈추면(중단): 나머지는 그 자리에 멈춤 (op 4), 큰 경고. 자동으로 내리지는 않는다 ('모두 착륙' 이나 스페이스).
    경고가 떠 있는 동안은 목표·장면을 받지 않는다 ('경고 지움').
  * 드론 사이 가장 가까운 중심 거리 (태그 상태 TGOTO 의 위치) 를 늘 보여 주고, 0.45 m 아래면 기록에 경고.
  * 날다가 한 드론의 TT-D-ERG 가 꺼지면 (태그가 그만둠: 이웃 관을 5 s 안에 못 받음, Poll 끊김, 계산 실패 등) 모든 드론을
    그 자리에 멈추고 (op 4) 큰 경고. 스스로 다시 켜지 않는다: '모두 착륙' / 스페이스, 또는 사람이 '경고 지움' 뒤
    'TT-D-ERG 다시 켜기 (모두)' (모두 끄고 새 시작 프레임으로 같이 켬).
  * --max-time (기본 240 s) 이 지나면 모두 착륙 (태그는 시작 뒤 300 s 에 스스로 착륙).
  * 날면서 놓은 가상 장애물(op 11)을 한 태그라도 받지 않으면 큰 경고 + 모두 멈춤 (그 드론은 장애물을 모름).
  * 지켜보기 (0.1 s 마다) 에 오류가 나면 드론마다 따로 계속 보고, 큰 경고 ('모두 착륙 권함') 를 띄운다.
  * 드론마다의 안전 (태그 상태 3 s 없으면 그 드론 LAND, BLE 끊김이면 FC 가 3 s 뒤 LAND 등) 은 n6_goto 그대로.

시뮬레이션 (--sim): 드론마다 n6_goto 의 SimTagLink (가짜 FC + 실제 태그 펌웨어 코드) 를 쓰되 DLL 을 드론 수만큼 다른 이름으로
  복사해 부른다 (드론마다 자기 전역 변수). SimRadio 가 모든 드론의 시간을 같이 돌리고 (2 ms 걸음, 20 ms 프레임) UWB 를 흉내 낸다
  (태그 폴더의 ttd_multisim.py 와 같은 순서, 같은 K3 규칙):
    프레임 f 의 +2 ms: 차례(f % 6)인 태그의 거리 셋 (실제 자리 + 잡음), +6 ms: 무선 — heartbeat 는 차례 태그(슬롯 0),
    추가 슬롯 j = 0..2 의 주인은 (차례 + 1 + j) % 6. 주인이 있으면 조각 2개 (조각 0 = 상태 기록 v3.6, 조각 1 = 관 기록 v3.7,
    fcl_test_shim.c 의 shim_tx_broadcast) 를 방송, 다른 드론마다 조각마다 --sim-radio-loss 로 잃고 shim_rx_fragment 로 받음.
    +10 ms: 드론마다 shim_frame (tag_f.c 의 제어 계산 순서: 제어, 거리, 이웃 상태, 이웃 관, tick, 상태 기록, 관 기록).
  드론마다 시작 자리 --sim-start (기본: 2대 (-0.6, 0), (1.2, 0); 3대 (1.0, 0), (-0.05, ±0.61) 세모 — 돌아 바꾸기가 벽 규칙 안;
  4~6대 x -0.7 / 0.3 / 1.3, y ±0.7 의 격자),
  FC 는 n6_goto 의 SimLink (0.25 s 1차 지연, 명령 지연·미끄러짐 없음: 실제 측정 MeasuredFC 보다 낙관적),
  FC 좌표·기수·광류 밀림은 드론마다 다르게. 태그 DLL 소스 = --tag-src (기본 v3.7: C:\n6\tagv3_stage39\tag).

사용법 (C:\n6\venv 의 파이썬)
  C:\n6\venv\Scripts\python.exe C:\n6\fly\n6_swarm.py                        # 3호기, 5호기, 6호기 (--drones 3,5,6)
  C:\n6\venv\Scripts\python.exe C:\n6\fly\n6_swarm.py --drones 3,5 --alt 1.0 --speed 0.5
  C:\n6\venv\Scripts\python.exe C:\n6\fly\n6_swarm.py --sim                  # 3대 시뮬레이션
  C:\n6\venv\Scripts\python.exe C:\n6\fly\n6_swarm.py --drones 3,5 --sim --obstacle 0.3,0,0.3
  C:\n6\venv\Scripts\python.exe C:\n6\fly\n6_swarm.py --drones 3,5 --sim "--sim-start=-0.6,0.3;1.2,-0.3"
기록: C:\n6\fly\logs\n6_swarm_<시각>.log (모든 드론 + 이 프로그램, 줄마다 [D<번호>] / [모두]),
      n6_swarm_<시각>_d<번호>.log, _d<번호>_trace.csv, _d<번호>_uwb.csv (드론마다, n6_goto 와 같은 형식)
"""
from __future__ import annotations

import argparse
import asyncio
import collections
import ctypes
import datetime as _dt
import importlib.util
import math
import random
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import n6_goto as ng  # noqa: E402  (드론 하나의 제어 N6Goto, 화면 App, 가짜 FC + 태그 DLL SimTagLink)
import n6_fly as nf  # noqa: E402
from n6_fly import FC_COMPID, FC_SYSID, MODE_LAND, TestAborted, TestFailed, mode_name  # noqa: E402

# --------------------------------------------------------------------------
# 상수
# --------------------------------------------------------------------------
TAG_SRC_V37 = ng.TAG_SRC_V37   # TT-D-ERG 가 있는 태그 펌웨어 (v3.7, 명령 판 4) 소스 (--sim 의 DLL, ttd_multisim.py)
DEFAULT_DRONES = "3,5,6"      # 11-29 고른 기체: 3호기 (태그 2), 5호기 (태그 4), 6호기 (태그 5). 2대면 3,5 부터. 모두 GUID_TIMEOUT 0.5
MAX_DRONES = 6
SPEED_MAX = 0.5               # m/s: 이 시험들의 한도 (TT-D-ERG v_max 기본 0.5)
TAKEOFF_GAP_S = 1.0           # 모두 이륙: 피~ 뒤 드론마다 이만큼 늦게 시동 (모두 시동되면 이륙도 이 간격)
READY_S = 30.0                # 모두 이륙: 모두 준비(시작 자리)될 때까지 이만큼 기다림
ARM_ALL_S = 5.0               # 모두 이륙: 마지막 드론의 시동 차례 뒤 이만큼 안에 모두 시동이 확인돼야 (아니면 아무도 안 뜸.
                              # 첫 드론은 바닥에서 시동 건 채 (N-1) x 1 s + 이만큼까지 기다림: FC DISARM_DELAY 10 s 아래)
TAKEOFF_DRIFT_M = 0.15        # 이륙하며 옆으로 밀리는 어림 (11-29 v3.4 실측 22~35 cm, v3.5 부터 0.4 m 에서 태그가 자리 잡음)
GOAL_SEP_M = 2 * ng.TTD_R_A + 0.2   # 목표끼리 이만큼 (0.7 m) 안이면 거절 (같은 목표면 서로 돌기만 하고 도착하지 못함)
GROUND_SEP_M = round(GOAL_SEP_M + 2 * TAKEOFF_DRIFT_M, 3)   # 모두 이륙: 바닥 자리끼리 이만큼 (1.0 m) (이륙·오름은 안 피함)
GROUND_FIX_S = 8.0            # 바닥 자리 = 최근 이만큼의 정상 UWBPOS 가운데값 (1 Hz, BLE 로 30~40 % 빠짐: 2점 넘게)
# 바닥(시작) 자리는 벽에서 이만큼 안쪽: 태그 op 13 은 그때 자리가 R_a + 5 cm (0.30 m) 안쪽이어야 받는다. 둘째 드론부터는
# 이륙한 자리로 곧장 되돌아가지 못하므로 (옆 드론이 날고 있음, 까닭 13) 이륙 밀림만큼 더 (검토 11-29: 0.30 m 로는 여유 없음)
START_IN_M = round(ng.TTD_R_A + 0.05 + TAKEOFF_DRIFT_M, 3)   # 0.45 m
GOAL_IN_M = ng.TTD_WALL_IN + 0.01   # 장면 목표는 벽에서 이만큼 안쪽으로 당긴다 (목표 규칙 0.55 m: x -0.65~1.25, y -0.65~0.65)
CLOSE_WARN_M = 0.45           # 드론 사이 중심 거리가 이 아래면 경고 (R_a 0.25 x 2 = 0.5 에서 5 cm 봐줌)
LOST_S = 3.0                  # BLE·태그 상태가 이만큼 없으면 나머지 드론을 멈춤
TG_FRESH_S = 2.0              # 태그 상태(TGOTO, 4 Hz)가 이 안이면 새 값
TTD_FRESH_S = ng.TTD_FRESH_S  # TT-D-ERG 상태("TTD", 1 Hz)가 이 안이면 새 값 (화면: N6Goto.ttd_view)
FRAME_S = 0.020               # 앵커 1 의 Poll 프레임 (TGOTO time_usec = 프레임 x 20000)
TTD_LEAD_FRAMES = 150         # TT-D-ERG 시작 프레임 c = 지금 프레임 + 이만큼 (3 s: 모든 드론이 op 13 을 받을 시간)
TTD_SETTLE_S = 1.5            # 마지막 드론이 날기 시작하고(이륙한 자리에 섬) 이만큼 뒤 모두 같이 TT-D-ERG 켬
TTD_BITS = ng.TGF_TTD_ON | ng.TGF_TTD_WAIT
SCENARIO_NAME = {"swap": "자리 바꾸기", "cycle": "돌아 바꾸기", "opposite": "맞은편으로", "home": "제자리로"}
OPPOSITE_TOL_M = 0.35         # 맞은편으로: 가운데에 대해 뒤집은 점과 짝의 이륙한 자리가 이만큼 안이어야 (원 위에 마주 보게)


def opposite_pairs(spots, ks=None) -> Tuple[Optional[List[int]], str]:
    """'맞은편으로' 의 짝: 드론 i 의 짝 = 이륙한 자리를 가운데 (모든 이륙한 자리의 평균) 에 대해 뒤집은 점에 가장 가까운
    이륙한 자리의 드론. 짝수 대이고, 짝이 서로 맞고 (i -> j 이면 j -> i, 자기 자신은 안 됨), 뒤집은 점과 짝 자리의 차이가
    모두 OPPOSITE_TOL_M 아래여야 한다. 돌려줌: (드론 순번마다 짝의 순번, "") 또는 (None, 못 하는 까닭)"""
    n = len(spots)
    ks = list(ks) if ks is not None else list(range(1, n + 1))
    if n < 2 or n % 2:
        return None, f"드론이 짝수 대일 때만 (지금 {n}대)"
    cx = sum(p[0] for p in spots) / n
    cy = sum(p[1] for p in spots) / n
    partner, resid = [], []
    for x, y in spots:
        rx, ry = 2 * cx - x, 2 * cy - y
        d = [math.hypot(px - rx, py - ry) for px, py in spots]
        j = min(range(n), key=d.__getitem__)
        partner.append(j)
        resid.append(d[j])
    hint = "드론을 가운데를 둘러싼 원 위에 서로 마주 보게 놓았나요?"
    for i, j in enumerate(partner):
        if j == i:
            return None, f"드론 {ks[i]} 이 가운데 (x {cx:+.2f}, y {cy:+.2f}) 에 너무 가까워 맞은편 짝이 없음 — {hint}"
    for i, j in enumerate(partner):
        if partner[j] != i:
            return None, (f"드론 {ks[i]} 의 맞은편은 드론 {ks[j]} 인데 드론 {ks[j]} 의 맞은편은 드론 {ks[partner[j]]} "
                          f"— 짝이 서로 맞지 않음. {hint}")
    for i, j in enumerate(partner):
        if resid[i] >= OPPOSITE_TOL_M:
            x, y = spots[i]
            return None, (f"드론 {ks[i]} 의 맞은편 (x {2 * cx - x:+.2f}, y {2 * cy - y:+.2f}) 과 짝 드론 {ks[j]} 의 이륙한 자리가 "
                          f"{resid[i]:.2f} m 떨어짐 — {OPPOSITE_TOL_M:g} m 안이어야. {hint}")
    return partner, ""


def default_starts(n: int) -> List[Tuple[float, float]]:
    """--sim 의 시작 자리 (기본 방 x -1.2~1.8, y -1.2~1.2): 2대 정면 바꾸기, 3대 세모 (돌아 바꾸기), 4~6대 격자.
    모두 벽에서 0.45 m 넘게 (START_IN_M), 서로 1.0 m (GROUND_SEP_M) 넘게 떨어짐"""
    if n == 1:
        return [(0.3, 0.0)]
    if n == 2:
        return [(-0.6, 0.0), (1.2, 0.0)]
    if n == 3:                       # tag/test_ttd.py 의 tri(0.74) 보다 조금 작게 (UWB 흔들림에도 벽 규칙 안)
        r = 0.70
        return [(round(0.3 + r, 3), 0.0), (round(0.3 - r / 2, 3), round(r * math.sqrt(3) / 2, 3)),
                (round(0.3 - r / 2, 3), round(-r * math.sqrt(3) / 2, 3))]
    grid = [(-0.7, -0.7), (1.3, 0.7), (-0.7, 0.7), (1.3, -0.7), (0.3, -0.7), (0.3, 0.7)]
    return grid[:n]


def snap(dq) -> tuple:
    """다른 스레드가 덧붙이는 중일 수 있는 deque 를 복사 (화면 스레드에서 읽을 때)"""
    for _ in range(3):
        try:
            return tuple(dq)
        except RuntimeError:
            continue
    return ()


def use_tag_src(tag_src: Path) -> None:
    """--sim 의 태그 DLL 소스. n6_goto main 과 같은 자리 (다른 소스면 build/src_<폴더> 에 따로, 지금 판 DLL 을 덮지 않게)"""
    if Path(tag_src) != ng.TAG_SRC_DIR:
        ng._TAG_SRC.update(dir=Path(tag_src), out=ng.BUILD_DIR / ("src_" + Path(tag_src).parent.name))
    else:
        ng._TAG_SRC.update(dir=ng.TAG_SRC_DIR, out=ng.BUILD_DIR)


def load_multisim(tag_src: Path):
    """태그 폴더의 ttd_multisim.py (DLL 복사·부르기, K3 상수). 태그 판마다 그 폴더의 것을 쓴다"""
    path = Path(tag_src) / "ttd_multisim.py"
    if not path.exists():
        raise RuntimeError(f"{path} 가 없음 — --sim 은 TT-D-ERG 가 있는 태그 소스 (v3.7) 가 필요")
    spec = importlib.util.spec_from_file_location("ttd_multisim", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


_SIM_LIBS: dict = {"dll": None, "libs": [], "ms": None}


def load_sim_libs(n: int, ms) -> list:
    """태그 DLL 을 n 개 이름으로 복사해 부른다 (드론마다 자기 전역 변수). n6_goto.load_tag_dll 은 하나뿐이라 따로.
    한 프로그램 안에서는 부른 것을 다시 쓴다 (SimTagLink 가 shim_init 으로 처음부터 다시 시작)"""
    dll = ng.build_tag_dll()
    if _SIM_LIBS["dll"] != dll or len(_SIM_LIBS["libs"]) < n:
        out = dll.parent / "swarm"
        try:
            libs = ms.load(dll, n, out)
        except OSError:              # 다른 프로그램이 예전 복사본을 쓰는 중 (윈도는 쓰는 중인 DLL 을 못 바꿈)
            libs = ms.load(dll, n, Path(tempfile.mkdtemp(prefix="n6swarm_dll_")))
        _SIM_LIBS.update(dll=dll, libs=libs, ms=ms)
    return _SIM_LIBS["libs"][:n]


def ttd_running(ctl: ng.N6Goto, now: Optional[float] = None) -> bool:
    """태그가 TT-D-ERG 를 돌리는 중 (TGOTO 표시 65536, 새 상태)"""
    st = ctl.tg
    now = time.monotonic() if now is None else now
    return ctl.tag_mode and st is not None and now - st.t < TG_FRESH_S and bool(st.flags & ng.TGF_TTD_ON)


def task_running(ctl: ng.N6Goto) -> bool:
    t = ctl._test_task
    return t is not None and not t.done()


# --------------------------------------------------------------------------
# 기록: 드론마다 파일 하나 + 모두 합친 파일·화면 하나
# --------------------------------------------------------------------------
class SwarmConsole(ng.GuiConsole):
    """모든 드론과 이 프로그램의 사건을 한 파일·한 화면에 (줄마다 [D<번호>] 또는 [모두])"""

    def relay(self, label: str, text: str) -> None:
        with self._lock:
            self._to_log(f"[{label}] {text}")
        self.q.put(f"{self._stamp(False)} [{label}] {text}")

    def event(self, text: str) -> None:
        self.relay("모두", text)


class DroneConsole(ng.GuiConsole):
    """드론 하나의 기록 파일 (n6_goto 와 같은 형식). 화면에는 합친 기록으로 넘긴다"""

    def __init__(self, log_path: Path, swarm_con: SwarmConsole, label: str):
        super().__init__(log_path)
        self.swarm_con, self.label = swarm_con, label

    def event(self, text: str) -> None:
        with self._lock:
            self._to_log(text)
        self.swarm_con.relay(self.label, text)


# --------------------------------------------------------------------------
# 드론 하나 = N6Goto + 경고음 자리와 TT-D-ERG 켜기만 바꿈
# --------------------------------------------------------------------------
class SwarmGoto(ng.N6Goto):
    def __init__(self, args, console, link, trace_path: Path):
        super().__init__(args, console, link, trace_path)
        self.gate: Optional["Countdown"] = None     # 모두 이륙의 경고음 (없으면 n6_goto 와 같이 혼자)
        self.member: Optional["Member"] = None
        self.takeoff_spot: Optional[Tuple[float, float]] = None   # 이번 이륙의 시작 자리 (지도, 태그가 잡은 것)
        self.tg_usec: Optional[Tuple[int, float]] = None   # 마지막 TGOTO 의 time_usec (= 태그 프레임 x 20000), 받은 때
        self.ttd_sent: Optional[Tuple[int, int, int]] = None   # 같이 켤 때 보낸 op 13 의 (b, c, d)

    def _on_uwb(self, msg, now: float) -> None:
        name = msg.name.decode("ascii", "ignore") if isinstance(msg.name, (bytes, bytearray)) else msg.name
        if name.rstrip("\x00").startswith("TGOTO"):
            self.tg_usec = (int(msg.time_usec), now)
        super()._on_uwb(msg, now)

    def frame_now(self, now: float) -> Optional[float]:
        """태그(앵커 1)의 지금 프레임 어림: 마지막 TGOTO 의 프레임 + 받은 뒤 지난 프레임 (2 s 넘게 묵었으면 None)"""
        u = self.tg_usec
        if u is None or now - u[1] > TG_FRESH_S:
            return None
        return u[0] / (FRAME_S * 1e6) + (now - u[1]) / FRAME_S

    async def _countdown(self) -> None:
        self.takeoff_spot = self.target          # _tag_home 이 태그 상태로 잡은 지금 자리
        if self.gate is None or self.member is None:
            await super()._countdown()
            return
        await self.gate.wait(self.member)

    async def _before_takeoff(self) -> None:
        """시동 확인 뒤: 모든 드론의 시동이 확인될 때까지 바닥에서 기다린다 (검토 11-29: 둘째 드론이 시동을 못 하면 첫 드론만
        떠 있었다). 하나라도 못 하면 TestFailed → n6_goto 가 바닥에서 LAND (시동 끔)"""
        if self.gate is None or self.member is None:
            return
        self._phase = "이륙 차례"
        await self.gate.wait_takeoff(self.member)

    def ttd_on_hint(self) -> str:
        """n6_swarm 에는 'TT-D-ERG 로 피하기' 체크가 없다: 모두 같이 다시 켜는 단추"""
        return "'경고 지움' 뒤 'TT-D-ERG 다시 켜기 (모두)'"

    def _return_later_text(self) -> str:
        if self.member is not None and self.member.in_group:
            return ("    이륙한 자리로 되돌아가기: 옆 드론이 날고 있어 지금은 곧장 못 감 (태그 까닭 13, 바라는 것) → "
                    "모두 TT-D-ERG 를 켠 뒤 되돌아감")
        return super()._return_later_text()

    async def _ttd_switch(self, on: bool, *args, **kw) -> Optional[int]:
        """n6_goto 는 날기 시작하고 1.5 s 뒤 드론마다 켠다. 여러 대일 때는 섞이지 않게 Swarm 이 모두 같이 켠다 (ttd_group_on)"""
        if on and self.member is not None and self.member.in_group:
            return None
        return await super()._ttd_switch(on, *args, **kw)

    async def ttd_group_on(self, need: int, start_frame: int, mask: int) -> Optional[int]:
        """op 13 켬: a = 1, b = 이웃 수, c = 시작 프레임 (모두 같은 값), d = 기다릴 이웃 태그 비트. 돌려주는 것: result"""
        if not self.ttd_supported():
            self.c.event(f"⚠ 이 태그 펌웨어는 TT-D-ERG 가 없음 (명령 판 {self.tag_protocol}, 판 4 필요)")
            return None
        self.ttd_sent = (need, start_frame, mask)
        ids = [i for i in range(MAX_DRONES) if mask >> i & 1]
        res = await self._tag_op(ng.TG_TTD, 1.0, float(need), float(start_frame), float(mask),
                                 what=f"TT-D-ERG 켬 (모두 같이, 프레임 {start_frame})")
        if res == ng.ACCEPTED:
            if hasattr(self, "_ttd_want"):          # n6_goto 의 '태그가 날면서 껐음' 알림도 켬 (까닭 글을 경고에 씀)
                self._ttd_want, self._ttd_seen, self._ttd_need = True, 0, need
                self._ttd_fails0 = self.ttd.fails if self.ttd is not None else 0
                self.ttd_dropped = ""
            self.c.event(f"TT-D-ERG 켬: 프레임 {start_frame} 에 모두 같이 시작 (이웃 태그 {ids} 의 관 {need}대를 기다림, "
                         f"목표는 벽에서 {max(self.margin, ng.TTD_WALL_IN):g} m 안쪽)")
        return res


class Member:
    """화면·묶음에서 드론 하나: 번호, 색, 바닥 UWB 자리, 이번 비행의 상태"""

    def __init__(self, idx: int, k: int, ctl: SwarmGoto, link, con: DroneConsole):
        self.idx, self.k, self.tag = idx, k, k - 1
        self.ctl, self.link, self.con = ctl, link, con
        self.color = ng.NBR_COLORS[self.tag % len(ng.NBR_COLORS)]
        self.fixes: "collections.deque" = collections.deque(maxlen=30)   # (받은 때, x, y) 정상 UWBPOS
        self.last_uwb_t = 0.0
        self.down_since: Optional[float] = None
        self.reset_flight()
        self.in_group = False

    def reset_flight(self) -> None:
        self.in_group = True
        self.started = False
        self.was_flying = False
        self.fly_t = 0.0
        self.reported = False
        self.pending_hold = False
        self.ttd_seen_n: Optional[int] = None   # 같이 켠 op 13 을 태그가 받은 때의 상태 수 (그 뒤 상태는 TT-D-ERG 표시가 있어야)


# --------------------------------------------------------------------------
# 모두 이륙: 같이 듣는 경고음 + 1 s 간격 시동
# --------------------------------------------------------------------------
class Countdown:
    """드론마다 N6Goto 의 이륙 순서(_flight)를 그대로 돌리되, 경고음 자리(_countdown)에서 모두 준비(GUIDED, 시작 자리,
    장애물)될 때까지 기다린다. 다 되면 삐(0 s) 삐(1 s) 삐(2 s) 피~(3 s) 를 한 번 (노트북 + 모든 FC 부저), 피~ 때 첫 드론,
    그 뒤 gap 마다 다음 드론이 시동. 시동한 드론은 바닥에서 모든 드론의 시동이 확인될 때까지 기다렸다가 (_before_takeoff),
    모두 되면 첫 드론부터 gap 마다 이륙. 하나라도 준비·시동 못 하거나 끊기면 아직 뜨지 않은 드론은 모두 그만둔다
    (시동한 드론은 n6_goto 가 바닥에서 LAND = 시동 끔)"""

    def __init__(self, swarm: "Swarm", members: List[Member], gap: float):
        self.sw, self.members, self.gap = swarm, list(members), gap
        self.ready: set = set()
        self.passed: set = set()            # 시동 차례가 옴
        self.armed_k: set = set()           # 시동이 확인됨 (바닥에서 이륙 차례를 기다림)
        self.lifted: set = set()            # 이륙 차례가 옴
        self.release: Dict[int, float] = {}
        self.all_armed_t: Optional[float] = None
        self.failed = ""
        self.cause: Optional[int] = None    # 그만두게 한 드론 (그 드론이 아닌, 차례를 기다리던 드론의 멈춤은 바라는 것)
        self.t_start = time.monotonic()
        self.go_t: Optional[float] = None
        self.task: Optional[asyncio.Task] = None

    def start(self) -> None:
        self.task = asyncio.get_running_loop().create_task(self._run())

    def finished(self) -> bool:
        return bool(self.failed) or len(self.lifted) == len(self.members)

    def abort(self, why: str, cause: Optional[int] = None) -> None:
        if self.finished():
            return
        self.failed, self.cause = why, cause
        left = [m.k for m in self.members if m.k not in self.passed]
        arming = [m.k for m in self.members if m.k in self.passed and m.k not in self.armed_k]
        ground = [m.k for m in self.members if m.k in self.armed_k and m.k not in self.lifted]
        self.sw.c.event(f"■ 모두 이륙 그만: {why} → 아직 시동하지 않은 드론 {left} 은 이륙하지 않음"
                        + (f", 시동을 기다리던 드론 {arming} 은 뜨지 않음" if arming else "")
                        + (f", 시동하고 바닥에서 기다리던 드론 {ground} 은 뜨지 않고 LAND (바닥이면 시동 끔)" if ground else ""))
        if self.task is not None and not self.task.done() and self.task is not asyncio.current_task():
            self.task.cancel()

    def _dead(self) -> Tuple[Optional[int], str]:
        for m in self.members:
            if not task_running(m.ctl):
                return m.k, f"드론 {m.k} 의 이륙 순서가 끝남 (준비 실패·취소)"
        return None, ""

    async def _run(self) -> None:
        try:
            while len(self.ready) < len(self.members):
                if self.failed:
                    return
                k, why = self._dead()
                if why:
                    self.abort(why, k)
                    return
                if time.monotonic() - self.t_start > READY_S:
                    late = [m.k for m in self.members if m.k not in self.ready]
                    self.abort(f"{READY_S:g} s 안에 모두 준비되지 않음 (드론 {late})")
                    return
                await asyncio.sleep(0.05)
            self.sw.c.event(f"모두 준비됨 → 경고음 한 번: 삐 · 삐 · 삐 · 피~ (피~ 와 함께 드론 "
                            f"{self.members[0].k} 부터 {self.gap:g} s 간격으로 시동. 취소 = 스페이스)")
            for i in range(4):
                if self.failed:
                    return
                k, why = self._dead()
                if why:
                    self.abort(why, k)
                    return
                self.sw.beep_all(short=i < 3)
                if i < 3:
                    await asyncio.sleep(1.0)
            self.go_t = t = time.monotonic()
            for i, m in enumerate(self.members):
                self.release[m.k] = t + i * self.gap
        except asyncio.CancelledError:
            pass

    async def wait(self, m: Member) -> None:
        """드론 m 의 _countdown: 내 차례 (피~ + 순번 x gap) 까지 기다린다. 그만두면 TestFailed (시동 안 함)"""
        ctl = m.ctl
        self.ready.add(m.k)
        ctl.c.event("3/5 경고음: 모든 드론이 준비되면 같이 (삐 · 삐 · 삐 · 피~, 차례로 시동. 취소 = 스페이스)")

        def go() -> bool:
            if not self.failed and self.release:    # 차례를 기다리는 동안 먼저 간 드론이 빠지면 (시동 거부 등) 그만
                k, why = self._dead()
                if why:
                    self.abort(why, k)
            return bool(self.failed) or (m.k in self.release and time.monotonic() >= self.release[m.k])
        try:
            ok = await ctl._wait(go, READY_S + 6.0 + self.gap * len(self.members))
        except asyncio.CancelledError:
            self.abort(f"드론 {m.k} 취소 ({ctl._cancel_reason or '킬'})", m.k)
            raise
        except TestAborted as e:
            self.abort(f"드론 {m.k}: {e}", m.k)
            raise
        if self.failed:
            raise TestFailed(f"모두 이륙 그만 ({self.failed}) — 시동하지 않음")
        if not ok:
            self.abort(f"드론 {m.k} 이 너무 오래 기다림", m.k)
            raise TestFailed("모두 이륙: 차례가 오지 않음 — 시동하지 않음")
        self.passed.add(m.k)
        ctl.c.event(f"    모두 이륙: {m.idx + 1}번째 차례 → 시동 (피~ 뒤 {time.monotonic() - self.go_t:.1f} s)")

    async def wait_takeoff(self, m: Member) -> None:
        """드론 m 의 시동이 확인된 뒤 (_before_takeoff): 모든 드론의 시동이 확인될 때까지 바닥에서 기다렸다가, 모두 되면
        순번 x gap 뒤 이륙. 마지막 시동 차례 뒤 ARM_ALL_S 안에 안 되거나, 하나라도 그만두면 TestFailed (이륙하지 않음.
        n6_goto 가 시동 상태라 LAND 를 보냄 → 바닥이면 FC 가 시동을 끔)"""
        ctl = m.ctl
        n = len(self.members)
        i = next((j for j, o in enumerate(self.members) if o is m), m.idx)
        self.armed_k.add(m.k)
        if len(self.armed_k) < n:
            ctl.c.event("    모두 이륙: 시동됨 → 모든 드론의 시동이 확인될 때까지 바닥에서 기다림")
        last = max(self.release.values()) if self.release else time.monotonic()

        def go() -> bool:
            now = time.monotonic()
            if not self.failed:
                k, why = self._dead()
                if why:
                    self.abort(why, k)
                elif self.all_armed_t is None:
                    if len(self.armed_k) == n:
                        self.all_armed_t = now
                        self.sw.c.event(f"모두 시동됨 (피~ 뒤 {now - (self.go_t or now):.1f} s) → 드론 {self.members[0].k} 부터 "
                                        f"{self.gap:g} s 간격으로 이륙")
                    elif now > last + ARM_ALL_S:
                        late = [o.k for o in self.members if o.k not in self.armed_k]
                        self.abort(f"드론 {late} 의 시동이 {ARM_ALL_S:g} s 안에 확인 안 됨", late[0])
            return bool(self.failed) or (self.all_armed_t is not None and now >= self.all_armed_t + i * self.gap)
        try:
            ok = await ctl._wait(go, ARM_ALL_S + self.gap * (n + 1) + 2.0)
        except asyncio.CancelledError:
            self.abort(f"드론 {m.k} 취소 ({ctl._cancel_reason or '킬'})", m.k)
            raise
        except TestAborted as e:
            self.abort(f"드론 {m.k}: {e}", m.k)
            raise
        if self.failed:
            raise TestFailed(f"모두 이륙 그만 ({self.failed}) — 이륙하지 않음")
        if not ok:
            self.abort(f"드론 {m.k} 이 이륙 차례를 너무 오래 기다림", m.k)
            raise TestFailed("모두 이륙: 이륙 차례가 오지 않음 — 이륙하지 않음")
        self.lifted.add(m.k)
        ctl.c.event(f"    모두 이륙: 모두 시동됨 → {i + 1}번째 이륙 (피~ 뒤 {time.monotonic() - (self.go_t or 0.0):.1f} s)")


# --------------------------------------------------------------------------
# 여러 대 묶음 (asyncio 스레드)
# --------------------------------------------------------------------------
class Swarm:
    def __init__(self, args: argparse.Namespace, console: SwarmConsole, members: List[Member], radio=None):
        self.a, self.c, self.members, self.radio = args, console, members, radio
        self.obstacles: List[Tuple[float, float, float]] = list(members[0].ctl.obstacles) if members else []
        self.gate: Optional[Countdown] = None
        self.alarm = ""
        self.alarm_t = 0.0
        self.user_land = False          # '모두 착륙' 을 누름 (내려오는 것은 바라는 것)
        self.user_kill = False
        self.min_pair: Optional[Tuple[float, int, int]] = None   # (중심 거리, 드론, 드론)
        self.min_seen: Optional[float] = None                    # 이번 비행에서 가장 가까웠던 거리 (기록용)
        self._close_t: Dict[Tuple[int, int], float] = {}
        self._task: Optional[asyncio.Task] = None
        self._err_n = 0                  # 지켜보기 오류 수
        self._err_t = -1e9               # 마지막으로 기록한 때 (5 s 마다 다시)
        self._max_time_done = False
        self.ttd_task: Optional[asyncio.Task] = None   # 모두 같이 TT-D-ERG 켜기 (비행마다 한 번, 다시 켜지 않음)
        self.ttd_c: Optional[int] = None               # 그때 보낸 시작 프레임

    # ---------------- 시작 / 끝 ----------------
    def start(self) -> None:
        self._task = asyncio.get_running_loop().create_task(self._start())

    async def _start(self) -> None:
        for i, m in enumerate(self.members):
            m.ctl.start_tasks()
            if self.radio is None and i + 1 < len(self.members):
                await asyncio.sleep(1.5)          # BLE 스캔이 한꺼번에 몰리지 않게
        await self._watch_loop()

    async def shutdown(self) -> None:
        if self.gate is not None:
            self.gate.abort("종료")
        if self._task is not None:
            self._task.cancel()
        await asyncio.gather(*(m.ctl.shutdown() for m in self.members), return_exceptions=True)

    # ---------------- 보기 ----------------
    def member(self, idx: int) -> Optional[Member]:
        return self.members[idx] if 0 <= idx < len(self.members) else None

    def ground_pos(self, m: Member, now: Optional[float] = None, need: int = 2) -> Optional[Tuple[float, float]]:
        """바닥 자리: 최근 GROUND_FIX_S 의 정상 UWBPOS 가운데값 (need 점 미만이면 None). 화면 스레드에서도 부름"""
        now = time.monotonic() if now is None else now
        pts = [(x, y) for t, x, y in snap(m.fixes) if now - t <= GROUND_FIX_S]
        if len(pts) < need:
            return None
        xs, ys = sorted(p[0] for p in pts), sorted(p[1] for p in pts)
        return xs[len(xs) // 2], ys[len(ys) // 2]

    def position(self, m: Member, now: float) -> Optional[Tuple[float, float]]:
        """지금 자리: 태그 상태 (시작 자리 뒤), 없으면 바닥 UWB"""
        st = m.ctl.tag_status_view()
        if st is not None and now - st.t < TG_FRESH_S:
            return st.x, st.y
        return self.ground_pos(m, now, need=1)

    def _anchors_ok(self, m: Member, now: float) -> bool:
        return any(now - t <= ng.UWB_CHECK_S and st == 0 and used == 7 for t, st, used in snap(m.ctl.uwb_hist))

    def group(self) -> List[Member]:
        return [m for m in self.members if m.in_group]

    # ---------------- 모두 이륙 ----------------
    def takeoff_check(self) -> List[str]:
        """모두 이륙을 막는 까닭들 (빈 목록 = 됨). 화면 스레드에서도 부름 (읽기만)"""
        why: List[str] = []
        now = time.monotonic()
        if self.alarm:
            why.append("경고가 떠 있음 ('경고 지움' 을 먼저)")
        if self.gate is not None and not self.gate.finished():
            why.append("이미 모두 이륙 중")
        pos: Dict[int, Tuple[float, float]] = {}
        ids: Dict[int, List[int]] = {}
        for m in self.members:
            ctl, who = m.ctl, f"드론 {m.k}"
            if not ctl.link.connected:
                why.append(f"{who}: BLE 연결 안 됨")
                continue
            # 이웃 비트(op 13 d)·색·이름은 태그 번호 = k-1 로 본다. 태그를 다시 올렸거나 시험 보드(ID5)면 날면서 서로 못 기다림
            tid = ctl.tag_id
            if tid is None:
                why.append(f"{who}: 태그 번호를 아직 모름 (TGOTO·UWBPOS 가 안 옴)")
            else:
                ids.setdefault(tid, []).append(m.k)
                if tid != m.tag:
                    why.append(f"{who}: 태그 번호 {tid} — {m.tag} 이어야 (드론 k = 태그 k-1. 태그 펌웨어의 ID 확인)")
            # n6_goto 의 이륙 조건. 판 3 태그 모드의 '1 Hz 값이 BLE 로 잠깐 빠짐' 만이면 막지 않는다 (start_flight 가 기다림)
            pre = (ctl.blocking_preconditions() if hasattr(ctl, "blocking_preconditions")
                   else ctl.flight_preconditions())
            if pre:
                why.append(f"{who}: " + ", ".join(pre))
            if not ctl.tag_mode:
                why.append(f"{who}: 태그가 점 이동 제어를 맡지 않음 (op 0 답 없음)")
            elif not ctl.ttd_supported():
                why.append(f"{who}: 태그 명령 판 {ctl.tag_protocol} — TT-D-ERG 가 있는 판 4 (tagf-v3.7) 가 아님")
            if not ctl.uwb_cfg_ok:
                why.append(f"{who}: 태그에 앵커 좌표가 안 들어감")
            elif not self._anchors_ok(m, now):
                why.append(f"{who}: 최근 {ng.UWB_CHECK_S:g} s 에 앵커 셋을 다 쓴 정상 UWB 위치가 없음 — "
                           f"{ctl._uwb_missing_text()}")
            p = self.ground_pos(m, now)
            if p is None:
                why.append(f"{who}: 바닥 자리(UWB)를 모름 (최근 {GROUND_FIX_S:g} s 에 정상 UWBPOS 2개 미만)")
                continue
            pos[m.k] = p
            wall = max(ctl.margin, START_IN_M)
            if not ctl.in_room(p[0], p[1], wall):
                why.append(f"{who}: 바닥 자리 (x {p[0]:+.2f}, y {p[1]:+.2f}) 가 벽에서 {wall:.2f} m 안쪽이 아님 "
                           f"(TT-D-ERG 를 켤 때 그 자리가 R_a + 5 cm 안쪽이어야 + 이륙 밀림 {TAKEOFF_DRIFT_M:g} m)")
            for ox, oy, orad in self.obstacles:
                if math.hypot(p[0] - ox, p[1] - oy) < orad + ng.TTD_R_A + ng.TTD_START_KEEP_M:
                    why.append(f"{who}: 바닥 자리가 가상 장애물 ({ox:+.2f}, {oy:+.2f}) 의 피하는 거리 "
                               f"{orad + ng.TTD_R_A:.2f} m (+{ng.TTD_START_KEEP_M:g}) 안 (TT-D-ERG 가 그 자리에서 못 움직임)")
        for tid, ks in sorted(ids.items()):
            if len(ks) > 1:
                why.append(f"드론 {ks} 의 태그 번호가 같음 ({tid}) — 태그마다 번호가 달라야 (UWB 차례·이웃 관)")
        ks = sorted(pos)
        for i, a in enumerate(ks):
            for b in ks[i + 1:]:
                d = math.hypot(pos[a][0] - pos[b][0], pos[a][1] - pos[b][1])
                if d < GROUND_SEP_M:
                    why.append(f"드론 {a} 과 {b} 가 {d:.2f} m 떨어짐 — {GROUND_SEP_M:g} m 넘게 떨어뜨려 놓기")
        return why

    def log_list(self, head: str, items: List[str]) -> None:
        self.c.event(head)
        for w in items:
            self.c.event("    · " + w)

    def takeoff_all(self, alt: float) -> bool:
        why = self.takeoff_check()
        if why:
            self.log_list("모두 이륙 못 함:", why)
            return False
        self.user_land = self.user_kill = False
        self._max_time_done = False
        self.min_seen = None
        self.ttd_task = None
        self.ttd_c = None
        gate = Countdown(self, self.members, float(self.a.takeoff_gap))
        self.gate = gate
        now = time.monotonic()
        spots = ", ".join(f"드론 {m.k} ({p[0]:+.2f}, {p[1]:+.2f})" for m in self.members
                          for p in [self.ground_pos(m, now)])
        self.c.event(f"=== 모두 이륙 ({len(self.members)}대, {alt:.1f} m): 준비 → 경고음 한 번 → "
                     f"{self.a.takeoff_gap:g} s 간격 시동. 바닥 자리 {spots} ===")
        for m in self.members:
            m.reset_flight()
            m.started = True
            m.ctl.gate, m.ctl.member = gate, m
        for m in self.members:
            old = m.ctl._test_task
            m.ctl.start_flight(alt)
            if m.ctl._test_task is old or m.ctl._test_task is None:
                gate.abort(f"드론 {m.k} 이 이륙 순서를 시작하지 못함", m.k)
                break
        gate.start()
        return True

    def beep_all(self, short: bool) -> None:
        """경고음 한 번: 노트북 스피커 하나 + 모든 FC 부저 (n6_goto 의 _beep 과 같은 소리)"""
        loop = asyncio.get_running_loop()
        hz, ms = ng.BEEP_SHORT if short else ng.BEEP_LONG
        if ng.winsound is not None:
            loop.run_in_executor(None, ng.winsound.Beep, hz, ms)
        tune = ng.TUNE_SHORT if short else ng.TUNE_LONG
        for m in self.members:
            ctl = m.ctl
            if not ctl.a.no_fc_beep and ctl.link.connected:
                loop.create_task(ctl.send(ctl.tx.play_tune_encode(FC_SYSID, FC_COMPID, tune, b"")))

    # ---------------- 모두에게 ----------------
    def land_all(self) -> None:
        self.user_land = True
        if self.gate is not None:
            self.gate.abort("모두 착륙")
        self.c.event("모두 착륙: 날고 있는 드론은 그 자리에서 정밀 착륙 (op 5)")
        for m in self.members:
            m.ctl.land()

    def kill_all(self) -> None:
        """스페이스: 모든 드론에 바로 LAND (다른 드론 상태와 상관없이, 드론마다 따로 보냄)"""
        self.user_kill = True
        sent = []
        for m in self.members:
            ctl = m.ctl
            will = ctl.s.armed or task_running(ctl)
            ctl.kill()                                  # 이륙 순서 취소 + LAND 3번 + op 6 (n6_goto)
            if not will and ctl.link.connected:         # 시동이 꺼져 보여도 보낸다 (HEARTBEAT 가 빠졌을 수도)
                asyncio.get_running_loop().create_task(ctl._send_mode_burst(MODE_LAND, "킬 (모두)"))
            sent.append(m.k)
        if self.gate is not None:
            self.gate.abort("킬")
        self.c.event(f"■ 킬 (모두): 드론 {sent} 에 LAND — 그 자리 수직 하강")

    def hold_all(self) -> None:
        """Esc: 날고 있는 드론은 그 자리 멈춤 (op 4). 모두 이륙 중이면 그것도 그만 (아직 뜨지 않은 드론은 뜨지 않음, 시동한
        드론은 바닥에서 LAND), 오르는 중인 드론은 날기 시작하면 바로 멈춤, TT-D-ERG 는 켜지 않음 (검토 11-29)"""
        gate = self.gate
        if gate is not None and not gate.finished():
            gate.abort("모두 멈춤 (Esc)")
        held, later = [], []
        for m in self.members:
            ctl = m.ctl
            ctl._return_spot = None                     # 멈춤: TT-D-ERG 를 켠 뒤에도 이륙한 자리로 가지 않음
            if ctl.flying:
                ctl.hold()
                held.append(m.k)
            elif ctl.s.armed and task_running(ctl) and m.in_group and m.k in (gate.lifted if gate is not None else ()):
                m.pending_hold = True                   # 오르는 중: 날기 시작하면 (_watch) 바로 멈춤
                later.append(m.k)
        parts = ([f"드론 {held} 그 자리 멈춤 (op 4)"] if held else []) + \
                ([f"오르는 중인 드론 {later} 은 날기 시작하면 바로 멈춤"] if later else [])
        self.c.event("모두 멈춤: " + ("; ".join(parts) if parts else "날고 있는 드론 없음"))

    def clear_alarm(self) -> None:
        if self.alarm:
            self.c.event("경고 지움 (목표·장면을 다시 받음)")
        self.alarm = ""

    # ---------------- 목표 ----------------
    def _goal_block(self, members: List[Member], now: float) -> str:
        if self.alarm:
            return "경고가 떠 있음 ('경고 지움' 을 누른 뒤)"
        for m in members:
            ctl = m.ctl
            if not ctl.flying:
                return f"드론 {m.k} 이 날고 있지 않음"
            if ctl._land_request or ctl._phase == "내려오는 중":
                return f"드론 {m.k} 이 착륙 중"
        for m in self.members:              # TT-D-ERG 를 켠 드론과 안 켠 드론을 섞어 날리지 않음 (태그가 점 이동을 거절)
            if (m.ctl.flying or m.ctl.s.armed) and not ttd_running(m.ctl, now):
                return f"드론 {m.k} 의 TT-D-ERG 가 안 돎 (켜지는 중이면 잠깐 뒤에, 섞어 날지 않음)"
        return ""

    def _goal_ok(self, m: Member, f: float, r: float, others: Dict[int, Tuple[float, float]]) -> str:
        ctl = m.ctl
        wall = max(ctl.margin, ng.TTD_WALL_IN)
        if not ctl.in_room(f, r, wall):
            return f"벽에서 {wall:g} m 안쪽이 아님 (TT-D-ERG 목표 규칙)"
        for ox, oy, orad in self.obstacles:
            if math.hypot(f - ox, r - oy) < orad + ng.TTD_R_A:
                return f"가상 장애물 ({ox:+.2f}, {oy:+.2f}) 안"
        for k, (gx, gy) in others.items():
            d = math.hypot(f - gx, r - gy)
            if d < GOAL_SEP_M:
                return f"드론 {k} 의 목표 (x {gx:+.2f}, y {gy:+.2f}) 와 {d:.2f} m — {GOAL_SEP_M:g} m 넘게 떨어져야"
        return ""

    def goal(self, idx: int, f: float, r: float) -> bool:
        """왼쪽 클릭: 고른 드론의 목표 (TT-D-ERG 가 피하며 감)"""
        m = self.member(idx)
        if m is None:
            return False
        now = time.monotonic()
        why = self._goal_block([m], now)
        if not why:
            others = {o.k: o.ctl.target for o in self.members if o is not m and o.ctl.flying}
            others.update({o.k: p for o in self.members if o is not m and not o.ctl.flying
                           for p in [self.position(o, now)] if p is not None})
            why = self._goal_ok(m, f, r, others)
        if why:
            self.c.event(f"드론 {m.k} 목표 (x {f:+.2f}, y {r:+.2f}) 무시: {why}")
            return False
        m.ctl.set_target(f, r)
        return True

    def _clamp(self, m: Member, p: Tuple[float, float]) -> Tuple[float, float]:
        fmin, fmax, rmin, rmax = m.ctl.bounds
        w = max(m.ctl.margin, GOAL_IN_M)
        return min(max(p[0], fmin + w), fmax - w), min(max(p[1], rmin + w), rmax - w)

    def scenario(self, kind: str) -> bool:
        """장면 단추: 모든 드론의 목표를 한 번에 (같은 100 ms 안). 목표 = 이륙한 자리 (swap: 서로, cycle: 다음 드론,
        opposite: 가운데를 지나 맞은편 드론 (opposite_pairs), home: 자기)"""
        name = SCENARIO_NAME.get(kind, kind)
        ms, n = self.members, len(self.members)
        now = time.monotonic()
        if kind == "swap" and n != 2:
            self.c.event(f"{name}: 드론이 2대일 때만 (지금 {n}대 — 3대 이상은 '돌아 바꾸기')")
            return False
        if kind == "cycle" and n < 3:
            self.c.event(f"{name}: 드론이 3대 넘을 때만 (지금 {n}대 — 2대는 '자리 바꾸기')")
            return False
        if kind == "opposite" and (n < 2 or n % 2):
            self.c.event(f"{name}: 드론이 짝수 대일 때만 (지금 {n}대)")
            return False
        why = self._goal_block(ms, now)
        if not why and any(m.ctl.takeoff_spot is None for m in ms):
            why = "이륙한 자리를 모르는 드론이 있음"
        if why:
            self.c.event(f"{name} 못 함: {why}")
            return False
        spots = [m.ctl.takeoff_spot for m in ms]
        if kind == "swap":
            goals = [spots[1], spots[0]]
        elif kind == "cycle":
            goals = [spots[(i + 1) % n] for i in range(n)]
        elif kind == "opposite":
            partner, bad = opposite_pairs(spots, [m.k for m in ms])
            if partner is None:
                self.c.event(f"{name} 못 함: {bad}")
                return False
            goals = [spots[j] for j in partner]
            self.c.event(f"{name}: 짝 " + ", ".join(f"드론 {ms[i].k} ↔ {ms[j].k}" for i, j in enumerate(partner) if i < j))
        else:
            goals = list(spots)
        goals = [self._clamp(m, g) for m, g in zip(ms, goals)]
        for i, (m, g) in enumerate(zip(ms, goals)):
            others = {o.k: goals[j] for j, o in enumerate(ms) if j != i}
            bad = self._goal_ok(m, g[0], g[1], others)
            if bad:
                self.c.event(f"{name} 못 함: 드론 {m.k} 의 목표 (x {g[0]:+.2f}, y {g[1]:+.2f}) — {bad}")
                return False
        t0 = time.monotonic()
        for m, g in zip(ms, goals):
            m.ctl.set_target(g[0], g[1])         # 태그에 보내는 것은 다음 차례에 모두 한꺼번에 (드론마다 따로)
        self.c.event(f"장면 '{name}': " + ", ".join(f"드론 {m.k} → (x {g[0]:+.2f}, y {g[1]:+.2f})"
                                                   for m, g in zip(ms, goals))
                     + f" (모두 {1000 * (time.monotonic() - t0):.0f} ms 안에 보냄)")
        return True

    # ---------------- 가상 장애물 ----------------
    def add_obstacle(self, x: float, y: float, r: float) -> bool:
        """오른쪽 클릭: 모든 드론에 같은 장애물 (드론마다 op 11). 드론·목표·이륙한 자리 위에는 놓지 않음.
        태그마다의 답을 모아 본다: 날고 있는데 하나라도 받지 않으면 큰 경고 + 모두 멈춤 (검토 11-29: 그 드론만 모른 채 지나감)"""
        now = time.monotonic()
        if not 0.05 <= r <= 1.0:
            self.c.event(f"장애물 반지름 {r:g} m 는 0.05 ~ 1.0 m 만")
            return False
        if len(self.obstacles) >= ng.OBSTACLE_MAX:
            self.c.event(f"가상 장애물은 {ng.OBSTACLE_MAX}개까지")
            return False
        if not self.members[0].ctl.in_room(x, y, 0.0):
            self.c.event(f"(x {x:+.2f}, y {y:+.2f}) 는 지도 밖이라 장애물로 안 놓음")
            return False
        keep = r + ng.TTD_R_A + 0.05
        for m in self.members:
            pts = [("자리", self.position(m, now)), ("이륙한 자리", m.ctl.takeoff_spot)]
            if m.ctl.flying:
                pts.append(("목표", m.ctl.target))
            for what, p in pts:
                if p is not None and math.hypot(p[0] - x, p[1] - y) < keep:
                    self.c.event(f"장애물 (x {x:+.2f}, y {y:+.2f}, 반지름 {r:.2f}) 안 놓음: 드론 {m.k} 의 {what} "
                                 f"(x {p[0]:+.2f}, y {p[1]:+.2f}) 와 {keep:.2f} m 안")
                    return False
        sent = [(m, m.ctl.add_obstacle(x, y, r, check=False)) for m in self.members]
        self.obstacles = list(self.members[0].ctl.obstacles)
        pend = [(m, t) for m, t in sent if t is not None]
        if pend:
            asyncio.get_running_loop().create_task(
                self._check_obstacle_ops(pend, f"가상 장애물 (x {x:+.2f}, y {y:+.2f}, 반지름 {r:.2f})", True))
        return True

    def clear_obstacles(self) -> None:
        sent = [(m, m.ctl.clear_obstacles()) for m in self.members]
        self.obstacles = []
        pend = [(m, t) for m, t in sent if t is not None]
        if pend:
            asyncio.get_running_loop().create_task(self._check_obstacle_ops(pend, "장애물 지우기", False))

    async def _check_obstacle_ops(self, pend: list, what: str, adding: bool) -> None:
        """날면서 보낸 op 11 의 답을 모두 본다. 넣기를 하나라도 받지 않으면: 날고 있으면 큰 경고 + 모두 멈춤 (그 드론은 지도의
        장애물을 모른 채 곧장 지나갈 수 있음), 바닥이면 기록만 (이륙할 때 처음부터 다시 보냄). 지우기는 기록만 (없는 장애물을
        피하는 것은 위험하지 않음, 다음 이륙 때 지워짐)"""
        res = await asyncio.gather(*(t for _m, t in pend), return_exceptions=True)
        bad = [(m, r) for (m, _t), r in zip(pend, res) if r != ng.ACCEPTED]
        if not bad:
            return
        m, r = bad[0]
        why = ("답이 없음" if r is None else repr(r) if isinstance(r, BaseException)
               else m.ctl.tag_deny_text(ng.TG_OBSTACLE) or "거부")
        who = [o.k for o, _r in bad]
        grp = self.group()
        airborne = any(o.ctl.flying or o.ctl.s.armed for o in grp)
        if adding and airborne and m.in_group and not (self.user_land or self.user_kill):
            self._raise_alarm(m, f"{what}(op 11)을 태그가 받지 않음 ({why}{', 드론 ' + str(who) if len(who) > 1 else ''}) — "
                                 "이 드론은 그 장애물을 모름 (곧장 지나갈 수 있음)", grp, time.monotonic(), hold_self=True)
        else:
            self.c.event(f"⚠ 드론 {who}: {what}(op 11)을 태그가 받지 않음 ({why}) — "
                         + ("이륙할 때 처음부터 다시 보냄" if adding else "다음 이륙 때 지워짐 (그때까지 그 자리를 피할 수 있음)"))

    # ---------------- 지켜보기 (0.1 s 마다) ----------------
    async def _watch_loop(self) -> None:
        while True:
            try:
                self._watch(time.monotonic())
            except Exception as e:  # noqa: BLE001  (지켜보기가 멈추면 안 됨)
                self._watch_error("지켜보기", e)
            await asyncio.sleep(0.1)

    def _watch_error(self, where: str, e: BaseException) -> None:
        """지켜보기의 한 부분이 오류: 다른 드론·다른 부분은 계속 본다 (드론마다 따로 try). 5 s 마다 다시 기록하고 큰 경고
        (검토 11-29: 오류 하나가 그 0.1 s 의 모든 안전 지켜보기를 건너뛰고, 기록은 처음 한 번뿐이었다)"""
        now = time.monotonic()
        self._err_n += 1
        if now - self._err_t >= 5.0:
            self._err_t = now
            self.c.event(f"⚠ 지켜보기 오류 ({where}: {e!r}, 지금까지 {self._err_n}번) — 나머지는 계속 지켜봄. 모두 착륙 권함")
        if not self.alarm:
            self.alarm, self.alarm_t = (f"⚠ 지켜보기 오류 ({where}: {type(e).__name__}) — 이 프로그램의 안전 지켜보기가 "
                                        "다 돌지 않을 수 있음: 모두 착륙 권함 ('모두 착륙' 또는 스페이스)"), now

    def _watch(self, now: float) -> None:
        for m in self.members:
            try:
                self._watch_member(m, now)
            except Exception as e:  # noqa: BLE001
                self._watch_error(f"드론 {m.k}", e)
        grp = self.group()
        if grp:
            try:
                self._watch_group(grp, now)
            except Exception as e:  # noqa: BLE001
                self._watch_error("모두 지켜보기", e)
        try:
            self._watch_distance(now)
        except Exception as e:  # noqa: BLE001
            self._watch_error("드론 사이 거리", e)

    def _watch_member(self, m: Member, now: float) -> None:
        ctl = m.ctl
        u = ctl.uwb_last
        if u is not None and u[0] != m.last_uwb_t:
            m.last_uwb_t = u[0]
            if u[3] == 0:
                m.fixes.append((u[0], float(u[1]), float(u[2])))
        if ctl.link.connected:
            m.down_since = None
        elif m.down_since is None:
            m.down_since = now
        if m.in_group and ctl.flying and not m.was_flying:
            m.was_flying, m.fly_t = True, now
            if m.pending_hold:
                m.pending_hold = False
                ctl.hold()
                self.c.event(f"    드론 {m.k}: 날기 시작 → 경고·멈춤 때문에 그 자리 멈춤 (op 4)")

    def _watch_group(self, grp: List[Member], now: float) -> None:
        if all(not m.ctl.s.armed and not task_running(m.ctl) for m in grp) and \
                (self.gate is None or self.gate.finished()):
            flew = any(m.was_flying for m in grp)
            for m in grp:
                m.in_group = m.started = False
            self.user_land = self.user_kill = False
            near = f", 가장 가까웠던 중심 거리 {self.min_seen:.2f} m" if self.min_seen is not None else ""
            self.c.event(("=== 모든 드론 착지 (시동 꺼짐)" + near + " ===") if flew else "=== 모두 이륙: 아무도 날지 않고 끝남 ===")
            return
        if not (self.user_land or self.user_kill):
            for m in grp:
                if not m.reported:
                    try:
                        why, hold_self = self._trouble(m, grp, now)
                        if why:
                            self._raise_alarm(m, why, grp, now, hold_self=hold_self)
                    except Exception as e:  # noqa: BLE001  (한 드론의 오류가 다른 드론의 지켜보기를 막지 않게)
                        self._watch_error(f"드론 {m.k} 이상 확인", e)
            try:
                first = [m.fly_t for m in grp if m.was_flying]
                if first and not self._max_time_done and now - min(first) > self.a.max_time:
                    self._max_time_done = True
                    self.c.event(f"최대 비행 시간 {self.a.max_time:g} s 가 지남 → 모두 착륙")
                    self.land_all()
            except Exception as e:  # noqa: BLE001
                self._watch_error("최대 비행 시간", e)
            try:
                self._maybe_ttd_start(grp, now)
            except Exception as e:  # noqa: BLE001
                self._watch_error("TT-D-ERG 같이 켜기", e)

    # ---------------- 모두 같이 TT-D-ERG 켜기 ----------------
    def _maybe_ttd_start(self, grp: List[Member], now: float) -> None:
        """모두 이륙이 끝나 모든 드론이 날고 (이륙한 자리에 섬) TTD_SETTLE_S 가 지나면 한 번: 모두 같은 c 로 op 13"""
        gate = self.gate
        if (self.ttd_task is not None or self.alarm or gate is None or not gate.finished() or gate.failed
                or len(gate.lifted) != len(grp)):
            return
        if not all(m.was_flying and m.ctl.flying and m.ctl._phase == "비행" and m.ctl._tg_gate == 0
                   and not m.ctl._land_request for m in grp):
            return
        if now - max(m.fly_t for m in grp) < TTD_SETTLE_S:
            return
        self.ttd_task = asyncio.get_running_loop().create_task(self._ttd_group_start(grp))

    def ttd_restart(self) -> bool:
        """'TT-D-ERG 다시 켜기 (모두)' 단추 (사람이 누름, 경고를 지운 뒤). 모두 날고 있을 때만: 모두 끄고 (op 13 a = 0,
        그 자리에 섬) 새 시작 프레임으로 같이 켬 (이미 켜진 태그는 다른 c 를 거절하므로 먼저 끈다)"""
        grp = self.group()
        why = ("경고가 떠 있음 ('경고 지움' 을 먼저)" if self.alarm
               else "켜는 중" if self.ttd_task is not None and not self.ttd_task.done()
               else "날고 있는 드론이 없음" if not grp
               else next((f"드론 {m.k} 이 날고 있지 않음 (또는 착륙 중)" for m in grp
                          if not (m.ctl.flying and m.ctl._phase == "비행" and not m.ctl._land_request)), ""))
        if why:
            self.c.event(f"TT-D-ERG 다시 켜기 못 함: {why}")
            return False
        self.ttd_task = asyncio.get_running_loop().create_task(self._ttd_restart(grp))
        return True

    async def _ttd_restart(self, grp: List[Member]) -> None:
        self.c.event("TT-D-ERG 다시 켜기 (모두): 먼저 모두 끔 (op 13 a = 0, 그 자리에 섬) → 새 시작 프레임으로 같이 켬")
        for m in grp:
            m.ttd_seen_n = None
            m.reported = False
            if hasattr(m.ctl, "_ttd_want"):
                m.ctl._ttd_want = False             # 끄라고 함: n6_goto 의 '태그가 껐음' 알림을 내지 않게
        res = await asyncio.gather(*(m.ctl._tag_op(ng.TG_TTD, 0.0, what="TT-D-ERG 끔 (다시 켜기 전)") for m in grp),
                                   return_exceptions=True)
        bad = next((m for m, r in zip(grp, res) if r != ng.ACCEPTED), None)
        if bad is not None:
            self._raise_alarm(bad, "TT-D-ERG 다시 켜기: 끄기(op 13 a = 0)를 받지 않음", grp, time.monotonic(), hold_self=True)
            return
        await asyncio.sleep(0.6)                    # 꺼진 상태가 노트북에 오게 (그 뒤 상태로 프레임 번호를 잡음)
        if self.alarm or self.user_land or self.user_kill:
            return
        await self._ttd_group_start(grp)

    async def _ttd_group_start(self, grp: List[Member]) -> None:
        now = time.monotonic()
        frames = [f for f in (m.ctl.frame_now(now) for m in grp) if f is not None]
        if len(frames) < len(grp):
            bad = next(m for m in grp if m.ctl.frame_now(now) is None)
            self._raise_alarm(bad, "TT-D-ERG 를 같이 켜지 못함: 태그 프레임 번호를 모름 (TGOTO 가 2 s 넘게 안 옴)", grp, now,
                              hold_self=True)
            return
        for m in grp:                       # 태그 op 13 은 벽만 본다: 장애물의 피하는 거리 안이면 기준점이 처음부터 못 움직임
            st = m.ctl.tag_status_view()
            hit = m.ctl.obstacle_hit(st.x, st.y) if st is not None else None
            if hit is not None:
                self._raise_alarm(m, f"TT-D-ERG 를 켜지 않음: 지금 자리 (x {st.x:+.2f}, y {st.y:+.2f}) 가 가상 장애물 "
                                     f"({hit[0]:+.2f}, {hit[1]:+.2f}) 의 피하는 거리 {hit[2] + ng.TTD_R_A:.2f} m 안", grp, now,
                                  hold_self=True)
                return
        c = int(max(frames)) + TTD_LEAD_FRAMES
        self.ttd_c = c
        n = len(grp)
        plan = [(m, sum(1 << o.tag for o in grp if o is not m)) for m in grp]
        self.c.event(f"모두 날고 있음 → TT-D-ERG 를 같이 켬 (op 13): 시작 프레임 {c} (지금 + {TTD_LEAD_FRAMES} = 약 "
                     f"{TTD_LEAD_FRAMES * FRAME_S:g} s 뒤), 이웃 {n - 1}대, "
                     + ", ".join(f"드론 {m.k} 은 태그 {[o.tag for o in grp if o is not m]} (비트 {mask})" for m, mask in plan))
        res = await asyncio.gather(*(m.ctl.ttd_group_on(n - 1, c, mask) for m, mask in plan), return_exceptions=True)
        for (m, _mask), r in zip(plan, res):
            if r == ng.ACCEPTED:
                m.ttd_seen_n = m.ctl.tg_n            # 이 뒤에 온 상태는 TT-D-ERG 표시 (기다림 또는 돎) 가 있어야
        bad = [(m, r) for (m, _), r in zip(plan, res) if r != ng.ACCEPTED]
        if bad and not (self.user_land or self.user_kill):
            m, r = bad[0]
            why = (m.ctl.tag_deny_text(ng.TG_TTD) if isinstance(r, int) else "") or \
                  ("답이 없음" if r is None else repr(r) if isinstance(r, BaseException) else "거부")
            self._raise_alarm(m, f"TT-D-ERG 켜기(op 13)를 받지 않음 ({why}) — 다른 드론과 섞어 날지 않음", grp,
                              time.monotonic(), hold_self=True)
        elif not bad:
            self._send_returns(grp)

    def _send_returns(self, grp: List[Member]) -> None:
        """이륙한 자리로 되돌아가기를 태그가 까닭 13 (옆 드론이 날고 있어 곧은 이동은 안 됨) 으로 거절한 드론 (둘째부터):
        모두 op 13 을 받은 뒤 그 자리를 TT-D-ERG 목표로 (태그는 기다리는 동안 받은 목표를 시작할 때 쓴다). 장면 목표와 같은
        규칙: 벽에서 0.56 m 안쪽으로 당기고, 장애물 밖, 다른 드론 목표와 0.7 m (검토 11-29: 이륙 밀림을 못 고쳤음)"""
        if self.alarm or self.user_land or self.user_kill:
            return
        for m in grp:
            ctl = m.ctl
            spot, ctl._return_spot = ctl._return_spot, None
            if spot is None or not ctl.flying or ctl._land_request:
                continue
            gl = self._clamp(m, spot)
            others = {o.k: o.ctl.target for o in grp if o is not m}
            bad = self._goal_ok(m, gl[0], gl[1], others)
            if bad:
                self.c.event(f"    드론 {m.k}: 이륙한 자리 (x {gl[0]:+.2f}, y {gl[1]:+.2f}) 로 되돌아가지 않음 — {bad}")
                continue
            self.c.event(f"    드론 {m.k}: TT-D-ERG 를 켰음 → 이륙한 자리 (x {gl[0]:+.2f}, y {gl[1]:+.2f}) 로 되돌아감 "
                         "(이륙하며 밀린 만큼, TT-D-ERG 목표)")
            ctl.set_target(*gl)

    def _trouble(self, m: Member, grp: List[Member], now: float) -> Tuple[str, bool]:
        """이 드론이 '누르지 않았는데' 빠지는가: (까닭, 이 드론도 멈출지). 빈 까닭 = 괜찮음"""
        ctl = m.ctl
        if m.was_flying and not ctl.flying:
            if not ctl.link.connected:
                return "BLE 끊김 → 이 드론은 비행을 놓음 (FC 가 3 s 뒤 스스로 LAND)", False
            return f"비행이 끝남 ({ctl._phase or '중단·착륙'}, 누른 사람 없음)", False
        if m.down_since is not None and now - m.down_since > LOST_S and (ctl.s.armed or m.was_flying):
            return f"BLE 가 {now - m.down_since:.1f} s 끊김", False
        if ctl.flying:
            st = ctl.tg
            age = now - st.t if st is not None else float("inf")
            if age > LOST_S:
                return f"태그 상태(TGOTO)가 {age:.1f} s 안 옴", False
            if ctl._phase == "내려오는 중":
                return "스스로 정밀 착륙을 시작함 (태그 안전장치·최대 시간)", False
            if ctl.s.custom_mode == MODE_LAND:
                return "FC 가 LAND 로 바뀜", False
            if (m.ttd_seen_n is not None and ctl.tg_n > m.ttd_seen_n and age < TG_FRESH_S and not st.flags & TTD_BITS
                    and not ctl._land_request):
                why = getattr(ctl, "ttd_dropped", "")    # n6_goto 가 태그 상태로 가린 까닭 (있으면)
                if not why:
                    tt = ctl.ttd_view(now)
                    why = "이웃 관을 5 s 안에 못 받음, Poll 끊김, 계산 실패 등" + (
                        f", 계산 실패 {tt.fails}번" if tt is not None and tt.fails else "")
                return f"TT-D-ERG 가 꺼짐 (태그가 그만둠: {why}) — 다시 켜지 않음", True
            return "", False
        if m.started and not m.was_flying and not task_running(ctl):
            gate = self.gate
            if gate is not None and gate.failed and m.k not in gate.lifted and gate.cause != m.k:
                return "", False             # 모두 이륙을 그만둬서 차례를 기다리던 드론이 뜨지 않음 (바라는 것)
            if any(o is not m and (o.ctl.s.armed or o.ctl.flying) for o in grp):
                return "이륙하다 멈춤 (시동·이륙·시작 실패)", False
        return "", False

    def _raise_alarm(self, m: Member, why: str, grp: List[Member], now: float, hold_self: bool = False) -> None:
        m.reported = True
        who = "모든 드론" if hold_self else "다른 드론"
        text = (f"⚠ 드론 {m.k}: {why} → {who}은 그 자리에 멈춤 (op 4). 자동으로 내리지 않음: "
                "'모두 착륙' 또는 스페이스(킬)")
        self.alarm, self.alarm_t = text, now
        self.c.event("⚠⚠⚠ " + text)
        if self.gate is not None:
            self.gate.abort(f"드론 {m.k} 이상", m.k)
        for o in grp:
            if o is m and not hold_self:
                continue
            if o.ctl.flying:
                o.ctl.hold()
                self.c.event(f"    드론 {o.k}: 그 자리 멈춤 (op 4)")
            elif o.ctl.s.armed and task_running(o.ctl):
                o.pending_hold = True
                self.c.event(f"    드론 {o.k}: 이륙 중 → 날기 시작하면 바로 멈춤")

    def _watch_distance(self, now: float) -> None:
        """가장 가까운 두 대 (태그 상태의 위치). 0.45 m 아래면 기록 (쌍마다 2 s 에 한 번)"""
        pts = []
        for m in self.members:
            st = m.ctl.tag_status_view()
            if st is not None and now - st.t < TG_FRESH_S:
                pts.append((m.k, st.x, st.y, m.ctl.s.armed))
        best = None
        for i, (ka, xa, ya, aa) in enumerate(pts):
            for kb, xb, yb, ab in pts[i + 1:]:
                d = math.hypot(xa - xb, ya - yb)
                if best is None or d < best[0]:
                    best = (d, ka, kb)
                if aa or ab:
                    self.min_seen = d if self.min_seen is None else min(self.min_seen, d)
                    if d < CLOSE_WARN_M and now - self._close_t.get((ka, kb), 0.0) > 2.0:
                        self._close_t[(ka, kb)] = now
                        self.c.event(f"⚠ 드론 {ka} 와 {kb} 의 중심 거리 {d:.2f} m ({CLOSE_WARN_M:g} m 아래)")
        self.min_pair = best


# --------------------------------------------------------------------------
# 시뮬레이션 (--sim): 드론마다 자기 태그 DLL + 같이 도는 시간과 UWB 무선
# --------------------------------------------------------------------------
class SimRadio:
    """모든 드론의 시간을 같이 돌린다 (2 ms 걸음, 20 ms 프레임 = 앵커 1 의 Poll) + UWB 무선 흉내 (ttd_multisim.Swarm 순서).
    프레임 f: +2 ms 차례(f % 6) 태그의 거리 셋, +6 ms 방송 (K3), +10 ms 드론마다 shim_frame (제어 계산)"""

    STEP_MS = 2

    def __init__(self, ms, loss: float = 0.005, seed: int = 1):
        self.ms = ms
        self.frame_ms, self.tags, self.k_extra = int(ms.FRAME_MS), int(ms.TAGS), int(ms.K_EXTRA)
        self.data_len = int(ms.DATA_LEN)
        self.loss = loss
        self.rng = random.Random(seed)
        self.links: List["SwarmSimLink"] = []
        self.by_tag: Dict[int, "SwarmSimLink"] = {}
        self.t0: Optional[float] = None
        self.k = 0
        self.ms0 = 1000
        self.ranges: dict = {}
        self.delivered: "collections.Counter" = collections.Counter()   # 보낸 태그 -> 받은 조각 수 (받는 쪽마다)
        self.lost: "collections.Counter" = collections.Counter()
        self.tube_tx: "collections.Counter" = collections.Counter()     # 보낸 태그 -> 둘째 조각에 관을 실은 방송 수
        self.rx_bad = 0
        self._busy = False
        self._a = (ctypes.c_uint8 * self.data_len)()
        self._b = (ctypes.c_uint8 * self.data_len)()

    def add(self, link: "SwarmSimLink") -> None:
        self.links.append(link)
        self.by_tag[link.tag_id] = link

    def start(self) -> None:
        if self.t0 is None:
            self.t0 = time.monotonic()

    def advance_to(self, target: float) -> None:
        if self.t0 is None or self._busy:
            return
        want = int((target - self.t0) * 1000) // self.STEP_MS
        self._busy = True
        try:
            while self.k < want:
                self.k += 1
                now_ms = self.ms0 + self.k * self.STEP_MS
                t = self.t0 + self.k * self.STEP_MS / 1000.0
                live = [L for L in self.links if not L._closing]
                for L in live:
                    L.sim_step(self.k, now_ms, t)
                frame, ph = divmod(now_ms, self.frame_ms)
                if ph == 2:
                    L = self.by_tag.get(frame % self.tags)
                    if L is not None and not L._closing:
                        self.ranges[L.tag_id] = L.range_mm()
                elif ph == 6:
                    self._radio(frame, live)
                elif ph == 10:
                    for L in live:
                        r = self.ranges.pop(L.tag_id, None)
                        mm = (ctypes.c_int32 * 3)(*(r[0] if r else (0, 0, 0)))
                        L.lib.shim_frame(frame, 1 if r else 0, mm, r[1] if r else 0, 1, now_ms)
                        L._pump()
        finally:
            self._busy = False

    def _radio(self, frame: int, live: List["SwarmSimLink"]) -> None:
        turn = frame % self.tags
        senders = [(turn, 0)] + [((turn + 1 + j) % self.tags, j + 1) for j in range(self.k_extra)]
        for tag, slot in senders:
            L = self.by_tag.get(tag)
            if L is None or L._closing:
                continue
            self.tube_tx[tag] += L.lib.shim_tx_broadcast(frame, slot, 60, self._a, self._b)
            frags = (bytes(self._a), bytes(self._b))
            for R in live:
                if R is L:
                    continue
                for f in frags:
                    if self.rng.random() < self.loss:
                        self.lost[tag] += 1
                        continue
                    self.delivered[tag] += 1
                    if R.lib.shim_rx_fragment(f, len(f) + 2) < 0:
                        self.rx_bad += 1


class SwarmSimLink(ng.SimTagLink):
    """--sim 의 드론 하나: n6_goto 의 가짜 FC + 태그 펌웨어 코드 (이 드론만의 DLL 복사본). 시간과 프레임은 SimRadio 가 돌린다
    (SimTagLink 는 혼자 2 ms 걸음 + shim_control 을 했다: 여기서는 shim_frame 으로 상태·관 기록을 만들고 이웃 것을 받는다)"""

    def __init__(self, console, radio: SimRadio, lib, tag_id: int, phase: int = 0, **kw):
        super().__init__(console, tag_id=tag_id, lib=lib, **kw)
        self.radio = radio
        self.phase = phase                 # FC 메시지를 내는 때를 드론마다 조금 다르게 (2 ms 걸음 수)
        radio.add(self)

    async def run(self) -> None:
        self.radio.start()
        await asyncio.sleep(0.5)
        self.connected = True
        self.c.event(f"시뮬레이션 FC + 태그 펌웨어 DLL (태그 {self.tag_id}, {self.dll_path.name}) 에 연결됨 (BLE 없음)")
        self.on_state(True)
        while not self._closing:
            now = time.monotonic()
            self.radio.advance_to(now)
            self._flush_laptop(now)
            await asyncio.sleep(0.004)

    def _advance_to(self, target: float) -> None:
        self.radio.advance_to(target)           # 모든 드론을 같이 (태그 시간은 늘 같은 프레임)

    def sim_step(self, k: int, now_ms: int, t: float) -> None:
        """2 ms 한 걸음: 가짜 FC, FC 가 내는 메시지 (50 Hz 위치 등), fcl_tick, 태그가 낸 것 꺼내기"""
        self._k, self._now_ms, self._sim_now = k, now_ms, t
        self._step(self.STEP_MS / 1000.0, t)
        kk = k + self.phase
        if kk % 500 == 1:
            self._emit("hb")
            self._emit("sys")
        if kk % 10 == 0:
            self._emit("lpn")
        if kk % 50 == 0:
            self._emit("att")
        if kk % 100 == 0:
            self._emit("rf")
        self.lib.fcl_tick(now_ms)
        self._pump()

    def range_mm(self) -> Tuple[list, int]:
        """내 차례의 거리 (SimTagLink._uwb_ranges 와 같은 셈): 실제 안테나 자리에서 앵커 셋까지 + 잡음 (mm, 오는 앵커 비트)"""
        cfg = self.uwb_cfg
        anchors = {k: cfg[k] for k in (1, 2, 3)} if all(k in cfg for k in (1, 2, 3)) else self.anchors_true
        off, bias = (cfg[0][0], cfg[0][1]) if 0 in cfg else (0.045, 0.0)
        x, y = self.room_truth()
        h = -self.d + 0.02 + off                 # 가짜 거리 센서 = 높이 + 0.02
        rs = []
        for k in (1, 2, 3):
            ax, ay, az = anchors[k]
            rs.append(math.sqrt((x - ax) ** 2 + (y - ay) ** 2 + (h - az) ** 2) - bias
                      + self._rng.gauss(0, self.range_noise))
        if self._rng.random() < self.outlier_p:
            rs[self._rng.randrange(3)] += self._rng.uniform(0.5, 1.5)
            self.uwb_outliers += 1
        self.uwb_sent += 1
        return [int(round(1000 * r)) if self.uwb_valid & (1 << i) else 0 for i, r in enumerate(rs)], self.uwb_valid

    def drop(self) -> None:
        """시험: BLE 가 끊긴 것처럼 (FC·태그·UWB 무선은 계속 돈다. 다시 붙지 않음)"""
        if self.connected:
            self.connected = False
            self.c.event("시뮬레이션: BLE 끊김 (시험)")
            self.on_state(False)


# --------------------------------------------------------------------------
# 만들기
# --------------------------------------------------------------------------
def drone_argv(a: argparse.Namespace, k: int, n: int) -> List[str]:
    """드론 k 의 n6_goto 인자 (모두 TT-D-ERG, 이웃 n-1 대, 같은 장애물)"""
    argv = ["--name", f"N6-DRONE-{k}", "--alt", f"{a.alt:g}", "--speed", f"{a.speed:g}", "--room", a.room,
            "--origin", a.origin, "--margin", f"{a.margin:g}", "--max-time", f"{min(900.0, a.max_time + 40.0):g}",
            "--log-dir", a.log_dir, "--anchors", a.anchors, "--antenna-offset", f"{a.antenna_offset:g}",
            "--scan-timeout", f"{a.scan_timeout:g}", "--ttd", "--ttd-neighbors", str(n - 1),
            "--obstacle-r", f"{a.obstacle_r:g}", "--tag-src", a.tag_src]
    argv += [f"--obstacle={x:g},{y:g},{r:g}" for x, y, r in a.obstacles]
    argv += ["--no-fc-beep"] if a.no_fc_beep else []
    argv += ["--no-arm"] if a.no_arm else []
    argv += ["--sim", "--sim-tag-dll", "--sim-guid-timeout", f"{a.sim_guid_timeout:g}"] if a.sim else []
    return argv


async def build_swarm(a: argparse.Namespace, console: SwarmConsole, stamp: str) -> Swarm:
    """드론마다 N6Goto (+ --sim 이면 SwarmSimLink, 아니면 BLE) 를 만들고 연결을 시작한다. asyncio 스레드에서 부른다"""
    log_dir = Path(a.log_dir)
    n = len(a.drone_list)
    radio, libs = None, []
    if a.sim:
        use_tag_src(Path(a.tag_src))
        ms = load_multisim(Path(a.tag_src))
        libs = load_sim_libs(n, ms)
        radio = SimRadio(ms, loss=a.sim_radio_loss, seed=a.sim_seed)
    rng = random.Random(a.sim_seed)
    yaws = (30.0, -20.0, 75.0, 0.0, 140.0, -100.0)      # FC 의 기수 (드론마다 다르게: 좌표 바꾸기 시험)
    members = []
    for i, k in enumerate(a.drone_list):
        dargs = ng.parse_args(drone_argv(a, k, n))
        if dargs.anchor_coords is None and a.sim:
            dargs.anchor_coords = dict(ng.ANCHORS_1128)
        dcon = DroneConsole(log_dir / f"n6_swarm_{stamp}_d{k}.log", console, f"D{k}")
        if a.sim:
            link = SwarmSimLink(dcon, radio, libs[i], tag_id=k - 1, phase=3 * i,
                                guid_timeout=a.sim_guid_timeout, start=(3.0 + i, -1.0 - 0.5 * i), yaw0_deg=yaws[i % 6],
                                drift=(rng.uniform(-0.012, 0.012), rng.uniform(-0.012, 0.012)),
                                room_start=a.sim_starts[i], place_err_deg=rng.uniform(-3.0, 3.0),
                                uwb_noise_m=0.03, outlier_p=0.02, anchors=dargs.anchor_coords,
                                drop_p=a.sim_ble_loss, seed=a.sim_seed * 100 + i)
        else:
            link = nf.BleLink(dargs.name, dcon, a.scan_timeout)
        ctl = SwarmGoto(dargs, dcon, link, log_dir / f"n6_swarm_{stamp}_d{k}_trace.csv")
        m = Member(i, k, ctl, link, dcon)
        m.in_group = False
        ctl.member = m
        members.append(m)
    sw = Swarm(a, console, members, radio)
    sw.start()
    return sw


# --------------------------------------------------------------------------
# 화면 (메인 스레드): n6_goto.App 의 지도 그리기를 그대로 (구역, 찍히는 곳, 좌표) + 드론마다 색
# --------------------------------------------------------------------------
class SwarmApp(ng.App):
    def __init__(self, root, swarm: Swarm, loop: asyncio.AbstractEventLoop, args: argparse.Namespace,
                 console: SwarmConsole):
        import tkinter as tk
        from tkinter import messagebox
        self.tk, self.mb = tk, messagebox
        self.root, self.sw, self.loop, self.a, self.con = root, swarm, loop, args, console
        self.ctl = swarm.members[0].ctl          # 지도 틀 (구역, 여유) 은 모든 드론이 같다 (App.draw_static 이 봄)
        self.closing = False
        self.cursor: Optional[Tuple[float, float]] = None
        self.demo_step = 0
        self.sel = 0
        root.title("n6_swarm - 드론 " + ", ".join(str(m.k) for m in swarm.members) + (" [SIM] 시뮬레이션" if args.sim else ""))
        root.configure(bg=ng.BG)
        self.font = ("Malgun Gothic", 10)
        self.bold = ("Malgun Gothic", 11, "bold")
        self.mono = ("Consolas", 10)
        self.fmin, self.fmax, self.rmin, self.rmax = self.ctl.bounds
        W, H = self.rmax - self.rmin, self.fmax - self.fmin
        self.ppm = max(60, min(140, int((ng.work_area_height(root) - 160) / (H + 1.0))))
        self.pad = 50
        cw = int(round(W * self.ppm)) + 2 * self.pad
        ch = int(round(H * self.ppm)) + 2 * self.pad
        self.cv = tk.Canvas(root, width=cw, height=ch, bg=ng.BG, highlightthickness=0, cursor="crosshair")
        self.cv.grid(row=0, column=0, sticky="n", padx=(8, 4), pady=8)
        side = tk.Frame(root, bg=ng.BG)
        side.grid(row=0, column=1, sticky="nsew", padx=(4, 8), pady=8)
        root.columnconfigure(1, weight=1)
        root.rowconfigure(0, weight=1)

        self.alarm_var = tk.StringVar(value="")
        self.alarm_lbl = tk.Label(side, textvariable=self.alarm_var, font=("Malgun Gothic", 15, "bold"), bg=ng.BG,
                                  fg="white", wraplength=620, justify="left", anchor="w")
        self.alarm_lbl.pack(fill="x")
        self.gap_var = tk.StringVar(value="가장 가까운 두 대: -")
        self.gap_lbl = tk.Label(side, textvariable=self.gap_var, font=("Malgun Gothic", 13, "bold"), bg=ng.BG, anchor="w")
        self.gap_lbl.pack(fill="x", pady=(2, 0))
        self.sel_var = tk.StringVar(value="")
        tk.Label(side, textvariable=self.sel_var, font=self.bold, bg=ng.BG, anchor="w").pack(fill="x")

        box = tk.LabelFrame(side, text=" 드론 (숫자 키 / 줄을 눌러 고름) ", font=self.font, bg=ng.BG)
        box.pack(fill="x", pady=(4, 0))
        heads = ("키", "드론", "연결", "FC", "높이", "단계", "TT-D-ERG (상태 · 묶음 · 틈)", "답 빠짐")
        widths = (3, 10, 6, 12, 6, 16, 30, 7)
        for c, (h, w) in enumerate(zip(heads, widths)):
            tk.Label(box, text=h, font=("Malgun Gothic", 9), bg=ng.BG, fg="#555", width=w, anchor="w").grid(
                row=0, column=c, sticky="w", padx=1)
        self.rows = []
        for i, m in enumerate(swarm.members):
            vs = [tk.StringVar(value="-") for _ in heads]
            lbs = []
            for c, w in enumerate(widths):
                lb = tk.Label(box, textvariable=vs[c], font=self.bold if c < 2 else self.font, bg=ng.BG, width=w,
                              anchor="w")
                lb.grid(row=i + 1, column=c, sticky="w", padx=1, pady=1)
                lb.bind("<Button-1>", lambda _e, i=i: self.select(i))
                lbs.append(lb)
            lbs[1].configure(fg=m.color)
            vs[0].set(f"{i + 1}")
            vs[1].set(f"드론 {m.k} (T{m.tag})")
            self.rows.append((vs, lbs))

        btns = tk.Frame(side, bg=ng.BG)
        btns.pack(fill="x", pady=(8, 0))

        def button(parent, text, cmd, r, c, color, span=1):
            b = tk.Button(parent, text=text, command=cmd, font=self.bold, bg=color, fg="white",
                          activebackground=color, takefocus=0, relief="flat", height=1)
            b.grid(row=r, column=c, columnspan=span, sticky="ew", padx=3, pady=2)
            return b

        btns.columnconfigure(0, weight=1)
        btns.columnconfigure(1, weight=1)
        button(btns, "모두 이륙 (경고음 한 번 → 1 s 간격)", self.on_takeoff, 0, 0, "#2e7d4f")
        button(btns, "모두 착륙 (제자리 내려옴)", lambda: self.post(self.sw.land_all), 0, 1, "#c77700")
        button(btns, "모두 멈춤 (Esc)", self.on_hold, 1, 0, "#4b6584")
        button(btns, "경고 지움", lambda: self.post(self.sw.clear_alarm), 1, 1, "#7a7f87")
        button(btns, "TT-D-ERG 다시 켜기 (모두, 경고 지운 뒤)", lambda: self.post(self.sw.ttd_restart), 2, 0, "#5b4b8a",
               span=2)
        button(btns, "킬: 모두 그 자리 LAND (스페이스)", self.on_kill, 3, 0, "#b23b3b", span=2)
        scen = tk.LabelFrame(side, text=" 장면 (목표 = 이륙한 자리, 모두 TT-D-ERG) ", font=self.font, bg=ng.BG)
        scen.pack(fill="x", pady=(6, 0))
        for c in range(4):
            scen.columnconfigure(c, weight=1)
        button(scen, "자리 바꾸기 (2대)", lambda: self.post(self.sw.scenario, "swap"), 0, 0, "#5b4b8a")
        button(scen, "돌아 바꾸기 (3대)", lambda: self.post(self.sw.scenario, "cycle"), 0, 1, "#5b4b8a")
        button(scen, "맞은편으로 (짝수)", lambda: self.post(self.sw.scenario, "opposite"), 0, 2, "#5b4b8a")
        button(scen, "제자리로", lambda: self.post(self.sw.scenario, "home"), 0, 3, "#5b4b8a")
        tk.Label(side, text="왼쪽 클릭 = 고른 드론의 목표 · 오른쪽 클릭 = 가상 장애물 (모든 드론) · Shift+오른쪽 = 모두 지움",
                 font=("Malgun Gothic", 9), bg=ng.BG, fg="#555", anchor="w", wraplength=620,
                 justify="left").pack(fill="x", pady=(4, 0))

        logbox = tk.LabelFrame(side, text=" 기록 (모든 드론) ", font=self.font, bg=ng.BG)
        logbox.pack(fill="both", expand=True, pady=(6, 0))
        self.log = tk.Text(logbox, height=8, width=80, wrap="word", font=("Malgun Gothic", 9), state="disabled",
                           takefocus=0, bg="white", relief="flat")
        sb = tk.Scrollbar(logbox, command=self.log.yview, takefocus=0)
        self.log.configure(yscrollcommand=sb.set)
        self.log.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")

        self.draw_static()
        self.cv.bind("<Button-1>", self.on_click)
        self.cv.bind("<Button-3>", self.on_right_click)
        self.cv.bind("<Shift-Button-3>", lambda _e: self.post(self.sw.clear_obstacles))
        self.cv.bind("<Motion>", self.on_motion)
        self.cv.bind("<Leave>", lambda _e: setattr(self, "cursor", None))
        root.bind_all("<space>", self.on_kill)
        root.bind_all("<Escape>", self.on_hold)
        for i in range(len(swarm.members)):
            root.bind_all(f"<Key-{i + 1}>", lambda _e, i=i: self.select(i))
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.geometry("+0+0")
        root.after(100, self.tick)

    # ---------------- 그리기 ----------------
    def draw_static(self) -> None:
        super().draw_static()
        cv = self.cv
        w = max(self.ctl.margin, ng.TTD_WALL_IN)
        x0, y0 = self.w2s(self.fmax - w, self.rmin + w)
        x1, y1 = self.w2s(self.fmin + w, self.rmax - w)
        cv.create_rectangle(x0, y0, x1, y1, outline="#8e44ad", dash=(2, 4))
        _, yb = self.w2s(self.fmin, self.rmax)
        cv.create_text(self.pad, yb + 30, anchor="nw", font=("Malgun Gothic", 9), fill="#8e44ad",
                       text=f"보라 점선 안 = TT-D-ERG 목표 (벽에서 {w:g} m)")

    def select(self, i: int):
        if 0 <= i < len(self.sw.members):
            self.sel = i
        return "break"

    def draw_dynamic(self) -> None:
        cv, sw = self.cv, self.sw
        cv.delete("dyn")
        now = time.monotonic()
        for x, y, r in list(sw.obstacles):
            sx, sy = self.w2s(x, y)
            rr = r * self.ppm
            cv.create_oval(sx - rr, sy - rr, sx + rr, sy + rr, outline="#c0392b", fill="#f5b7b1", width=2,
                           tags=("dyn", "obs"))
            rr2 = (r + ng.TTD_R_A) * self.ppm
            cv.create_oval(sx - rr2, sy - rr2, sx + rr2, sy + rr2, outline="#c0392b", dash=(4, 4), tags=("dyn", "obs"))
        for i, m in enumerate(sw.members):
            self._draw_member(i, m, now)
        if self.cursor is not None:
            f, r = self.cursor
            m = sw.member(self.sel)
            ok = self.ctl.in_room(f, r, max(self.ctl.margin, ng.TTD_WALL_IN))
            x, y = self.w2s(f, r)
            cv.create_text(x + 12, y - 12, anchor="sw", text=f"드론 {m.k if m else '?'} 목표?  x {f:+.2f}  y {r:+.2f}",
                           font=self.mono, fill="#333" if ok else "#b00", tags="dyn")

    def _draw_member(self, i: int, m: Member, now: float) -> None:
        cv, ctl, col = self.cv, m.ctl, m.color
        tags = ("dyn", f"d{m.k}")
        try:
            trail = tuple(ctl.trail)
        except RuntimeError:
            trail = ()
        if len(trail) >= 2:
            pts = [c for p in trail for c in self.w2s(*p)]
            cv.create_line(*pts, fill=ng.fade_color(col, 0.55), width=2, tags=tags)
        g = ctl.gui_state()
        if ctl.home is None:                         # 처음 이륙 전: 바닥 UWB 자리 (기체 앞 = 지도 위로 놓았다고 보고)
            p = self.sw.ground_pos(m, now, need=1)
            g = (p[0], p[1], 0.0, 0.0, 0.0) if p is not None else None
        if ctl.flying and g is not None:             # 목표: 드론 색 X (도착하면 가늘게), 가는 중이면 점선
            tf, tr = ctl.target
            tx, ty = self.w2s(tf, tr)
            dx, dy = self.w2s(g[0], g[1])
            if not ctl.arrived:
                cv.create_line(dx, dy, tx, ty, fill=col, dash=(4, 3), tags=tags)
            s, wdt = 8, (2 if ctl.arrived else 3)
            cv.create_line(tx - s, ty - s, tx + s, ty + s, fill=col, width=wdt, tags=tags)
            cv.create_line(tx - s, ty + s, tx + s, ty - s, fill=col, width=wdt, tags=tags)
            cv.create_text(tx + s + 2, ty - s, anchor="sw", text=str(m.k), fill=col, font=("Malgun Gothic", 8, "bold"),
                           tags=tags)
        st = ctl.ttd_view(now)                       # TT-D-ERG 기준점 p^v: 드론 색 + (더 새 TGOTO 가 꺼짐이면 안 그림)
        if st is not None and st.state in (1, 2, 3):
            px, py = self.w2s(*st.pv)
            s = 6
            cv.create_line(px - s, py, px + s, py, fill=col, width=2, tags=tags)
            cv.create_line(px, py - s, px, py + s, fill=col, width=2, tags=tags)
        if g is None:
            return
        f, r, _vf, _vr, dyaw = g
        stale = ctl.home is not None and ctl.view_age() > 2.0 * ctl.view_late_s()
        c = ng.STALE if stale else col
        x, y = self.w2s(f, r)
        ra = ng.TTD_R_A * self.ppm                   # R_a: 두 드론의 이 원이 닿으면 중심 거리 0.5 m
        cv.create_oval(x - ra, y - ra, x + ra, y + ra, outline=c, width=2 if i == self.sel else 1,
                       dash=None if i == self.sel else (3, 4), tags=tags)
        rad = ng.DRONE_R * self.ppm
        cv.create_oval(x - rad, y - rad, x + rad, y + rad, outline=c, width=3,
                       fill=ng.fade_color(col, 0.8) if i == self.sel else "", tags=tags)
        hx, hy = self.w2s(f + 2 * ng.DRONE_R * math.cos(dyaw), r + 2 * ng.DRONE_R * math.sin(dyaw))
        cv.create_line(x, y, hx, hy, fill=c, width=2, arrow="last", tags=tags)
        cv.create_text(x, y, text=str(m.k), fill=c, font=("Malgun Gothic", 10, "bold"), tags=tags)

    # ---------------- 주기 ----------------
    def _update_status(self) -> None:
        sw = self.sw
        now = time.monotonic()
        for i, m in enumerate(sw.members):
            vs, lbs = self.rows[i]
            ctl, s = m.ctl, m.ctl.s
            vs[2].set("연결됨" if ctl.link.connected else "끊김")
            if s.last_hb == 0.0:
                vs[3].set("응답 없음")
            else:
                vs[3].set(f"{mode_name(s.custom_mode)} {'ON' if s.armed else 'OFF'}" + (" 끊김!" if now - s.last_hb > 3 else ""))
            st = ctl.tg if ctl.tag_mode else None
            h = ctl.height()
            vs[4].set(f"{st.h:.2f}" if st is not None and now - st.t < TG_FRESH_S else (f"{h:.2f}" if h is not None else "-"))
            ph = ctl._phase or "대기"
            if st is not None and now - st.t < TG_FRESH_S:
                ph += f" · {ng.TG_STATE_NAME.get(st.state, st.state)}"
            vs[5].set(ph)
            tt = ctl.ttd_view(now)                   # "TTD" 1 Hz 의 '끈 뒤 한 번' 이 빠져도 켜짐으로 남지 않게
            if tt is not None and tt.state != 0:
                txt = ng.TTD_STATE_NAME.get(tt.state, str(tt.state))
                if tt.state in (2, 3):
                    txt += f" · {ng.TTD_BINDING_NAME.get(tt.binding, tt.binding)}"
                    txt += f" · {tt.gap:.2f} m" if tt.gap < 30 else ""
                txt += f" · 관 {tt.tubes}"
            elif not ctl.tag_mode:
                txt = "-"
            else:
                txt = "꺼짐" + ("" if ctl.ttd_supported() else f" (판 {ctl.tag_protocol}: 없음)")
            vs[6].set(txt)
            vs[7].set(f"{ctl.tag_acks_lost}/{ctl.tag_cmds}")
            bg = "#dde8f7" if i == self.sel else ng.BG
            for lb in lbs:
                lb.configure(bg=bg)
        if sw.alarm:
            self.alarm_var.set(sw.alarm)
            self.alarm_lbl.configure(bg="#c0392b")
        else:
            self.alarm_var.set("")
            self.alarm_lbl.configure(bg=ng.BG)
        mp = sw.min_pair
        if mp is None:
            self.gap_var.set("가장 가까운 두 대: -")
            self.gap_lbl.configure(fg="#333")
        else:
            d, ka, kb = mp
            self.gap_var.set(f"가장 가까운 두 대: 드론 {ka}-{kb}  {d:.2f} m"
                             + (f"   (이번 비행 최소 {sw.min_seen:.2f} m)" if sw.min_seen is not None else ""))
            self.gap_lbl.configure(fg="#c0392b" if d < CLOSE_WARN_M else "#c77700" if d < 0.6 else "#2e7d4f")
        m = sw.member(self.sel)
        self.sel_var.set(f"고른 드론: {m.k} (키 {self.sel + 1}) — 왼쪽 클릭 = 이 드론의 목표" if m else "")

    # ---------------- 입력 ----------------
    def on_click(self, ev) -> None:
        f, r = self.s2w(ev.x, ev.y)
        self.post(self.sw.goal, self.sel, round(f, 2), round(r, 2))

    def on_right_click(self, ev) -> None:
        f, r = self.s2w(ev.x, ev.y)
        self.post(self.sw.add_obstacle, round(f, 2), round(r, 2), float(self.a.obstacle_r))

    def on_kill(self, _ev=None):
        self.post(self.sw.kill_all)
        return "break"

    def on_hold(self, _ev=None):
        self.post(self.sw.hold_all)
        return "break"

    def on_takeoff(self) -> None:
        sw = self.sw
        why = sw.takeoff_check()
        if why:
            self.post(sw.log_list, "모두 이륙 못 함:", why)
            return
        alt = float(self.a.alt)
        now = time.monotonic()
        spots = "\n".join(f"  드론 {m.k}: x {p[0]:+.2f}, y {p[1]:+.2f}" for m in sw.members
                          for p in [sw.ground_pos(m, now)] if p is not None)
        ok = self.mb.askokcancel(
            "모두 이륙",
            f"{len(sw.members)}대를 {alt:.1f} m 로 이륙합니다 (모두 TT-D-ERG).\n\n"
            f"삐 · 삐 · 삐 (1초 간격) 다음 긴 '피~' 와 함께 드론 {sw.members[0].k} 부터 "
            f"{self.a.takeoff_gap:g}초 간격으로 시동이 걸리고, 모두 시동되면 같은 간격으로 이륙합니다.\n"
            "모든 기체 앞이 지도 위쪽(+x)을 보나요? 프롭과 주변 사람을 확인했나요?\n"
            f"드론끼리 {GROUND_SEP_M:g} m 넘게, 벽에서 {START_IN_M:.2f} m 넘게 떨어져 있나요? (이륙하며 밀려도 닿지 않게)\n\n"
            f"바닥 자리 (UWB):\n{spots}\n\n언제든 스페이스 = 모두 그 자리 착륙",
            default=self.mb.CANCEL, parent=self.root)
        if ok:
            self.post(sw.takeoff_all, alt)

    def on_close(self) -> None:
        if self.closing:
            return
        if any(m.ctl.s.armed for m in self.sw.members) and not self.mb.askokcancel(
                "끝내기", "시동 상태인 드론이 있습니다. LAND 를 보내고 끝낼까요?", default=self.mb.CANCEL, parent=self.root):
            return
        self.closing = True
        fut = asyncio.run_coroutine_threadsafe(self.sw.shutdown(), self.loop)
        deadline = time.monotonic() + 10.0

        def wait_done():
            if fut.done() or time.monotonic() > deadline:
                self._drain_log()
                self.root.destroy()
            else:
                self.root.after(100, wait_done)

        wait_done()


# --------------------------------------------------------------------------
def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="드론 여러 대: 지도에서 드론마다 점 찍기, 모두 TT-D-ERG 로 피함. 킬 = 스페이스 (모두)")
    p.add_argument("--drones", default=DEFAULT_DRONES,
                   help="드론 번호 (쉼표, 1~6, 6대까지): k -> BLE N6-DRONE-k, 태그 번호 k-1. "
                        f"기본 {DEFAULT_DRONES} (3호기, 5호기, 6호기). 2대면 3,5")
    p.add_argument("--alt", type=float, default=1.0, help="이륙 높이 m (0.3~1.5). 기본 1.0")
    p.add_argument("--speed", type=float, default=0.5, help=f"최고 속도 m/s (0.1~{SPEED_MAX}). 기본 0.5")
    p.add_argument("--room", default="2.4x3", help="구역 '가로x세로' m (n6_goto 와 같음). 기본 2.4x3")
    p.add_argument("--origin", default="1.2,1.2", help="(0,0) 의 위치 (n6_goto 와 같음). 기본 1.2,1.2")
    p.add_argument("--margin", type=float, default=0.3, help="지도 가장자리에서 이만큼 안쪽만 (m)")
    p.add_argument("--max-time", type=float, default=240.0,
                   help="첫 드론이 날기 시작하고 이 시간이 지나면 모두 착륙 s (30~280. 태그는 시작 뒤 300 s 에 스스로)")
    p.add_argument("--takeoff-gap", type=float, default=TAKEOFF_GAP_S, help="모두 이륙: 드론 사이 시동 간격 s (0.5~3)")
    p.add_argument("--no-arm", action="store_true", help="연결·표시만 (이륙 막음)")
    p.add_argument("--no-fc-beep", action="store_true", help="FC 부저로 경고음 보내지 않음")
    p.add_argument("--scan-timeout", type=float, default=8.0)
    p.add_argument("--log-dir", default=str(ng.HERE / "logs"))
    p.add_argument("--anchors", default=str(ng.DEFAULT_ANCHORS), help="앵커 좌표 CSV (모든 태그에 보냄)")
    p.add_argument("--antenna-offset", type=float, default=0.045, help="태그 안테나 높이 - 거리 센서 값 m (n6_goto 와 같음)")
    p.add_argument("--obstacle", action="append", default=[], metavar="X,Y,R",
                   help="가상 장애물 '지도 x,y,반지름' m (모든 드론에, 여러 번, 8개까지). x 가 음수면 --obstacle=-0.3,0,0.3")
    p.add_argument("--obstacle-r", type=float, default=0.3, help="오른쪽 클릭으로 놓는 장애물의 반지름 m (기본 0.3)")
    p.add_argument("--sim", action="store_true", help="기체 없이: 드론마다 가짜 FC + 태그 펌웨어 DLL 복사본 + UWB 무선 흉내")
    p.add_argument("--sim-start", default="",
                   help="--sim: 드론마다 시작 자리 'x,y;x,y;...' (지도 m). 음수로 시작하면 \"--sim-start=-0.6,0;1.2,0\"")
    p.add_argument("--sim-guid-timeout", type=float, default=0.5, help="--sim 의 GUID_TIMEOUT (기본 0.5)")
    p.add_argument("--sim-ble-loss", type=float, default=0.0, help="--sim: 태그 → 노트북 메시지를 이 확률로 버림 (0~0.9)")
    p.add_argument("--sim-radio-loss", type=float, default=0.005, help="--sim: UWB 방송 조각을 받는 쪽마다 이 확률로 잃음")
    p.add_argument("--sim-seed", type=int, default=1)
    p.add_argument("--tag-src", default=str(TAG_SRC_V37),
                   help=f"--sim 의 태그 펌웨어 소스 폴더 (기본 v3.7: {TAG_SRC_V37})")
    a = p.parse_args(argv)
    try:
        a.drone_list = [int(v) for v in a.drones.split(",") if v.strip()]
    except ValueError:
        p.error("--drones 는 '3,4' 처럼")
    if not 1 <= len(a.drone_list) <= MAX_DRONES or len(set(a.drone_list)) != len(a.drone_list) or \
            not all(1 <= k <= MAX_DRONES for k in a.drone_list):
        p.error(f"--drones 는 1~{MAX_DRONES} 의 서로 다른 번호, {MAX_DRONES}개까지")
    if not 0.1 <= a.speed <= SPEED_MAX:
        p.error(f"--speed 는 0.1 ~ {SPEED_MAX} m/s")
    if not 30.0 <= a.max_time <= 280.0:
        p.error("--max-time 은 30 ~ 280 s")
    if not 0.5 <= a.takeoff_gap <= 3.0:
        p.error("--takeoff-gap 은 0.5 ~ 3 s")
    if not 0.0 <= a.sim_ble_loss <= 0.9 or not 0.0 <= a.sim_radio_loss <= 0.5:
        p.error("--sim-ble-loss 는 0 ~ 0.9, --sim-radio-loss 는 0 ~ 0.5")
    try:
        a.obstacles = [tuple(float(v) for v in s.split(",")) for s in a.obstacle]
        assert all(len(o) == 3 and o[2] > 0 for o in a.obstacles) and len(a.obstacles) <= ng.OBSTACLE_MAX
    except (ValueError, AssertionError):
        p.error(f"--obstacle 은 '0.3,0,0.3' 처럼 (반지름 > 0, {ng.OBSTACLE_MAX}개까지)")
    n = len(a.drone_list)
    if a.sim_start:
        try:
            a.sim_starts = [tuple(float(v) for v in s.split(",")) for s in a.sim_start.split(";") if s.strip()]
            assert all(len(s) == 2 for s in a.sim_starts)
        except (ValueError, AssertionError):
            p.error("--sim-start 는 'x,y;x,y' 처럼")
        if len(a.sim_starts) != n:
            p.error(f"--sim-start 는 드론 수({n})만큼")
    else:
        a.sim_starts = default_starts(n)
    if (a.sim_start or a.sim_ble_loss) and not a.sim:
        p.error("--sim-start, --sim-ble-loss 는 --sim 과 같이만")
    d0 = ng.parse_args(drone_argv(a, a.drone_list[0], n))     # 구역·높이 등은 n6_goto 가 확인 (틀리면 여기서 끝남)
    a.bounds, a.demo = d0.bounds, False
    return a


def main(argv: Optional[List[str]] = None) -> None:
    args = parse_args(argv)
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass
    stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    log_dir = Path(args.log_dir)
    console = SwarmConsole(log_dir / f"n6_swarm_{stamp}.log")
    if args.sim:
        use_tag_src(Path(args.tag_src))
        console.event(f"태그 펌웨어 DLL: {ng.build_tag_dll()} (소스 {ng._TAG_SRC['dir']}) — 드론마다 복사해 부름")
    loop = asyncio.new_event_loop()
    threading.Thread(target=loop.run_forever, name="n6_swarm-asyncio", daemon=True).start()
    swarm = asyncio.run_coroutine_threadsafe(build_swarm(args, console, stamp), loop).result(120)
    fmin, fmax, rmin, rmax = args.bounds
    console.event(f"n6_swarm 시작 — 드론 {args.drone_list}{' (시뮬레이션)' if args.sim else ''}, 지도 앞뒤 {fmin:+g}~{fmax:+g} m, "
                  f"좌우 {rmin:+g}~{rmax:+g} m, 최고 {args.speed:g} m/s, 모두 TT-D-ERG (이웃 {len(args.drone_list) - 1}대), "
                  f"기록 {console.log_path}")
    if args.sim:
        console.event("시뮬레이션 시작 자리: " + ", ".join(f"드론 {k} ({x:+.2f}, {y:+.2f})"
                                                     for k, (x, y) in zip(args.drone_list, args.sim_starts)))
    import tkinter as tk
    root = tk.Tk()
    SwarmApp(root, swarm, loop, args, console)
    try:
        root.mainloop()
    finally:
        loop.call_soon_threadsafe(loop.stop)
        for m in swarm.members:
            m.con.close()
        console.close()


if __name__ == "__main__":
    main()
