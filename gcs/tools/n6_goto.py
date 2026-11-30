#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""
n6_goto.py — 드론 1대: 지도에서 점을 찍으면 그 점으로 간다. 높이는 그대로, x·y 만 움직인다. (tkinter 화면)

경로는 n6_fly.py 와 같다: 노트북 --BLE--> XIAO --> N6 보드(tagf) --> FC (ArduCopter 4.7, GUIDED).
BLE 연결, 지상국 하트비트(5 Hz, sysid 250), FC 설정, 페일세이프 파라미터 확인, GUIDED/시동/이륙/착륙 순서는
n6_fly.py 의 코드를 그대로 가져다 쓴다(같은 폴더에 n6_fly.py 가 있어야 한다).

좌표
  * UWB 보정 켬 (기본, 태그 tagf-v3.3 필요): 지도 = 앵커를 잰 바닥 좌표 (구역 가운데 (0,0), x 앞, y 오른쪽, 1칸 1 m).
    기체는 지도 위쪽(+x)을 보게 놓는다. 시작 자리는 시동 직전의 UWB 위치로 잡는다.
    FC 위치(광류, 부드럽지만 밀림)를 UWB(흔들리지만 안 밀림)로 고친다 (UwbFusion). FC 설정은 바꾸지 않는다.
    앵커 좌표는 --anchors CSV 에서 읽어 연결할 때 태그에 보낸다. 태그가 v3.3 이 아니면 아래처럼 FC 위치만 쓴다.
  * UWB 끔 (--no-uwb, 또는 태그가 UWB 를 안 보냄): 시동 직전 자리 = (0, 0), 그때 기체 앞 = +x. FC 위치만 쓰므로 밀릴 수 있다.
  * 한 번 잡은 원점은 FC 를 껐다 켜거나 '원점 다시 잡기' 를 누르기 전까지 그대로 쓴다 (두 번째 이륙도 같은 지도).
  * 화면의 'UWB 보정' 을 끄면 FC 위치만으로 유지한다 (UWB 는 계속 기록 -> 밀림을 비교하는 시험용).
  * 지도: 가로 4 m (좌우, y) x 세로 5 m (앞뒤, x) (--room). 원점은 기본으로 지도 가운데 (--origin 으로 바꿈).

태그 제어 (태그 tagf-v3.4, 태그의 fcl.h 7. 기본)
  * 연결할 때 태그에 "점 이동 제어가 되나" 묻는다 (COMMAND_LONG 31011, op 0). 받으면 태그가 위치 합치기와 속도 명령을 맡는다:
    노트북은 구역·최고 속도·UWB 켬/끔을 보내고, 시동 전에 시작 자리(op 1), 이륙 뒤 시작(op 2), 찍은 점(op 3), 멈춤(op 4),
    착륙(op 5: 태그가 자리를 잡은 채 내려와 0.2 m 에서 LAND), 킬(op 6 + LAND) 을 보낸다.
    화면의 위치·목표·도착·UWB 상태와 trace 기록은 태그의 상태 메시지(DEBUG_FLOAT_ARRAY "TGOTO", 약 4 Hz)로 그린다.
  * 태그 상태가 1.5 s 넘게 안 오면 경고, 3 s 넘게 안 오면 노트북이 FC 에 LAND 를 바로 보낸다.
  * 태그가 op 0 에 답이 없으면(v3.3 이하) 또는 --laptop-control 이면 아래의 노트북 제어로 난다 (예전과 같음).
    UWB 설정(v3.3)에도 답이 없고 UWBPOS 도 안 오는 태그(v3.2 이하)에는 op 0 을 묻지 않는다.
  * 명령 판 3 (태그 v3.5, 11-29: 태그 → 노트북 쪽 BLE 에서 답의 46 % 가 사라짐):
    - 명령마다 번호(token, param7)를 붙이고 다시 보낼 때도 같은 번호. 0.5 s 마다 8번까지.
      답(ACK)이 사라져도 태그 상태(TGOTO 값 14 = echo, 15 = token)가 이 번호면 그것으로 받음/거부를 안다.
    - op 0 뒤로 태그는 FC 위치·자세·거리 센서·UWBPOS 를 1 Hz 만 넘긴다 (30~40 % 빠짐): 노트북의 '새 값' 기준을 늘림.
      태그 상태는 바닥 2 Hz, 제어 중 4 Hz.
    - 이륙: 0.40 m 가 되면 바로 op 2 (param3 = 오를 높이). 나머지는 태그가 올리고 지킨다 (높이 0.97 m 를 기다리지 않음).
    - 이륙 전 UWB 확인: 최근 UWBPOS 에 앵커 셋을 다 쓴 정상 위치가 없으면 빠진 앵커를 알리고 이륙하지 않는다.
    - 이웃 태그 (v3.6): DEBUG_FLOAT_ARRAY "NBR" (array_id = 태그 번호) 를 지도에 그린다 (3 s 지나면 흐리게, 10 s 면 지움).
    - 이륙 중에 높이를 태그에 맡기는 것은 GUID_TIMEOUT 이 1 s 아래일 때만 (아니면 FC 이륙이 끝난 뒤 op 2, 높이 0).
  * 명령 판 4 (태그 v3.7, TT-D-ERG. --ttd, --obstacle, 화면 체크·오른쪽 클릭):
    - 인사의 답(ACK)에만 판 번호가 있다: 상태 echo 로만 받았으면 답이 올 때까지 다시 묻는다 (못 받으면 판 3 + 경고).
    - 시작 자리(op 1)를 받은 뒤 가상 장애물(op 11)을 처음부터 다시 보낸다 (태그는 op 1 에서 장애물·op 14 값을 지움).
      다 받지 않으면 이륙하지 않는다. 이륙한 자리에 선 뒤 op 13 으로 켜고, 켜기 전에 찍은 점은 다시 보낸다.
    - 날면서 태그가 TT-D-ERG 를 스스로 끄면 (ttd_fail, ttd_no_frame 등) 경고하고 화면 체크를 끈다. 다시 켜지 않는다:
      사람이 다시 체크하면 op 13. 꺼진 채로는 찍은 점으로 곧장 가며, 가상 장애물을 지나가는 점은 받지 않는다.
      op 13 을 태그가 받지 않았을 때 (구역 밖 등)도 같다. 켜기 전 (이륙한 자리에 서고 1.5 s 동안)에도
      가상 장애물을 지나가는 점은 받지 않는다 (곧장 가면 장애물 안으로 들어가 TT-D-ERG 가 그 자리에서 멈춘다).
    - 지금 자리가 가상 장애물의 피하는 거리 (R_o + R_a) 안이면 TT-D-ERG 가 움직이지 못한다: 그 자리에서는 이륙하지 않고
      (+5 cm), 날면서 켜지 않고, 날고 있는 기체 위에는 장애물을 놓지 않는다. 기준점이 3 s 넘게 멈추면 경고.
    - "TTD" 상태는 1 Hz (BLE 로 빠짐): 5 s 안의 것만 화면에. op 3 거절 까닭 13 = 옆 기체가 날고 있음 (태그 제어 중,
      TT-D-ERG 가 아니어도): 피하지 않는 곧은 이동은 안 됨.

움직이는 방법 (노트북 제어)
  * 노트북이 0.2 s 마다 속도 명령(SET_POSITION_TARGET_LOCAL_NED: 수평 속도, 높이 속도 0, 기수 방향 = 원점 때 방향)을 보낸다.
    속도 = 목표까지 거리 x 1.0 /s 를 최고 속도(화면에서 고름, 0.8 m/s 까지)로 자른 것. 속도 명령은 1 m/s^2 로 천천히 바꾼다.
  * 위치 목표 명령을 쓰지 않는 이유: 이 FC 들은 WP_SPD 가 10 m/s 라서, 위치만 주면 그 한도로 간다.
  * 기수 방향을 꼭 같이 보내는 이유: WP_YAW_BEHAVIOR 2 라서 안 보내면 가는 쪽으로 기체가 돈다.

안전
  * 이륙 전 경고음: 삐(0 s) 삐(1 s) 삐(2 s) 피~(3 s, 1초 길게). 피~ 와 함께 시동 → 이륙. 노트북 스피커 + FC 부저(있으면).
    GUIDED 는 경고음 전에 먼저 걸어 본다 (거부되면 경고음도 없이 멈춤).
  * 지도 가장자리에서 --margin(기본 0.3 m) 안쪽 점만 받는다. 기체가 지도 밖으로 나가면 LAND.
  * 위치 값이 1 s 넘게 안 오면 속도 0, 3 s 넘게 안 오면 LAND.
  * GUID_TIMEOUT 이 1 s 보다 길면 최고 속도를 0.3 m/s 로 묶는다. BLE 가 멈추면 FC 는 마지막 속도 명령으로
    GUID_TIMEOUT 동안 더 가기 때문이다 (3 s x 0.8 m/s = 2.4 m). 0.5 s 로 바꾸면 0.8 m/s 까지 쓴다.
  * 스페이스 = 킬 (그 자리 LAND, 착지하면 FC 가 시동 끔).  Esc = 그 자리에 멈춤.
    '비상 정지' 버튼을 1초 안에 두 번 = 모터 끔 (강제 DISARM, 공중이면 추락).
  * BLE 가 끊기면 FC 가 3 s 뒤 스스로 LAND (FS_GCS), 보드(tagf)가 LAND 9 s 뒤 시동을 끈다. 다시 붙어도 자동으로 날지 않는다.
  * --max-time(기본 300 s) 이 지나면 스스로 착륙한다.
  * 앵커 1 이 대본(프로그램 1, 2)을 돌리면 보드도 속도 명령을 보낸다. 이 화면을 쓸 때 앵커 1 은 대본 없는 판이어야 한다.

사용법 (C:\n6\venv 의 파이썬)
  C:\n6\venv\Scripts\python.exe C:\n6\fly\n6_goto.py --name N6-DRONE-1
  C:\n6\venv\Scripts\python.exe C:\n6\fly\n6_goto.py --name N6-DRONE-4 --alt 0.8 --origin 2,1   # 원점: 왼쪽 벽 2 m, 뒤쪽 벽 1 m
  C:\n6\venv\Scripts\python.exe C:\n6\fly\n6_goto.py --sim                                       # 기체 없이 가짜 FC 로 화면 시험
  C:\n6\venv\Scripts\python.exe C:\n6\fly\n6_goto.py --sim --sim-tag-dll                         # 가짜 FC + 실제 태그 펌웨어 코드(DLL)
  C:\n6\venv\Scripts\python.exe C:\n6\fly\n6_goto.py --name N6-DRONE-3 --laptop-control          # 태그가 v3.4 여도 노트북이 제어
  C:\n6\venv\Scripts\python.exe C:\n6\fly\n6_goto.py --sim --sim-tag-dll --sim-ble-loss 0.45 --sim-neighbor 1,-0.5
                 # 태그 → 노트북 메시지를 45 % 버림 + (1, -0.5) 에 떠 있는 가짜 이웃 태그
  --sim-tag-dll: C:\n6\tagv3\tag 의 fcl.c, upos.c, ufuse.c 를 zig cc 로 C:\n6\fly\build\fcl_tag.dll 로 만들어 쓴다
                 (소스가 더 새것이면 다시 만듦. 이 파이썬에 ziglang 이 있어야 함). --ttd 나 --obstacle 을 주고 --tag-src 를
                 주지 않으면 비행할 펌웨어 (TT-D-ERG 가 있는 v3.7, C:\n6\tagv3_stage39\tag) 로 만든다.
기록: C:\n6\fly\logs\n6_goto_<시각>.log (사건), n6_goto_<시각>_trace.csv (0.2 s 마다 위치, 목표, 속도 명령),
      n6_goto_<시각>_uwb.csv (UWB 한 점마다: 원래 UWB, 같은 때 FC, 받아들였는지, 보정 상태)
      태그 제어일 때: trace 는 태그 상태가 올 때마다 한 줄 (속도 명령 칸은 비움, 끝에 tag_state, tag_flags, innov 칸을 더함),
      uwb.csv 의 result 는 "tag", pred/innov/b/delta/frozen/target 은 그때의 태그 상태 값 (pred = 태그가 합친 위치).
"""
from __future__ import annotations

import argparse
import asyncio
import collections
import csv
import ctypes
import datetime as _dt
import math
import os
import queue
import random
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable, List, Optional, Tuple

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import n6_fly as nf  # noqa: E402  (BLE, 하트비트, FC 설정, 페일세이프 확인)
from n6_fly import (ACCEPTED, FC_COMPID, FC_SYSID, MODE_GUIDED, MODE_LAND, TestAborted,  # noqa: E402
                    TestFailed, mavlink2, mode_name, result_name)

try:
    import winsound
except ImportError:  # 윈도가 아니면 노트북 소리 없음
    winsound = None

# --------------------------------------------------------------------------
# 상수
# --------------------------------------------------------------------------
SPEED_MAX = 0.8            # m/s: 항속 한도 (2026-11-28 사용자 결정)
SPEED_SLOW = 0.3           # GUID_TIMEOUT 이 길거나 모를 때의 한도
GUID_TIMEOUT_OK_S = 1.0
CONTROL_PERIOD_S = 0.2     # 속도 명령 5 Hz (위치 값도 5 Hz 로 온다)
KP = 1.0                   # 1/s
ACCEL = 1.0                # m/s^2: 노트북 쪽 속도 명령 변화 한도 (FC 도 WP_ACC, PSC_NE_JERK 로 다듬는다)
LAG_S = 0.2                # 위치 값이 늦게 오는 만큼 앞을 내다본다
ARRIVE_M = 0.08
POS_HOLD_S = 1.0
POS_LAND_S = 3.0
YAW_FRESH_S = 2.0
DRONE_R = 0.15             # 3인치 덕트 기체 반지름 어림 (화면용)
# SET_POSITION_TARGET_LOCAL_NED type_mask: 위치(1|2|4), 가속(64|128|256), 회전 속도(2048) 무시 -> 속도 + 기수 방향
TYPE_MASK_VEL_YAW = 0x0007 | 0x01C0 | 0x0800
BEEP_SHORT = (1000, 150)   # Hz, ms
BEEP_LONG = (1500, 1000)
TUNE_SHORT = b"MFT150L8O6C"   # FC 부저 (MML). 톤 부저가 없는 FC 는 무시한다
TUNE_LONG = b"MFT120L2O6C"
ESTOP_WINDOW_S = 1.0
# 정밀 착륙: 자리를 잡은 채 이 속도로 내려와 이 높이(거리 센서)에서 LAND 로 넘김
DESCEND_MS, LAND_HANDOFF_M, DESCEND_MAX_S = 0.30, 0.20, 10.0
# UWB (태그 tagf-v3.3 이 위치를 풀어 보냄. 태그의 fcl.h 6)
TAG_SYSID, TAG_COMPID = 251, 191
CMD_UWB_CONFIG = 31010                     # MAV_CMD_USER_1, 태그가 받는 설정 명령
DEFAULT_ANCHORS = HERE / "anchors.csv"   # --anchors 로 줌 (firmware/uwb/results/*_room_anchors/)
UWB_STATUS = {0: "정상", 1: "좌표 없음", 2: "거리 모자람", 3: "안 풀림", 4: "세 거리 안 맞음", 5: "엉뚱한 곳"}
# 태그 제어 (태그 tagf-v3.4, 태그의 fcl.h 7)
CMD_TGOTO = 31011                          # MAV_CMD_USER_2, param1 = 무엇 (0 인사 ~ 10 UWB 다시 맞춤)
TG_HELLO, TG_HOME, TG_START, TG_GOTO, TG_HOLD, TG_DESCEND, TG_STOP, TG_SPEED, TG_FENCE, TG_UWB_USE, TG_REALIGN = range(11)
TGS_OFF, TGS_FLY, TGS_DESCEND = 0, 1, 2   # 태그 상태 메시지의 '상태'
TG_STATE_NAME = {TGS_OFF: "꺼짐", TGS_FLY: "제어 중", TGS_DESCEND: "내려오는 중"}
# 태그 상태 메시지의 '표시' 비트 (fcl.c 의 tg_flag)
TGF_BASE, TGF_STARTED, TGF_FROZEN, TGF_TRIP_REJ, TGF_TRIP_DRIFT = 1, 2, 4, 8, 16
TGF_ARRIVED, TGF_POS_STALE, TGF_HOME_FAIL, TGF_FENCE = 32, 64, 128, 256
TGF_TRIP_TOTAL, TGF_UWB_STALE, TGF_LANDING, TGF_BRAKE, TGF_FC_ONLY, TGF_GCS_SP = 512, 1024, 2048, 4096, 8192, 16384
TGF_ALT_BAD = 32768        # 판 3: 높이 값이 서로 안 맞거나 안 올라 태그가 그 비행 동안 높이를 FC 에 돌려줌
TGF_TRIPS = TGF_TRIP_REJ | TGF_TRIP_DRIFT | TGF_TRIP_TOTAL
# 태그가 거절한 까닭 (판 2: COMMAND_ACK result_param2 = op | 까닭 << 8, 태그의 fcl.c enum tg_deny)
# TT-D-ERG (태그 v3.7, 태그의 fcl.h 9)
TG_OBSTACLE, TG_STEP_TEST, TG_TTD, TG_TTD_PARAM = 11, 12, 13, 14
TTD_STATE_NAME = {0: "꺼짐", 1: "기다림", 2: "피하며 감", 3: "도착"}
TTD_BINDING_NAME = {0: "가속 한도", 1: "관 1(목표 쪽)", 2: "이웃·장애물", 3: "벽", 4: "속도 한도"}
TGF_TTD_ON, TGF_TTD_WAIT, TGF_STEP = 65536, 131072, 262144
TTD_R_A = 0.25              # 태그 기본 R_a (드론 몸 반지름 + 여유), 화면에 장애물 + R_a 를 점선으로
TTD_WALL_IN = 0.55          # TT-D-ERG 목표는 벽에서 max(여유, R_a + zeta_w = 0.25 + 0.3) 안쪽 (태그가 그 밖은 거절)
TTD_FRESH_S = 5.0           # "TTD" 상태는 1 Hz (v3.7 마지막 판, 전에는 2 Hz) 에 BLE 로 45 % 까지 빠짐 → 이만큼 안이면 새 값
TTD_NEED_MASK_MAX = 63      # op 13 의 d (COMMAND_LONG param5) = 관을 받아야 할 이웃 태그 번호 비트 (0~5). 0 = 수만 봄 (예전)
OBSTACLE_MAX = 8
TGD_HEIGHT = 7              # 거절 까닭 7 = 높이 모자람
# 거절 까닭 13 (v3.7 마지막 판, 태그 fcl.c ttd_air_neighbor): TT-D-ERG 가 아닌 목표(op 3)·계단 시험(op 12)인데 2 s 안에
# 들은 이웃이 태그 제어 중 (관의 AIR 또는 상태의 CONTROL = 날기·내려오기. TT-D-ERG 로 나는지는 상관없음).
# 번호는 태그 fcl.c 의 enum tg_deny 와 같아야 한다 (test_n6_goto.py K 가 태그 소스의 enum 과 맞춰 봄)
TGD_NBR_TTD = 13
TTD_START_KEEP_M = 0.05     # 이륙 전: 지금 자리가 장애물의 R_o + R_a + 이만큼 밖이어야 (안이면 TT-D-ERG 기준점이 못 움직임)
TTD_STUCK_S = 3.0           # TT-D-ERG 기준점이 이만큼 멈추면 (delta <= 0, 태그 E ttd_frozen 과 같은 기준) 노트북 경고
TG_DENY_TEXT = {1: "지금 상태에서는 못 함", 2: "태그가 본 FC 값(HEARTBEAT·위치·기수)이 늦음", 3: "시동·모드가 맞지 않음",
                4: "시작 자리(op 1)가 없음", 5: "UWB 시작 자리가 없거나, 최근 2 s 정상 UWB 가 없거나, 보정이 스스로 멈춤",
                6: "구역 밖 (또는 구역 설정 없음)",
                7: "0.3 m 넘게 떠 있지 않음, 또는 높이를 FC 에 맡기는데 FC 가 아직 오르내리는 중 (0.2 m/s 넘게)",
                8: "기수가 시작 자리 때와 20도 넘게 다름",
                9: "태그가 LAND 를 보내는 중", 10: "앵커 1 대본이 도는 중", 11: "값이 틀림", 12: "태그가 모르는 명령",
                TGD_NBR_TTD: "옆 기체가 날고 있음 (2 s 안에 들음): 피하지 않는 곧은 이동은 안 됨"}
TG_OP_NAME = {0: "인사", 1: "시작 자리", 2: "시작", 3: "목표", 4: "멈춤", 5: "정밀 착륙", 6: "그만", 7: "최고 속도",
              8: "구역", 9: "UWB 켬/끔", 10: "UWB 다시 맞춤", 11: "가상 장애물", 12: "계단 응답 시험", 13: "TT-D-ERG 켬/끔",
              14: "TT-D-ERG 값"}
TG_STATUS_WARN_S = 1.5      # 태그 상태가 이만큼 안 오면 경고 (4 Hz, BLE 로 30~40 % 빠져도 자주 울리지 않게)
TG_STATUS_LAND_S = 3.0      # 이만큼 안 오면 노트북이 FC 에 LAND 를 바로 보냄
TG_HOME_WAIT_S = 3.5        # 시작 자리(op 1) 뒤 UWB 시작 자리를 기다리는 시간 (태그는 3 s 에 포기)
TG_HOME_WAIT3_S = 5.0       # 판 3: 바닥의 태그 상태가 2 Hz 라 시작 자리 알림을 더 기다림
TG_OFF_GRACE_S = 1.5        # 제어 중 태그 상태가 '꺼짐'인데 FC 가 아직 GUIDED 면 이만큼 기다렸다 LAND
TG_RETURN_MAX_M = 0.30      # 이륙 뒤 '이륙한 자리로' 되돌아가기는 이 거리 안일 때만 (넘으면 지도가 옮겨 간 것)
TG_POS_LAND_S = 6.0         # 태그 제어 중 노트북에 오는 FC 위치(약 1 Hz)가 이만큼 없고 태그도 'FC 위치 늦음'이면 LAND
TG_POS_LAND_HARD_S = 15.0   # 태그 표시와 상관없이 이만큼 없으면 LAND (태그가 0.3 s / 1 s 로 먼저 지킨다)
# 판 3 (태그 v3.5): 명령 번호(token) + 상태 메시지의 echo, 태그 모드의 1 Hz, 이륙 중 시작
TG_TRIES3, TG_TRY_S3 = 8, 0.5   # 태그 명령을 0.5 s 마다 8번까지 (같은 번호. 태그는 5 s 안의 같은 명령을 다시 하지 않음)
TG_HELLO_PROTO_TRIES = 6    # 인사(op 0)를 상태의 echo 로만 받으면 (답 ACK 가 빠짐) 판 번호를 읽으려고 이만큼까지 다시 물음
UWB_CFG_TRIES, UWB_CFG_TRY_S = 8, 0.5   # UWB 설정(31010)도 (같은 값을 다시 넣는 것이라 몇 번이든 괜찮음)
TAG_POS_FRESH_S = 5.0       # 판 3 태그 모드: FC 위치·기수는 1 Hz 로 와서 30~40 % 빠짐 → 이만큼 안이면 새 값으로 봄
TG_GROUND_FRESH_S = 3.0     # 판 3: 바닥의 태그 상태(2 Hz)가 이만큼 안이면 새 값
TG_START_AT_M = 0.40        # 판 3: 이륙 중 이 높이가 되면 시작(op 2, 오를 높이)을 보냄 (태그는 0.3 m 부터 받음)
TG_FRESH_GRACE_S = 3.0      # 판 3: 이륙 때 1 Hz 값이 잠깐 안 왔으면 이만큼 기다렸다가 다시 봄
TG_START_RETRY_S = 6.0     # 높이 모자람(까닭 7)으로 거절되면 0.3 s 마다 다시, 이만큼까지
TG_H_LEAD_S = 0.2           # 상태의 높이는 BLE·거리 센서만큼 늦다: 오르는 빠르기 x (받은 뒤 시간 + 이만큼) 을 더해 봄
TG_DESCEND_MAX3_S = 15.0    # 판 3 태그의 정밀 착륙 한도 (내려올 시간 + 4 s, 최대 15 s)
UWB_CHECK_S = 4.0           # 이륙 전 UWB 확인: 최근 이만큼의 UWBPOS 에 앵커 셋을 다 쓴 정상 위치 (없으면 이만큼 더 기다림)
# 이웃 태그 (태그 v3.6: DEBUG_FLOAT_ARRAY "NBR", array_id = 이웃 번호 0~5)
NBR_FADE_S, NBR_DROP_S = 3.0, 10.0   # 기록 나이가 이만큼 넘으면 흐리게 / 지움
NBRF_VALID, NBRF_FUSED, NBRF_CTRL, NBRF_UWB_TRIP, NBRF_UWB_STALE, NBRF_LANDING, NBRF_RAW = 1, 2, 4, 8, 16, 32, 64
# --sim-tag-dll: 태그 펌웨어의 보드와 상관없는 부분을 PC 용 DLL 로 (tag/test_fcl.py 와 같은 옵션)
TAG_SRC_DIR = Path(r"C:\n6\tagv3\tag")
TAG_SRC_V37 = Path(r"C:\n6\tagv3_stage39\tag")   # 비행할 펌웨어 (tagf-v3.7, 명령 판 4, TT-D-ERG): --ttd/--obstacle 흉내의 기본
TAG_DLL_SOURCES = ("fcl.c", "upos.c", "ufuse.c", "fcl_test_shim.c")
TAG_DLL_HEADERS = ("fcl.h", "upos.h", "ufuse.h", "frames.h")
BUILD_DIR = HERE / "build"
ANCHORS_1128 = {1: (4.954, 0.202, 2.58), 2: (-0.619, -2.895, 2.38), 3: (-2.219, 3.443, 2.38)}   # CSV 가 없을 때 (시뮬레이션)


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def rot(th: float, a: float, b: float) -> Tuple[float, float]:
    c, s = math.cos(th), math.sin(th)
    return a * c - b * s, a * s + b * c


def seg_dist(p: Tuple[float, float], a: Tuple[float, float], b: Tuple[float, float]) -> float:
    """점 p 와 선분 a-b 사이의 가장 짧은 거리"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    t = 0.0 if n < 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def load_anchors(path: Path) -> dict:
    """앵커 좌표 CSV (name,x_m,y_m,z_m; # 줄은 설명) -> {1: (x, y, z), 2: ..., 3: ...}"""
    out = {}
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        p = line.strip().split(",")
        if len(p) >= 4 and p[0] in ("A1", "A2", "A3"):
            out[int(p[0][1])] = (float(p[1]), float(p[2]), float(p[3]))
    if sorted(out) != [1, 2, 3]:
        raise ValueError(f"{path}: A1, A2, A3 가 다 있어야 합니다")
    return out


def _int_of(v, default: int = 0) -> int:
    """float 를 정수로 (NaN, inf 면 default)"""
    v = float(v)
    return int(round(v)) if math.isfinite(v) else default


class TagStatus:
    """태그 상태 메시지 하나 (DEBUG_FLOAT_ARRAY "TGOTO", sysid 251). 지도 좌표 m, m/s.
    판 3: 값 14 = 마지막으로 처리한 명령 (op | 까닭 << 8 | 받음 0x10000), 15 = 그 명령의 param7 (노트북 번호 token).
    pymavlink 는 모자란 값을 0 으로 채우므로 판 2 태그는 echo = token = 0 (노트북 번호는 1 부터라 안 맞음)"""

    __slots__ = ("t", "x", "y", "vx", "vy", "tx", "ty", "h", "state", "flags", "b", "delta_deg", "innov", "speed",
                 "echo", "token")

    def __init__(self, t: float, d) -> None:
        self.t = t                                   # 받은 때 (monotonic)
        self.x, self.y, self.vx, self.vy, self.tx, self.ty, self.h = (float(v) for v in d[:7])
        self.state, self.flags = int(round(d[7])), int(round(d[8]))
        self.b = (float(d[9]), float(d[10]))
        self.delta_deg, self.innov, self.speed = float(d[11]), float(d[12]), float(d[13])
        self.echo = _int_of(d[14]) if len(d) >= 16 else 0
        self.token = _int_of(d[15], -1) if len(d) >= 16 else 0

    @property
    def echo_op(self) -> int:
        return self.echo & 0xFF

    @property
    def echo_why(self) -> int:
        return (self.echo >> 8) & 0xFF

    @property
    def echo_ok(self) -> bool:
        return bool(self.echo & 0x10000)


class TtdStatus:
    """태그의 TT-D-ERG 상태 (DEBUG_FLOAT_ARRAY "TTD", 2 Hz, 태그 v3.7). 지도 좌표 m"""

    __slots__ = ("t", "pv", "pr", "delta", "binding", "n_held", "gap", "state", "tubes", "fails", "n_obs")

    def __init__(self, t: float, d) -> None:
        self.t = t
        self.pv = (float(d[0]), float(d[1]))
        self.pr = (float(d[2]), float(d[3]))
        self.delta = float(d[4])
        self.binding = int(round(d[5]))
        self.n_held = int(round(d[6]))
        self.gap = float(d[7])
        self.state = int(round(d[8]))
        self.tubes = int(round(d[9])) if len(d) > 9 else 0
        self.fails = int(round(d[10])) if len(d) > 10 else 0
        self.n_obs = int(round(d[11])) if len(d) > 11 else 0


class NbrStatus:
    """이웃 태그 하나 (DEBUG_FLOAT_ARRAY "NBR", array_id = 그 태그 번호). 지도 m, m/s.
    data = x, y, vx, vy, 목표 x, y, 높이, 그 기록의 나이 s (보낼 때), 상태 (0/1/2), 표시 (NBRF_*)"""

    __slots__ = ("t", "x", "y", "vx", "vy", "tx", "ty", "h", "age", "state", "flags")

    def __init__(self, t: float, d) -> None:
        self.t = t                                   # 받은 때 (monotonic)
        self.x, self.y, self.vx, self.vy, self.tx, self.ty, self.h, self.age = (float(v) for v in d[:8])
        self.state, self.flags = int(round(d[8])), int(round(d[9]))

    def age_now(self, now: float) -> float:
        """지금 이 기록이 얼마나 묵었나: 받은 뒤 시간 + 보낼 때의 나이"""
        return now - self.t + max(0.0, self.age)


class UwbFusion:
    """FC 위치(광류, 부드럽지만 밀림)를 UWB 위치(흔들리지만 안 밀림)로 고친다. 지도 좌표 = 앵커를 잰 바닥 좌표.

    지도 위치 = Rot(delta) · q + b,   q = Rot(-yaw0) · (FC 위치 - 시동 때 FC 위치)   (시동 때 기체 앞 = 지도 +x 로 놓음)
      b     : 시작 자리 + 지금까지의 밀림. UWB 와의 차이를 TAU_S 에 걸쳐 따라간다 (몇 cm 흔들림은 평균된다).
      rate  : b 가 바뀌는 빠르기 (= FC 가 밀리는 빠르기, 지도 좌표). b 만 따라가면 꾸준한 밀림에 늘 rate x TAU_S 만큼
              늦으므로 같이 잰다 (알파-베타). 제어는 -rate 를 속도 명령에 미리 더해 밀림을 상쇄한다.
      delta : 기체를 놓은 방향 오차 + FC 기수의 밀림. 1~2 s 사이에 30 cm 넘게 움직인 구간들의 이동 방향을
              FC 와 UWB 끼리 비교해 천천히 고친다 (짧은 구간이라 그 사이의 밀림이 거의 안 섞임).
    UWB 한 점은 태그가 같은 순간의 FC 위치와 짝지어 보낸다 -> BLE 지연과 상관없이 맞춘다.
    버리는 것: 태그가 버린 것(상태 0 아님), 예상 자리(FC 이동량으로)에서 GATE_M 넘게 벗어난 것.
      앵커가 셋뿐이라 거리 하나가 틀려도 잔차로는 잘 안 잡히고 위치가 튄다 (1 m 틀리면 45~140 cm) -> 이 기준이 주 거름망."""

    GATE_M = 0.30
    TAU_S = 2.0
    RATE_MAX = 0.10          # m/s: 이보다 빠른 밀림은 믿지 않는다
    WINDOW_S = 30.0          # 방향 비교 구간을 모아 두는 시간
    PAIR_MIN_S, PAIR_MAX_S, PAIR_MIN_M = 0.8, 2.0, 0.30
    MIN_PAIRS = 5
    ROT_GAIN = 0.30          # 새 구간이 들어올 때마다 (모은 구간 전체의 평균 방향 쪽으로) 이만큼
    MAX_ROT = math.radians(20.0)
    INIT_S = 1.5
    STALE_S = 3.0
    # 안전장치: UWB 와 FC 가 계속 안 맞으면 보정을 스스로 끈다 (11-28 3호기: 좌우가 뒤집힌 앵커 좌표로 보정이 기체를 끌고 감)
    TRIP_WINDOW_S, TRIP_MIN_N, TRIP_REJECT_FRAC = 5.0, 8, 0.40
    TRIP_DRIFT_M, TRIP_DRIFT_S = 0.50, 10.0   # 보정량(b)이 10 s 안에 0.5 m 넘게 바뀌면 (5 cm/s: 광류 밀림으로는 너무 빠름)
    # (11-29: 'b 가 모두 1 m 넘게 옮겨 감' 안전장치는 뺐다. 11-29 비행에서 b 가 FC 밀림을 따라 1.16 cm/s 로 꾸준히 옮겨 가
    #  2~3분 비행이면 멀쩡한 보정을 끄게 된다. 태그 ufuse.c 와 같음)

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.base: Optional[Tuple[float, float, float]] = None   # n0, e0, -yaw0
        self.delta = 0.0
        self.b: Optional[Tuple[float, float]] = None
        self.b0: Optional[Tuple[float, float]] = None
        self.rate = (0.0, 0.0)
        self.window: "collections.deque" = collections.deque()   # 받아들인 점 (t, q, u)
        self.pairs: "collections.deque" = collections.deque()    # 방향 비교 구간 (t, dq, du)
        self.raw: "collections.deque" = collections.deque()      # 태그가 정상이라 한 것 전부 (t, q, u)
        self.recent: "collections.deque" = collections.deque(maxlen=50)   # 화면: (x, y, 받아들임)
        self.rx_t: "collections.deque" = collections.deque(maxlen=60)
        self.n_ok = self.n_rej = self.n_bad = 0
        self.last_ok_t = 0.0
        self.last_add_t: Optional[float] = None
        self.rej_since: Optional[float] = None
        self.last_innov = 0.0
        self.results: "collections.deque" = collections.deque()  # (t, 받아들였나) 최근 것
        self.b_start: Optional[Tuple[float, float]] = None      # 지금 b 를 잡은 때의 값 (보정량 기준)
        self.b_hist: "collections.deque" = collections.deque()   # (t, b) 최근 TRIP_DRIFT_S
        self.tripped = ""                                         # 스스로 끈 까닭 (빈 문자열 = 안 끔)
        self.frozen = False

    def set_base(self, n0: float, e0: float, yaw0: float) -> None:
        self.base = (n0, e0, -yaw0)

    def q_of(self, n: float, e: float) -> Tuple[float, float]:
        n0, e0, th = self.base
        return rot(th, n - n0, e - e0)

    def predict(self, q: Tuple[float, float]) -> Tuple[float, float]:
        x, y = rot(self.delta, *q)
        bx, by = self.b if self.b is not None else (0.0, 0.0)
        return x + bx, y + by

    def to_room(self, n: float, e: float) -> Tuple[float, float]:
        return self.predict(self.q_of(n, e))

    def vel_to_room(self, vn: float, ve: float) -> Tuple[float, float]:
        return rot(self.delta + self.base[2], vn, ve)

    def vel_to_ned(self, vx: float, vy: float) -> Tuple[float, float]:
        return rot(-(self.delta + self.base[2]), vx, vy)

    frozen = False        # True: 보정을 멈춘다 (b, delta 그대로, 비교 시험용). 차이는 계속 잰다

    def add(self, now: float, x: float, y: float, status: int, fc_n: float, fc_e: float, fc_age: float) -> str:
        self.rx_t.append(now)
        if status != 0 or self.base is None or not (0.0 <= fc_age <= 0.5):
            self.n_bad += status != 0
            return "skip"
        q = self.q_of(fc_n, fc_e)
        self.raw.append((now, q, (x, y)))
        while self.raw and now - self.raw[0][0] > 3.0:
            self.raw.popleft()
        if self.b is None:
            self.recent.append((x, y, False))
            return "wait"
        dt = 0.25 if self.last_add_t is None else min(1.0, max(0.0, now - self.last_add_t))
        if not self.frozen:                       # 지난 점 뒤로 밀린 만큼 b 를 먼저 옮겨 놓는다
            bpx, bpy = self.b[0] + self.rate[0] * dt, self.b[1] + self.rate[1] * dt
        else:
            bpx, bpy = self.b
        dx, dy = rot(self.delta, *q)
        ix, iy = x - (dx + bpx), y - (dy + bpy)
        self.last_innov = math.hypot(ix, iy)
        if self.last_innov > self.GATE_M and not self.frozen:
            self.n_rej += 1
            if self.rej_since is None:
                self.rej_since = now
            self.recent.append((x, y, False))
            self._check_trip(now, False)
            return "reject"
        self._check_trip(now, True)
        self.rej_since = None
        self.n_ok += 1
        self.last_ok_t = now
        self.recent.append((x, y, True))
        self.last_add_t = now
        if self.frozen:
            return "ok"
        a = min(1.0, dt / self.TAU_S)
        beta = a * a / (2.0 - a)                  # 알파-베타 (임계 감쇠)
        self.b = (bpx + a * ix, bpy + a * iy)
        if dt > 0.0:
            rx = self.rate[0] + beta * ix / dt
            ry = self.rate[1] + beta * iy / dt
            r = math.hypot(rx, ry)
            if r > self.RATE_MAX:
                rx, ry = rx * self.RATE_MAX / r, ry * self.RATE_MAX / r
            self.rate = (rx, ry)
        self._update_rotation(now, q, (x, y))
        return "ok"

    def _update_rotation(self, now: float, q_now: Tuple[float, float], u_now: Tuple[float, float]) -> None:
        """1~2 s 전의 받아들인 점과 지금 점: FC 이동(dq)과 UWB 이동(du)의 방향 차이를 모은다"""
        w = self.window
        best = None
        for t, q, u in w:
            if self.PAIR_MIN_S <= now - t <= self.PAIR_MAX_S:
                d = math.hypot(q_now[0] - q[0], q_now[1] - q[1])
                if d >= self.PAIR_MIN_M and (best is None or d > best[0]):
                    best = (d, q, u, t)
        w.append((now, q_now, u_now))
        while w and now - w[0][0] > self.PAIR_MAX_S + 0.5:
            w.popleft()
        if best is not None:
            _, q, u, t0 = best
            dt = now - t0                       # 그 사이 밀린 만큼(rate) UWB 이동에서 빼고 비교
            self.pairs.append((now, (q_now[0] - q[0], q_now[1] - q[1]),
                               (u_now[0] - u[0] - self.rate[0] * dt, u_now[1] - u[1] - self.rate[1] * dt)))
        while self.pairs and now - self.pairs[0][0] > self.WINDOW_S:
            self.pairs.popleft()
        if len(self.pairs) < self.MIN_PAIRS or best is None:
            return
        sdot = sum(dq[0] * du[0] + dq[1] * du[1] for _, dq, du in self.pairs)
        scross = sum(dq[0] * du[1] - dq[1] * du[0] for _, dq, du in self.pairs)
        want = math.atan2(scross, sdot)
        new = max(-self.MAX_ROT, min(self.MAX_ROT, self.delta + self.ROT_GAIN * wrap_pi(want - self.delta)))
        # 지금 자리에서 위치가 튀지 않게 b 를 같이 옮긴다 (돌림은 원점 기준이라)
        ox, oy = rot(self.delta, *q_now)
        nx, ny = rot(new, *q_now)
        self.b = (self.b[0] + ox - nx, self.b[1] + oy - ny)
        self.delta = new

    def _check_trip(self, now: float, accepted: bool) -> None:
        """버리는 비율이 높거나 보정량이 너무 커지면 보정을 끈다 (frozen). 끈 뒤에는 사람이 다시 켤 때까지 그대로"""
        if self.frozen:
            return
        self.results.append((now, accepted))
        while self.results and now - self.results[0][0] > self.TRIP_WINDOW_S:
            self.results.popleft()
        n = len(self.results)
        rej = sum(1 for _, ok in self.results if not ok)
        if self.b is not None:
            self.b_hist.append((now, self.b))
            while self.b_hist and now - self.b_hist[0][0] > self.TRIP_DRIFT_S:
                self.b_hist.popleft()
        if n >= self.TRIP_MIN_N and rej / n >= self.TRIP_REJECT_FRAC:
            self.tripped = f"최근 {self.TRIP_WINDOW_S:g} s 의 UWB {n}개 중 {rej}개가 예상 자리에서 30 cm 넘게 벗어남"
        elif self.b_hist and math.hypot(self.b[0] - self.b_hist[0][1][0], self.b[1] - self.b_hist[0][1][1]) > self.TRIP_DRIFT_M:
            self.tripped = f"보정량이 {self.TRIP_DRIFT_S:g} s 안에 {self.TRIP_DRIFT_M:g} m 넘게 바뀜 (광류 밀림으로는 너무 빠름)"
        if self.tripped:
            self.frozen = True

    def set_use(self, on: bool) -> None:
        """사람이 켜고 끔 (태그 ufuse_set_use 와 같음). 켜면 스스로 끈 기록을 지운다"""
        self.frozen = not on
        if on:
            self.tripped = ""
            self.results.clear()
            self.b_hist.clear()

    def drift_rate(self) -> Tuple[float, float]:
        """지도 좌표의 밀림 빠르기 (보정이 켜져 있고 건강할 때만)"""
        return (0.0, 0.0) if self.frozen or self.b is None else self.rate

    def offset_from_raw(self, now: float, span: float) -> Optional[Tuple[float, float]]:
        """최근 span 초 동안 태그가 정상이라 한 점들로 b 를 새로 잡는다 (가운데값). 3점 미만이면 None"""
        pts = [(u[0] - rot(self.delta, *q)[0], u[1] - rot(self.delta, *q)[1]) for t, q, u in self.raw if now - t <= span]
        if len(pts) < 3:
            return None
        xs, ys = sorted(p[0] for p in pts), sorted(p[1] for p in pts)
        return xs[len(xs) // 2], ys[len(ys) // 2]

    def start(self, now: float) -> Optional[Tuple[float, float]]:
        """b 를 처음 잡는다. 돌려주는 것: 이전 가정((0,0) 이었거나 이전 b)에서 옮긴 양 (dx, dy). 못 잡으면 None"""
        b = self.offset_from_raw(now, self.INIT_S)
        if b is None:
            return None
        old = self.b if self.b is not None else (0.0, 0.0)
        self.b = b
        self.b_start = b
        if self.b0 is None:
            self.b0 = b
        self.window.clear()
        self.results.clear()
        self.b_hist.clear()
        self.rate = (0.0, 0.0)
        self.rej_since = None
        self.last_add_t = None
        return b[0] - old[0], b[1] - old[1]

    def rx_rate(self, now: float) -> float:
        """최근 2 s 에 받은 UWB 수 / s. 화면 스레드에서도 부른다: 다른 스레드가 덧붙이는 중일 수 있어 복사해서 센다"""
        for _ in range(3):
            try:
                times = tuple(self.rx_t)
                break
            except RuntimeError:
                continue
        else:
            return 0.0
        return sum(1 for t in times if now - t <= 2.0) / 2.0

    def healthy(self, now: float) -> bool:
        return self.b is not None and now - self.last_ok_t < self.STALE_S

    def mismatch(self, now: float) -> bool:
        return self.rej_since is not None and now - self.rej_since > 3.0


class GuiConsole(nf.Console):
    """n6_fly.Console 과 같은 로그 파일 형식. 화면에는 큐로 넘긴다 (터미널에 쓰지 않음)."""

    def __init__(self, log_path: Path):  # noqa: D107 (부모 __init__ 은 터미널을 본다 -> 쓰지 않음)
        log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log_path = log_path
        self._log = open(log_path, "a", encoding="utf-8", buffering=1)
        self._status = ""
        self._live = False
        self.q: "queue.Queue[str]" = queue.Queue()
        self._lock = threading.Lock()

    def event(self, text: str) -> None:
        with self._lock:
            self._to_log(text)
        self.q.put(f"{self._stamp(False)} {text}")

    def status(self, text: str) -> None:
        self._status = text


# --------------------------------------------------------------------------
# 제어 (asyncio 스레드에서 돈다)
# --------------------------------------------------------------------------
class N6Goto(nf.N6Fly):
    def __init__(self, args: argparse.Namespace, console, link, trace_path: Path):
        super().__init__(args, console, link)
        self.pos: Optional[Tuple[float, float, float, float, float]] = None   # FC 의 n, e, d, vn, ve
        self.pos_t = 0.0
        self.pos_vz = 0.0                  # FC 위치의 vz (NED, 아래가 +). 판 3 이륙 때 오르는 빠르기로
        self.pos_boot_ms = 0
        self.yaw: Optional[float] = None
        self.yaw_t = 0.0
        self.home: Optional[Tuple[float, float, float]] = None   # n0, e0, yaw0 (시동 직전)
        self.home_when = ""
        self.target = (0.0, 0.0)
        self.arrived = True
        self.speed = min(max(args.speed, 0.1), SPEED_MAX)
        self.guid_timeout: Optional[float] = None
        self.cmd = (0.0, 0.0)
        self.flying = False
        self.trail: "collections.deque[Tuple[float, float]]" = collections.deque(maxlen=1500)
        self.bounds = args.bounds          # (앞 최소, 앞 최대, 오른쪽 최소, 오른쪽 최대) m
        self.margin = args.margin
        self.sent_yaws: List[float] = []   # 시험용: 보낸 기수 방향
        self._t0 = time.monotonic()
        self._tasks: List[asyncio.Task] = []
        self._trace_path = trace_path
        self._trace_file = None
        self._trace = None
        self._trace_rows = 0
        self._estop_t = 0.0
        # UWB
        self.anchors: Optional[dict] = getattr(args, "anchor_coords", None)
        self.fusion: Optional[UwbFusion] = UwbFusion() if self.anchors else None
        self.uwb_last: Optional[Tuple[float, float, float, int, float, float]] = None   # t, x, y, 상태, 잔차, 높이
        self.uwb_cfg_ok = False
        self._uwb_cfg_task: Optional[asyncio.Task] = None
        self._uwb_cfg_t = 0.0
        self._uwb_cfg_answered: Optional[bool] = None   # 지난 UWB 설정에 태그가 하나라도 답했나 (None = 아직)
        self._tag_waiters: dict = {}
        self._tag_why: dict = {}           # (명령, op) -> 마지막 답의 거절 까닭 (태그 판 2)
        self._tg_flag_seen = 0             # 지난 태그 상태의 표시 (새로 선 경고만 알리려고)
        self._tg_tripped_prev = False      # 지난 태그 상태가 '보정 스스로 끔'이었나
        self._tag_trip_active = False      # 태그가 스스로 끈 것을 알렸고 아직 안 켜짐 (화면 체크)
        self._tag_locks: dict = {}         # (명령, op) -> asyncio.Lock: 같은 명령은 하나씩 (답이 op 만 알려 주므로)
        self._tag_progress: dict = {}      # (명령, op) -> 마지막 답의 progress (op 0 = 태그 판 번호)
        self._hello_acks = 0               # 받은 인사(op 0)의 답(ACK) 수. 판 번호는 답에만 있다 (echo 에는 없음)
        self.tag_protocol = 0
        self._uwb_file = None
        self._uwb_csv = None
        self._trip_reported = False
        self.uwb_use = True                # 화면의 'UWB 보정' 체크 (태그 제어 때 op 9 로 보냄)
        # 태그 제어 (태그 tagf-v3.4)
        self.tag_mode = False              # 연결할 때 op 0 에 태그가 답하면 True
        self._tag_checking = False         # 연결 설정 중 (op 0 답을 기다리는 동안 이륙 막음)
        self._late_hello_n = 0             # 인사의 답·echo 가 다 빠졌는데 태그 상태가 오면 다시 인사한 횟수 (2번까지)
        self.tg: Optional[TagStatus] = None
        self.tg_n = 0                      # 받은 태그 상태 수 (명령의 답 뒤에 온 것인지 가리는 데 씀)
        self.tg_b0: Optional[Tuple[float, float]] = None   # 이번 시작 자리에서 태그가 처음 잡은 b
        self._tg_follow = False            # 목표·도착을 태그 상태에서 받음 (op 2 를 받은 뒤)
        self._tg_gate = 0                  # 답을 기다리는 목표/멈춤 명령 수 (그동안 온 상태의 목표는 옛 것)
        self._speed_task: Optional[asyncio.Task] = None
        self.uwb_recent: "collections.deque" = collections.deque(maxlen=50)   # 태그 제어 때 화면의 UWB 점
        # 판 3 (태그 v3.5)
        self._tag_token = 0                # 태그 명령 번호 (param7). 1 부터, 다시 보낼 때는 같은 번호
        self._tag_echo_waiters: dict = {}  # token -> (op, Future): 상태 메시지의 echo 로 결과를 받는다
        self.tag_cmds = 0                  # 이번 실행에서 태그에 보낸 명령 수 (다시 보낸 것은 하나로)
        self.tag_acks_lost = 0             # 그중 답(ACK)이 빠진 횟수 (받은 것이 확인된 명령만 셈)
        self.tag_id: Optional[int] = None  # 내 태그 번호 (TGOTO/UWBPOS 의 array_id)
        self.uwb_hist: "collections.deque" = collections.deque(maxlen=64)   # UWBPOS (받은 때, 상태, 쓴 앵커)
        # 높이 값 (받은 때, m, 종류): "tg" 태그 상태, "rf" 거리 센서, "z" FC 위치 -z, "uwb" UWBPOS 안테나 높이 - 안테나
        self._h_samples: "collections.deque" = collections.deque(maxlen=16)
        self._tg_alt: Optional[float] = None   # 판 3: op 2 로 태그에 준 높이 (도달을 한 번 알림)
        self._tg_alt_t0 = 0.0
        self.nbrs: dict = {}               # 이웃 태그 번호 -> NbrStatus (마지막 것)
        # TT-D-ERG (태그 v3.7): 가상 장애물 (x, y, R_o) 와 켬 여부, 태그 상태
        self.obstacles: List[Tuple[float, float, float]] = []
        for spec in getattr(args, "obstacle", []) or []:
            x, y, r = (float(v) for v in spec.split(","))
            self.obstacles.append((x, y, r))
        self.ttd_req = bool(getattr(args, "ttd", False))
        self.ttd: Optional["TtdStatus"] = None
        # 날면서 태그가 TT-D-ERG 를 스스로 껐는지 (ttd_fail, ttd_no_frame, ttd_wait_timeout, op 9 끔 등). 다시 켜지 않는다:
        # 사람이 체크를 다시 켜면 op 13 을 다시 보낸다
        self._ttd_want = False             # op 13 켬을 태그가 받았고, 아직 끄라고 하지 않음 (이번 비행)
        self._ttd_seen = 0                 # 그 뒤 태그 상태에서 본 표시 (TGF_TTD_ON / TGF_TTD_WAIT)
        self._ttd_need = 0
        self._ttd_fails0 = 0
        self.ttd_dropped = ""              # 빈 문자열 = 아님. 아니면 태그가 끈 (또는 켜지 않은) 까닭 (화면·경고용)
        self.ttd_drop_ui = False           # 화면이 한 번 가져가 'TT-D-ERG 로 피하기' 체크를 끈다
        # 이번 비행에서 태그에 보낸 마지막 목표 (찍은 점, 또는 이륙한 자리로). op 13 을 받으면 태그는 그 자리에 서므로
        # 켠 뒤 다시 보낸다: op 13 이 가는 동안 새로 찍었으면 그 새 점 (검토 11-29: 옛 점을 다시 보내 새 점이 사라졌음)
        self._last_goal: Optional[Tuple[float, float]] = None
        self._goal_n = 0                   # set_target 이 태그에 보낸 목표 수
        self._return_spot: Optional[Tuple[float, float]] = None   # 이륙한 자리로를 까닭 13 으로 거절당함 (켠 뒤 보냄)
        self._ttd_stuck_t: Optional[float] = None   # TT-D-ERG 기준점이 멈춘 (delta <= 0) 첫 "TTD" 를 받은 때
        self._ttd_stuck_n = 0
        self._ttd_stuck_said = False

    def start_tasks(self) -> None:
        loop = asyncio.get_running_loop()
        self._tasks = [loop.create_task(self.link.run()), loop.create_task(self._heartbeat_loop()),
                       loop.create_task(self._nbr_loop())]

    def _on_link_state(self, up: bool) -> None:
        if up:          # 연결 설정(_configure_fc)이 UWB 설정을 보낸다: 그 전에 온 '좌표 없음'으로 또 보내지 않게
            self._uwb_cfg_t = time.monotonic()
        super()._on_link_state(up)

    def _config_running(self) -> bool:
        t = self._config_task
        return t is not None and not t.done()

    def _tag_slow(self) -> bool:
        """판 3 태그 모드: 태그가 FC 위치·자세·거리 센서·UWBPOS 를 노트북에 1 Hz 만 넘긴다"""
        return self.tag_mode and self.tag_protocol >= 3

    def _pos_fresh_s(self) -> float:
        return TAG_POS_FRESH_S if self._tag_slow() else 1.0

    def _yaw_fresh_s(self) -> float:
        return TAG_POS_FRESH_S if self._tag_slow() else YAW_FRESH_S

    def _fc_view_ok(self) -> bool:
        """원점용 FC 위치·기수가 새것인가 (판 3 태그 모드는 1 Hz 라 기준이 길다. 태그가 op 1 에서 다시 본다)"""
        now = time.monotonic()
        return self.pos_age() <= self._pos_fresh_s() and bool(self.yaw_t) and now - self.yaw_t < self._yaw_fresh_s()

    # ---------------- 좌표 ----------------
    def speed_limit(self) -> float:
        g = self.guid_timeout
        return SPEED_MAX if (g is not None and g <= GUID_TIMEOUT_OK_S) else SPEED_SLOW

    def speed_now(self) -> float:
        return max(0.05, min(self.speed, self.speed_limit()))

    def in_room(self, f: float, r: float, inset: float = 0.0) -> bool:
        fmin, fmax, rmin, rmax = self.bounds
        return fmin + inset <= f <= fmax - inset and rmin + inset <= r <= rmax - inset

    def frame(self) -> Optional[Tuple[float, float, float]]:
        """원점 (n0, e0, yaw0). 아직 안 잡았으면 지금 자리 (시동하면 여기가 원점이 된다)."""
        if self.home is not None:
            return self.home
        if self.pos is not None and self.yaw is not None:
            return self.pos[0], self.pos[1], self.yaw
        return None

    def uwb_on(self) -> bool:
        """UWB 로 고치는 중인가 (시작 자리를 UWB 로 잡았음)"""
        return self.fusion is not None and self.fusion.base is not None and self.fusion.b is not None

    def gui_state(self) -> Optional[Tuple[float, float, float, float, float]]:
        """(앞 x, 오른쪽 y, 앞 속도, 오른쪽 속도, 원점 때 대비 기수 rad). UWB 가 켜져 있으면 앵커 좌표(지도) 기준.
        태그 제어: 태그 상태의 x, y, vx, vy. 기수 = 지금 ATTITUDE - 노트북 원점 때 기수 + 태그의 delta"""
        st = self.tag_status_view()
        if st is not None:
            dyaw = wrap_pi(self.yaw - self.home[2]) if (self.yaw is not None and self.home is not None) else 0.0
            return st.x, st.y, st.vx, st.vy, wrap_pi(dyaw + math.radians(st.delta_deg))
        fr, p = self.frame(), self.pos
        if fr is None or p is None:
            return None
        n0, e0, y0 = fr
        dy = wrap_pi(self.yaw - y0) if self.yaw is not None else 0.0
        if self.fusion is not None and self.fusion.base is not None and self.home is not None:
            x, y = self.fusion.to_room(p[0], p[1])
            vx, vy = self.fusion.vel_to_room(p[3], p[4])
            rx, ry = self.fusion.drift_rate()          # FC 속도 + 밀림 빠르기 = 실제 속도 (지도)
            return x, y, vx + rx, vy + ry, wrap_pi(dy + self.fusion.delta)
        c, s = math.cos(y0), math.sin(y0)
        dn, de = p[0] - n0, p[1] - e0
        return (dn * c + de * s, -dn * s + de * c, p[3] * c + p[4] * s, -p[3] * s + p[4] * c, dy)

    def ned_velocity(self, vf: float, vr: float) -> Tuple[float, float]:
        if self.fusion is not None and self.fusion.base is not None:
            return self.fusion.vel_to_ned(vf, vr)
        y0 = self.home[2]
        c, s = math.cos(y0), math.sin(y0)
        return vf * c - vr * s, vf * s + vr * c

    def uwb_ground_fix(self) -> Optional[Tuple[float, float]]:
        """시동 전 화면용: 태그가 정상이라 한 마지막 UWB 위치 (1 s 안, 판 3 태그 모드는 1 Hz 라 2.5 s 안)"""
        u = self.uwb_last
        if u is None or u[3] != 0 or time.monotonic() - u[0] > (2.5 if self._tag_slow() else 1.0):
            return None
        return u[1], u[2]

    def _descent_height(self) -> Optional[float]:
        """정밀 착륙용 높이: 거리 센서(1 s 안)를 먼저, 없으면 FC 높이(LOCAL_POSITION_NED)"""
        s = self.s
        if s.rf_m is not None and s.rf_t and time.monotonic() - s.rf_t < 1.0:
            return s.rf_m
        if s.lpn_z is not None and s.lpn_t and time.monotonic() - s.lpn_t < 1.0:
            return -s.lpn_z
        return None

    def pos_age(self) -> float:
        return time.monotonic() - self.pos_t if self.pos_t else float("inf")

    def tag_status_view(self) -> Optional[TagStatus]:
        """화면·제어에 쓸 태그 상태: 태그 제어이고 시작 자리 기준(BASE)이 있을 때만.
        판 3 태그는 op 0 뒤로 시작 자리 전에도 상태를 보낸다 (그때 x, y 는 0 이라 쓰지 않음)"""
        st = self.tg
        if self.tag_mode and st is not None and st.flags & TGF_BASE:
            return st
        return None

    def view_age(self) -> float:
        """화면의 위치 값이 얼마나 묵었나: 태그 제어면 태그 상태, 아니면 FC 위치"""
        st = self.tag_status_view()
        if st is not None:
            return time.monotonic() - st.t
        return self.pos_age()

    def view_late_s(self) -> float:
        """화면에서 '늦은 값'으로 볼 나이: 태그 상태는 2~4 Hz (판 3 바닥 2 Hz), FC 위치는 5 Hz"""
        return 1.2 if self.tag_status_view() is not None else 0.6

    def uwb_use_now(self) -> bool:
        """태그에 보낼 UWB 보정 켬/끔: 체크 상태. 앵커 좌표가 없으면(--no-uwb 등) 끔"""
        return self.uwb_use and self.fusion is not None

    # ---------------- 수신 ----------------
    def _handle(self, msg, now: float) -> None:
        super()._handle(msg, now)
        mtype = msg.get_type()
        if msg.get_srcSystem() == TAG_SYSID and mtype == "DEBUG_FLOAT_ARRAY":
            self._on_uwb(msg, now)
            return
        if msg.get_srcSystem() != FC_SYSID:
            return
        if mtype == "LOCAL_POSITION_NED":
            if (self.pos_boot_ms and msg.time_boot_ms + 5000 < self.pos_boot_ms and self.home is not None
                    and not self.s.armed):
                self.home = None
                if self.fusion is not None:
                    self.fusion.reset()
                self.c.event("FC 시간이 되돌아감 (FC 를 다시 켠 듯) → 원점은 다음 시동 때 다시 잡음")
            self.pos_boot_ms = msg.time_boot_ms
            self.pos = (msg.x, msg.y, msg.z, msg.vx, msg.vy)
            self.pos_vz = msg.vz
            self.pos_t = now
            self._h_samples.append((now, -msg.z, "z"))
            if self.s.armed and self.home is not None and not self.tag_mode:   # 태그 제어면 지나온 길은 태그 상태로
                g = self.gui_state()
                if g is not None:
                    self.trail.append((g[0], g[1]))
        elif mtype == "ATTITUDE":
            self.yaw, self.yaw_t = msg.yaw, now
        elif mtype == "DISTANCE_SENSOR" and msg.orientation == nf.RANGEFINDER_DOWN and msg.current_distance < 400:
            self._h_samples.append((now, msg.current_distance / 100.0, "rf"))

    # ---------------- UWB (태그) ----------------
    def _on_uwb(self, msg, now: float) -> None:
        name = msg.name.decode("ascii", "ignore") if isinstance(msg.name, (bytes, bytearray)) else msg.name
        name = name.rstrip("\x00")
        if name.startswith("NBR"):
            self._on_nbr(int(msg.array_id), msg.data, now)
            return
        if name.startswith("TTD"):
            d = msg.data
            if len(d) >= 9 and all(math.isfinite(float(v)) for v in d[:9]):
                old = self.ttd
                self.ttd = TtdStatus(now, d)
                if old is None or old.state != self.ttd.state:
                    self.c.event(f"    TT-D-ERG: {TTD_STATE_NAME.get(self.ttd.state, self.ttd.state)} "
                                 f"(관 {self.ttd.n_held}개, 장애물 {self.ttd.n_obs}개)")
                self._check_ttd_stuck(self.ttd)
            return
        if name.startswith("TGOTO"):
            self.tag_id = int(msg.array_id)
            self._on_tgoto(msg.data, now)
            return
        if not name.startswith("UWBPOS"):
            return
        self.tag_id = int(msg.array_id)
        d = msg.data
        status = int(round(d[7])) % 16
        self.uwb_last = (now, d[0], d[1], status, d[2], d[6])
        self.uwb_hist.append((now, status, (int(round(d[7])) // 16) & 7))
        if status != 1:              # 안테나 높이 = 거리 센서(없으면 FC 높이) + 안테나 높이
            self._h_samples.append((now, float(d[6]) - self.a.antenna_offset, "uwb"))
        if status == 1:              # 태그에 좌표가 없다 (다시 켜짐 등) -> 다시 보냄
            self.uwb_cfg_ok = False
            # 연결 설정이 도는 중이면 그쪽이 보낸다 (11-29: 둘이 같이 보내 설정이 두 번씩 갔다)
            if (self.anchors and now - self._uwb_cfg_t > 3.0 and not self._config_running()
                    and (self._uwb_cfg_task is None or self._uwb_cfg_task.done())):
                self._uwb_cfg_task = asyncio.get_running_loop().create_task(self._send_uwb_config(rehello=True))
            return
        if self.tag_mode:            # 태그가 합친다: 노트북은 기록과 화면 점만
            self.uwb_recent.append((d[0], d[1], status == 0))
            self._write_uwb_tag(now, d, status)
            return
        if self.fusion is not None:
            res = self.fusion.add(now, d[0], d[1], status, d[3], d[4], d[5])
            self._write_uwb(now, d, status, res)
            if self.fusion.tripped and not self._trip_reported:
                self._trip_reported = True
                self.c.event(f"⚠ UWB 보정을 스스로 껐습니다: {self.fusion.tripped}. 지금부터 FC 위치만으로 유지합니다. "
                             "앵커 좌표(좌우), 기체 방향, 태그를 확인하세요. 다시 켜려면 'UWB 보정' 체크")

    def _on_tgoto(self, d, now: float) -> None:
        """태그 상태 (약 4 Hz). 태그 제어 중이면 목표·도착·지나온 길·trace 를 여기서"""
        if len(d) < 14:
            return
        st = TagStatus(now, d)
        self.tg = st
        self.tg_n += 1
        self._h_samples.append((now, st.h, "tg"))
        # 판 3: 답(ACK)을 기다리는 명령의 번호가 실려 오면 그것으로 결과를 안다 (답이 BLE 에서 사라졌어도)
        w = self._tag_echo_waiters.get(st.token) if st.token > 0 else None
        if w is not None and not w[1].done() and st.echo_op == w[0]:
            key = (CMD_TGOTO, w[0])
            self._tag_why[key] = st.echo_why
            self._tag_progress[key] = max(self._tag_progress.get(key, 0), 3)    # echo 는 판 3 부터
            w[1].set_result(ACCEPTED if st.echo_ok else mavlink2.MAV_RESULT_DENIED)
        if not self.tag_mode:
            # 판 3 태그는 인사(op 0)를 받은 뒤에만 이 상태를 보낸다 (그때부터 FC 값을 1 Hz 로 줄여 넘김).
            # 인사의 답과 echo 가 다 빠져 노트북만 '태그 모드 아님'이면 노트북 제어가 1 Hz 값으로 날게 된다 -> 다시 인사
            if (st.token > 0 and st.echo_op == TG_HELLO and st.echo_ok and not self.a.laptop_control
                    and not self.flying and not self._tag_checking and self._late_hello_n < 2
                    and self.link.connected):
                self._late_hello_n += 1
                self._tag_checking = True
                asyncio.get_running_loop().create_task(self._late_tag_hello())
            return
        if self._tg_follow and self._tg_gate == 0:     # 목표/멈춤 명령의 답을 기다리는 중이면 옛 목표라 안 받음
            self.target = (st.tx, st.ty)
            self.arrived = bool(st.flags & TGF_ARRIVED)
        if self.s.armed and self.home is not None:
            self.trail.append((st.x, st.y))
        # 스스로 끔은 '안 끔 -> 끔'으로 바뀐 때만 본다: 사람이 다시 켠 직후 오는, 태그가 op 9 를 받기 전에 만든 상태의
        # 옛 표시로 다시 끄지 않게 (검토 11-29)
        tripped = bool(st.flags & TGF_TRIPS)
        edge = tripped and not self._tg_tripped_prev
        self._tg_tripped_prev = tripped
        if not tripped:
            self._tag_trip_active = False
        if edge and not self._trip_reported:
            self._tag_trip_active = True
            self._trip_reported = True
            self.uwb_use = False                          # 화면 체크도 꺼짐 (다음 이륙 때도 끈 채로 보냄)
            why = ("최근 5 s 의 UWB 중 40 % 넘게 예상 자리에서 30 cm 넘게 벗어남" if st.flags & TGF_TRIP_REJ
                   else "보정량이 10 s 안에 0.5 m 넘게 바뀜 (광류 밀림으로는 너무 빠름)" if st.flags & TGF_TRIP_DRIFT
                   else "보정이 시작 자리 때보다 모두 1.0 m 넘게 옮겨 감 (천천히 쌓이는 UWB 치우침, 사람이 앵커를 가림 등)")
            self.c.event(f"⚠ 태그가 UWB 보정을 스스로 껐습니다: {why}. 가던 것을 멈추고 FC 위치만으로 그 자리에 섭니다. "
                         "앵커 좌표(좌우), 기체 방향, 태그를 확인하세요. 다시 켜려면 'UWB 보정' 체크")
        for bit, text in ((TGF_UWB_STALE, "태그에 정상 UWB 가 3 s 넘게 없음 (밀림 앞먹임 끔)"),
                          (TGF_LANDING, "태그가 LAND 를 보내는 중 (FC 가 GUIDED 를 벗어날 때까지 1 s 마다)"),
                          (TGF_GCS_SP, "태그가 제어하는 동안 노트북에서 간 속도 명령을 막음 (두 제어가 섞이지 않게)")):
            if st.flags & bit and not self._tg_flag_seen & bit:
                if bit == TGF_LANDING and self._phase == "내려오는 중":
                    continue                              # 정밀 착륙의 끝 (바닥 근처에서 LAND): 경고가 아님
                self.c.event(f"⚠ {text}")
            elif not st.flags & bit and self._tg_flag_seen & bit and bit == TGF_UWB_STALE:
                self.c.event("    태그에 정상 UWB 가 다시 옴")
        if st.flags & TGF_ALT_BAD and not self._tg_flag_seen & TGF_ALT_BAD:
            # 태그가 높이를 FC 에 돌려줌: 노트북도 '목표 높이로 오름' 표시·확인을 멈춘다 (FC 가 지금 높이를 지킴)
            self._tg_alt = None
            self.c.event("⚠ 태그가 높이 값을 못 믿어 (거리 센서와 FC 높이가 0.3 m 넘게 다르거나, 오르라는데 안 오름) "
                         "이 비행 동안 높이를 FC 에 돌려줌 — 옆 이동은 그대로. 착륙 버튼 권함, 거리 센서 확인")
        self._tg_flag_seen = st.flags
        self._check_ttd_drop(st)
        if self.flying:
            self._write_trace_tag(st)

    def _check_ttd_drop(self, st: TagStatus) -> None:
        """TT-D-ERG 를 켰는데 (op 13 받음, 그 뒤 상태에 켜짐 표시를 봄) 날면서 태그 상태에서 꺼짐: 태그가 스스로 껐다.
        한 번 경고하고 화면 체크를 끄게 한다. 다시 켜지 않는다 (사람이 체크를 다시 켜면 op 13)"""
        on = st.flags & (TGF_TTD_ON | TGF_TTD_WAIT)
        if not self._ttd_want:
            return
        if on:
            self._ttd_seen |= on
            return
        if (not self._ttd_seen or self.ttd_dropped or not self.flying or self._land_request
                or st.state != TGS_FLY or self._phase != "비행"):
            return
        tt = self.ttd
        if not self.uwb_use:
            why = "UWB 보정을 꺼서 (op 9: 이웃과 같은 지도가 아님)"
        elif st.flags & TGF_TRIPS:
            why = "태그가 UWB 보정을 스스로 멈춰서"
        elif tt is not None and tt.fails > self._ttd_fails0:
            why = "TT-D-ERG 계산 실패 (태그 E ttd_fail)"
        elif not self._ttd_seen & TGF_TTD_ON:
            why = (f"이웃 {self._ttd_need}대의 관을 5 s 안에 못 받음 (태그 E ttd_wait_timeout)" if self._ttd_need
                   else "시작할 때 실패 (벽 가까이 등, 태그 E ttd_fail)")
        else:
            why = "앵커 1 프레임이 1 s 넘게 끊겼거나 계산 실패 (태그 E ttd_no_frame / ttd_fail, 태그 SD 기록 확인)"
        self._ttd_want = False
        self.ttd_dropped = why
        self.ttd_drop_ui = True
        self.c.event(f"⚠ 태그가 날면서 TT-D-ERG 를 껐음: {why}. 태그는 그 자리에 섬 — 이제 찍는 점으로는 곧장 감 "
                     f"(장애물·이웃을 피하지 않음). 자동으로 다시 켜지 않음: 피하려면 {self.ttd_on_hint()}")

    def ttd_on_hint(self) -> str:
        """TT-D-ERG 를 사람이 (다시) 켜는 길 (기록 글). n6_swarm 은 체크가 없고 단추가 다르다 (SwarmGoto 가 바꿈)"""
        return "'TT-D-ERG 로 피하기' 를 다시 체크 (op 13)"

    def _check_ttd_stuck(self, tt: TtdStatus) -> None:
        """TT-D-ERG 가 도는데 기준점이 TTD_STUCK_S 넘게 안 움직임 (delta <= 0, 태그 E ttd_frozen 과 같은 기준. 태그는 SD 에만
        적는다): 지금 자리가 장애물·이웃의 피하는 거리 안이거나 길이 막힘. 목표를 받아도 움직이지 못하므로 한 번 경고"""
        if self.flying and tt.state in (2, 3) and not tt.delta > 0.0:
            if self._ttd_stuck_t is None:
                self._ttd_stuck_t, self._ttd_stuck_n = tt.t, 0
            self._ttd_stuck_n += 1
            if (not self._ttd_stuck_said and self._ttd_stuck_n >= 3 and tt.t - self._ttd_stuck_t >= TTD_STUCK_S):
                self._ttd_stuck_said = True
                gap = f", 가장 작은 틈 {tt.gap:.2f} m" if tt.gap < 30 else ""
                self.c.event(f"⚠ TT-D-ERG 기준점이 {TTD_STUCK_S:g} s 넘게 안 움직임 (delta {tt.delta:.2f}{gap}): 지금 자리가 "
                             "가상 장애물·이웃의 피하는 거리 안이거나 길이 막힘 — 목표를 받아도 못 감. 멈춤 또는 착륙 권함")
        else:
            self._ttd_stuck_t, self._ttd_stuck_n, self._ttd_stuck_said = None, 0, False

    def tag_tripped(self) -> bool:
        st = self.tg
        return self.tag_mode and st is not None and self._tag_trip_active

    def _on_ack(self, msg) -> None:
        if msg.get_srcSystem() != TAG_SYSID:
            super()._on_ack(msg)
            return
        p2 = int(msg.result_param2) & 0xFFFFFFFF
        key = (msg.command, p2 & 0xFF)          # 판 2: 둘째 바이트 = 거절한 까닭 (판 1 은 0)
        self._tag_why[key] = (p2 >> 8) & 0xFF
        self._tag_progress[key] = int(msg.progress)
        if key == (CMD_TGOTO, TG_HELLO):
            self._hello_acks += 1
        for fut in list(self._tag_waiters.get(key, [])):
            if not fut.done():
                fut.set_result(msg.result)

    def tag_deny_text(self, op: int) -> str:
        why = self._tag_why.get((CMD_TGOTO, op), 0)
        text = TG_DENY_TEXT.get(why, f"까닭 {why}") if why else ""
        if why == TGD_NBR_TTD:
            text += f" — TT-D-ERG 로 피하며 가야 함 ({self.ttd_on_hint()} 뒤 목표)"
        return text

    def _new_token(self) -> int:
        self._tag_token = self._tag_token % 0xFFFFFF + 1     # 1 ~ 2^24-1 (태그가 float 로 그대로 돌려줌)
        return self._tag_token

    async def tag_command(self, cmd: int, *params: float, retries: Optional[int] = None,
                          timeout: Optional[float] = None) -> Optional[int]:
        """태그(sysid 251)에 COMMAND_LONG 을 보내고 답(result)을 돌려준다. 답이 없으면 None.
        31011: param7 = 이 명령의 번호(token, 다시 보낼 때도 같음), confirmation = 다시 보낸 횟수.
        판 3 태그: 0.5 s 마다 8번까지. 답(ACK)이 사라져도 보낸 뒤 온 태그 상태의 echo 가 이 번호·op 면 그것이 결과"""
        p = [float(x) for x in params] + [0.0] * (7 - len(params))
        op = int(round(p[0]))
        key = (cmd, op)
        tgoto = cmd == CMD_TGOTO
        if tgoto and self.tag_protocol >= 3:
            retries, timeout = TG_TRIES3 - 1, TG_TRY_S3
        retries = 2 if retries is None else retries
        timeout = 1.0 if timeout is None else timeout
        loop = asyncio.get_running_loop()
        # 같은 (명령, op) 는 하나씩: 답에는 op 만 있어서 둘이 겹치면 첫 답이 둘 다를 끝낸다 (목표 두 번 빨리 찍기 등)
        lock = self._tag_locks.setdefault(key, asyncio.Lock())
        async with lock:
            token = 0
            echo: Optional[asyncio.Future] = None
            if tgoto:
                token = self._new_token()
                p[6] = float(token)
                echo = loop.create_future()
                self._tag_echo_waiters[token] = (op, echo)
            self.tag_cmds += 1
            try:
                for attempt in range(retries + 1):
                    fut: asyncio.Future = loop.create_future()
                    self._tag_waiters.setdefault(key, []).append(fut)
                    try:
                        # confirmation = 다시 보낸 횟수: 태그 판 2 는 값이 같으면 다시 하지 않고 처음 답을 보낸다
                        if not await self.send(self.tx.command_long_encode(TAG_SYSID, TAG_COMPID, cmd, attempt, *p)):
                            return None
                        await asyncio.wait([fut] if echo is None else [fut, echo], timeout=timeout,
                                           return_when=asyncio.FIRST_COMPLETED)
                        if fut.done():
                            res, how = fut.result(), "ack"
                        elif echo is not None and echo.done():
                            res, how = echo.result(), "echo"
                        else:
                            continue
                    finally:
                        self._tag_waiters[key].remove(fut)
                    self._note_tag_answer(cmd, op, res, attempt, how)
                    return res
                return None
            finally:
                if echo is not None:
                    self._tag_echo_waiters.pop(token, None)

    def _note_tag_answer(self, cmd: int, op: int, res: int, attempt: int, how: str) -> None:
        """답이 늦거나 빠졌던 명령을 한 줄로 (답 빠짐 수를 셈. 처음 보낸 것에 답이 오면 아무것도 안 씀)"""
        lost = attempt + (1 if how == "echo" else 0)
        if lost == 0:
            return
        self.tag_acks_lost += lost
        what = (f"op {op} {TG_OP_NAME.get(op, '')}".rstrip() if cmd == CMD_TGOTO
                else f"UWB 설정 {'안테나' if op == 0 else f'A{op}'}")
        how_text = (f"태그 상태(echo)로 확인 ({attempt + 1}번 보냄)" if how == "echo"
                    else f"{attempt + 1}번째 보냄에 답")
        self.c.event(f"    태그 답: {what} {'받음' if res == ACCEPTED else '거부'} — {how_text}, "
                     f"답 빠짐 누적 {self.tag_acks_lost}번 / 명령 {self.tag_cmds}개")

    # ---------------- 이웃 태그 (태그 v3.6 "NBR") ----------------
    def _on_nbr(self, nid: int, d, now: float) -> None:
        if not 0 <= nid <= 5 or nid == self.tag_id or len(d) < 10:
            return
        if not all(math.isfinite(float(v)) for v in d[:10]):
            return
        nb = NbrStatus(now, d)
        old = self.nbrs.get(nid)
        if old is None and nb.age_now(now) > NBR_DROP_S:
            return                                    # 처음부터 너무 묵은 기록
        self.nbrs[nid] = nb
        if old is None:
            self.c.event(f"이웃 태그 {nid} 보임: x {nb.x:+.2f}, y {nb.y:+.2f} m, 높이 {nb.h:.2f} m, "
                         f"{TG_STATE_NAME.get(nb.state, nb.state)}")

    def _prune_nbrs(self, now: float) -> None:
        for nid, nb in list(self.nbrs.items()):
            if nb.age_now(now) > NBR_DROP_S:
                del self.nbrs[nid]
                self.c.event(f"이웃 태그 {nid} 안 보임 ({NBR_DROP_S:g} s 넘게 소식 없음, "
                             f"마지막 x {nb.x:+.2f}, y {nb.y:+.2f} m)")

    async def _nbr_loop(self) -> None:
        while True:
            await asyncio.sleep(0.5)
            self._prune_nbrs(time.monotonic())

    def neighbor_view(self, now: float) -> List[Tuple[int, float, float, float, float, bool, str]]:
        """화면용 이웃: (번호, x, y, 목표 x, 목표 y, 흐림, 이름표). 화면 스레드에서도 부른다 (복사해서 봄)"""
        for _ in range(3):
            try:
                items = sorted(dict(self.nbrs).items())
                break
            except RuntimeError:
                continue
        else:
            return []
        out = []
        for nid, nb in items:
            age = nb.age_now(now)
            if age > NBR_DROP_S:
                continue
            label = f"T{nid}"
            if nb.flags & NBRF_LANDING:
                label += " 착륙"
            if nb.flags & (NBRF_UWB_TRIP | NBRF_UWB_STALE):
                label += " UWB!"
            if nb.flags & NBRF_RAW:
                label += " (UWB만)"
            out.append((nid, nb.x, nb.y, nb.tx, nb.ty, age > NBR_FADE_S, label))
        return out

    async def _send_uwb_config(self, rehello: bool = False) -> None:
        """태그에 앵커 좌표 셋과 안테나 높이·거리 보정을 보낸다. 태그가 v3.3 이 아니면 답이 없다.
        0.5 s 마다 8번까지 (BLE 로 답이 잘 빠짐. 같은 값을 다시 넣는 것이라 괜찮음). 첫 설정에 답이 없고 UWBPOS 도
        본 적이 없으면 (v3.2 이하 태그) 나머지는 보내지 않는다.
        rehello: 태그가 다시 켜진 듯해서(좌표 없음) 보내는 것: 태그 제어면 인사(op 0)도 다시 (태그 모드로)"""
        self._uwb_cfg_t = time.monotonic()
        items = [(k, *self.anchors[k]) for k in (1, 2, 3)] + [(0, self.a.antenna_offset, self.a.range_bias, 0.0)]
        results = []
        for which, a, b, c in items:
            results.append(await self.tag_command(CMD_UWB_CONFIG, which, a, b, c, retries=UWB_CFG_TRIES - 1,
                                                  timeout=UWB_CFG_TRY_S))
            if not self.link.connected:
                return
            if results == [None] and self.uwb_last is None:
                break
        self._uwb_cfg_answered = any(r is not None for r in results)
        if all(r == ACCEPTED for r in results):
            self.uwb_cfg_ok = True
            self.c.event("태그에 앵커 좌표 보냄 (UWB 위치 켜짐): " + ", ".join(
                f"A{k} ({x:+.2f}, {y:+.2f}, {z:.2f})" for k, (x, y, z) in sorted(self.anchors.items()))
                + f", 안테나 높이 {self.a.antenna_offset:.2f} m")
        elif all(r is None for r in results):
            self.c.event("태그가 UWB 설정에 답이 없음 — 태그가 tagf-v3.3 이 아니면 UWB 없이 FC 위치만 씀")
        else:
            self.c.event(f"⚠ 태그가 UWB 설정 일부를 거부: {results}")
        if rehello and self.tag_mode and not self.a.laptop_control and self._uwb_cfg_answered and self.link.connected:
            res = await self.tag_command(CMD_TGOTO, TG_HELLO, retries=TG_TRIES3 - 1, timeout=TG_TRY_S3)
            self.c.event("태그가 다시 켜진 듯 (앵커 좌표 없음) → 인사(op 0)도 다시 보냄: "
                         + ("태그 모드 받음" if res == ACCEPTED else "인사에 답 없음"))

    # ---------------- 태그 제어 (태그 tagf-v3.4, fcl.h 7) ----------------
    async def _tag_hello(self) -> None:
        """op 0: 태그가 점 이동 제어를 하는 판인지 묻는다. 답이 없으면(v3.3 이하) 노트북이 제어.
        판 3 태그는 op 0 을 받으면 상태 메시지를 바로 보내기 시작하므로 답이 사라져도 echo 로 안다"""
        if self.a.laptop_control:
            self.tag_mode = False
            self.c.event("--laptop-control: 노트북이 점 이동 제어 (태그에 묻지 않음)")
            return
        # 판을 아직 모르므로 판 3 처럼 0.5 s 마다 8번 (판 2 태그는 다시 보낸 횟수로 같은 명령임을 안다)
        key = (CMD_TGOTO, TG_HELLO)
        self._tag_progress.pop(key, None)          # 판 번호는 이번 연결의 답으로만 (지난 연결 것을 쓰지 않음)
        acks0 = self._hello_acks
        res = await self.tag_command(CMD_TGOTO, TG_HELLO, retries=TG_TRIES3 - 1, timeout=TG_TRY_S3)
        if not self.link.connected:
            return
        if res == ACCEPTED and self._hello_acks == acks0:
            # 받음을 상태의 echo 로만 앎 (답 ACK 가 BLE 에서 빠짐). 판 번호는 답의 progress 에만 있다: echo 만 보고 판 3 으로
            # 두면 v3.7 태그(판 4)에서 TT-D-ERG·가상 장애물이 꺼진다 -> 답이 올 때까지 다시 물음 (인사는 몇 번 받아도 같음)
            for _ in range(TG_HELLO_PROTO_TRIES):
                await self.tag_command(CMD_TGOTO, TG_HELLO, retries=TG_TRIES3 - 1, timeout=TG_TRY_S3)
                if self._hello_acks == acks0 and self.link.connected:
                    await asyncio.sleep(0.3)       # 늦게 오는 답
                if self._hello_acks > acks0 or not self.link.connected:
                    break
            if not self.link.connected:
                return
            if self._hello_acks == acks0:
                self.c.event(f"    ⚠ 인사(op 0)를 태그 상태(echo)로만 받음 — 답(ACK)이 {TG_HELLO_PROTO_TRIES + 1}번 다 빠져 "
                             "태그 판 번호를 모름 → 판 3 으로 봄 (TT-D-ERG·가상 장애물 끔). 다시 연결하면 다시 물음")
        if res == ACCEPTED:
            self.tag_mode = True
            self.tag_protocol = self._tag_progress.get(key, 0)
            ver = "v3.7 (TT-D-ERG)" if self.tag_protocol >= 4 else "v3.5" if self.tag_protocol >= 3 else "v3.4"
            self.c.event(f"태그가 점 이동 제어를 맡음 ({ver}, 명령 판 {self.tag_protocol})"
                         + (": 명령 번호·echo, FC 값 1 Hz, 이륙 중 시작" if self.tag_protocol >= 3 else "")
                         + (", TT-D-ERG·가상 장애물 (op 11~14)" if self.tag_protocol >= 4 else ""))
            if self.tag_protocol < 2:
                self.c.event("    ⚠ 태그 펌웨어가 검토 전 판(1): FC 위치 끊김·HEARTBEAT 하나 빠짐 등의 안전장치가 덜 됨. "
                             "검토 뒤 판(2)을 올린 뒤 날리기")
        else:
            self.tag_mode = False
            self.c.event("태그가 점 이동 제어(op 0)에 " + ("답이 없음" if res is None else f"거부 ({result_name(res)})")
                         + " → 노트북이 제어 (태그가 v3.4 가 아니면 예전 방식)")

    async def _late_tag_hello(self) -> None:
        """인사의 답·echo 가 다 빠졌는데 판 3 태그 상태가 옴 (태그는 태그 모드): 인사를 다시 보내 노트북도 태그 모드로"""
        try:
            self.c.event("태그 상태가 옴 = 태그는 인사(op 0)를 받았음 (답이 빠졌던 것) → 인사를 다시 보냄")
            await self._tag_hello()
        finally:
            self._tag_checking = False

    async def _tag_op(self, op: int, *params: float, what: str, retries: Optional[int] = None,
                      quiet_why: Tuple[int, ...] = ()) -> Optional[int]:
        """태그 명령 하나. 받지 않으면 기록에 남긴다 (quiet_why 의 까닭으로 거절되면 부른 쪽이 따로 씀).
        돌려주는 것: result (답이 없으면 None)"""
        res = await self.tag_command(CMD_TGOTO, op, *params, retries=retries)
        if res is not None and res != ACCEPTED and self._tag_why.get((CMD_TGOTO, op), 0) in quiet_why:
            return res
        if res != ACCEPTED and self.link.connected:
            why = self.tag_deny_text(op) if res is not None else ""
            self.c.event(f"⚠ 태그가 {what}(op {op})을 " + ("거부" if res is not None else "받았다는 답이 없음")
                         + (f": {why}" if why else ""))
        return res

    async def _next_tg(self, after: int, timeout: float) -> Optional[TagStatus]:
        """after 번째 뒤에 온 태그 상태를 기다린다 (timeout 안에 안 오면 None)"""
        end = time.monotonic() + timeout
        while self.tg_n <= after:
            if time.monotonic() >= end:
                return None
            await asyncio.sleep(0.05)
        return self.tg

    async def _tag_goto(self, f: float, r: float, d: float) -> None:
        self._tg_gate += 1
        try:
            res = await self._tag_op(TG_GOTO, f, r, what=f"목표 (x {f:+.2f}, y {r:+.2f})")
        finally:
            self._tg_gate -= 1
        if res == ACCEPTED:
            self.c.event(f"목표 → x {f:+.2f}, y {r:+.2f} m (거리 {d:.2f} m, 최고 {self.speed_now():.1f} m/s) — 태그가 받음")

    async def _tag_hold(self) -> None:
        self._tg_gate += 1
        try:
            res = await self._tag_op(TG_HOLD, what="멈춤")
        finally:
            self._tg_gate -= 1
        if res == ACCEPTED:
            st = await self._next_tg(self.tg_n, 1.5)
            if st is not None:
                self.c.event(f"멈춤 → x {st.tx:+.2f}, y {st.ty:+.2f} m 에 섬 (태그가 정함)")

    async def _tag_stop(self) -> None:
        res = await self.tag_command(CMD_TGOTO, TG_STOP, retries=1, timeout=0.5)   # 판 3 은 0.5 s x 8번
        self.c.event("    태그 그만(op 6): " + ("받음" if res == ACCEPTED else "답 없음" if res is None else "거부"))

    async def _tag_speed(self) -> None:
        """최고 속도 슬라이더: 0.3 s 멈춘 뒤 마지막 값을 태그에 (끌어도 명령이 쏟아지지 않게)"""
        sent = None
        while self.link.connected:
            await asyncio.sleep(0.3)
            want = round(self.speed_now(), 2)
            if want == sent:
                return
            if await self._tag_op(TG_SPEED, want, what=f"최고 속도 {want:.2f} m/s") != ACCEPTED:
                return
            sent = want
            self.c.event(f"최고 속도 {want:.1f} m/s → 태그")

    async def _tag_realign(self) -> None:
        old = self.tg.b if self.tg is not None else None
        res = await self.tag_command(CMD_TGOTO, TG_REALIGN)
        if res != ACCEPTED:
            self.c.event("UWB 다시 맞춤: " + ("태그 답 없음" if res is None else
                                             "태그가 못 함 (최근 1.5 s 에 정상 UWB 위치가 3개 미만, 또는 시동 중)"))
            return
        st = await self._next_tg(self.tg_n, 1.0)
        if st is None or old is None:
            self.c.event("UWB 다시 맞춤: 태그가 받음")
            return
        self._shift_map((st.b[0] - old[0], st.b[1] - old[1]), "UWB 다시 맞춤 (태그)")

    def uwb_realign(self) -> None:
        """'UWB 다시 맞춤': 최근 1.5 s 의 UWB 로 시작 자리를 다시 잡는다. 기체는 그 자리에 있게 목표도 같이 옮긴다"""
        if self.s.armed:
            self.c.event("UWB 다시 맞춤: 날고 있는 중에는 안 됨 (위치가 한 번에 뛰어 기체가 움직일 수 있음). 착륙한 뒤에")
            return
        if self.tag_mode:
            if self.tg is None:
                self.c.event("UWB 다시 맞춤: 아직 원점이 없음 (한 번 이륙한 뒤에)")
                return
            self.c.event("    (태그 제어: 이륙할 때마다 태그가 시작 자리를 새로 잡으므로, 이것은 지금 지도 표시만 맞춥니다)")
            asyncio.get_running_loop().create_task(self._tag_realign())
            return
        if self.fusion is None or self.fusion.base is None:
            self.c.event("UWB 다시 맞춤: 아직 원점이 없음 (한 번 이륙한 뒤에)")
            return
        shift = self.fusion.start(time.monotonic())
        if shift is None:
            self.c.event("UWB 다시 맞춤: 최근 1.5 s 에 정상 UWB 위치가 3개 미만 — 못 함")
            return
        self._shift_map(shift, "UWB 다시 맞춤")

    def _shift_map(self, shift: Tuple[float, float], why: str) -> None:
        """추정 위치가 shift 만큼 옮겨졌을 때: 목표와 지나온 길도 같이 옮겨 기체가 움직이지 않게"""
        dx, dy = shift
        self.target = (self.target[0] + dx, self.target[1] + dy)
        self.trail = collections.deque(((x + dx, y + dy) for x, y in self.trail), maxlen=self.trail.maxlen)
        self.c.event(f"{why}: 지도 위치를 ({dx:+.2f}, {dy:+.2f}) m 옮김 (목표도 같이)")

    # ---------------- 연결 때 설정 ----------------
    async def _configure_fc(self) -> None:
        self._tag_checking = True
        try:
            await self._configure_fc_steps()
        finally:
            if self._config_task is None or self._config_task is asyncio.current_task() or self._config_task.done():
                self._tag_checking = False          # (다시 연결해 새 설정 작업이 돌고 있으면 그쪽이 끈다)

    async def _configure_fc_steps(self) -> None:
        await super()._configure_fc()
        if not self.link.connected:
            return
        if self.anchors:
            # '좌표 없음' UWBPOS 로 이미 보내는 중이면 그것을 기다린다 (둘이 같이 보내지 않게)
            t = self._uwb_cfg_task
            if t is None or t.done():
                t = self._uwb_cfg_task = asyncio.get_running_loop().create_task(self._send_uwb_config())
            await t
        if (self.anchors and self._uwb_cfg_answered is False and self.uwb_last is None
                and not self.a.laptop_control):
            # UWB 설정(v3.3)에도 답이 없고 UWBPOS 도 안 오는 태그는 점 이동 제어(v3.4)도 없다: 3 s 더 묻지 않는다
            self.tag_mode = False
            self.c.event("태그가 UWB 설정에도 답이 없어 점 이동 제어는 묻지 않음 → 노트북이 제어 (v3.2 이하 태그)")
        else:
            await self._tag_hello()
        self._tag_checking = False
        if not self.link.connected:
            return
        await self._read_params(["GUID_TIMEOUT"])
        self._note_guid_timeout()
        # 기수 방향: tagf 보드는 ATTITUDE 를 스스로 다시 요청하고 노트북에 2 Hz 로 넘긴다 (스트림을 끈 뒤 1.5 s 안에).
        # 안 오면(투명 브리지 보드 등) 노트북이 2 Hz 로 요청한다. 판 3 태그 모드는 태그가 일부러 1 Hz 로 넘긴다 (요청 안 함)
        slow = self._tag_slow()

        def yaw_ok() -> bool:
            return bool(self.yaw_t) and time.monotonic() - self.yaw_t < self._yaw_fresh_s()
        end = time.monotonic() + 5.0
        while time.monotonic() < end and not yaw_ok():
            if not self.link.connected:
                return
            await asyncio.sleep(0.2)
        if not yaw_ok() and self.link.connected:
            if slow:
                self.c.event("기수 방향(ATTITUDE)이 5 s 동안 안 옴 (태그가 1 Hz 로 넘김) — 이륙 누를 때 다시 봄")
                return
            self.c.event("기수 방향(ATTITUDE)이 안 옴 → 2 Hz 로 요청")
            await self.command(mavlink2.MAV_CMD_SET_MESSAGE_INTERVAL, mavlink2.MAVLINK_MSG_ID_ATTITUDE, 500000)

    async def _check_failsafe_params(self) -> None:
        """n6_fly 의 확인 (값마다 3번 요청). BLE 에서 값이 빠져 '못 읽음'이면 두 번까지 더 한다
        (11-29: 태그 → 노트북 쪽에서 메시지의 16~46 % 가 사라짐)"""
        for i in range(3):
            await super()._check_failsafe_params()
            if i == 2 or not self.link.connected or not any("못 읽음" in w for w in self.fs_problems):
                return
            self.fs_checked = False                # 다시 읽는 동안 '확인 중' (이륙 버튼이 또 읽기를 시작하지 않게)
            self.c.event("    페일세이프 파라미터를 다시 읽음 (BLE 에서 빠진 값)")

    async def _read_params(self, names: List[str]) -> None:
        for n in names:
            self.params.pop(n, None)
        for _round in range(6):                    # BLE 로 값이 잘 빠져서 (11-29) 3번 -> 6번까지
            todo = [n for n in names if n not in self.params]
            if not todo or not self.link.connected:
                return
            for n in todo:
                await self.send(self.tx.param_request_read_encode(FC_SYSID, FC_COMPID, n.encode(), -1))
                await asyncio.sleep(0.3)
            end = time.monotonic() + 1.5
            while time.monotonic() < end and any(n not in self.params for n in names):
                await asyncio.sleep(0.1)

    def _note_guid_timeout(self) -> None:
        g = self.params.get("GUID_TIMEOUT")
        if g is not None and g == self.guid_timeout:
            return                              # 이미 알린 값
        self.guid_timeout = g
        if g is None:
            self.c.event(f"GUID_TIMEOUT 을 못 읽음 → 최고 속도 {SPEED_SLOW} m/s 로 묶음 (이륙 누를 때 다시 읽음)")
        elif g > GUID_TIMEOUT_OK_S:
            self.c.event(f"⚠ GUID_TIMEOUT {g:g} s: BLE 가 멈추면 FC 가 마지막 속도로 {g:g} s 더 갑니다. "
                         f"그래서 최고 속도를 {SPEED_SLOW} m/s 로 묶습니다 (0.5 s 로 바꾸면 {SPEED_MAX} m/s 까지).")
        else:
            self.c.event(f"GUID_TIMEOUT {g:g} s → 최고 속도 {SPEED_MAX} m/s 까지 씀")

    # ---------------- 이륙 ----------------
    def flight_preconditions(self) -> List[str]:
        why = self._test_preconditions()
        now = time.monotonic()
        if self._tag_slow() and "FC HEARTBEAT 없음" in why and self.s.last_hb and now - self.s.last_hb <= 6.0:
            # HEARTBEAT 는 1 Hz 라 BLE 로 셋만 빠져도 3 s 를 넘는다. 판 3 태그는 op 1·op 2 에서 1.5 s 안의 것을 다시 본다
            why.remove("FC HEARTBEAT 없음")
        if self.pos_age() > self._pos_fresh_s():   # 판 3 태그 모드는 1 Hz (태그가 op 1 에서 FC 값을 다시 본다)
            why.append("FC 위치 값(LOCAL_POSITION_NED)이 안 옴 — 광류/거리 센서, EKF 원점 확인")
        if not (self.yaw_t and now - self.yaw_t < self._yaw_fresh_s()):
            why.append("기수 방향(ATTITUDE)이 안 옴")
        if self._tag_slow() and (self.tg is None or now - self.tg.t > TG_GROUND_FRESH_S):
            why.append("태그 상태(TGOTO)가 안 옴 (BLE, 태그 확인)")
        if self._tag_checking:
            why.append("연결 설정 중 (태그 점 이동 제어 확인, 몇 초 뒤 다시)")
        return why

    # 판 3 태그 모드에서 1 Hz 값이 BLE 로 잠깐 빠져 생기는 까닭 (몇 초 기다리면 풀림)
    _STALE_WHY = ("FC HEARTBEAT 없음", "FC 위치 값(LOCAL_POSITION_NED)", "기수 방향(ATTITUDE)", "태그 상태(TGOTO)")

    def _stale_only(self, why: List[str]) -> bool:
        return bool(why) and self._tag_slow() and all(w.startswith(self._STALE_WHY) for w in why)

    def blocking_preconditions(self) -> List[str]:
        """화면 이륙 버튼용: 판 3 태그 모드의 '값이 잠깐 안 옴'만 있으면 막지 않는다 (start_flight 가 3 s 기다려 다시 봄)"""
        why = self.flight_preconditions()
        return [] if self._stale_only(why) else why

    async def _flight_when_fresh(self, alt: float) -> None:
        """판 3 태그 모드: 1 Hz 값이 BLE 로 잠깐 빠졌으면 3 s 까지 기다렸다가 이륙 (검토: 45 % 빠짐에서 12 % 가 거절됨)"""
        def why() -> List[str]:
            # 이 기다림 작업이 _test_task 라서 n6_fly 의 '이미 시험 중' 이 늘 붙는다: 그것은 빼고 본다
            # (검토 11-29: 그래서 값이 바로 돌아와도 3 s 뒤 늘 '이륙 못 함: 이미 시험 중')
            return [w for w in self.flight_preconditions() if w != "이미 시험 중"]
        try:
            ok = await self._wait(lambda: not why(), TG_FRESH_GRACE_S)
        except TestAborted as e:               # 기다리는 동안 BLE 끊김 등 (시동 전이라 보낼 것은 없음)
            self.c.event(f"이륙 못 함: {e} (값을 기다리는 동안)")
            return
        except asyncio.CancelledError:
            self.c.event(f"■ 취소: {self._cancel_reason} (이륙 전, 값을 기다리는 동안)")
            raise
        if not ok:
            self.c.event("이륙 못 함: " + "; ".join(why()) + f" ({TG_FRESH_GRACE_S:g} s 기다림)")
            return
        self.a.alt = alt
        await self._flight()

    def start_flight(self, alt: float) -> None:
        why = self.flight_preconditions()
        if self._stale_only(why):
            self.c.event("    FC/태그 값이 잠깐 안 옴 (BLE 빠짐) → " + f"{TG_FRESH_GRACE_S:g} s 까지 기다렸다가 이륙")
            self._test_task = asyncio.get_running_loop().create_task(self._flight_when_fresh(alt))
            return
        if why:
            self.c.event("이륙 못 함: " + "; ".join(why))
            if (self.fs_checked and any("못 읽음" in w for w in self.fs_problems) and self.link.connected
                    and (self._fs_task is None or self._fs_task.done())):
                self.fs_checked = False
                self._fs_task = asyncio.get_running_loop().create_task(self._check_failsafe_params())
            return
        self.a.alt = alt
        self._test_task = asyncio.get_running_loop().create_task(self._flight())

    async def _uwb_start_on_ground(self) -> None:
        """시동 전, 바닥에서: 최근 UWB 위치로 시작 자리를 잡는다 (최대 3 s 기다림). 못 잡으면 (0,0) 으로 보고
        날면서 UWB 가 들어오면 그때 잡는다 (목표도 같이 옮겨 기체가 움직이지 않게)."""
        f = self.fusion
        if f is None:
            self.c.event("    UWB 끔 (--no-uwb 또는 앵커 좌표 없음): 시작 자리 = (0, 0), FC 위치만 씀")
            return
        end = time.monotonic() + 3.0
        shift = None
        while time.monotonic() < end:
            shift = f.start(time.monotonic())
            if shift is not None:
                break
            await self._wait(lambda: False, 0.25)
        if shift is None:
            why = "태그 설정이 안 됨 (v3.3 이 아님?)" if not self.uwb_cfg_ok else "정상 UWB 위치가 1.5 s 에 3개 미만"
            if not self.a.uwb_optional:
                if f.b is None and not self.trail:
                    self.home = None          # 다음 이륙 때 원점부터 다시 (11-28: 두 번째 시도가 이 확인을 건너뛰었음)
                    f.reset()
                raise TestFailed(f"UWB 로 시작 자리를 못 잡아 이륙하지 않음 ({why}). 앵커 전원·태그를 확인하거나, "
                                 "UWB 없이 날려면 --uwb-optional")
            self.c.event(f"    ⚠ UWB 로 시작 자리를 못 잡음 ({why}) → (0, 0) 으로 보고 출발. 날면서 UWB 가 오면 맞춤")
            return
        self.c.event(f"    UWB 시작 자리 x {f.b[0]:+.2f}, y {f.b[1]:+.2f} m (지도 = 앵커 좌표)")

    def _beep(self, short: bool) -> None:
        hz, ms = BEEP_SHORT if short else BEEP_LONG
        if winsound is not None:
            asyncio.get_running_loop().run_in_executor(None, winsound.Beep, hz, ms)
        if not self.a.no_fc_beep and self.link.connected:
            tune = TUNE_SHORT if short else TUNE_LONG
            asyncio.get_running_loop().create_task(self.send(self.tx.play_tune_encode(FC_SYSID, FC_COMPID, tune, b"")))

    async def _flight(self) -> None:
        a, s, c = self.a, self.s, self.c
        try:
            c.event(f"=== 비행: GUIDED → 경고음 → 시동 → {a.alt:.1f} m 이륙 → 점 찍어 이동 (킬 = 스페이스) ==="
                    + (" [태그 제어]" if self.tag_mode else ""))
            if self.guid_timeout is None:
                await self._read_params(["GUID_TIMEOUT"])
                self._note_guid_timeout()
            self._phase = "원점"
            await self.send_origin()
            await asyncio.sleep(0.2)

            self._phase = "GUIDED"
            res = await self.command(mavlink2.MAV_CMD_DO_SET_MODE,
                                     mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MODE_GUIDED)
            if res is not None and res != ACCEPTED:
                raise TestFailed(f"GUIDED 거부 ({result_name(res)}) — FC 메시지 확인 (위치 추정/EKF 원점?)")
            if res == ACCEPTED:
                s.custom_mode = MODE_GUIDED
            elif not await self._wait(lambda: s.custom_mode == MODE_GUIDED, 5.0):
                raise TestFailed("ACK 도 HEARTBEAT 도 없어 GUIDED 확인 안 됨")
            self._guard_mode = MODE_GUIDED
            c.event("1/5 GUIDED 확인")

            if self.tag_mode:
                await self._tag_home()           # 원점 + 태그에 구역·속도·UWB 설정 + 태그가 시작 자리
            else:
                await self._laptop_home()

            self._phase = "경고음"
            await self._countdown()

            self._phase = "시동"
            res = await self.command(mavlink2.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            if res is not None and res != ACCEPTED:
                raise TestFailed(f"시동 거부 ({result_name(res)}) — PreArm 메시지 확인")
            if res == ACCEPTED:
                s.armed = True
            elif not await self._wait(lambda: s.armed, 5.0):
                raise TestFailed("ACK 도 HEARTBEAT 도 없어 시동 확인 안 됨")
            self._guard_armed = True
            c.event("    시동 확인")
            await self._before_takeoff()         # n6_swarm: 모든 드론이 시동될 때까지 바닥에서 (n6_goto 1대는 바로)
            z0 = s.lpn_z if (s.lpn_z is not None and self._fresh(s.lpn_t)) else None
            rf0 = s.rf_m if (s.rf_m is not None and self._fresh(s.rf_t)) else None

            self._phase = "이륙"
            target_h = a.alt - 0.1
            c.event(f"4/5 이륙 명령 ({a.alt:.1f} m)")
            t0 = time.monotonic()                # 이륙 시간은 명령을 보낸 때부터
            tg_seq: Optional[int] = None
            # 이륙 중에 태그에 높이를 맡기는 것(op 2 param3)은 GUID_TIMEOUT 이 1 s 아래일 때만:
            # 3 s 면 태그 명령이 끊겨도 FC 가 마지막 오르는 속도를 3 s 더 지켜 (0.4 m/s x 3 s) 높이 한도를 넘을 수 있다
            early = (self.tag_mode and self.tag_protocol >= 3 and self.guid_timeout is not None
                     and self.guid_timeout <= GUID_TIMEOUT_OK_S)
            if self.tag_mode and self.tag_protocol >= 3 and not early:
                gt = "못 읽음" if self.guid_timeout is None else f"{self.guid_timeout:g} s"
                c.event(f"    GUID_TIMEOUT {gt} (> {GUID_TIMEOUT_OK_S:g} s) → 이륙 중에는 높이를 태그에 맡기지 않음: "
                        "FC 이륙이 끝난 뒤 태그에 넘김")
            if early:
                # 판 3: 이륙 명령의 답을 기다리지 않고 (답이 BLE 에서 사라질 수 있음) 높이를 보다가 0.40 m 에서 태그에 시작
                takeoff = asyncio.get_running_loop().create_task(self.command(
                    mavlink2.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, a.alt, retries=0, timeout=2.0, quiet=True))
                try:
                    tg_seq = await self._tag_takeoff3(t0, takeoff)
                finally:
                    if not takeoff.done():
                        takeoff.cancel()
            else:
                res = await self.command(mavlink2.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, a.alt,
                                         retries=0, timeout=2.0, quiet=True)
                if res is not None and res != ACCEPTED:
                    raise TestFailed(f"이륙 명령 거부 ({result_name(res)})")

                def climbed() -> Optional[float]:
                    if s.rf_m is not None and self._fresh(s.rf_t) and s.rf_m < 4.0:
                        return s.rf_m - (rf0 if rf0 is not None else 0.0)
                    if s.lpn_z is not None and self._fresh(s.lpn_t):
                        return -(s.lpn_z - z0) if z0 is not None else -s.lpn_z
                    return None

                if await self._wait(lambda: (climbed() or 0.0) >= target_h, 8.0):
                    # 이륙이 끝나기 전에 속도 명령을 보내면 FC 는 그 높이에서 멈춘다 -> 목표 3 cm 안까지 + 0.5 s 더 기다림
                    await self._wait(lambda: (climbed() or 0.0) >= a.alt - 0.03, 3.0)
                    await self._wait(lambda: False, 0.5)
                    h = climbed()                # 거리 센서·FC 높이가 다 2 s 넘게 늦으면 None (태그 모드는 1 Hz, BLE 로 빠짐)
                    c.event(f"    {h:.2f} m 도달 (이륙 명령 뒤 {time.monotonic() - t0:.1f} s)" if h is not None else
                            f"    {target_h:.2f} m 넘게 오름 — 그 뒤 높이 값이 2 s 넘게 안 옴 (BLE), FC 이륙은 끝난 것으로 봄 "
                            f"(이륙 명령 뒤 {time.monotonic() - t0:.1f} s)")
                else:
                    h = climbed()
                    c.event(f"    8초 안에 {target_h:.2f} m 못 감 (지금 {h if h is not None else float('nan'):.2f} m) "
                            "— 그 높이에서 받음. 이상하면 착륙")

            self._phase = "비행"
            if self.tag_mode:
                await self._tag_fly(tg_seq)      # 태그가 제어, 노트북은 지켜봄
            else:
                await self._control_loop()

            self._phase = "착륙"
            self._guard_mode = None
            # 내리는 중이라 시동 꺼짐은 바라는 것 (BLE 로 LAND 의 답·HEARTBEAT 가 빠지면 착지를 먼저 볼 수 있음)
            self._guard_armed = False
            res = await self.command(mavlink2.MAV_CMD_DO_SET_MODE,
                                     mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MODE_LAND)
            if res == ACCEPTED:
                s.custom_mode = MODE_LAND
            if await self._wait(lambda: s.custom_mode == MODE_LAND or not s.armed, 5.0):
                if s.custom_mode == MODE_LAND:
                    self._guard_mode = MODE_LAND
                c.event("5/5 LAND 확인 — 착지하면 FC 가 시동을 끔" if s.armed else "5/5 이미 착지 (시동 꺼짐)")
            else:
                c.event("    ⚠ 5초 안에 LAND 확인 안 됨 — 스페이스(킬)로 다시")
            self._phase = "착지대기"
            if await self._wait(lambda: not s.armed, 30.0):
                c.event("=== 착지, 시동 꺼짐 ===")
            else:
                c.event("⚠ 30초가 지나도 시동 상태 — 높이 확인 후 스페이스, 바닥이면 비상 정지")
        except TestAborted as e:
            if e.link:
                self._land_after_relink = True
            c.event(f"■ 중단: {e} — 자동으로 GUIDED 로 되돌리지 않음")
        except TestFailed as e:
            c.event(f"■ {e}")
            if s.armed and s.custom_mode == MODE_GUIDED and self.link.connected:
                c.event("    시동 상태라 LAND 전송")
                await self._send_mode_burst(MODE_LAND, "LAND")
        except asyncio.CancelledError:
            c.event(f"■ 취소: {self._cancel_reason}")
            raise
        except Exception as e:  # noqa: BLE001  (이 작업이 말없이 죽으면 떠 있는 기체를 아무도 내리지 않는다)
            c.event(f"■ 오류: {e!r} — 비행 순서가 멈춤")
            if s.armed and self.link.connected:
                c.event("    시동 상태라 LAND 전송" + (" + 태그 그만 (op 6)" if self.tag_mode else ""))
                await self._send_mode_burst(MODE_LAND, "오류")
                if self.tag_mode:
                    try:
                        await self._tag_stop()
                    except Exception as e2:  # noqa: BLE001
                        c.event(f"    (태그 그만 못 보냄: {e2!r})")
            elif s.armed:
                c.event("    BLE 끊김: FC 가 GCS 페일세이프로 스스로 LAND")
        finally:
            self.flying = False
            self._tg_follow = False
            self._tg_alt = None
            self._guard_mode = None
            self._guard_armed = False
            self._phase = ""
            self.cmd = (0.0, 0.0)
            if self._trace_file is not None:
                self._trace_file.flush()

    async def _before_takeoff(self) -> None:
        """시동이 확인된 뒤, 이륙 명령 전 (바닥). n6_goto 1대는 바로 이륙. n6_swarm 은 모든 드론의 시동이 확인될 때까지
        기다린다 (하나라도 시동 못 하면 TestFailed → 바닥에서 LAND, 아무도 뜨지 않음)"""
        return

    async def _countdown(self) -> None:
        """이륙 전 경고음. 끝나면(피~) 바로 시동. n6_swarm 은 여러 대가 같이 듣는 경고음으로 바꾼다"""
        self.c.event("3/5 경고음: 삐 · 삐 · 삐 · 피~ (취소 = 스페이스)")
        for _ in range(3):
            self._beep(short=True)
            await self._wait(lambda: False, 1.0)
        self._beep(short=False)

    async def _laptop_home(self) -> None:
        """노트북 제어: 원점(시동 직전 자리와 기수 방향, 한 번 잡으면 계속 씀)과 UWB 시작 자리"""
        c = self.c
        # 원점: 시동 직전 자리와 기수 방향 (한 번 잡으면 계속 씀)
        if self.pos_age() > 1.0 or not (self.yaw_t and time.monotonic() - self.yaw_t < YAW_FRESH_S):
            raise TestFailed("위치나 기수 방향 값이 없어 원점을 못 잡음")
        if self.home is None:
            self.home = (self.pos[0], self.pos[1], self.yaw)
            self.home_when = _dt.datetime.now().strftime("%H:%M:%S")
            self.trail.clear()
            if self.fusion is not None:
                self.fusion.reset()
                self.fusion.set_base(*self.home)
            c.event(f"2/5 원점 = 지금 자리 (FC 위치 N {self.pos[0]:+.2f}, E {self.pos[1]:+.2f} m, "
                    f"기수 {math.degrees(self.yaw):.0f}°)")
        else:
            g = self.gui_state()
            c.event(f"2/5 원점은 그대로 ({self.home_when}에 잡은 것). 지금 자리 x {g[0]:+.2f}, y {g[1]:+.2f} m")
        if self.fusion is not None and self.fusion.b is None:
            # 이번 이륙에서 UWB 시작 자리를 아직 못 잡았으면 (첫 이륙이든, 지난번에 실패했든) 바닥에서 다시 잡는다
            await self._uwb_start_on_ground()
        g = self.gui_state()
        if not self.in_room(g[0], g[1], self.margin):
            raise TestFailed(f"지금 자리 (x {g[0]:+.2f}, y {g[1]:+.2f}) 가 지도 안쪽이 아님 — "
                             "기체를 옮겼으면 '원점 다시 잡기'")
        self.target = (g[0], g[1])
        self.arrived = True

    def _uwb_missing_text(self) -> str:
        """최근 UWBPOS 로 본 UWB 상태 한 줄: 빠진 앵커 (쓴 앵커 비트 1 = A1, 2 = A2, 4 = A3) 또는 상태"""
        hist = tuple(self.uwb_hist)
        now = time.monotonic()
        if not hist or now - hist[-1][0] > 2 * UWB_CHECK_S:
            return "UWBPOS 가 안 옴 (태그·BLE 확인)"
        last = next((u for u in reversed(hist) if u[1] != 1), None)
        if last is None:
            return "태그에 앵커 좌표가 없음"
        _t, st, used = last
        miss = [f"A{i + 1}" for i in range(3) if not used & (1 << i)]
        if miss:
            return ", ".join(miss) + " 거리가 안 옴" + ("" if st == 0 else f" ({UWB_STATUS.get(st, st)})")
        return f"세 앵커 거리는 오지만 위치가 '{UWB_STATUS.get(st, st)}'"

    async def _uwb_precheck(self, use: bool) -> None:
        """시작 자리(op 1) 전: 최근 UWB_CHECK_S 의 UWBPOS 에 앵커 셋을 다 쓴 정상 위치가 하나는 있어야 한다 (1 Hz 로 오고
        빠지기도 하므로 없으면 UWB_CHECK_S 더 기다리고, 그동안 UWBPOS 가 하나도 안 왔으면 하나 올 때까지 조금 더).
        없으면 빠진 앵커를 알리고 이륙하지 않는다 (시작 자리를 시도하지 않음). UWB 보정을 껐거나 --uwb-optional 이면 알리기만."""
        def good() -> bool:
            now = time.monotonic()
            return any(now - t <= UWB_CHECK_S and st == 0 and used == 7 for t, st, used in tuple(self.uwb_hist))

        def seen(within: float) -> bool:
            hist = tuple(self.uwb_hist)
            return bool(hist) and time.monotonic() - hist[-1][0] <= within
        if await self._wait(good, UWB_CHECK_S):
            return
        if not seen(UWB_CHECK_S):
            # UWBPOS 가 하나도 안 왔다 (앵커가 아니라 BLE 로 빠진 것일 수 있음): 하나 올 때까지 2 x UWB_CHECK_S 더
            await self._wait(lambda: good() or seen(0.3), 2 * UWB_CHECK_S)
            if good():
                return
        msg = f"이륙 전 UWB 확인: 앵커 셋을 다 쓴 정상 UWB 위치가 없음 — {self._uwb_missing_text()}"
        if use and not self.a.uwb_optional:
            raise TestFailed(msg + ". 앵커 전원·자리를 확인하거나, UWB 없이 날려면 --uwb-optional")
        self.c.event("    ⚠ " + msg + (" (UWB 보정 끔)" if not use else " (--uwb-optional: 그래도 진행)"))

    def _tag_height_now(self, t_cmd: float = 0.0, z_ground: Optional[float] = None) -> Optional[float]:
        """판 3 이륙: 지금 높이 어림. 이륙 명령(t_cmd) 뒤에 받은 높이 값 (태그 상태 2 Hz, FC 거리 센서·FC 위치의 z·UWBPOS 의
        안테나 높이 1 Hz. BLE 로 30~40 % 빠짐) 가운데 가장 새것에, 받은 뒤 오른 만큼을 더한다.
        오르는 빠르기 = 그 값과 0.25 s 넘게 앞선 값(없으면 이륙 명령 때 바닥 0 m)의 차이, FC 위치의 vz 중 큰 것.
        너무 일찍 보내면 태그가 까닭 7 로 거절하고 노트북이 0.3 s 뒤 다시 보낸다. z_ground: 시동 전 FC 위치의 z"""
        now = time.monotonic()
        pts = sorted((t, h + z_ground if k == "z" else h) for t, h, k in tuple(self._h_samples)
                     if t > t_cmd and (k != "z" or z_ground is not None))
        if not pts or now - pts[-1][0] > 2.6:
            return None
        t1, h1 = pts[-1]
        t0, h0 = next(((t, h) for t, h in reversed(pts) if t1 - t >= 0.25), (t_cmd, 0.0))
        rates = [0.0, (h1 - h0) / (t1 - t0)] if t1 - t0 > 0.1 else [0.0]
        if self.pos_t > t_cmd and now - self.pos_t < 2.6:
            rates.append(-self.pos_vz)                 # NED: 아래가 +
        return h1 + min(1.0, max(rates)) * (now - t1 + TG_H_LEAD_S)

    async def _tag_takeoff3(self, t0: float, takeoff: asyncio.Task) -> int:
        """판 3: 이륙 명령 뒤 높이가 TG_START_AT_M 이 되면 바로 시작(op 2, param2 = FC 만, param3 = 오를 높이).
        거절 까닭이 높이(7)면 0.3 s 마다 다시 (TG_START_RETRY_S 까지). 받으면 태그가 높이까지 올리고 지킨다
        (GUIDED 에서 속도 명령이 오면 FC 의 이륙은 끝난다). 돌려주는 것: 받았을 때의 상태 수 (그 뒤 상태만 봄)"""
        a, c, s = self.a, self.c, self.s
        z_ground = s.lpn_z if (s.lpn_z is not None and s.lpn_t and 0.0 <= t0 - s.lpn_t < 10.0) else None

        def height() -> Optional[float]:
            return self._tag_height_now(t0, z_ground)

        def denied() -> bool:
            return (takeoff.done() and not takeoff.cancelled() and takeoff.exception() is None
                    and takeoff.result() not in (None, ACCEPTED))
        reached = await self._wait(lambda: denied() or (height() or 0.0) >= TG_START_AT_M, 8.0)
        if denied():
            raise TestFailed(f"이륙 명령 거부 ({result_name(takeoff.result())})")
        h = height()
        hs = f"{h:.2f} m" if h is not None else "높이 모름"
        if not reached:
            c.event(f"    8초 안에 {TG_START_AT_M:g} m 못 감 (지금 {hs}) — 그래도 태그에 시작을 보냄. 이상하면 착륙")
        # UWB 시작 자리가 없으면(--uwb-optional 이나 UWB 끔으로 여기까지 옴) FC 만으로 시작하라고 알린다 (param2 = 1)
        fc_only = not (self.tg is not None and self.tg.flags & TGF_STARTED)
        if fc_only:
            c.event("    UWB 시작 자리 없음 → 태그에 FC 위치만으로 시작하라고 보냄 (op 2, param2 = 1)")
        c.event(f"    높이 {hs} (이륙 명령 뒤 {time.monotonic() - t0:.1f} s) → 태그에 시작 (op 2, 오를 높이 {a.alt:.2f} m)")
        end = time.monotonic() + TG_START_RETRY_S
        low = other = 0
        while True:
            res = await self.tag_command(CMD_TGOTO, TG_START, 1.0 if fc_only else 0.0, a.alt)
            if res == ACCEPTED:
                break
            self._check_guards()
            why = self._tag_why.get((CMD_TGOTO, TG_START), 0) if res is not None else 0
            text = self.tag_deny_text(TG_START) if res is not None else ""
            if res is not None and why == TGD_HEIGHT and time.monotonic() < end:
                low += 1
                if low == 1:
                    c.event(f"    태그: 아직 0.3 m 아래 → {TG_START_RETRY_S:g} s 까지 0.3 s 마다 다시")
                await self._wait(lambda: False, 0.3)
                continue
            other += res is not None and why != TGD_HEIGHT
            if res is None or why == TGD_HEIGHT or other >= 3:
                raise TestFailed("태그가 제어 시작(op 2)을 " + ("거부" if res is not None else "받았다는 답이 없음")
                                 + (f": {text}" if text else "") + " → LAND")
            c.event(f"    태그 제어 시작(op 2) 거부 ({text}) — 다시 ({other}/3)")
            await self._wait(lambda: False, 0.3)
        seq = self.tg_n
        self._tg_alt, self._tg_alt_t0 = a.alt, t0
        c.event(f"    태그가 시작을 받음 (이륙 명령 뒤 {time.monotonic() - t0:.1f} s): 태그가 {a.alt:.2f} m 까지 올리고 지킴")
        return seq

    async def _tag_home(self) -> None:
        """태그 제어: 노트북 원점(기수 표시용) + 태그에 구역(op 8)·최고 속도(op 7)·UWB 켬/끔(op 9) → 시작 자리(op 1).
        태그는 지금 FC 위치·기수를 원점으로 두고 3 s 안에 UWB 3점으로 시작 자리를 잡는다 (상태 표시 STARTED)."""
        c = self.c
        # 판 3 태그 모드는 FC 위치·기수가 1 Hz (30~40 % 빠짐): 바로 포기하지 않고 5 s 까지 기다린다
        if not await self._wait(self._fc_view_ok, 5.0 if self._tag_slow() else 0.0):
            raise TestFailed("위치나 기수 방향 값이 없어 원점을 못 잡음")
        # 태그가 시작 자리를 이륙마다 다시 잡으므로 노트북 원점(기수 비교용)도 같이 새로 잡는다
        self.home = (self.pos[0], self.pos[1], self.yaw)
        self.home_when = _dt.datetime.now().strftime("%H:%M:%S")
        self.trail.clear()
        c.event(f"2/5 원점 = 지금 자리 (FC 위치 N {self.pos[0]:+.2f}, E {self.pos[1]:+.2f} m, "
                f"기수 {math.degrees(self.yaw):.0f}°) — 태그에 점 이동 설정")
        fmin, fmax, rmin, rmax = self.bounds
        use = self.uwb_use_now()
        if self.uwb_cfg_ok:                   # 태그에 앵커 좌표가 있으면: 세 앵커 거리가 다 오는지 먼저 (11-29: A2 가 100 s 안 옴)
            await self._uwb_precheck(use)
        for op, params, what in ((TG_FENCE, (fmin, fmax, rmin, rmax, self.margin), "구역 설정"),
                                 (TG_SPEED, (self.speed_now(),), "최고 속도"),
                                 (TG_UWB_USE, (1.0 if use else 0.0,), "UWB 보정 켬/끔")):
            res = await self._tag_op(op, *params, what=what)
            if res != ACCEPTED:
                raise TestFailed(f"태그가 {what}(op {op})을 " + ("거부" if res is not None else "받았다는 답이 없음")
                                 + " → 이륙하지 않음")
        res = await self._tag_op(TG_HOME, what="시작 자리")
        if res != ACCEPTED:
            why = self.tag_deny_text(TG_HOME) if res is not None else ""
            raise TestFailed("태그가 시작 자리(op 1)를 " + (f"거부 ({why or '태그가 본 FC 위치·기수 값이 없거나 시동 상태'})"
                                                       if res is not None else "받았다는 답이 없음") + " → 이륙하지 않음")
        seq = self.tg_n                       # 답 뒤에 온 상태만 본다 (답보다 먼저 만든 것은 옛 시작 자리)
        self.tg_b0 = None
        wait_s = TG_HOME_WAIT3_S if self.tag_protocol >= 3 else TG_HOME_WAIT_S
        # 태그에 앵커 좌표가 있으면 UWB 보정을 껐어도 태그는 시작 자리를 UWB 로 잡는다 (지도가 b 만큼 옮겨 감).
        # 그것을 기다리지 않고 목표를 잡으면 이륙 뒤 그만큼 혼자 날아간다 (검토 11-29: 시뮬레이션에서 1.27 m)
        if use or self.uwb_cfg_ok:
            ok = await self._wait(lambda: self.tg_n > seq and bool(self.tg.flags & (TGF_STARTED | TGF_HOME_FAIL)),
                                  wait_s)
        else:
            ok = await self._wait(lambda: self.tg_n > seq, 1.5 if self.tag_protocol < 3 else 3.0)
        if self.tg_n <= seq:
            raise TestFailed("태그 상태(TGOTO)가 안 옴 → 이륙하지 않음 (BLE, 태그 판 확인)")
        st = self.tg
        if ok and st.flags & TGF_STARTED and use:
            self.tg_b0 = st.b
            c.event(f"    UWB 시작 자리 x {st.b[0]:+.2f}, y {st.b[1]:+.2f} m (태그가 잡음, 지도 = 앵커 좌표)")
        elif not use:
            c.event("    UWB 끔 (--no-uwb, 앵커 좌표 없음 또는 체크 끔): 시작 자리 = (0, 0), FC 위치만 씀 (태그)"
                    if not st.flags & TGF_STARTED else
                    f"    UWB 보정 끔: 시작 자리만 UWB (x {st.b[0]:+.2f}, y {st.b[1]:+.2f} m), 그 뒤 FC 위치만 (태그)")
        else:
            why = ("태그가 3 s 안에 정상 UWB 위치 3개를 못 받음" if st.flags & TGF_HOME_FAIL
                   else f"{wait_s:g} s 안에 태그가 시작 자리를 못 알림")
            if not self.uwb_cfg_ok:
                why += ", 태그 UWB 설정 안 됨"
            else:
                why += f" — 최근 UWBPOS: {self._uwb_missing_text()}"
            if not self.a.uwb_optional:
                raise TestFailed(f"UWB 로 시작 자리를 못 잡아 이륙하지 않음 ({why}). 앵커 전원·태그를 확인하거나, "
                                 "UWB 없이 날려면 --uwb-optional")
            c.event(f"    ⚠ UWB 로 시작 자리를 못 잡음 ({why}) → 바닥에 있는 동안 UWB 가 오면 태그가 늦게라도 잡음, "
                    "못 잡은 채 이륙하면 FC 위치만으로 (0, 0) 에서 출발 (태그는 날면서 시작 자리를 잡지 않음)")
        # 태그 판 1 은 op 1 에서 UWB 보정 상태를 켬으로 되돌렸다 (판 2 부터는 그대로 둠) -> 판 1 만 체크 상태를 한 번 더
        if self.tag_protocol < 2 and \
                await self._tag_op(TG_UWB_USE, 1.0 if use else 0.0, what="UWB 보정 켬/끔") != ACCEPTED:
            raise TestFailed("태그가 UWB 보정 켬/끔(op 9)을 받지 않음 → 이륙하지 않음")
        # TT-D-ERG (태그 v3.7): 가상 장애물을 처음부터 다시 보냄. 꼭 op 1 을 받은 뒤 (v3.7 마지막 판은 op 1 에서 장애물을 지움)
        if (self.obstacles or self.ttd_req) and not await self._send_obstacles():
            raise TestFailed("태그가 가상 장애물(op 11)을 다 받지 않음 → 이륙하지 않음 (장애물 없이 날지 않게). "
                             "BLE 확인 뒤 다시 이륙")
        g = self.gui_state()
        if g is None:
            raise TestFailed("태그 상태에 시작 자리 기준이 없음 → 이륙하지 않음 (태그 확인)")
        if not self.in_room(g[0], g[1], self.margin):
            raise TestFailed(f"지금 자리 (x {g[0]:+.2f}, y {g[1]:+.2f}) 가 지도 안쪽이 아님 — 기체를 지도 안쪽에 놓기")
        # TT-D-ERG 는 이륙한 자리에서 켠다: 그 자리가 장애물의 피하는 거리 안이면 기준점이 처음부터 못 움직인다 (태그 op 13 은
        # 벽만 본다. 검토 11-29: (0, 0) 에서 장애물 (0.3, 0, 0.3) 이면 목표를 받아도 20 s 제자리)
        hit = self.obstacle_hit(g[0], g[1], TTD_START_KEEP_M) if (self.ttd_req and self.ttd_supported()) else None
        if hit is not None:
            raise TestFailed(f"지금 자리 (x {g[0]:+.2f}, y {g[1]:+.2f}) 가 가상 장애물 ({hit[0]:+.2f}, {hit[1]:+.2f}) 의 "
                             f"피하는 거리 {hit[2] + TTD_R_A:.2f} m (+{TTD_START_KEEP_M:g}) 안 — TT-D-ERG 가 여기서는 움직이지 "
                             "못함. 기체나 장애물을 옮긴 뒤 다시 → 이륙하지 않음")
        self.target = (g[0], g[1])
        self.arrived = True

    def obstacle_hit(self, x: float, y: float, extra: float = 0.0) -> Optional[Tuple[float, float, float]]:
        """(x, y) 가 가상 장애물의 피하는 거리 (R_o + R_a + extra) 안이면 그 장애물 (x, y, R_o), 아니면 None"""
        for ox, oy, orad in list(self.obstacles):
            if math.hypot(x - ox, y - oy) < orad + TTD_R_A + extra:
                return ox, oy, orad
        return None

    def _return_later_text(self) -> str:
        """이륙한 자리로(op 3)를 태그가 까닭 13 (옆 기체가 날고 있음) 으로 거절했을 때의 기록 한 줄"""
        later = (self.ttd_req and self.ttd_supported())
        return ("    이륙한 자리로 되돌아가기: 옆 기체가 날고 있어 태그가 곧은 이동을 받지 않음 (까닭 13) → "
                + ("TT-D-ERG 를 켠 뒤 되돌아감" if later else "지금 자리에 섬"))

    async def _ttd_auto_on(self, delay: float) -> None:
        """--ttd: 이륙한 자리에 서고 delay 뒤 op 13. 그사이 사람이 체크를 끄면 켜지 않음 (검토 11-29)"""
        await asyncio.sleep(delay)
        if self.ttd_req and self.flying and self.link.connected and not self._land_request:
            await self._ttd_switch(True)

    async def _tag_fly(self, started_seq: Optional[int] = None) -> None:
        """태그 제어 비행: op 2 로 태그가 제어를 맡고, 노트북은 50 ms 마다 지켜본다.
        started_seq: 판 3 은 이륙 중에 op 2 를 이미 보냈다 (_tag_takeoff3, 그때의 상태 수). None 이면 여기서 op 2.
        착륙 버튼·최대 시간 = op 5 (태그가 자리를 잡은 채 내려와 바닥 근처에서 LAND 를 보냄)."""
        a, s, c = self.a, self.s, self.c
        res = None
        if started_seq is None:
            # UWB 시작 자리가 없으면(--uwb-optional 이나 UWB 끔으로 여기까지 옴) FC 만으로 시작하라고 알린다 (param2 = 1).
            # 태그 판 2 는 시작 자리 없이 그냥 시작하면 거절한다 (지도와 구역이 앵커 좌표가 아니게 되므로)
            fc_only = not (self.tg is not None and self.tg.flags & TGF_STARTED)
            if fc_only:
                c.event("    UWB 시작 자리 없음 → 태그에 FC 위치만으로 시작하라고 보냄 (op 2, param2 = 1)")
            # 판 3 태그는 FC 가 아직 오르거나 내리는 중(|vz| > 0.2)이면 까닭 7(높이)로 거절한다 -> TG_START_RETRY_S 까지 다시.
            # 다른 까닭이나 답 없음은 3번까지
            end = time.monotonic() + TG_START_RETRY_S
            tries = low = 0
            while tries < 3:
                res = await self.tag_command(CMD_TGOTO, TG_START, 1.0 if fc_only else 0.0, retries=0, timeout=1.0)
                if res == ACCEPTED or not self.link.connected:
                    break
                self._check_guards()
                why = self.tag_deny_text(TG_START) if res is not None else ""
                if (res is not None and self.tag_protocol >= 3 and time.monotonic() < end
                        and self._tag_why.get((CMD_TGOTO, TG_START), 0) == TGD_HEIGHT):
                    low += 1
                    if low == 1:
                        c.event(f"    태그: 아직 오르는 중이거나 낮음 ({why}) → {TG_START_RETRY_S:g} s 까지 0.3 s 마다 다시")
                    await self._wait(lambda: False, 0.3)
                    continue
                tries += 1
                c.event(f"    태그 제어 시작(op 2) {'거부' if res is not None else '답 없음'}"
                        + (f" ({why})" if why else "") + f" — 다시 ({tries}/3)")
                await self._wait(lambda: False, 0.3)
            if res != ACCEPTED:
                why = self.tag_deny_text(TG_START) if res is not None else ""
                raise TestFailed("태그가 제어 시작(op 2)을 " + ("거부" if res is not None else "받았다는 답이 없음")
                                 + (f": {why}" if why else "") + " (3번) → LAND")
            seq = self.tg_n
        else:
            seq = started_seq
        home_t = self.target                     # 이륙 전에 잡은 자리 (_tag_home)
        self._tg_follow = True
        self._land_request = False
        self._ttd_want, self._ttd_seen, self.ttd_dropped = False, 0, ""   # TT-D-ERG 꺼짐 알림은 비행마다 새로
        self._last_goal, self._return_spot = None, None
        self._ttd_stuck_t, self._ttd_stuck_n, self._ttd_stuck_said = None, 0, False
        # 태그는 op 2 때의 자리를 잡는다. 노트북 제어처럼 이륙하는 동안 밀린 만큼 이륙한 자리로 되돌아가게 목표로 보낸다.
        # 단 지금 자리에서 TG_RETURN_MAX_M 넘게 멀면 보내지 않는다 (그사이 지도가 옮겨 갔다는 뜻: 혼자 멀리 날아가지 않게)
        st0 = self.tg
        far = st0 is not None and math.hypot(home_t[0] - st0.x, home_t[1] - st0.y) > TG_RETURN_MAX_M
        if far:
            c.event(f"    ⚠ 이륙한 자리 (x {home_t[0]:+.2f}, y {home_t[1]:+.2f}) 가 지금 자리 (x {st0.x:+.2f}, y {st0.y:+.2f}) 에서 "
                    f"{TG_RETURN_MAX_M:g} m 넘게 멂 → 되돌아가지 않고 지금 자리에 섬")
        elif self.in_room(home_t[0], home_t[1], self.margin):
            self._tg_gate += 1
            try:
                # 옆 기체가 날고 있으면 (n6_swarm 의 둘째 드론부터) 태그가 곧은 이동을 까닭 13 으로 거절한다: 바라는 것이라
                # ⚠ 대신 한 줄로 쓰고, TT-D-ERG 를 켠 뒤 되돌아간다 (검토 11-29)
                res = await self._tag_op(TG_GOTO, *home_t, what="이륙한 자리로", quiet_why=(TGD_NBR_TTD,))
            finally:
                self._tg_gate -= 1
            if res == ACCEPTED:
                self._last_goal = home_t
                c.event(f"    이륙한 자리 (x {home_t[0]:+.2f}, y {home_t[1]:+.2f}) 에 섬 (태그)")
            elif res is not None and self._tag_why.get((CMD_TGOTO, TG_GOTO), 0) == TGD_NBR_TTD:
                self._return_spot = home_t
                c.event(self._return_later_text())
        self.flying = True
        self._open_trace()
        c.event("비행 중 (태그가 제어) — 지도를 누르면 그 점으로 갑니다 (Esc = 멈춤, 스페이스 = 킬)")
        if self.ttd_req:                            # TT-D-ERG: 이륙한 자리에 선 뒤 켬 (태그가 그 자리에서 기준점을 잡는다)
            asyncio.get_running_loop().create_task(self._ttd_auto_on(1.5))
        t_start = time.monotonic()
        late = False
        descending, t_desc = False, 0.0
        desc_max = (TG_DESCEND_MAX3_S if self.tag_protocol >= 3 else DESCEND_MAX_S) + 3.0
        off_since: Optional[float] = None
        while True:
            now = time.monotonic()
            if s.custom_mode == MODE_LAND:
                if not s.armed:
                    # LAND + 시동 꺼짐을 한 번에 봄: 그사이의 HEARTBEAT(1 Hz)가 BLE 에서 빠졌다. 이미 착지함
                    self._guard_armed = False
                c.event(("    태그가 바닥 근처에서 LAND 로 넘김" if descending else
                         "FC 가 LAND 로 바뀜 (태그가 보냄: 구역 밖·FC 위치 끊김, 또는 조종기)")
                        + (" → 착지 기다림" if s.armed else " — 이미 착지, 시동 꺼짐"))
                return
            if descending and s.custom_mode != MODE_GUIDED:
                raise TestAborted(f"모드가 {mode_name(s.custom_mode)}(으)로 바뀜")
            self._check_guards()
            st = self.tg
            fresh = st is not None and self.tg_n > seq
            if fresh and st.state == TGS_OFF and st.flags & TGF_LANDING:
                # 태그가 LAND 를 보냈다 (정밀 착륙의 끝, 또는 안전장치). FC 의 HEARTBEAT(1 Hz, 빠지기도 함)를 기다리지 않음
                c.event("    태그가 LAND 를 보냄" + (" (바닥 근처)" if descending else " (태그 안전장치)") + " → 착지 기다림")
                return
            if fresh and st.state == TGS_DESCEND and not descending:
                descending, t_desc = True, now      # 태그가 스스로 내려오기 시작 (UWB 5 s 없음, 최대 시간 등)
                self._guard_mode = None
                self._phase = "내려오는 중"
                c.event("⚠ 태그가 스스로 정밀 착륙을 시작함 ("
                        + ("정상 UWB 가 오래 없음" if st.flags & TGF_UWB_STALE else "태그의 최대 비행 시간 또는 안전장치")
                        + f", 지금 높이 {st.h:.2f} m)")
            if (self._tg_alt is not None and fresh and st.state == TGS_FLY and abs(st.h - self._tg_alt) < 0.05):
                c.event(f"    높이 {st.h:.2f} m 도달 (이륙 명령 뒤 {now - self._tg_alt_t0:.1f} s, 태그가 올림)")
                self._tg_alt = None
            age = now - st.t if st is not None else float("inf")
            if age > TG_STATUS_LAND_S:
                c.event(f"⚠ 태그 상태가 {age:.1f} s 동안 안 옴 → 노트북이 FC 에 LAND 를 바로 보냄")
                await self._send_mode_burst(MODE_LAND, "태그 상태 끊김")
                return
            if age > TG_STATUS_WARN_S and not late:
                late = True
                c.event(f"⚠ 태그 상태가 {age:.1f} s 늦음 ({TG_STATUS_LAND_S:g} s 넘으면 LAND)")
            elif age <= TG_STATUS_WARN_S and late:
                late = False
                c.event("태그 상태 다시 옴")
            # 태그가 1 Hz 로 넘기는 FC 위치 (BLE 로 30~40 % 빠짐: 6 s 도 가끔 빔). 태그도 'FC 위치 늦음'이면 정말 끊긴 것.
            # 태그가 0.3 s 에 멈추고 1 s 에 LAND 한다. 태그 표시가 정상이어도 TG_POS_LAND_HARD_S 면 LAND
            pa = self.pos_age()
            stale = st is not None and bool(st.flags & TGF_POS_STALE)
            if pa > TG_POS_LAND_HARD_S or (pa > TG_POS_LAND_S and (st is None or stale)):
                raise TestFailed(f"FC 위치 값이 {pa:.1f} s 동안 안 옴" + (" (태그도 FC 위치 늦음)" if stale else "")
                                 + " → LAND")
            if st is not None and self.tg_n > seq and st.state == TGS_OFF:
                if off_since is None:
                    off_since = now
                elif now - off_since > TG_OFF_GRACE_S:
                    c.event("⚠ 태그가 제어를 그만둠 (FC 는 아직 GUIDED) → LAND")
                    await self._send_mode_burst(MODE_LAND, "태그 그만")
                    return
            else:
                off_since = None
            if not descending and not self._land_request and now - t_start > a.max_time:
                c.event(f"최대 비행 시간 {a.max_time:g} s 가 지나 착륙합니다")
                self._land_request = True
            if self._land_request and not descending:
                h = st.h if st is not None else float("nan")
                res = await self.tag_command(CMD_TGOTO, TG_DESCEND)
                if res != ACCEPTED:
                    c.event("⚠ 태그가 정밀 착륙(op 5)을 " + ("거부" if res is not None else "받았다는 답이 없음")
                            + " → 바로 LAND")
                    return
                descending, t_desc = True, time.monotonic()
                self._guard_mode = None          # 태그가 바닥 근처에서 LAND 로 바꾼다 (위에서 따로 봄)
                self._phase = "내려오는 중"
                slow = " (0.5 m 아래 0.15 m/s, 옆으로 7 cm 넘게 밀리면 멈춰 자리부터)" if self.tag_protocol >= 3 else ""
                c.event(f"착륙: 태그가 그 자리에 멈추며 자리를 잡은 채 {DESCEND_MS:g} m/s 로 내려옴{slow} → "
                        f"{LAND_HANDOFF_M:g} m 에서 태그가 LAND (지금 높이 {h:.2f} m)")
            if descending and time.monotonic() - t_desc > desc_max:
                c.event("    내려오는 시간이 너무 김 → LAND")
                return
            await asyncio.sleep(0.05)

    async def _control_loop(self) -> None:
        a, c = self.a, self.c
        loop = asyncio.get_running_loop()
        t_start = time.monotonic()
        next_t = loop.time()
        vf_cmd, vr_cmd = 0.0, 0.0
        holding = False
        descending, t_desc = False, 0.0
        self._land_request = False
        self.flying = True
        self._open_trace()
        c.event("비행 중 — 지도를 누르면 그 점으로 갑니다 (Esc = 멈춤, 스페이스 = 킬)")
        while True:
            self._check_guards()
            f = self.fusion
            if f is not None and f.base is not None and f.b is None:     # 바닥에서 못 잡았으면 날면서
                shift = f.start(time.monotonic())
                if shift is not None:
                    self._shift_map(shift, "날면서 UWB 시작 자리를 잡음")
            if self._land_request and not descending:
                # 정밀 착륙: 바로 LAND 로 넘기지 않고, 자리를 잡은 채(UWB 보정 그대로) 천천히 내려온 뒤 바닥 근처에서 LAND
                # (11-28: LAND 로 바로 넘기면 FC 혼자 광류로 내려오며 마지막 30 cm 에서 20 cm 밀려 목표에서 30 cm 에 내림)
                descending, t_desc = True, time.monotonic()
                self._phase = "내려오는 중"
                h = self._descent_height()
                c.event(f"착륙: 지금 자리를 잡은 채 {DESCEND_MS:g} m/s 로 내려옴 → {LAND_HANDOFF_M:g} m 에서 LAND "
                        f"(지금 높이 {h:.2f} m)" if h is not None else "착륙: 높이 값이 없어 바로 LAND")
                if h is None:
                    return
            if descending:
                h = self._descent_height()
                if h is None or h <= LAND_HANDOFF_M or time.monotonic() - t_desc > DESCEND_MAX_S:
                    c.event(f"    바닥 근처 ({h:.2f} m) → LAND" if h is not None else "    높이 값이 끊김 → LAND")
                    return
            if time.monotonic() - t_start > a.max_time:
                c.event(f"최대 비행 시간 {a.max_time:g} s 가 지나 착륙합니다")
                return
            age = self.pos_age()
            g = self.gui_state()
            want_f = want_r = 0.0
            dist = float("nan")
            if age > POS_LAND_S:
                raise TestFailed(f"위치 값이 {age:.1f} s 동안 안 옴 → LAND")
            if age > POS_HOLD_S or g is None:
                if not holding:
                    c.event(f"위치 값이 {age:.1f} s 늦음 → 속도 0 (3 s 넘으면 LAND)")
                    holding = True
            else:
                if holding:
                    c.event("위치 값 다시 옴")
                    holding = False
                f, r, vf, vr, _dy = g
                if not self.in_room(f, r):
                    raise TestFailed(f"기체가 지도 밖 (x {f:+.2f}, y {r:+.2f} m) → LAND")
                tf, tr = self.target
                ef, er = tf - (f + vf * LAG_S), tr - (r + vr * LAG_S)
                d = math.hypot(ef, er)
                k = min(KP, self.speed_now() / d) if d > 1e-6 else 0.0
                want_f, want_r = ef * k, er * k
                if self.fusion is not None:            # FC 가 밀리는 만큼 미리 반대로 (UWB 보정이 켜져 있을 때)
                    rx, ry = self.fusion.drift_rate()
                    want_f, want_r = want_f - rx, want_r - ry
                dist = math.hypot(tf - f, tr - r)
                if not self.arrived and dist < ARRIVE_M and math.hypot(vf, vr) < 0.15:
                    self.arrived = True
                    c.event(f"도착 (x {f:+.2f}, y {r:+.2f} m, 남은 {dist * 100:.0f} cm)")
            step = ACCEL * CONTROL_PERIOD_S
            vf_cmd += max(-step, min(step, want_f - vf_cmd))
            vr_cmd += max(-step, min(step, want_r - vr_cmd))
            sp = math.hypot(vf_cmd, vr_cmd)
            lim = self.speed_now()
            if sp > lim:
                vf_cmd, vr_cmd = vf_cmd * lim / sp, vr_cmd * lim / sp
            vn, ve = self.ned_velocity(vf_cmd, vr_cmd)
            yaw0 = self.home[2]
            vz = DESCEND_MS if descending else 0.0          # NED: + = 아래
            await self.send(self.tx.set_position_target_local_ned_encode(
                int((time.monotonic() - self._t0) * 1000) & 0xFFFFFFFF, FC_SYSID, FC_COMPID,
                mavlink2.MAV_FRAME_LOCAL_NED, TYPE_MASK_VEL_YAW,
                0, 0, 0, vn, ve, vz, 0, 0, 0, yaw0, 0))
            self.sent_yaws.append(yaw0)
            self.cmd = (vf_cmd, vr_cmd)
            self._write_trace(g, age, dist, vf_cmd, vr_cmd)
            next_t += CONTROL_PERIOD_S
            delay = next_t - loop.time()
            if delay < 0:
                next_t, delay = loop.time(), 0.0
            await asyncio.sleep(delay)

    # ---------------- 기록 ----------------
    def _write_uwb(self, now: float, d, status: int, result: str) -> None:
        """UWB 한 점마다 한 줄 (n6_goto_<시각>_uwb.csv): 원래 UWB, 같은 때 FC, 그때의 보정 상태"""
        f = self.fusion
        if self._uwb_file is None and not self._open_uwb_csv():
            return
        pred = (float("nan"), float("nan"))
        if f.base is not None:
            pred = f.predict(f.q_of(d[3], d[4]))
        b = f.b if f.b is not None else (float("nan"), float("nan"))
        self._uwb_csv.writerow([_dt.datetime.now().strftime("%H:%M:%S.%f")[:-3], f"{now - self._t0:.3f}",
                                f"{d[0]:.3f}", f"{d[1]:.3f}", f"{d[2]:.3f}", status, int(round(d[7])) // 16,
                                f"{d[6]:.3f}", f"{d[3]:.3f}", f"{d[4]:.3f}", f"{d[5]:.3f}", result,
                                f"{pred[0]:.3f}", f"{pred[1]:.3f}", f"{f.last_innov:.3f}", f"{b[0]:.3f}", f"{b[1]:.3f}",
                                f"{math.degrees(f.delta):.2f}", int(f.frozen), int(self.s.armed),
                                f"{self.target[0]:.3f}", f"{self.target[1]:.3f}"])
        self._uwb_rows = getattr(self, "_uwb_rows", 0) + 1
        if self._uwb_rows % 20 == 0:
            self._uwb_file.flush()

    def _open_uwb_csv(self) -> bool:
        try:
            path = Path(str(self._trace_path).replace("_trace.csv", "_uwb.csv"))
            self._uwb_file = open(path, "a", newline="", encoding="utf-8")
            self._uwb_csv = csv.writer(self._uwb_file)
            self._uwb_csv.writerow(["wall", "t", "uwb_x", "uwb_y", "residual", "status", "used", "height",
                                    "fc_n", "fc_e", "fc_age", "result", "pred_x", "pred_y", "innov",
                                    "b_x", "b_y", "delta_deg", "frozen", "armed", "target_x", "target_y"])
        except OSError:
            return False
        return True

    def _write_uwb_tag(self, now: float, d, status: int) -> None:
        """태그 제어: UWB 한 점마다 한 줄 (같은 칸). 합친 위치·보정 상태는 그때의 태그 상태 값, result = tag"""
        if self._uwb_file is None and not self._open_uwb_csv():
            return
        st = self.tg
        nan = float("nan")
        x, y, inn = (st.x, st.y, st.innov) if st is not None else (nan, nan, nan)
        b = st.b if st is not None else (nan, nan)
        dd = st.delta_deg if st is not None else nan
        fz = int(bool(st.flags & TGF_FROZEN)) if st is not None else ""
        self._uwb_csv.writerow([_dt.datetime.now().strftime("%H:%M:%S.%f")[:-3], f"{now - self._t0:.3f}",
                                f"{d[0]:.3f}", f"{d[1]:.3f}", f"{d[2]:.3f}", status, int(round(d[7])) // 16,
                                f"{d[6]:.3f}", f"{d[3]:.3f}", f"{d[4]:.3f}", f"{d[5]:.3f}", "tag",
                                f"{x:.3f}", f"{y:.3f}", f"{inn:.3f}", f"{b[0]:.3f}", f"{b[1]:.3f}", f"{dd:.2f}", fz,
                                int(self.s.armed), f"{self.target[0]:.3f}", f"{self.target[1]:.3f}"])
        self._uwb_rows = getattr(self, "_uwb_rows", 0) + 1
        if self._uwb_rows % 20 == 0:
            self._uwb_file.flush()

    def _open_trace(self) -> None:
        if self._trace is not None:
            return
        try:
            self._trace_file = open(self._trace_path, "a", newline="", encoding="utf-8")
            self._trace = csv.writer(self._trace_file)
            self._trace.writerow(["wall", "t", "pos_age", "x", "y", "vx", "vy", "yaw_rel_deg", "height",
                                  "target_x", "target_y", "dist", "cmd_vx", "cmd_vy", "speed_limit", "mode",
                                  "uwb_on", "b_x", "b_y", "delta_deg", "frozen", "fc_only_x", "fc_only_y"]
                                 + (["tag_state", "tag_flags", "innov"] if self.tag_mode else []))
        except OSError as e:
            self.c.event(f"(trace 파일을 못 엶: {e!r})")

    def _write_trace_tag(self, st: TagStatus) -> None:
        """태그 제어: 태그 상태가 올 때마다 한 줄. pos_age = 상태를 받고 지난 시간, 속도 명령 칸은 비움 (태그만 앎)"""
        if self._trace is None:
            return
        now = time.monotonic()
        g = self.gui_state()
        dist = math.hypot(st.tx - st.x, st.ty - st.y)
        row = [_dt.datetime.now().strftime("%H:%M:%S.%f")[:-3], f"{now - self._t0:.3f}", f"{now - st.t:.3f}"]
        row += [f"{v:.3f}" for v in g[:4]] + [f"{math.degrees(g[4]):.1f}"]
        row += [f"{st.h:.3f}", f"{st.tx:.3f}", f"{st.ty:.3f}", f"{dist:.3f}", "", "", f"{st.speed:.2f}",
                mode_name(self.s.custom_mode)]
        row += [int(bool(st.flags & TGF_STARTED)), f"{st.b[0]:.3f}", f"{st.b[1]:.3f}", f"{st.delta_deg:.2f}",
                int(bool(st.flags & TGF_FROZEN)), "", ""]
        row += [st.state, st.flags, f"{st.innov:.3f}"]
        self._trace.writerow(row)
        self._trace_rows += 1
        if self._trace_rows % 10 == 0:
            self._trace_file.flush()

    def _write_trace(self, g, age, dist, vf_cmd, vr_cmd) -> None:
        if self._trace is None:
            return
        h = self.height()
        row = [_dt.datetime.now().strftime("%H:%M:%S.%f")[:-3], f"{time.monotonic() - self._t0:.3f}",
               f"{age:.3f}" if age != float("inf") else ""]
        row += [f"{v:.3f}" for v in g[:4]] + [f"{math.degrees(g[4]):.1f}"] if g else ["", "", "", "", ""]
        row += [f"{h:.3f}" if h is not None else "", f"{self.target[0]:.3f}", f"{self.target[1]:.3f}",
                f"{dist:.3f}" if dist == dist else "", f"{vf_cmd:.3f}", f"{vr_cmd:.3f}",
                f"{self.speed_now():.2f}", mode_name(self.s.custom_mode)]
        f = self.fusion
        if f is not None and f.base is not None and f.b is not None and self.pos is not None:
            # fc_only: 시작 자리(b0)만 UWB 로 잡고 그 뒤 보정 없이 FC 위치를 따라갔다면의 자리 (밀림 비교용)
            q = f.q_of(self.pos[0], self.pos[1])
            b0 = f.b0 if f.b0 is not None else f.b
            row += [1, f"{f.b[0]:.3f}", f"{f.b[1]:.3f}", f"{math.degrees(f.delta):.2f}", int(f.frozen),
                    f"{q[0] + b0[0]:.3f}", f"{q[1] + b0[1]:.3f}"]
        else:
            row += [0, "", "", "", "", "", ""]
        self._trace.writerow(row)
        self._trace_rows += 1
        if self._trace_rows % 10 == 0:        # 2 s 마다 디스크로 (프로그램이 갑자기 꺼져도 남게)
            self._trace_file.flush()

    # ---------------- 화면에서 부르는 것 (asyncio 스레드에서 실행) ----------------
    def set_target(self, f: float, r: float) -> None:
        if not self.flying:
            self.c.event("점은 비행 중(이륙이 끝난 뒤)에만 받습니다")
            return
        if not self.in_room(f, r, self.margin):
            self.c.event(f"(x {f:+.2f}, y {r:+.2f}) 는 지도 가장자리 {self.margin:g} m 안쪽이 아니라 무시")
            return
        # TT-D-ERG 중 (태그 상태 표시, 또는 op 13 켬을 받았고 아직 그 표시의 상태가 안 옴: 켠 바로 뒤 다시 보내는 목표도)
        if (self.ttd_active() or (self._ttd_want and self.ttd_req)) and \
                not self.in_room(f, r, max(self.margin, TTD_WALL_IN)):
            self.c.event(f"(x {f:+.2f}, y {r:+.2f}) 무시: TT-D-ERG 목표는 벽에서 {max(self.margin, TTD_WALL_IN):g} m 안쪽만 "
                         "(벽 가까이 두면 멈춰 버림, 시뮬레이터 쪽 규칙)")
            return
        for ox, oy, orad in self.obstacles:
            if math.hypot(f - ox, r - oy) < orad + TTD_R_A:
                self.c.event(f"(x {f:+.2f}, y {r:+.2f}) 무시: 가상 장애물 ({ox:+.2f}, {oy:+.2f}) 안쪽")
                return
        g = self.gui_state()
        # 피하기를 바라는데 (체크, 또는 태그가 날면서 껐음) TT-D-ERG 가 돌지 않음: 켜기 전 (이륙한 자리에 서고 1.5 s), 태그가
        # op 13 을 받지 않음, 태그가 날면서 끔, 이 태그 펌웨어에 없음. 이 점은 곧장 간다 -> 가상 장애물을 지나가는 점은 받지 않는다
        # (검토 11-29: 켜기 전에 찍은 점으로 곧장 가다 장애물 안에 들어가, 켠 뒤 TT-D-ERG 가 그 자리에서 멈춤)
        if self.tag_mode and (self.ttd_dropped or self.ttd_req) and not self.ttd_active() and not self._ttd_want:
            hit = self._crossing(g, f, r)
            if hit is not None:
                if self.ttd_dropped:
                    why, fix = (f"TT-D-ERG 가 꺼진 채라 (까닭: {self.ttd_dropped})",
                                f"{self.ttd_on_hint()} 하거나 장애물을 지우기")
                elif not self.ttd_supported():
                    why, fix = ("이 태그 펌웨어에는 TT-D-ERG 가 없어 (태그 v3.7 필요)", "장애물을 비켜 두 번에 나눠 찍기")
                else:
                    why, fix = ("TT-D-ERG 가 아직 안 켜져서 (이륙한 자리에 서고 1.5 s 뒤 켬)",
                                "기록에 'TT-D-ERG 켬' 이 나온 뒤 다시 찍기")
                self.c.event(f"(x {f:+.2f}, y {r:+.2f}) 무시: {why} 곧장 가면 가상 장애물 ({hit[0]:+.2f}, {hit[1]:+.2f}) 을 "
                             f"지나감 — {fix}")
                return
            if self.ttd_dropped:
                self.c.event(f"⚠ TT-D-ERG 가 꺼진 채 (까닭: {self.ttd_dropped}): (x {f:+.2f}, y {r:+.2f}) 로 곧장 감 — "
                             f"장애물·이웃을 피하지 않음. 피하려면 {self.ttd_on_hint()}")
        self.target = (f, r)
        self.arrived = False
        d = math.hypot(f - g[0], r - g[1]) if g else float("nan")
        if self.tag_mode:                      # 태그에 보내고 답을 기록 (목표·도착은 태그 상태로 다시 옴)
            self._last_goal = (f, r)
            self._goal_n += 1
            asyncio.get_running_loop().create_task(self._tag_goto(f, r, d))
            return
        self.c.event(f"목표 → x {f:+.2f}, y {r:+.2f} m (거리 {d:.2f} m, 최고 {self.speed_now():.1f} m/s)")

    def _crossing(self, g, f: float, r: float) -> Optional[Tuple[float, float]]:
        """지금 자리 g 에서 (f, r) 로 곧장 가면 가상 장애물의 피하는 거리 (R_o + R_a) 안으로 들어가는가: 그 장애물 (x, y).
        이미 안에 있으면 더 가까이 가는 길만 (밖으로 나가는 점은 받음: 그래야 장애물 안에서 빠져나올 수 있다)"""
        if g is None:
            return None
        p = (g[0], g[1])
        for ox, oy, orad in list(self.obstacles):
            d = seg_dist((ox, oy), p, (f, r))
            if d < orad + TTD_R_A and d < math.hypot(p[0] - ox, p[1] - oy) - 1e-3:
                return ox, oy
        return None

    # ---------------- TT-D-ERG (태그 v3.7) ----------------
    def ttd_supported(self) -> bool:
        return self.tag_mode and self.tag_protocol >= 4

    def ttd_active(self) -> bool:
        st = self.tg
        return self.tag_mode and st is not None and bool(st.flags & (TGF_TTD_ON | TGF_TTD_WAIT))

    def ttd_view(self, now: float) -> Optional[TtdStatus]:
        """화면용 TT-D-ERG 상태: TTD_FRESH_S 안의 "TTD" (1 Hz, BLE 로 빠지기도 함). 그보다 새 태그 상태(4 Hz)가 꺼짐이면 None
        ("TTD" 의 '끈 뒤 한 번' 이 빠져도 켜짐으로 남지 않게)"""
        tt, st = self.ttd, self.tg
        if not self.tag_mode or tt is None or now - tt.t > TTD_FRESH_S:
            return None
        if tt.state != 0 and st is not None and st.t > tt.t and not st.flags & (TGF_TTD_ON | TGF_TTD_WAIT):
            return None
        return tt

    def ttd_request_clear(self) -> None:
        """화면이 'TT-D-ERG 로 피하기' 체크를 끈 것을 따라감 (태그가 날면서 끈 뒤). 태그에는 보내지 않는다"""
        self.ttd_req = False

    def add_obstacle(self, x: float, y: float, r: float, check: bool = True) -> Optional[asyncio.Task]:
        """화면 오른쪽 클릭: 가상 장애물 (태그가 '서 있는 드론' 처럼 피한다, 방송하지 않음).
        날고 있으면 드론의 지금 자리·목표가 그 피하는 거리 (R_o + R_a) 안인 장애물은 놓지 않는다 (TT-D-ERG 가 그 자리에서
        움직이지 못함. check=False: n6_swarm 이 모든 드론을 먼저 봤음). 돌려주는 것: 태그에 보낸 op 11 작업 (없으면 None)"""
        if len(self.obstacles) >= OBSTACLE_MAX:
            self.c.event(f"가상 장애물은 {OBSTACLE_MAX}개까지")
            return None
        if not self.in_room(x, y, 0.0):
            self.c.event(f"(x {x:+.2f}, y {y:+.2f}) 는 지도 밖이라 장애물로 안 놓음")
            return None
        if check and (self.flying or self.s.armed):
            g = self.gui_state()
            keep = r + TTD_R_A
            pts = [("지금 자리", (g[0], g[1]) if g is not None else None)] + ([("목표", self.target)] if self.flying else [])
            for what, p in pts:
                if p is not None and math.hypot(p[0] - x, p[1] - y) < keep:
                    self.c.event(f"장애물 (x {x:+.2f}, y {y:+.2f}, 반지름 {r:.2f}) 안 놓음: 드론의 {what} "
                                 f"(x {p[0]:+.2f}, y {p[1]:+.2f}) 가 피하는 거리 {keep:.2f} m 안 (TT-D-ERG 가 못 움직임)")
                    return None
        self.obstacles.append((x, y, r))
        self.c.event(f"가상 장애물 놓음: x {x:+.2f}, y {y:+.2f}, 반지름 {r:.2f} m (점선 = 드론 중심이 못 들어가는 곳)")
        if self.ttd_supported() and self.link.connected:
            return asyncio.get_running_loop().create_task(self._tag_op(TG_OBSTACLE, x, y, r, what="가상 장애물"))
        return None

    def clear_obstacles(self) -> Optional[asyncio.Task]:
        self.obstacles.clear()
        self.c.event("가상 장애물 모두 지움")
        if self.ttd_supported() and self.link.connected:
            return asyncio.get_running_loop().create_task(self._tag_op(TG_OBSTACLE, 0.0, 0.0, 0.0, what="장애물 지우기"))
        return None

    async def _send_obstacles(self) -> bool:
        """태그에 장애물을 처음부터 다시 (지우고 하나씩). 이륙 전, 시작 자리(op 1)를 받은 뒤에 부른다:
        v3.7 마지막 판 태그는 op 1 에서 장애물을 지우고 op 14 값을 기본으로 되돌린다 (이 차례를 바꾸지 말 것).
        돌려주는 것: 모두 받았으면 True (판 4 가 아닌 태그는 화면에만 두므로 True)"""
        if not self.ttd_supported():
            if self.obstacles or self.ttd_req:
                self.c.event("⚠ 이 태그 펌웨어는 TT-D-ERG·가상 장애물이 없음 (태그 v3.7 필요) — 장애물은 화면에만")
            return True
        ok = await self._tag_op(TG_OBSTACLE, 0.0, 0.0, 0.0, what="장애물 지우기") == ACCEPTED
        for x, y, r in list(self.obstacles):
            ok = await self._tag_op(TG_OBSTACLE, x, y, r, what=f"가상 장애물 ({x:+.2f}, {y:+.2f})") == ACCEPTED and ok
        if self.obstacles and ok:
            self.c.event(f"    태그에 가상 장애물 {len(self.obstacles)}개 보냄")
        return ok

    def set_ttd(self, on: bool) -> None:
        """화면의 'TT-D-ERG 로 피하기' 체크. 날고 있으면 바로 켜고 끔 (op 13), 아니면 이륙한 뒤 켬"""
        self.ttd_req = on
        if not on:
            self.ttd_dropped = ""                  # 사람이 끔: 곧장 가는 것을 고름 (꺼짐 경고 그만)
        if self.flying and self.tag_mode and self.link.connected:
            asyncio.get_running_loop().create_task(self._ttd_switch(on))
        else:
            self.c.event("TT-D-ERG 로 피하기: " + ("켬 (이륙한 뒤 태그가 맡으면 켬)" if on else "끔"))

    async def _ttd_switch(self, on: bool, need_mask: int = 0) -> Optional[int]:
        """op 13: a = 켬/끔, b = 관을 받아야 할 이웃 수, c = 시작 프레임 (0 = 바로), d = 관을 받아야 할 이웃 태그 번호 비트
        (need_mask, n6_swarm 용. 0 = 예전처럼 수만 봄. 이 판을 모르는 태그는 d 를 보지 않는다). n6_goto 1대는 0.
        돌려주는 것: 태그의 답 (없으면 None)"""
        if not self.ttd_supported():
            self.c.event("⚠ 이 태그 펌웨어는 TT-D-ERG 가 없음 (태그 v3.7 필요)")
            return None
        st = self.tag_status_view()
        hit = self.obstacle_hit(st.x, st.y) if (on and self.flying and st is not None) else None
        if hit is not None:
            # 태그 op 13 은 벽만 본다: 장애물의 피하는 거리 안에서 켜면 기준점이 처음부터 못 움직인다 (검토 11-29)
            why = (f"지금 자리 (x {st.x:+.2f}, y {st.y:+.2f}) 가 가상 장애물 ({hit[0]:+.2f}, {hit[1]:+.2f}) 의 피하는 거리 "
                   f"{hit[2] + TTD_R_A:.2f} m 안")
            self.ttd_dropped, self.ttd_drop_ui = why + " 이라 켜지 않음", True
            self.c.event(f"⚠ TT-D-ERG 를 켜지 않음: {why} (켜면 그 자리에서 못 움직임). 장애물에서 먼 쪽 점을 찍어 "
                         f"빠져나온 뒤 {self.ttd_on_hint()}")
            return None
        mask = int(need_mask) & TTD_NEED_MASK_MAX if on else 0
        if self.tag_id is not None:
            mask &= ~(1 << self.tag_id)            # 내 번호는 빼고
        nb = float(getattr(self.a, "ttd_neighbors", 0) or 0)
        if mask:
            nb = max(nb, float(bin(mask).count("1")))
        if not on:
            self._ttd_want = False                 # 끄라고 함: 그 뒤 꺼짐은 태그가 스스로 끈 것이 아님
        # 켜기 전에 찍어 가는 중인 점: 태그는 op 13 을 받으면 그 자리에 멈추고 가던 목표를 버린다 (fcl.c op 13).
        # 이륙 1.5 s 뒤 켜는데 '비행 중'을 보자마자 찍은 점이 그렇게 사라졌다 (11-29 시험 K) -> 켠 뒤 다시 보냄.
        # 다시 보내는 것은 켠 뒤에 본 가장 새 목표 (op 13 이 가는 동안 새로 찍었으면 그 점. 검토 11-29: 옛 점을 보냈음)
        en_route = on and self._tg_follow and not self.arrived and self._last_goal is not None
        n0 = self._goal_n
        res = await self._tag_op(TG_TTD, 1.0 if on else 0.0, nb if on else 0.0, 0.0, float(mask),
                                 what="TT-D-ERG 켬" if on else "TT-D-ERG 끔")
        if res == ACCEPTED:
            if on:
                self._ttd_want, self._ttd_seen, self._ttd_need = True, 0, int(nb)
                self._ttd_fails0 = self.ttd.fails if self.ttd is not None else 0
                self.ttd_dropped = ""
                who = f" (태그 {', '.join(str(i) for i in range(6) if mask >> i & 1)})" if mask else ""
                self.c.event(f"TT-D-ERG 켬: 이제 찍은 점으로 갈 때 장애물·이웃을 피함 (이웃 관 {int(nb)}대{who} 기다림, "
                             f"목표는 벽에서 {max(self.margin, TTD_WALL_IN):g} m 안쪽)")
                newer = self._goal_n != n0
                goal, what = ((self._last_goal, "켜기 전에 찍은 점" + (" (켜는 동안 새로 찍은 것)" if newer else ""))
                              if self._last_goal is not None and (en_route or newer)
                              else (self._return_spot, "이륙한 자리 (옆 기체 때문에 곧장 못 갔음)"))
                self._return_spot = None
                if goal is not None and self.flying and not self._land_request:
                    self.c.event(f"    {what} (x {goal[0]:+.2f}, y {goal[1]:+.2f}) 을 TT-D-ERG 목표로 다시 보냄")
                    self.set_target(*goal)
            else:
                self.c.event("TT-D-ERG 끔: 그 자리에 멈춤, 다시 곧장 가기 (v3.5 방식)")
        elif on and self.flying and self.link.connected and not self._land_request:
            # 태그가 켜기를 받지 않음 (구역 밖, UWB, FC 값 늦음 등): 체크를 끄고 '꺼진 채' 로 다룬다 (장애물을 지나가는 점은 거름)
            why = self.tag_deny_text(TG_TTD) if res is not None else ""
            self.ttd_dropped = ("태그가 켜기(op 13)를 " + ("거부" if res is not None else "받았다는 답이 없음")
                                + (f": {why}" if why else ""))
            self.ttd_drop_ui = True
            self.c.event(f"⚠ TT-D-ERG 가 안 켜짐 ({self.ttd_dropped}) → 찍는 점으로 곧장 감 (가상 장애물을 지나가는 점은 "
                         f"받지 않음). 다시 켜려면 {self.ttd_on_hint()}")
        return res

    def set_speed(self, v: float) -> None:
        """화면의 최고 속도 슬라이더. 태그 제어면 태그에도 (op 7)"""
        self.speed = v
        if self.tag_mode and self.link.connected and (self._speed_task is None or self._speed_task.done()):
            self._speed_task = asyncio.get_running_loop().create_task(self._tag_speed())

    def hold(self) -> None:
        if not self.flying:
            return
        self._last_goal, self._return_spot = None, None   # 멈춤: TT-D-ERG 를 켠 뒤에도 옛 목표를 다시 보내지 않음
        if self.tag_mode:                      # 태그가 지금 속도로 멈추는 자리를 정한다 (op 4)
            self.arrived = False
            asyncio.get_running_loop().create_task(self._tag_hold())
            return
        g = self.gui_state()
        if g is None:
            return
        f, r, vf, vr, _ = g
        sp = math.hypot(vf, vr)
        k = sp / (2.0 * ACCEL)                # 지금 속도에서 멈추는 데 드는 거리만큼 앞
        f2, r2 = f + vf * k, r + vr * k
        fmin, fmax, rmin, rmax = self.bounds
        m = self.margin
        self.target = (min(max(f2, fmin + m), fmax - m), min(max(r2, rmin + m), rmax - m))
        self.arrived = False
        self.c.event(f"멈춤 → x {self.target[0]:+.2f}, y {self.target[1]:+.2f} m 에 섬")

    def land(self) -> None:
        if self.flying:
            self._land_request = True
        elif self.s.armed:
            self.c.event("착륙: 시동 상태 → LAND 전송")
            asyncio.get_running_loop().create_task(self._send_mode_burst(MODE_LAND, "LAND"))
        else:
            self.c.event("착륙: 시동이 꺼져 있음")

    def kill(self) -> None:
        running = self._test_task is not None and not self._test_task.done()
        self._cancel_test("킬")
        if self.s.armed or running:
            self.c.event("■ 킬: LAND 3번 — 그 자리 수직 하강, 착지하면 FC 가 시동 끔")
            asyncio.get_running_loop().create_task(self._send_mode_burst(MODE_LAND, "킬"))
            if self.tag_mode and self.link.connected:   # 태그도 명령을 그만 보내게 (op 6)
                asyncio.get_running_loop().create_task(self._tag_stop())

    def estop_press(self) -> None:
        now = time.monotonic()
        if now - self._estop_t > ESTOP_WINDOW_S:
            self._estop_t = now
            self.c.event("비상 정지: 1초 안에 한 번 더 누르면 모터를 끕니다 (공중이면 추락!)")
            return
        self._estop_t = 0.0
        self._cancel_test("비상 정지")
        asyncio.get_running_loop().create_task(self._estop())

    async def _estop(self) -> None:
        if not self.link.connected:
            self.c.event("비상 정지: BLE 끊김이라 못 보냄")
            return
        self.c.event("■ 비상 정지: 강제 DISARM 3번")
        for i in range(3):
            await self.send(self.tx.command_long_encode(
                FC_SYSID, FC_COMPID, mavlink2.MAV_CMD_COMPONENT_ARM_DISARM, i, 0, nf.FORCE_DISARM_MAGIC, 0, 0, 0, 0, 0))
            await asyncio.sleep(0.1)

    def reset_home(self) -> None:
        if self.s.armed:
            self.c.event("원점 다시 잡기: 시동 중에는 안 됨")
            return
        self.home = None
        self.trail.clear()
        self.tg_b0 = None
        if self.fusion is not None:
            self.fusion.reset()
        self.c.event("원점 지움 → 다음 시동 때 다시 잡음" + (" (UWB 로 시작 자리)" if self.fusion else " (그 자리가 0, 0)"))

    def set_uwb_use(self, on: bool) -> None:
        if self.tag_mode:
            self.uwb_use = on
            if on:
                self._trip_reported = False
                self._tag_trip_active = False
                self._tg_tripped_prev = True     # 아직 길에 있는 옛 상태(끔 표시)는 '새로 끔'으로 보지 않는다
            self.c.event("UWB 보정 켬 (태그)" if on else "UWB 보정 끔 (태그: FC 위치만으로 유지 — 밀림 비교용. UWB 는 계속 기록)")
            if self.link.connected:
                asyncio.get_running_loop().create_task(
                    self._tag_op(TG_UWB_USE, 1.0 if on else 0.0, what="UWB 보정 켬/끔"))
            return
        if self.fusion is None:
            return
        self.uwb_use = on
        self.fusion.set_use(on)                    # 켜면: 스스로 끈 기록을 지우고 다시 센다
        if on:
            self._trip_reported = False
        self.c.event("UWB 보정 켬" if on else "UWB 보정 끔 (FC 위치만으로 유지 — 밀림 비교용. UWB 는 계속 기록)")

    async def shutdown(self) -> None:
        self._quitting = True
        self._cancel_test("종료")
        if self.tag_cmds:
            self.c.event(f"태그 명령 {self.tag_cmds}개, 그중 답(ACK)이 빠진 것 {self.tag_acks_lost}번 "
                         "(다시 보내거나 태그 상태 echo 로 확인)")
        if self.s.armed and self.link.connected:
            self.c.event("종료 전에 LAND 전송 (시동 상태)")
            try:
                await asyncio.wait_for(self._send_mode_burst(MODE_LAND, "종료"), 1.5)
            except BaseException:
                pass
        try:
            await asyncio.wait_for(self.link.close(), 4.0)
        except BaseException:
            pass
        for t in self._tasks:
            t.cancel()
        await asyncio.gather(*self._tasks, return_exceptions=True)
        for fh in (self._trace_file, self._uwb_file):
            if fh is not None:
                try:
                    fh.close()
                except OSError:
                    pass


# --------------------------------------------------------------------------
# 가짜 FC (--sim, 시험용): BleLink 와 같은 모양
# --------------------------------------------------------------------------
class SimLink:
    """BLE 대신 붙는 가짜 ArduCopter. 위치·자세를 보내고, 모드/시동/이륙/속도 명령/LAND/GCS 페일세이프를 흉내 낸다.
    FC 의 위치 좌표는 일부러 원점에서 떨어져 있고(시작 N 3.0, E -1.0) 기수도 30° 돌아 있다 (좌표 변환 시험)."""

    def __init__(self, console, guid_timeout: float = 3.0, start=(3.0, -1.0), yaw0_deg: float = 30.0,
                 delay_s: float = 0.12, noise_m: float = 0.005, uwb: bool = True, drift=(0.0, 0.0),
                 room_start=(0.3, -0.2), place_err_deg: float = 4.0, uwb_noise_m: float = 0.03,
                 outlier_p: float = 0.03, mirror_y: bool = False):
        """uwb: 태그(tagf-v3.3) 흉내 (설정 명령에 답하고 UWB 위치를 보냄).
        drift: FC 위치 추정이 날면서 밀리는 속도 (북, 동 m/s). FC 는 자기 추정을 붙잡으므로 실제 기체는 반대로 밀린다.
        room_start, place_err_deg: 기체를 놓은 실제 자리(지도)와 방향 오차 (지도 +x 에서 돌아간 각)."""
        self.c = console
        self.connected = False
        self.on_bytes: Callable[[bytes], None] = lambda d: None
        self.on_state: Callable[[bool], None] = lambda up: None
        self._sink = nf._Sink()
        self.mav = mavlink2.MAVLink(self._sink, srcSystem=FC_SYSID, srcComponent=FC_COMPID)
        self.tag_mav = mavlink2.MAVLink(self._sink, srcSystem=TAG_SYSID, srcComponent=TAG_COMPID)
        self.uwb, self.drift_v = uwb, (float(drift[0]), float(drift[1]))
        self.drift_off = [0.0, 0.0]
        self.room_start, self.room_rot = room_start, math.radians(place_err_deg)
        self.start_ne, self.yaw_fc0 = (float(start[0]), float(start[1])), math.radians(yaw0_deg)
        self.uwb_noise, self.outlier_p = uwb_noise_m, outlier_p
        self.mirror_y = mirror_y          # 앵커 좌표의 좌우가 뒤집힌 경우 흉내 (11-28 3호기)
        self.uwb_cfg: dict = {}
        self.uwb_sent = self.uwb_outliers = 0
        self._uwb_k = 0
        self.rx = mavlink2.MAVLink(None, srcSystem=FC_SYSID, srcComponent=FC_COMPID)
        self.rx.robust_parsing = True
        self.params = {"MAV_GCS_SYSID": 250.0, "FS_GCS_ENABLE": 5.0, "FS_GCS_TIMEOUT": 3.0,
                       "GUID_TIMEOUT": float(guid_timeout)}
        self.n, self.e, self.d = float(start[0]), float(start[1]), 0.0
        self.vn = self.ve = self.vd = 0.0
        self.yaw = math.radians(yaw0_deg)
        self.yaw_target: Optional[float] = None
        self.mode, self.armed, self.origin = 0, False, False
        self.on_ground_armed = False      # 시동했고 아직 이륙 명령 전 (ArduCopter: 바닥, 명령으로 뜨지 않음)
        self.climb_to: Optional[float] = None
        self.alt_hold: Optional[float] = None
        self.vel_target, self.vel_t = (0.0, 0.0), 0.0
        self.vel_d = 0.0
        self.gcs_t = 0.0
        self.ground_t: Optional[float] = None
        self.delay, self.noise = delay_s, noise_m
        self.mute_position = False
        self.max_cmd_speed = 0.0
        self.cmd_during_takeoff = 0
        self.tunes = 0
        self.events: List[str] = []
        self._closing = False
        self._boot = time.monotonic()

    def _ms(self) -> int:
        return int((time.monotonic() - self._boot) * 1000)

    def _out(self, msg) -> None:
        self.mav.send(msg)
        data = self._sink.take()
        asyncio.get_running_loop().call_later(self.delay, self._deliver, data)

    def _deliver(self, data: bytes) -> None:
        if self.connected:
            self.on_bytes(data)

    def _text(self, text: str) -> None:
        self.events.append(text)
        self._out(self.mav.statustext_encode(mavlink2.MAV_SEVERITY_INFO, text.encode()[:50]))

    def _ack(self, cmd: int, ok: bool = True) -> None:
        self._out(self.mav.command_ack_encode(cmd, ACCEPTED if ok else mavlink2.MAV_RESULT_DENIED, 0, 0, 250, 190))

    async def run(self) -> None:
        await asyncio.sleep(0.5)
        self.connected = True
        self.c.event("시뮬레이션 FC 에 연결됨 (BLE 없음)")
        self.on_state(True)
        dt = 0.02
        nxt = {"hb": 0.0, "lpn": 0.0, "att": 0.0, "sys": 0.0, "rf": 0.0, "uwb": 0.0}
        every = {"hb": 1.0, "lpn": 0.2, "att": 0.5, "sys": 1.0, "rf": 0.2, "uwb": 0.12}
        while not self._closing:
            now = time.monotonic()
            self._step(dt, now)
            for k in nxt:
                if now >= nxt[k]:
                    nxt[k] = now + every[k]
                    self._emit(k)
            await asyncio.sleep(dt)

    def _emit(self, k: str) -> None:
        ms = self._ms()
        if k == "hb":
            base = mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mavlink2.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
            self._out(self.mav.heartbeat_encode(mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                                base, self.mode, mavlink2.MAV_STATE_ACTIVE))
        elif k == "lpn" and not self.mute_position:
            z = random.gauss(0, self.noise)
            rn, re_, rvn, rve = self.reported()
            self._out(self.mav.local_position_ned_encode(ms, rn + random.gauss(0, self.noise),
                                                         re_ + random.gauss(0, self.noise), self.d + z,
                                                         rvn, rve, self.vd))
        elif k == "uwb" and self.uwb:
            self._emit_uwb(ms)
        elif k == "att":
            self._out(self.mav.attitude_encode(ms, 0.0, 0.0, wrap_pi(self.yaw), 0.0, 0.0, 0.0))
        elif k == "sys":
            self._out(self.mav.sys_status_encode(0, 0, 0, 0, 16200, -1, -1, 0, 0, 0, 0, 0, 0))
        elif k == "rf":
            cm = max(1, int(round(-self.d * 100)) + 2)
            self._out(self.mav.distance_sensor_encode(ms, 1, 800, cm, 0, 0, 25, 0))

    def airborne(self) -> bool:
        return self.armed and self.d < -0.02

    def reported(self) -> Tuple[float, float, float, float]:
        """FC 가 보고하는 위치·속도 = 실제 + 밀림"""
        dv = self.drift_v if self.airborne() else (0.0, 0.0)
        return self.n + self.drift_off[0], self.e + self.drift_off[1], self.vn + dv[0], self.ve + dv[1]

    def room_truth(self) -> Tuple[float, float]:
        """실제 기체 자리를 지도(앵커) 좌표로"""
        q = rot(-self.yaw_fc0, self.n - self.start_ne[0], self.e - self.start_ne[1])
        x, y = rot(self.room_rot, *q)
        return x + self.room_start[0], y + self.room_start[1]

    def _emit_uwb(self, ms: int) -> None:
        """태그 흉내: 120 ms 마다 위치를 풀고, 노트북으로는 그중 하나 건너 하나 (약 4 Hz). 좌표가 없으면 1 s 마다 상태 1"""
        self._uwb_k += 1
        configured = all(k in self.uwb_cfg for k in (0, 1, 2, 3))
        if not configured:
            if self._uwb_k % 8 == 0:
                self._out_tag_uwb(ms, [0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.1, 1.0])
            return
        if self._uwb_k % 2:
            return
        x, y = self.room_truth()
        if self.mirror_y:
            y = -y
        x += random.gauss(0, self.uwb_noise)
        y += random.gauss(0, self.uwb_noise)
        if random.random() < self.outlier_p:     # 거리 하나가 틀린 경우: 위치가 0.5~1.4 m 튐 (잔차로는 못 잡음)
            ang, r = random.uniform(0, 2 * math.pi), random.uniform(0.5, 1.4)
            x, y = x + r * math.cos(ang), y + r * math.sin(ang)
            self.uwb_outliers += 1
        rn, re_, _, _ = self.reported()
        h = -self.d + self.uwb_cfg[0][0]
        self._out_tag_uwb(ms, [x, y, 0.04, rn, re_, 0.01, h, 0.0 + 16 * 7])
        self.uwb_sent += 1

    def _out_tag_uwb(self, ms: int, data: List[float]) -> None:
        self.tag_mav.send(self.tag_mav.debug_float_array_encode(ms * 1000, b"UWBPOS", 0, data + [0.0] * (58 - len(data))))
        out = self._sink.take()
        asyncio.get_running_loop().call_later(self.delay, self._deliver, out)

    def _step(self, dt: float, now: float) -> None:
        if self.armed and self.mode != MODE_LAND and self.gcs_t and now - self.gcs_t > self.params["FS_GCS_TIMEOUT"]:
            self.mode = MODE_LAND
            self._text("GCS Failsafe")
        if not self.armed:
            self.vn = self.ve = self.vd = 0.0
            return
        vt_n = vt_e = vt_d = 0.0
        if self.mode == MODE_GUIDED and self.on_ground_armed and self.climb_to is None:
            pass        # ArduCopter: 시동 뒤 이륙 명령 전에는 바닥 (land_complete: 속도·높이 명령으로 뜨지 않음)
        elif self.mode == MODE_GUIDED:
            if self.climb_to is not None:
                if -self.d < self.climb_to - 0.02:
                    vt_d = -0.5
                else:
                    self.alt_hold, self.climb_to = self.climb_to, None
            else:
                fresh = now - self.vel_t <= self.params["GUID_TIMEOUT"]
                if fresh:
                    vt_n, vt_e = self.vel_target
                if fresh and abs(self.vel_d) > 1e-3:   # 높이 속도 명령이 있으면 그대로, 높이 목표는 따라 옮김
                    vt_d = self.vel_d
                    self.alt_hold = -self.d
                elif self.alt_hold is not None:   # 높이 속도 0 = FC 는 높이 목표를 붙잡고 있다
                    vt_d = max(-0.5, min(0.5, 1.5 * (-self.alt_hold - self.d)))
        elif self.mode == MODE_LAND:
            vt_d = 0.5
        if self.airborne():          # FC 는 자기 추정(실제 + 밀림)의 속도를 맞춘다 -> 실제로는 밀림만큼 반대로
            vt_n -= self.drift_v[0]
            vt_e -= self.drift_v[1]
            self.drift_off[0] += self.drift_v[0] * dt
            self.drift_off[1] += self.drift_v[1] * dt
        a = 2.5 * dt
        for name, vt in (("vn", vt_n), ("ve", vt_e), ("vd", vt_d)):
            v = getattr(self, name)
            want = v + (vt - v) * min(1.0, dt / 0.25)
            setattr(self, name, v + max(-a, min(a, want - v)))
        self.n += self.vn * dt
        self.e += self.ve * dt
        self.d += self.vd * dt
        if self.yaw_target is not None:
            err = wrap_pi(self.yaw_target - self.yaw)
            self.yaw += max(-math.radians(90) * dt, min(math.radians(90) * dt, err))
        if self.d >= 0.0:
            self.d, self.vd = 0.0, min(self.vd, 0.0)
            if self.mode == MODE_LAND:
                if self.ground_t is None:
                    self.ground_t = now
                elif now - self.ground_t > 1.0:
                    self.armed = False
                    self.ground_t = None
                    self._text("Disarming motors")

    async def write(self, data: bytes) -> bool:
        if not self.connected:
            return False
        for msg in self.rx.parse_buffer(data) or []:
            self._from_gcs(msg)
        return True

    def _from_gcs(self, msg) -> None:
        t = msg.get_type()
        now = time.monotonic()
        if t == "HEARTBEAT":
            self.gcs_t = now
        elif t == "SET_GPS_GLOBAL_ORIGIN":
            if not self.origin:
                self.origin = True
                self._out(self.mav.gps_global_origin_encode(msg.latitude, msg.longitude, msg.altitude))
        elif t == "PARAM_REQUEST_READ":
            pid = msg.param_id
            pid = (pid.decode("ascii", "ignore") if isinstance(pid, (bytes, bytearray)) else pid).rstrip("\x00")
            if pid in self.params:
                self._out(self.mav.param_value_encode(pid.encode(), self.params[pid], 9, len(self.params), 0))
        elif t == "PLAY_TUNE":
            self.tunes += 1
        elif t == "SET_POSITION_TARGET_LOCAL_NED":
            if not (self.armed and self.mode == MODE_GUIDED):
                return
            if self.climb_to is not None:          # ArduCopter GUIDED: 속도 명령이 오면 이륙(takeoff)이 끝나고 그 명령을 따름
                self.cmd_during_takeoff += 1
                self.climb_to, self.alt_hold = None, -self.d
            self.vel_target, self.vel_t = (msg.vx, msg.vy), now
            self.vel_d = msg.vz
            self.max_cmd_speed = max(self.max_cmd_speed, math.hypot(msg.vx, msg.vy))
            if not msg.type_mask & 0x0400:
                self.yaw_target = msg.yaw
        elif t == "COMMAND_LONG" and msg.target_system == TAG_SYSID:
            if msg.command == CMD_UWB_CONFIG and self.uwb:      # 태그 흉내: 설정 받고 태그 이름으로 답
                which = int(round(msg.param1))
                self.uwb_cfg[which] = (msg.param2, msg.param3, msg.param4)
                self.tag_mav.send(self.tag_mav.command_ack_encode(CMD_UWB_CONFIG, ACCEPTED, 0, which, 250, 190))
                out = self._sink.take()
                asyncio.get_running_loop().call_later(self.delay, self._deliver, out)
        elif t == "COMMAND_LONG":
            cmd = msg.command
            if cmd == mavlink2.MAV_CMD_DO_SET_MODE:
                mode = int(msg.param2)
                ok = mode in (MODE_LAND,) or (mode == MODE_GUIDED and self.origin)
                if ok:
                    self.mode = mode
                    if mode != MODE_GUIDED:
                        self.climb_to = None
                self._ack(cmd, ok)
            elif cmd == mavlink2.MAV_CMD_COMPONENT_ARM_DISARM:
                if msg.param1 == 1:
                    if self.armed:                   # ArduPilot: 이미 시동이면 ACCEPTED (답이 사라져 다시 보낸 것)
                        self._ack(cmd, True)
                        return
                    ok = self.mode == MODE_GUIDED
                    if ok:
                        self.armed = True
                        self.yaw_target = None
                        # 지난 비행의 높이 목표·속도 명령을 남기지 않음 (이륙 명령 전 바닥에서 기다리는 동안 뜨지 않게)
                        self.alt_hold, self.climb_to = None, None
                        self.vel_target, self.vel_t, self.vel_d = (0.0, 0.0), 0.0, 0.0
                        self.on_ground_armed = True
                    self._ack(cmd, ok)
                else:
                    self.armed = False
                    self._ack(cmd, True)
            elif cmd == mavlink2.MAV_CMD_NAV_TAKEOFF:
                ok = self.armed and self.mode == MODE_GUIDED and self.d > -0.1
                if ok:
                    self.climb_to, self.alt_hold = msg.param7, None
                    self.on_ground_armed = False
                self._ack(cmd, ok)
            else:
                self._ack(cmd, True)

    async def close(self) -> None:
        self._closing = True
        self.connected = False


# --------------------------------------------------------------------------
# 가짜 FC + 실제 태그 펌웨어 코드 (--sim --sim-tag-dll, 시험용)
# --------------------------------------------------------------------------
_TAG_DLL: dict = {"lib": None, "path": None, "owner": None}


_TAG_SRC = {"dir": TAG_SRC_DIR, "out": BUILD_DIR}   # --tag-src 로 바꿈 (v3.7 시험 등)


def build_tag_dll(src_dir: Optional[Path] = None, out_dir: Optional[Path] = None) -> Path:
    """태그 펌웨어의 보드와 상관없는 부분(fcl.c, upos.c, ufuse.c + 시험용 fcl_test_shim.c, v3.7 부터 ttderg.c)을
    PC 용 DLL 로 만든다. 컴파일 옵션은 tag/test_fcl.py 와 같다 (zig cc). out_dir/fcl_tag.dll 이 소스·헤더보다 새것이면 그대로 쓴다."""
    src_dir = Path(src_dir or _TAG_SRC["dir"])
    out_dir = Path(out_dir or _TAG_SRC["out"])
    srcs = [src_dir / n for n in TAG_DLL_SOURCES]
    missing = [str(p) for p in srcs if not p.exists()]
    if missing:
        raise RuntimeError("태그 소스가 없음: " + ", ".join(missing))
    if (src_dir / "ttderg.c").exists():          # 태그 v3.7: TT-D-ERG
        srcs.append(src_dir / "ttderg.c")
    deps = srcs + [src_dir / n for n in TAG_DLL_HEADERS + ("ttderg.h", "ttderg_impl.inc") if (src_dir / n).exists()]
    out = out_dir / "fcl_tag.dll"
    if out.exists() and out.stat().st_mtime >= max(p.stat().st_mtime for p in deps):
        return out
    out_dir.mkdir(parents=True, exist_ok=True)
    tmp = out_dir / f"fcl_tag_new_{os.getpid()}.dll"
    cmd = [sys.executable, "-m", "ziglang", "cc", "-O2", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fPIC", "-shared",
           f"-I{src_dir}", "-o", str(tmp)] + [str(p) for p in srcs]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=300)
    except (OSError, subprocess.TimeoutExpired) as e:
        raise RuntimeError(f"태그 DLL 을 못 만듦 ({e!r}) — 이 파이썬에 ziglang 이 있어야 함 (pip install ziglang)")
    if r.returncode != 0:
        raise RuntimeError("태그 DLL 컴파일 실패:\n" + (r.stdout + r.stderr)[-3000:])
    try:
        tmp.with_suffix(".pdb").unlink()
    except OSError:
        pass
    try:
        os.replace(tmp, out)
    except OSError:          # 다른 프로그램이 예전 fcl_tag.dll 을 쓰는 중 (윈도는 쓰는 중인 DLL 을 못 바꿈) -> 새 이름 그대로
        return tmp
    return out


def load_tag_dll():
    """한 프로그램에 하나만 (펌웨어 상태가 전역 변수). 새 SimTagLink 가 shim_init 으로 처음부터 다시 시작한다"""
    if _TAG_DLL["lib"] is None:
        path = build_tag_dll()
        lib = ctypes.CDLL(str(path))
        lib.fcl_uwb_ranges.argtypes = [ctypes.c_uint32, ctypes.POINTER(ctypes.c_int32), ctypes.c_uint8, ctypes.c_uint32]
        lib.fcl_uwb_ranges.restype = None
        for fn in (lib.shim_take_fc, lib.shim_take_ble, lib.fcl_take_line):
            fn.restype = ctypes.c_uint
        _TAG_DLL.update(lib=lib, path=path)
    return _TAG_DLL["lib"]


class SimTagLink(SimLink):
    """가짜 FC (SimLink 의 움직임 그대로) 사이에 실제 태그 펌웨어 코드(DLL)를 끼운다:
         노트북 --write--> fcl_from_ble --[태그]--to_fc--> 가짜 FC --(FC 가 내는 것)--> fcl_from_fc --[태그]--to_ble--> 노트북
    노트북 쪽으로는 delay_s 뒤에 (보낸 차례 그대로). 태그가 FC 에 보내는 것(sysid 251)도 FC 명령처럼 받는다:
    SET_POSITION_TARGET_LOCAL_NED (frame 1, 기수), COMMAND_LONG DO_SET_MODE LAND, SET_MESSAGE_INTERVAL.
    시간: 2 ms 걸음으로 실제 시간을 따라간다. 걸음마다 fcl_tick, 20 ms 마다 FC 위치(50 Hz, 태그가 노트북으로는 줄여 넘김)와
    shim_control(대본 없음), 120 ms 마다 fcl_uwb_ranges (room_truth + 안테나 높이에서 앵커까지 거리 + 잡음).
    앵커 좌표: 노트북이 태그에 보낸 것 (아직 없으면 anchors, 그것도 없으면 CSV/ANCHORS_1128). mirror_y 면 실제 앵커가 좌우 뒤집힘.
    mute_hello: 노트북의 op 0(인사)을 태그에 넘기지 않음 (v3.3 태그처럼 답이 없음).
    drop_p: 태그 → 노트북 MAVLink 메시지를 하나씩 이 확률로 버림 (COMMAND_ACK, TGOTO 도. 11-29 실제 BLE: 답 46 %, 나머지 16~40 %).
    neighbors: [(x, y), ...] 지도의 그 자리에 떠 있는 가짜 이웃 태그 (번호 1, 2, ... 내 번호는 건너뜀).
      태그 v3.6 처럼 DEBUG_FLOAT_ARRAY "NBR" 를 돌아가며 모두 합쳐 약 2 개/s 보낸다 (nbr_on = False 면 멈춤)."""

    STEP_MS = 2
    BUF = 65536

    def __init__(self, console, *args, anchors: Optional[dict] = None, tag_id: int = 0, mute_hello: bool = False,
                 range_noise_m: Optional[float] = None, drop_p: float = 0.0, neighbors=(), seed: Optional[int] = None,
                 lib=None, **kw):
        """lib: 이 링크만 쓰는 태그 DLL (n6_swarm: 기체마다 다른 이름으로 복사해 부른 것, 자기 전역 변수).
        None 이면 한 프로그램에 하나 (load_tag_dll, 마지막에 만든 링크만 씀)"""
        super().__init__(console, *args, **kw)
        self.drop_p = max(0.0, min(0.95, float(drop_p)))
        self._rng = random.Random(seed)
        self._at_laptop = mavlink2.MAVLink(None, srcSystem=TAG_SYSID, srcComponent=TAG_COMPID)
        self._at_laptop.robust_parsing = True
        self.dropped: "collections.Counter" = collections.Counter()    # 버린 것: 메시지 종류 (DEBUG_FLOAT_ARRAY 는 이름)
        self.passed: "collections.Counter" = collections.Counter()
        ids = [i for i in range(6) if i != tag_id]
        self.neighbors = [(ids[k % len(ids)], float(x), float(y)) for k, (x, y) in enumerate(list(neighbors)[:5])]
        self.nbr_on = True
        self._nbr_k = 0
        self.tag_id = tag_id
        self.uwb_valid = 7               # 거리가 오는 앵커 비트 (1 = A1, 2 = A2, 4 = A3). 시험: 5 = A2 안 옴 (11-29 처음 100 s)
        self._own_lib = lib is not None
        self.lib = lib if self._own_lib else load_tag_dll()
        self.dll_path = Path(lib._name) if self._own_lib else _TAG_DLL["path"]
        self.lib.shim_init(tag_id, 20000)
        if not self._own_lib:
            _TAG_DLL["owner"] = self
        if anchors is None:
            try:
                anchors = load_anchors(DEFAULT_ANCHORS)
            except (OSError, ValueError):
                anchors = dict(ANCHORS_1128)
        self.anchors_true = dict(anchors)
        self.mute_hello = mute_hello
        self.range_noise = self.uwb_noise if range_noise_m is None else range_noise_m
        self._buf = ctypes.create_string_buffer(self.BUF)
        self._at_fc = mavlink2.MAVLink(None, srcSystem=FC_SYSID, srcComponent=FC_COMPID)
        self._at_fc.robust_parsing = True
        self._to_laptop: "collections.deque" = collections.deque()   # (보낼 때, 바이트)
        self._k = 0
        self._t_run: Optional[float] = None
        self._ms_base = 0
        self._now_ms = 0
        self._sim_now = time.monotonic()
        self._cur_src: Optional[Tuple[int, int]] = None
        # 시험용 기록
        self.cmd_src: "collections.Counter" = collections.Counter()   # SET_POSITION_TARGET 를 보낸 쪽 sysid
        self.cmd_speed_src: dict = {}                                   # 보낸 쪽마다 가장 빠른 명령 m/s
        self.tag_cmd_frames: set = set()
        self.tag_cmd_yaws: set = set()
        self.tag_cmd_during_takeoff = 0
        self.mode_cmds: List[Tuple[int, int, float, Tuple[float, float]]] = []   # (보낸 쪽, 모드, 높이, 그때 실제 자리)
        self.interval_reqs: List[Tuple[int, int, float]] = []                  # (보낸 쪽, 메시지 ID, µs)
        self.tg_ops: List[int] = []                                             # 노트북이 태그에 보낸 op (31011)
        self.tg_op_log: List[Tuple[int, float, float, int, int]] = []   # (op, 보낸 때, 그때 실제 높이, param7, confirmation)
        self.tg_op_params: List[Tuple[int, float, float, float, float]] = []   # (op, param2~5) 보낸 차례대로
        self.first_tag_cmd_h: Optional[float] = None                            # 태그의 첫 속도 명령 때 실제 높이 (시동 중)
        self.tag_events: List[str] = []                                         # 태그의 E 줄
        self.tag_lines: "collections.Counter" = collections.Counter()           # 줄 종류마다 수 (C, E, G, Q)
        self.to_laptop_bytes = 0
        self.bad_at_fc = 0

    def _ms(self) -> int:
        return self._now_ms

    def _owner(self) -> bool:
        return (self._own_lib or _TAG_DLL["owner"] is self) and not self._closing

    async def run(self) -> None:
        await asyncio.sleep(0.5)
        self._t_run = time.monotonic()
        self._sim_now = self._t_run
        self._ms_base = int((self._t_run - self._boot) * 1000)
        self._now_ms = self._ms_base
        self.connected = True
        self.c.event(f"시뮬레이션 FC + 태그 펌웨어 DLL 에 연결됨 (BLE 없음, {self.dll_path})")
        self.on_state(True)
        while not self._closing:
            now = time.monotonic()
            self._advance_to(now)
            self._flush_laptop(now)
            await asyncio.sleep(0.004)

    def _advance_to(self, target: float) -> None:
        """실제 시간 target 까지 2 ms 걸음으로 (펌웨어에 주는 ms 는 늘 늘어나기만 함)"""
        if self._t_run is None or not self._owner():
            return
        want = int((target - self._t_run) * 1000) // self.STEP_MS
        while self._k < want and self._owner():
            self._k += 1
            self._sim_now = self._t_run + self._k * self.STEP_MS / 1000.0
            self._now_ms = self._ms_base + self._k * self.STEP_MS
            self._sub_step()

    def _sub_step(self) -> None:
        k, ms, lib = self._k, self._now_ms, self.lib
        self._step(self.STEP_MS / 1000.0, self._sim_now)
        if k % 500 == 1:                 # 1 Hz
            self._emit("hb")
            self._emit("sys")
        if k % 10 == 0:                  # 50 Hz (태그가 요청하는 값)
            self._emit("lpn")
        if k % 50 == 0:                  # 10 Hz
            self._emit("att")
        if k % 100 == 0:                 # 5 Hz
            self._emit("rf")
        frame = ms // 20
        if k % 10 == 0:                  # 프레임마다: 대본 없음 (명령 IDLE), 기록 됨
            lib.shim_control(frame, 0, 0, 0, 255, 0, 0, 1, ms)
        if k % 60 == 0 and self.uwb:     # 내 차례 (6 프레임마다)
            self._uwb_ranges(frame)
        if k % 250 == 0 and self.neighbors and self.nbr_on:   # 가짜 이웃 (v3.6 NBR): 0.5 s 마다 하나씩 돌아가며
            self._emit_nbr()
        lib.fcl_tick(ms)
        self._pump()

    def _emit_nbr(self) -> None:
        nid, x, y = self.neighbors[self._nbr_k % len(self.neighbors)]
        self._nbr_k += 1
        data = [x, y, 0.0, 0.0, x, y, 1.0, self._rng.uniform(0.05, 0.3), float(TGS_FLY),
                float(NBRF_VALID | NBRF_FUSED | NBRF_CTRL)]
        self.tag_mav.send(self.tag_mav.debug_float_array_encode(self._now_ms * 1000, b"NBR", nid,
                                                                data + [0.0] * (58 - len(data))))
        self._to_laptop_add(self._sink.take())

    def _to_laptop_add(self, data: bytes) -> None:
        """태그가 노트북으로 보내는 바이트: drop_p 면 메시지마다 버릴지 정하고, delay 뒤에 보낼 줄에"""
        if self.drop_p > 0.0:
            keep = bytearray()
            for m in self._at_laptop.parse_buffer(data) or []:
                t = m.get_type()
                if t == "DEBUG_FLOAT_ARRAY":
                    nm = m.name.decode("ascii", "ignore") if isinstance(m.name, (bytes, bytearray)) else m.name
                    t = nm.rstrip("\x00")
                if self._rng.random() < self.drop_p:
                    self.dropped[t] += 1
                    continue
                self.passed[t] += 1
                keep += m.get_msgbuf()
            data = bytes(keep)
            if not data:
                return
        self.to_laptop_bytes += len(data)
        self._to_laptop.append((self._sim_now + self.delay, data))

    def _pump(self) -> None:
        """태그가 낸 것을 꺼낸다: FC 쪽은 가짜 FC 가 바로 받고, 노트북 쪽은 delay 뒤에 보낼 줄에, 기록 줄은 모아 둠"""
        lib, buf = self.lib, self._buf
        for _ in range(50):
            n_fc = lib.shim_take_fc(buf, self.BUF)
            if n_fc:
                for msg in self._at_fc.parse_buffer(ctypes.string_at(buf, n_fc)) or []:
                    self._fc_in(msg)
            n_ble = lib.shim_take_ble(buf, self.BUF)
            if n_ble:
                self._to_laptop_add(ctypes.string_at(buf, n_ble))
            if not n_fc and not n_ble:
                break
        while True:
            n = lib.fcl_take_line(buf, 256)
            if not n:
                break
            line = ctypes.string_at(buf, n).decode("ascii", "replace").strip()
            self.tag_lines[line[:1]] += 1
            if line.startswith("E,"):
                self.tag_events.append(line)

    def _flush_laptop(self, now: float) -> None:
        q = self._to_laptop
        while q and q[0][0] <= now:
            self._deliver(q.popleft()[1])

    def tag_event_names(self) -> List[str]:
        return [ln.split(",")[2] for ln in self.tag_events if ln.count(",") >= 2]

    # ---------------- FC 쪽 ----------------
    def _out(self, msg) -> None:
        """가짜 FC 가 내는 메시지: 태그의 UART7 로 (태그가 노트북에 넘길지 정한다)"""
        self.mav.send(msg)
        data = self._sink.take()
        if self._owner():
            self.lib.fcl_from_fc(data, len(data), self._now_ms)

    def _ack(self, cmd: int, ok: bool = True) -> None:
        ts, tc = self._cur_src if self._cur_src is not None else (250, 190)   # 보낸 쪽에 답 (태그가 보낸 것은 태그에)
        self._out(self.mav.command_ack_encode(cmd, ACCEPTED if ok else mavlink2.MAV_RESULT_DENIED, 0, 0, ts, tc))

    def _fc_in(self, msg) -> None:
        """태그가 FC 로 보낸 메시지 하나 (노트북 것을 넘긴 것 + 태그 자기 명령)"""
        t = msg.get_type()
        if t == "BAD_DATA":
            self.bad_at_fc += 1
            return
        src = msg.get_srcSystem()
        if t == "SET_POSITION_TARGET_LOCAL_NED":
            self.cmd_src[src] += 1
            if self.armed and self.mode == MODE_GUIDED:
                sp = math.hypot(msg.vx, msg.vy)
                self.cmd_speed_src[src] = max(self.cmd_speed_src.get(src, 0.0), sp)
            if src == TAG_SYSID:
                self.tag_cmd_frames.add(msg.coordinate_frame)
                self.tag_cmd_yaws.add(round(msg.yaw, 4))
                if self.climb_to is not None:
                    self.tag_cmd_during_takeoff += 1
                if self.first_tag_cmd_h is None and self.armed and self.mode == MODE_GUIDED:
                    self.first_tag_cmd_h = -self.d
        elif t == "COMMAND_LONG":
            if msg.command == mavlink2.MAV_CMD_DO_SET_MODE:
                self.mode_cmds.append((src, int(msg.param2), round(-self.d, 3), self.room_truth()))
            elif msg.command == mavlink2.MAV_CMD_SET_MESSAGE_INTERVAL:
                self.interval_reqs.append((src, int(msg.param1), float(msg.param2)))
        self._cur_src = (src, msg.get_srcComponent())
        try:
            self._from_gcs(msg)
        finally:
            self._cur_src = None

    def _uwb_ranges(self, frame: int) -> None:
        """내 차례의 거리: 실제 안테나 자리 (room_truth, 높이 = 거리 센서 값 + 안테나 높이) 에서 앵커 셋까지 + 잡음.
        outlier_p 의 확률로 거리 하나가 0.5~1.5 m 길게 (가려진 길) -> 태그가 버려야 한다"""
        cfg = self.uwb_cfg
        anchors = {k: cfg[k] for k in (1, 2, 3)} if all(k in cfg for k in (1, 2, 3)) else self.anchors_true
        off, bias = (cfg[0][0], cfg[0][1]) if 0 in cfg else (0.045, 0.0)
        x, y = self.room_truth()
        h = -self.d + 0.02 + off                 # 가짜 거리 센서 = 높이 + 0.02
        rs = []
        for k in (1, 2, 3):
            ax, ay, az = anchors[k]
            if self.mirror_y:
                ay = -ay
            rs.append(math.sqrt((x - ax) ** 2 + (y - ay) ** 2 + (h - az) ** 2) - bias + random.gauss(0, self.range_noise))
        if random.random() < self.outlier_p:
            rs[random.randrange(3)] += random.uniform(0.5, 1.5)
            self.uwb_outliers += 1
        mm = (ctypes.c_int32 * 3)(*[int(round(1000 * r)) if self.uwb_valid & (1 << i) else 0 for i, r in enumerate(rs)])
        self.lib.fcl_uwb_ranges(frame, mm, self.uwb_valid, self._now_ms)
        self.uwb_sent += 1

    # ---------------- 노트북 쪽 ----------------
    async def write(self, data: bytes) -> bool:
        if not self.connected or not self._owner():
            return False
        self._advance_to(time.monotonic())      # 태그 시간을 지금까지 (명령이 과거 시각으로 들어가지 않게)
        msgs = self.rx.parse_buffer(data) or []
        keep, dropped = [], False
        for m in msgs:
            if m.get_type() == "COMMAND_LONG" and m.target_system == TAG_SYSID:
                if m.command == CMD_UWB_CONFIG:
                    self.uwb_cfg[int(round(m.param1))] = (m.param2, m.param3, m.param4)
                elif m.command == CMD_TGOTO:
                    op = int(round(m.param1))
                    self.tg_ops.append(op)
                    self.tg_op_log.append((op, time.monotonic(), round(-self.d, 3), int(round(m.param7)),
                                           int(m.confirmation)))
                    self.tg_op_params.append((op, float(m.param2), float(m.param3), float(m.param4), float(m.param5)))
                    if self.mute_hello and op == TG_HELLO:
                        dropped = True
                        continue
            keep.append(m)
        if not dropped:
            self.lib.fcl_from_ble(data, len(data), self._now_ms)
        else:
            for m in keep:
                if m.get_type() != "BAD_DATA":
                    b = bytes(m.get_msgbuf())
                    self.lib.fcl_from_ble(b, len(b), self._now_ms)
        self._pump()
        return True

    async def close(self) -> None:
        await super().close()
        if _TAG_DLL["owner"] is self:
            _TAG_DLL["owner"] = None


# --------------------------------------------------------------------------
# 화면 (메인 스레드)
# --------------------------------------------------------------------------
BG = "#f4f5f7"
GRID = "#d9dde3"
AXIS = "#9aa3ad"
ROOM = "#4a4f57"
CLICK = "#6aa5a0"
TRAIL = "#4a90d9"
DRONE = "#1f5fbf"
STALE = "#9aa0a6"
TARGET = "#d0392b"
DONE = "#2e9e4f"
NBR_COLORS = ("#8e44ad", "#e67e22", "#16a085", "#b0306a", "#7d6608", "#34495e")   # 이웃 태그 번호 0~5


def fade_color(hex_color: str, k: float = 0.6) -> str:
    """색을 바탕색(흰색) 쪽으로 k 만큼 옅게 (오래된 이웃 표시)"""
    r, g, b = (int(hex_color[i:i + 2], 16) for i in (1, 3, 5))
    r, g, b = (int(round(v + (255 - v) * k)) for v in (r, g, b))
    return f"#{r:02x}{g:02x}{b:02x}"


def work_area_height(root) -> int:
    """작업 표시줄을 뺀 화면 높이 (윈도). 다른 OS 면 화면 높이 - 60"""
    try:
        import ctypes
        import ctypes.wintypes
        r = ctypes.wintypes.RECT()
        if ctypes.windll.user32.SystemParametersInfoW(0x0030, 0, ctypes.byref(r), 0):   # SPI_GETWORKAREA
            return r.bottom - r.top
    except Exception:
        pass
    return root.winfo_screenheight() - 60


class App:
    def __init__(self, root, ctl: N6Goto, loop: asyncio.AbstractEventLoop, args: argparse.Namespace,
                 console: GuiConsole):
        import tkinter as tk
        from tkinter import messagebox
        self.tk, self.mb = tk, messagebox
        self.root, self.ctl, self.loop, self.a, self.con = root, ctl, loop, args, console
        self.closing = False
        self.cursor: Optional[Tuple[float, float]] = None
        self.demo_step = 0
        root.title(f"n6_goto - {args.name}" + (" [SIM] 시뮬레이션" if args.sim else ""))
        root.configure(bg=BG)
        self.font = ("Malgun Gothic", 10)
        self.bold = ("Malgun Gothic", 11, "bold")
        self.mono = ("Consolas", 10)

        self.fmin, self.fmax, self.rmin, self.rmax = ctl.bounds
        W, H = self.rmax - self.rmin, self.fmax - self.fmin
        self.ppm = max(60, min(120, int((work_area_height(root) - 180) / (H + 1.0))))
        self.pad = 50
        cw = int(round(W * self.ppm)) + 2 * self.pad
        ch = int(round(H * self.ppm)) + 2 * self.pad
        self.cv = tk.Canvas(root, width=cw, height=ch, bg=BG, highlightthickness=0, cursor="crosshair")
        self.cv.grid(row=0, column=0, sticky="n", padx=(8, 4), pady=8)
        side = tk.Frame(root, bg=BG)
        side.grid(row=0, column=1, sticky="nsew", padx=(4, 8), pady=8)
        root.columnconfigure(1, weight=1)
        root.rowconfigure(0, weight=1)

        box = tk.LabelFrame(side, text=" 상태 ", font=self.font, bg=BG)
        box.pack(fill="x")
        self.vars = {}
        rows = [("ble", "BLE"), ("fc", "FC"), ("alt", "높이 / 배터리"), ("pos", "위치"),
                ("tgt", "목표"), ("spd", "속도 명령/실제"), ("yaw", "기수 (원점 대비)"), ("uwb", "UWB"),
                ("phase", "단계")]
        for i, (k, name) in enumerate(rows):
            tk.Label(box, text=name, font=self.font, bg=BG, anchor="w").grid(row=i, column=0, sticky="w", padx=6)
            v = tk.StringVar(value="-")
            self.vars[k] = v
            tk.Label(box, textvariable=v, font=self.mono, bg=BG, anchor="w", width=38).grid(
                row=i, column=1, sticky="w", padx=4)

        ctrl = tk.LabelFrame(side, text=" 설정 ", font=self.font, bg=BG)
        ctrl.pack(fill="x", pady=(8, 0))
        tk.Label(ctrl, text="이륙 높이 (m)", font=self.font, bg=BG).grid(row=0, column=0, sticky="w", padx=6)
        self.alt_var = tk.DoubleVar(value=args.alt)
        tk.Scale(ctrl, variable=self.alt_var, from_=0.3, to=1.5, resolution=0.1, orient="horizontal",
                 length=230, takefocus=0, bg=BG, highlightthickness=0, font=self.font).grid(row=0, column=1)
        tk.Label(ctrl, text="최고 속도 (m/s)", font=self.font, bg=BG).grid(row=1, column=0, sticky="w", padx=6)
        self.spd_var = tk.DoubleVar(value=ctl.speed)
        tk.Scale(ctrl, variable=self.spd_var, from_=0.1, to=SPEED_MAX, resolution=0.1, orient="horizontal",
                 length=230, takefocus=0, bg=BG, highlightthickness=0, font=self.font,
                 command=lambda _v: self.post(self.ctl.set_speed, float(self.spd_var.get()))).grid(row=1, column=1)
        self.cap_var = tk.StringVar(value="")
        tk.Label(ctrl, textvariable=self.cap_var, font=self.font, bg=BG, fg="#a05a00", anchor="w",
                 justify="left", wraplength=380).grid(row=2, column=0, columnspan=2, sticky="w", padx=6)
        self.uwb_var = tk.BooleanVar(value=True)
        tk.Checkbutton(ctrl, text="UWB 보정 (끄면 FC 위치만으로 유지 — 밀림 비교용)", variable=self.uwb_var,
                       font=self.font, bg=BG, takefocus=0, state="normal" if ctl.fusion else "disabled",
                       command=lambda: self.post(self.ctl.set_uwb_use, bool(self.uwb_var.get()))).grid(
            row=3, column=0, columnspan=2, sticky="w", padx=6)
        self.ttd_var = tk.BooleanVar(value=bool(args.ttd))
        tk.Checkbutton(ctrl, text="TT-D-ERG 로 피하기 (태그 v3.7) — 지도 오른쪽 클릭 = 가상 장애물, Shift+오른쪽 = 모두 지움",
                       variable=self.ttd_var, font=self.font, bg=BG, takefocus=0, wraplength=380, justify="left",
                       command=lambda: self.post(self.ctl.set_ttd, bool(self.ttd_var.get()))).grid(
            row=4, column=0, columnspan=2, sticky="w", padx=6)

        btns = tk.Frame(side, bg=BG)
        btns.pack(fill="x", pady=(8, 0))

        def button(text, cmd, r, c, color, span=1):
            b = tk.Button(btns, text=text, command=cmd, font=self.bold, bg=color, fg="white",
                          activebackground=color, takefocus=0, relief="flat", height=1)
            b.grid(row=r, column=c, columnspan=span, sticky="ew", padx=3, pady=2)
            return b

        btns.columnconfigure(0, weight=1)
        btns.columnconfigure(1, weight=1)
        self.b_takeoff = button("이륙 (경고음 → 시동)", self.on_takeoff, 0, 0, "#2e7d4f")
        button("착륙 (제자리 내려옴)", lambda: self.post(self.ctl.land), 0, 1, "#c77700")
        button("그 자리 멈춤 (Esc)", self.on_hold, 1, 0, "#4b6584")
        button("원점으로", lambda: self.post(self.ctl.set_target, 0.0, 0.0), 1, 1, "#4b6584")
        button("킬: 그 자리 LAND (스페이스)", self.on_kill, 2, 0, "#b23b3b", span=2)
        button("비상 정지: 1초 안에 두 번 (모터 끔 — 공중이면 추락)", lambda: self.post(self.ctl.estop_press),
               3, 0, "#6d1f1f", span=2)
        button("원점 다시 잡기", lambda: self.post(self.ctl.reset_home), 4, 0, "#7a7f87")
        button("UWB 다시 맞춤", lambda: self.post(self.ctl.uwb_realign), 4, 1, "#7a7f87")

        logbox = tk.LabelFrame(side, text=" 기록 ", font=self.font, bg=BG)
        logbox.pack(fill="both", expand=True, pady=(8, 0))
        self.log = tk.Text(logbox, height=5, width=56, wrap="word", font=("Malgun Gothic", 9), state="disabled",
                           takefocus=0, bg="white", relief="flat")
        sb = tk.Scrollbar(logbox, command=self.log.yview, takefocus=0)
        self.log.configure(yscrollcommand=sb.set)
        self.log.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")

        self.draw_static()
        self.cv.bind("<Button-1>", self.on_click)
        self.cv.bind("<Button-3>", self.on_right_click)
        self.cv.bind("<Shift-Button-3>", lambda _e: self.post(self.ctl.clear_obstacles))
        self.cv.bind("<Motion>", self.on_motion)
        self.cv.bind("<Leave>", lambda _e: setattr(self, "cursor", None))
        root.bind_all("<space>", self.on_kill)
        root.bind_all("<Escape>", self.on_hold)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.geometry("+0+0")
        root.after(100, self.tick)

    # ---------------- 좌표 ----------------
    def w2s(self, f: float, r: float) -> Tuple[float, float]:
        return self.pad + (r - self.rmin) * self.ppm, self.pad + (self.fmax - f) * self.ppm

    def s2w(self, x: float, y: float) -> Tuple[float, float]:
        return self.fmax - (y - self.pad) / self.ppm, self.rmin + (x - self.pad) / self.ppm

    def post(self, fn, *args) -> None:
        self.loop.call_soon_threadsafe(fn, *args)

    # ---------------- 그리기 ----------------
    def draw_static(self) -> None:
        cv = self.cv
        x0, y0 = self.w2s(self.fmax, self.rmin)
        x1, y1 = self.w2s(self.fmin, self.rmax)
        cv.create_rectangle(x0, y0, x1, y1, fill="white", outline="")
        for r in range(math.ceil(self.rmin - 1e-9), math.floor(self.rmax + 1e-9) + 1):
            x, _ = self.w2s(0, r)
            cv.create_line(x, y0, x, y1, fill=AXIS if r == 0 else GRID, width=2 if r == 0 else 1)
            cv.create_text(x, y1 + 14, text=f"{r:+d}" if r else "0", font=self.font, fill="#555")
        for f in range(math.ceil(self.fmin - 1e-9), math.floor(self.fmax + 1e-9) + 1):
            _, y = self.w2s(f, 0)
            cv.create_line(x0, y, x1, y, fill=AXIS if f == 0 else GRID, width=2 if f == 0 else 1)
            cv.create_text(x0 - 16, y, text=f"{f:+d}" if f else "0", font=self.font, fill="#555")
        m = self.ctl.margin
        mx0, my0 = self.w2s(self.fmax - m, self.rmin + m)
        mx1, my1 = self.w2s(self.fmin + m, self.rmax - m)
        cv.create_rectangle(mx0, my0, mx1, my1, outline=CLICK, dash=(5, 4))
        cv.create_rectangle(x0, y0, x1, y1, outline=ROOM, width=2)
        ox, oy = self.w2s(0, 0)
        cv.create_oval(ox - 5, oy - 5, ox + 5, oy + 5, outline=ROOM, width=2)
        cv.create_text(ox + 8, oy + 10, text="시작 (0,0)", anchor="nw", font=self.font, fill="#555")
        cv.create_text(x0, y0 - 28, anchor="nw", font=self.bold, fill=ROOM,
                       text=f"↑ 앞 = +x     → 오른쪽 = +y     ({self.rmax - self.rmin:g} m × {self.fmax - self.fmin:g} m, 1칸 = 1 m)")
        cv.create_text(x1, y1 + 30, anchor="ne", font=("Malgun Gothic", 9), fill=CLICK,
                       text=f"점선 안쪽만 찍힘 (벽에서 {m:g} m)")

    def draw_neighbors(self, now: float) -> None:
        """이웃 태그 (NBR): 번호마다 다른 색 원 + 번호, 목표가 다르면 점선. 3 s 넘게 묵으면 옅게 + 점선 원, 10 s 면 안 그림"""
        cv = self.cv
        rad = DRONE_R * self.ppm
        for nid, x, y, tx, ty, faded, label in self.ctl.neighbor_view(now):
            col = NBR_COLORS[nid % len(NBR_COLORS)]
            if faded:
                col = fade_color(col)
            tags = ("dyn", "nbr", f"nbr{nid}")
            sx, sy = self.w2s(x, y)
            if not faded and math.hypot(tx - x, ty - y) > 0.05:
                ex, ey = self.w2s(tx, ty)
                cv.create_line(sx, sy, ex, ey, fill=col, dash=(2, 4), tags=tags)
            cv.create_oval(sx - rad, sy - rad, sx + rad, sy + rad, outline=col, width=2,
                           dash=(4, 3) if faded else None, tags=tags)
            cv.create_text(sx + rad + 3, sy - rad, anchor="sw", text=label, fill=col,
                           font=("Malgun Gothic", 8, "bold"), tags=tags)

    def draw_ttd(self) -> None:
        """가상 장애물 (빨간 원 = 장애물, 점선 = 드론 중심이 못 들어가는 곳 R_o + R_a) 와 TT-D-ERG 기준점 (보라 +)"""
        cv, ctl = self.cv, self.ctl
        for x, y, r in list(ctl.obstacles):
            sx, sy = self.w2s(x, y)
            rr = r * self.ppm
            cv.create_oval(sx - rr, sy - rr, sx + rr, sy + rr, outline="#c0392b", fill="#f5b7b1", width=2, tags="dyn")
            rr2 = (r + TTD_R_A) * self.ppm
            cv.create_oval(sx - rr2, sy - rr2, sx + rr2, sy + rr2, outline="#c0392b", dash=(4, 4), tags="dyn")
        st = ctl.ttd_view(time.monotonic())          # "TTD" 는 1 Hz (빠지기도 함): TTD_FRESH_S 안의 것
        if st is not None and st.state in (1, 2, 3):
            px, py = self.w2s(*st.pv)
            s = 7
            cv.create_line(px - s, py, px + s, py, fill="#8e44ad", width=2, tags="dyn")
            cv.create_line(px, py - s, px, py + s, fill="#8e44ad", width=2, tags="dyn")

    def draw_dynamic(self) -> None:
        cv, ctl = self.cv, self.ctl
        cv.delete("dyn")
        try:
            trail = tuple(ctl.trail)
        except RuntimeError:
            trail = ()
        if len(trail) >= 2:
            pts = [c for p in trail for c in self.w2s(*p)]
            cv.create_line(*pts, fill=TRAIL, width=2, tags="dyn")
        if ctl.fusion is not None or ctl.tag_mode:   # UWB 점: 받아들인 것 초록, 버린 것 빨강 (태그 제어: 태그가 정상이라 한 것)
            try:
                recent = tuple(ctl.uwb_recent if ctl.tag_mode else ctl.fusion.recent)
            except RuntimeError:
                recent = ()
            for ux, uy, ok in recent:
                x, y = self.w2s(ux, uy)
                cv.create_oval(x - 2, y - 2, x + 2, y + 2, outline="", fill=DONE if ok else TARGET, tags="dyn")
        self.draw_neighbors(time.monotonic())
        self.draw_ttd()
        g = ctl.gui_state()
        ground = ctl.uwb_ground_fix() if ctl.home is None else None
        if ground is not None:                     # 시동 전: UWB 로 본 지금 자리 (기체 앞 = 지도 위로 놓았다고 보고)
            g = (ground[0], ground[1], 0.0, 0.0, 0.0)
        if ctl.flying and g is not None:
            tf, tr = ctl.target
            col = DONE if ctl.arrived else TARGET
            tx, ty = self.w2s(tf, tr)
            dx, dy = self.w2s(g[0], g[1])
            if not ctl.arrived:
                cv.create_line(dx, dy, tx, ty, fill=TARGET, dash=(4, 3), tags="dyn")
            s = 9
            cv.create_line(tx - s, ty - s, tx + s, ty + s, fill=col, width=3, tags="dyn")
            cv.create_line(tx - s, ty + s, tx + s, ty - s, fill=col, width=3, tags="dyn")
        if g is not None:
            f, r, _vf, _vr, dyaw = g
            stale = ctl.view_age() > 2.0 * ctl.view_late_s()
            col = STALE if stale else DRONE
            x, y = self.w2s(f, r)
            rad = DRONE_R * self.ppm
            cv.create_oval(x - rad, y - rad, x + rad, y + rad, outline=col, width=3, tags="dyn")
            hx, hy = self.w2s(f + 2 * DRONE_R * math.cos(dyaw), r + 2 * DRONE_R * math.sin(dyaw))
            cv.create_line(x, y, hx, hy, fill=col, width=3, arrow="last", tags="dyn")
        if self.cursor is not None:
            f, r = self.cursor
            ok = ctl.in_room(f, r, ctl.margin)
            x, y = self.w2s(f, r)
            cv.create_text(x + 12, y - 12, anchor="sw", text=f"x {f:+.2f}  y {r:+.2f}",
                           font=self.mono, fill="#333" if ok else "#b00", tags="dyn")

    # ---------------- 주기 ----------------
    def tick(self) -> None:
        if self.closing:
            return
        try:
            self._drain_log()
            self._update_status()
            self.draw_dynamic()
            if self.a.demo:
                self._demo()
        except Exception as e:      # 화면 한 번 그리다 실패해도 다음 갱신은 꼭 한다 (안 그러면 화면이 멈춘 채로 보임)
            if not getattr(self, "_tick_error_shown", False):
                self._tick_error_shown = True
                self.post(self.con.event, f"(화면 갱신 오류, 계속함: {e!r})")
        finally:
            self.root.after(100, self.tick)

    def _drain_log(self) -> None:
        lines = []
        try:
            while True:
                lines.append(self.con.q.get_nowait())
        except queue.Empty:
            pass
        if not lines:
            return
        self.log.configure(state="normal")
        for ln in lines:
            self.log.insert("end", ln + "\n")
        n = int(self.log.index("end-1c").split(".")[0])
        if n > 600:
            self.log.delete("1.0", f"{n - 600}.0")
        self.log.configure(state="disabled")
        self.log.see("end")

    def _update_status(self) -> None:
        ctl, s, v = self.ctl, self.ctl.s, self.vars
        now = time.monotonic()
        v["ble"].set(("연결됨" if ctl.link.connected else "찾는 중 / 끊김") + f"  ({self.a.name if not self.a.sim else '시뮬레이션'})")
        if s.last_hb == 0.0:
            v["fc"].set("응답 없음")
        else:
            age = now - s.last_hb
            v["fc"].set(f"{mode_name(s.custom_mode)}  시동 {'ON' if s.armed else 'OFF'}  "
                        f"(하트비트 {age:.1f} s 전{' — 끊김!' if age > 3 else ''})")
        h = ctl.height()
        rf = s.rf_m if (s.rf_m is not None and ctl._fresh(s.rf_t)) else None
        bat = f"{s.vbat:.2f} V" if (s.vbat is not None and ctl._fresh(s.vbat_t)) else "- V"
        st = ctl.tg if ctl.tag_mode else None
        if st is not None and now - st.t < 2.0:     # 태그 제어: 높이는 태그 상태로 (FC 값은 1 Hz 로만 옴)
            v["alt"].set(f"{st.h:.2f} m (태그)" + (f" / FC {h:.2f}" if h is not None else "") + f"  /  {bat}")
        else:
            v["alt"].set((f"{h:.2f} m" if h is not None else "-") + (f" (거리센서 {rf:.2f})" if rf is not None else "")
                         + f"  /  {bat}")
        g = ctl.gui_state()
        if g is None:
            v["pos"].set("-  (위치 값 없음)")
            v["yaw"].set("-")
        else:
            age = ctl.view_age()
            v["pos"].set(f"x {g[0]:+.2f}  y {g[1]:+.2f} m"
                         + (f"  ({age:.1f} s 전 값!)" if age > ctl.view_late_s() else ""))
            v["yaw"].set(f"{math.degrees(g[4]):+.0f}°")
        if ctl.flying and g is not None:
            tf, tr = ctl.target
            d = math.hypot(tf - g[0], tr - g[1])
            v["tgt"].set(f"x {tf:+.2f}  y {tr:+.2f} m  남은 {d:.2f} m" + ("  도착" if ctl.arrived else ""))
            if ctl.tag_mode and ctl.tg is not None:    # 명령은 태그만 안다: 실제 속도와 태그의 최고 속도
                v["spd"].set(f"태그 / {math.hypot(g[2], g[3]):.2f} m/s  (한도 {ctl.tg.speed:.1f})")
            else:
                v["spd"].set(f"{math.hypot(*ctl.cmd):.2f} / {math.hypot(g[2], g[3]):.2f} m/s  (한도 {ctl.speed_now():.1f})")
        else:
            v["tgt"].set("-")
            v["spd"].set("-")
        home = f"원점 {ctl.home_when}에 잡음" if ctl.home is not None else "원점 아직 (시동 때 그 자리)"
        who = ""
        if ctl.tag_mode:
            st = ctl.tg
            who = "  [태그 제어" + (f": {TG_STATE_NAME.get(st.state, st.state)}" if st is not None else "") + "]"
            if ctl.tag_acks_lost:
                who += f" 답 빠짐 {ctl.tag_acks_lost}/{ctl.tag_cmds}"
            tt = ctl.ttd_view(now)                  # "TTD" 1 Hz: TTD_FRESH_S 안의 것
            if tt is not None and tt.state != 0:
                # 기다림(1) 동안 태그는 묶음 -1 을 보낸다: 묶음·틈은 돌 때 (2 피하며 감, 3 도착) 만
                gap = f", 가장 작은 틈 {tt.gap:.2f} m" if tt.gap < 30 else ""
                bind = (f": {TTD_BINDING_NAME.get(tt.binding, tt.binding)} 이 묶음{gap}" if tt.state in (2, 3) else "")
                who += f"  [TT-D-ERG {TTD_STATE_NAME.get(tt.state, tt.state)}{bind}]"
            elif ctl.ttd_dropped and ctl.flying:
                who += "  [TT-D-ERG 꺼짐 — 다시 체크하면 다시 켬]"
        v["phase"].set(f"{ctl._phase or '대기'}  ({home}){who}")
        v["uwb"].set(self._uwb_text(now))
        f = ctl.fusion
        if f is not None and f.tripped and self.uwb_var.get():      # 스스로 껐으면 체크도 끔
            self.uwb_var.set(False)
        if ctl.tag_tripped() and self.uwb_var.get():                # 태그가 스스로 껐을 때도
            self.uwb_var.set(False)
        if ctl.ttd_drop_ui:                 # 태그가 날면서 TT-D-ERG 를 껐음: 체크도 끔 (다시 켜면 op 13, 저절로 켜지 않음)
            ctl.ttd_drop_ui = False
            self.ttd_var.set(False)
            self.post(ctl.ttd_request_clear)
        lim = ctl.speed_limit()
        if lim < SPEED_MAX:
            why = "못 읽음" if ctl.guid_timeout is None else f"{ctl.guid_timeout:g} s"
            self.cap_var.set(f"지금 한도 {lim:.1f} m/s — FC 의 GUID_TIMEOUT 이 {why} 라서 묶음 (0.5 s 면 0.8 까지)")
        else:
            self.cap_var.set(f"지금 한도 {lim:.1f} m/s")

    def _uwb_text(self, now: float) -> str:
        ctl, f = self.ctl, self.ctl.fusion
        if ctl.tag_mode:
            return self._uwb_text_tag(now)
        if f is None:
            return "끔 (FC 위치만)"
        u = ctl.uwb_last
        if u is None or now - u[0] > 2.0:
            return "안 옴" + ("" if ctl.uwb_cfg_ok else " (태그 설정 안 됨: v3.3?)")
        if f.b is None:
            st = UWB_STATUS.get(u[3], str(u[3]))
            return f"x {u[1]:+.2f} y {u[2]:+.2f} ({st}, 잔차 {100 * u[4]:.0f} cm)"
        db = (f.b[0] - f.b0[0], f.b[1] - f.b0[1]) if f.b0 is not None else (0.0, 0.0)
        txt = (f"{f.rx_rate(now):.1f}/s 버림{f.n_rej} 보정{db[0]:+.2f},{db[1]:+.2f} "
               f"회전{math.degrees(f.delta):+.1f}°")
        if f.tripped:
            txt += " [스스로 끔]"
        elif f.frozen:
            txt += " [끔]"
        if f.mismatch(now):
            txt += " ⚠불일치"
        elif not f.healthy(now):
            txt += " (최근 없음)"
        return txt

    def _uwb_text_tag(self, now: float) -> str:
        """태그 제어: 태그 상태의 보정량(b - 처음 b), 회전, 마지막 UWB 차이, 끔/스스로 끔 + 태그가 넘긴 UWB 원본 상태"""
        ctl = self.ctl
        st, u = ctl.tg, ctl.uwb_last
        slow = ctl._tag_slow()                      # 판 3: UWBPOS 1 Hz, 바닥의 태그 상태 2 Hz (BLE 로 빠지기도 함)
        raw = ("UWB 안 옴" if u is None or now - u[0] > (3.5 if slow else 2.0)
               else f"UWB {UWB_STATUS.get(u[3], str(u[3]))}")
        if raw != "UWB 안 옴" and u[3] != 1:
            miss = [f"A{i + 1}" for i in range(3) if not int(ctl.uwb_hist[-1][2]) & (1 << i)] if ctl.uwb_hist else []
            if miss:
                raw += " (" + ",".join(miss) + " 없음)"
        if st is None or now - st.t > (3.0 if slow else 2.0):
            return "태그 상태 안 옴 · " + raw
        if not st.flags & TGF_BASE:
            return "시작 자리 전 (이륙 누르면 잡음) · " + raw
        if not st.flags & TGF_STARTED:
            return ("시작 자리 못 잡음 (FC 위치만)" if st.flags & TGF_HOME_FAIL else "시작 자리 아직") + " · " + raw
        b0 = ctl.tg_b0 if ctl.tg_b0 is not None else st.b
        txt = f"보정{st.b[0] - b0[0]:+.2f},{st.b[1] - b0[1]:+.2f} 회전{st.delta_deg:+.1f}° 차이{100 * st.innov:.0f}cm"
        if st.flags & (TGF_TRIP_REJ | TGF_TRIP_DRIFT):
            txt += " [스스로 끔: " + ("버림 많음" if st.flags & TGF_TRIP_REJ else "보정량 급변") + "]"
        elif st.flags & TGF_FROZEN:
            txt += " [끔]"
        if st.flags & TGF_POS_STALE:
            txt += " ⚠FC 위치 늦음"
        return txt + " · " + raw

    # ---------------- 입력 ----------------
    def on_click(self, ev) -> None:
        f, r = self.s2w(ev.x, ev.y)
        f, r = round(f, 2), round(r, 2)
        self.post(self.ctl.set_target, f, r)

    def on_right_click(self, ev) -> None:
        f, r = self.s2w(ev.x, ev.y)
        self.post(self.ctl.add_obstacle, round(f, 2), round(r, 2), float(self.a.obstacle_r))

    def on_motion(self, ev) -> None:
        self.cursor = self.s2w(ev.x, ev.y)

    def on_kill(self, _ev=None):
        self.post(self.ctl.kill)
        return "break"

    def on_hold(self, _ev=None):
        self.post(self.ctl.hold)
        return "break"

    def on_takeoff(self) -> None:
        why = self.ctl.blocking_preconditions()
        if why:
            self.post(self.con.event, "이륙 못 함: " + "; ".join(why))
            if any("못 읽음" in w for w in why):
                self.post(self.ctl.start_flight, float(self.alt_var.get()))   # 다시 읽기를 시작시킴
            return
        alt = float(self.alt_var.get())
        if not self.a.demo:
            ok = self.mb.askokcancel(
                "이륙",
                f"{alt:.1f} m 로 이륙합니다.\n\n"
                "삐 · 삐 · 삐 (1초 간격) 다음 긴 '피~' 와 함께 시동이 걸립니다.\n"
                "기체 앞이 지도 위쪽(+x)을 보나요? 프롭과 주변 사람을 확인했나요?\n\n"
                "언제든 스페이스 = 그 자리 착륙",
                default=self.mb.CANCEL, parent=self.root)
            if not ok:
                return
        self.post(self.ctl.start_flight, alt)

    def on_close(self) -> None:
        if self.closing:
            return
        if self.ctl.s.armed and not self.mb.askokcancel(
                "끝내기", "시동 상태입니다. LAND 를 보내고 끝낼까요?", default=self.mb.CANCEL, parent=self.root):
            return
        self.closing = True
        fut = asyncio.run_coroutine_threadsafe(self.ctl.shutdown(), self.loop)
        deadline = time.monotonic() + 7.0

        def wait_done():
            if fut.done() or time.monotonic() > deadline:
                self._drain_log()
                self.root.destroy()
            else:
                self.root.after(100, wait_done)

        wait_done()

    # ---------------- 시뮬레이션 데모 (--sim --demo) ----------------
    def _demo(self) -> None:
        ctl = self.ctl
        if self.demo_step == 0 and not ctl.flight_preconditions():
            self.demo_step = 1
            self.on_takeoff()
        elif self.demo_step in (1, 3, 5) and ctl.flying and ctl.arrived:
            pts = {1: (1.6, 1.2), 3: (-1.5, -1.3), 5: (0.0, 0.0)}
            self.post(ctl.set_target, *pts[self.demo_step])
            self.demo_step += 1
        elif self.demo_step in (2, 4, 6) and ctl.flying and not ctl.arrived:
            self.demo_step += 1


# --------------------------------------------------------------------------
def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="드론 1대: 지도에서 찍은 점으로 이동 (높이 유지). 킬 = 스페이스")
    p.add_argument("--name", default="N6-DRONE-1", help="XIAO BLE 이름 (기본 N6-DRONE-1)")
    p.add_argument("--alt", type=float, default=1.0, help="이륙 높이 m (0.3~1.5, 화면에서도 바꿈). 기본 1.0")
    p.add_argument("--speed", type=float, default=0.5, help=f"처음 최고 속도 m/s (0.1~{SPEED_MAX}, 화면에서 바꿈)")
    p.add_argument("--room", default="2.4x3",
                   help="날 수 있는 구역 '가로x세로' m. 가로 = 좌우(y), 세로 = 앞뒤(x). "
                        "기본 2.4x3 (2026-11-28: 가운데에서 좌우 1.2, 뒤 1.2, 앞 1.8 m)")
    p.add_argument("--origin", default="1.2,1.2",
                   help="(0,0) 의 위치 '구역 왼쪽 끝에서 m,구역 뒤 끝에서 m'. 기본 1.2,1.2 (앵커 좌표의 가운데 표시)")
    p.add_argument("--margin", type=float, default=0.3, help="지도 가장자리에서 이만큼 안쪽만 찍힘 (m)")
    p.add_argument("--max-time", type=float, default=300.0, help="이 시간이 지나면 스스로 착륙 s (30~900)")
    p.add_argument("--no-arm", action="store_true", help="연결·표시만 (이륙 막음)")
    p.add_argument("--no-fc-beep", action="store_true", help="FC 부저로 경고음 보내지 않음")
    p.add_argument("--scan-timeout", type=float, default=8.0)
    p.add_argument("--log-dir", default=str(HERE / "logs"))
    p.add_argument("--anchors", default=str(DEFAULT_ANCHORS), help="앵커 좌표 CSV (name,x_m,y_m,z_m). 태그에 보냄")
    p.add_argument("--no-uwb", action="store_true", help="UWB 보정을 쓰지 않음 (시작 자리 = 0,0, FC 위치만)")
    p.add_argument("--uwb-optional", action="store_true",
                   help="바닥에서 UWB 시작 자리를 못 잡아도 (0,0) 으로 보고 이륙 (기본: 이륙하지 않음)")
    p.add_argument("--antenna-offset", type=float, default=0.045,
                   help="태그 안테나가 거리 센서 값보다 높은 만큼 m = 바닥~안테나 높이 - 바닥에서의 거리 센서 값. "
                        "기본 0.045 (2026-11-28 3호기: 안테나 9.5 cm - RNGFND1_GNDCLR 5 cm)")
    p.add_argument("--range-bias", type=float, default=0.0, help="이 태그의 모든 거리에 더할 보정 m (기본 0)")
    p.add_argument("--sim", action="store_true", help="기체 없이 가짜 FC 로 화면 시험")
    p.add_argument("--sim-guid-timeout", type=float, default=3.0, help="--sim 의 GUID_TIMEOUT (기본 3 = 지금 FC 들)")
    p.add_argument("--sim-drift", default="0.015,-0.010", help="--sim: FC 위치가 밀리는 속도 '북,동' m/s")
    p.add_argument("--sim-no-uwb", action="store_true", help="--sim: 태그가 UWB 를 안 보냄 (v3.2 태그 흉내)")
    p.add_argument("--laptop-control", action="store_true",
                   help="태그(v3.4)가 점 이동 제어를 할 수 있어도 노트북이 속도 명령을 보냄 (예전 방식)")
    p.add_argument("--sim-tag-dll", action="store_true",
                   help=fr"--sim: 태그를 실제 펌웨어 코드로 흉내 ({TAG_SRC_DIR} 를 zig 로 {BUILD_DIR}\fcl_tag.dll 로 만듦)")
    p.add_argument("--sim-ble-loss", type=float, default=0.0,
                   help="--sim-tag-dll: 태그 → 노트북 메시지를 이 확률로 버림 (0~0.9. 11-29 실제: 답 46 %%, 나머지 16~40 %%)")
    p.add_argument("--ttd", action="store_true",
                   help="TT-D-ERG 로 피하기 (태그 v3.7): 이륙해 자리를 잡은 뒤 켬. 화면 체크로도 켜고 끔")
    p.add_argument("--obstacle", action="append", default=[], metavar="X,Y,R",
                   help="가상 장애물 '지도 x,y,반지름' m (여러 번 줄 수 있음, 8개까지). 화면에서 오른쪽 클릭으로 놓고 "
                        "Shift+오른쪽 클릭으로 모두 지움. x 가 음수면 --obstacle=-0.3,0,0.3 처럼 =")
    p.add_argument("--obstacle-r", type=float, default=0.3, help="오른쪽 클릭으로 놓는 장애물의 반지름 m (기본 0.3)")
    p.add_argument("--ttd-neighbors", type=int, default=0,
                   help="TT-D-ERG 를 켤 때 관을 받아야 할 이웃 기체 수 (1대면 0, 2대면 1, 3대면 2)")
    p.add_argument("--tag-src", default=str(TAG_SRC_DIR),
                   help="--sim-tag-dll 이 쓰는 태그 펌웨어 소스 폴더 (기본 지금 판. --ttd/--obstacle 이면 TT-D-ERG 가 있는 "
                        "v3.7: C:\\n6\\tagv3_stage39\\tag)")
    p.add_argument("--sim-neighbor", action="append", default=[], metavar="X,Y",
                   help="--sim-tag-dll: 지도의 그 자리에 떠 있는 가짜 이웃 태그 (NBR 메시지, 여러 번 줄 수 있음). "
                        "x 가 음수면 --sim-neighbor=-1.2,1 처럼 = 로")
    p.add_argument("--demo", action="store_true", help=argparse.SUPPRESS)
    a = p.parse_args(argv)
    a.anchor_coords, a.anchor_note = None, ""
    if not a.no_uwb:
        try:
            a.anchor_coords = load_anchors(Path(a.anchors))
        except (OSError, ValueError) as e:
            a.anchor_note = f"앵커 좌표를 못 읽어 UWB 끔: {e}"
    if not -0.2 <= a.antenna_offset <= 1.0:
        p.error("--antenna-offset 는 -0.2 ~ 1.0 m")
    if not -0.5 <= a.range_bias <= 0.5:
        p.error("--range-bias 는 -0.5 ~ 0.5 m")
    try:
        a.sim_drift_v = tuple(float(v) for v in a.sim_drift.split(","))
        assert len(a.sim_drift_v) == 2
    except (ValueError, AssertionError):
        p.error("--sim-drift 는 '0.015,-0.01' 처럼")
    try:
        W, H = (float(v) for v in a.room.lower().split("x"))
    except ValueError:
        p.error("--room 은 '4x5' 처럼")
    if not (1.0 <= W <= 20.0 and 1.0 <= H <= 20.0):
        p.error("--room 은 1~20 m")
    if a.origin is None:
        ox, oy = W / 2.0, H / 2.0
    else:
        try:
            ox, oy = (float(v) for v in a.origin.split(","))
        except ValueError:
            p.error("--origin 은 '2,2.5' 처럼 (왼쪽 벽에서, 뒤쪽 벽에서 m)")
    if not (a.margin <= ox <= W - a.margin and a.margin <= oy <= H - a.margin):
        p.error("--origin 이 지도 가장자리 margin 안쪽이 아님")
    if not 0.3 <= a.alt <= 1.5:
        p.error("--alt 는 0.3 ~ 1.5 m")
    if not 0.1 <= a.speed <= SPEED_MAX:
        p.error(f"--speed 는 0.1 ~ {SPEED_MAX} m/s")
    if not 0.0 <= a.margin <= 1.0:
        p.error("--margin 은 0 ~ 1 m")
    if not 30.0 <= a.max_time <= 900.0:
        p.error("--max-time 은 30 ~ 900 s")
    if a.demo and not a.sim:
        p.error("--demo 는 --sim 과 같이만")
    if a.sim_tag_dll and not a.sim:
        p.error("--sim-tag-dll 은 --sim 과 같이만")
    if (a.sim_ble_loss or a.sim_neighbor) and not a.sim_tag_dll:
        p.error("--sim-ble-loss, --sim-neighbor 는 --sim --sim-tag-dll 과 같이만")
    if not 0.0 <= a.sim_ble_loss <= 0.9:
        p.error("--sim-ble-loss 는 0 ~ 0.9")
    try:
        a.sim_neighbors = [tuple(float(v) for v in s.split(",")) for s in a.sim_neighbor]
        assert all(len(n) == 2 for n in a.sim_neighbors) and len(a.sim_neighbors) <= 5
    except (ValueError, AssertionError):
        p.error("--sim-neighbor 는 '1,-0.5' 처럼 (5개까지)")
    a.bounds = (-oy, H - oy, -ox, W - ox)
    a.hover, a.hover_key, a.hover_max = 0.0, False, a.max_time   # n6_fly 가 보는 값
    return a


def tag_src_protocol(src: Path) -> Optional[int]:
    """태그 소스 fcl.c 의 TG_PROTOCOL (명령 판). 못 읽으면 None"""
    try:
        text = (Path(src) / "fcl.c").read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    import re
    m = re.search(r"TG_PROTOCOL\s*=\s*(\d+)", text)
    return int(m.group(1)) if m else None


def sim_tag_src(args: argparse.Namespace) -> Tuple[Path, str]:
    """--sim-tag-dll 이 쓸 태그 소스와 기록 한 줄. --ttd/--obstacle 인데 --tag-src 를 안 주었고 기본 소스가 판 4 (TT-D-ERG) 가
    아니면 비행할 펌웨어 (TAG_SRC_V37) 로 (검토 11-29: 기본 소스는 v3.5 라 연습 흉내에서 장애물을 곧장 지나갔음)"""
    src = Path(args.tag_src)
    if not (getattr(args, "sim_tag_dll", False) and (args.ttd or args.obstacle)) or src != TAG_SRC_DIR:
        return src, ""
    p = tag_src_protocol(src)
    if (p or 0) >= 4 or tag_src_protocol(TAG_SRC_V37) is None:
        return src, ""
    return TAG_SRC_V37, (f"--ttd/--obstacle: 기본 태그 소스 {src} 는 명령 판 {p} (TT-D-ERG 없음) → 비행할 펌웨어 "
                         f"{TAG_SRC_V37} (판 {tag_src_protocol(TAG_SRC_V37)}) 로 흉내 (다른 소스는 --tag-src)")


def main(argv: Optional[List[str]] = None) -> None:
    args = parse_args(argv)
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass
    stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    log_dir = Path(args.log_dir)
    console = GuiConsole(log_dir / f"n6_goto_{stamp}.log")
    src, note = sim_tag_src(args)
    if note:
        console.event(note)
    if src != TAG_SRC_DIR:                           # 다른 소스 (v3.7 시험 등): DLL 은 따로 둔다 (지금 판 것을 덮지 않게)
        _TAG_SRC.update(dir=src, out=BUILD_DIR / ("src_" + src.parent.name))
    if args.sim_tag_dll:
        console.event(f"태그 펌웨어 DLL: {build_tag_dll()} (소스 {_TAG_SRC['dir']})")   # 화면 전에 만들어 둔다 (몇 초)
    loop = asyncio.new_event_loop()
    threading.Thread(target=loop.run_forever, name="n6_goto-asyncio", daemon=True).start()

    async def setup() -> N6Goto:
        if args.sim and args.sim_tag_dll:
            link = SimTagLink(console, guid_timeout=args.sim_guid_timeout, uwb=not args.sim_no_uwb,
                              drift=args.sim_drift_v, anchors=args.anchor_coords, drop_p=args.sim_ble_loss,
                              neighbors=args.sim_neighbors)
        elif args.sim:
            link = SimLink(console, guid_timeout=args.sim_guid_timeout, uwb=not args.sim_no_uwb, drift=args.sim_drift_v)
        else:
            link = nf.BleLink(args.name, console, args.scan_timeout)
        ctl = N6Goto(args, console, link, log_dir / f"n6_goto_{stamp}_trace.csv")
        ctl.start_tasks()
        return ctl

    ctl = asyncio.run_coroutine_threadsafe(setup(), loop).result(10)
    fmin, fmax, rmin, rmax = args.bounds
    console.event(f"n6_goto 시작 — '{args.name}'{' (시뮬레이션)' if args.sim else ''}, 지도 앞뒤 {fmin:+g}~{fmax:+g} m, "
                  f"좌우 {rmin:+g}~{rmax:+g} m, 기록 {console.log_path}")
    if args.anchor_note:
        console.event("⚠ " + args.anchor_note)
    elif args.anchor_coords:
        console.event(f"UWB 보정 켬: 앵커 좌표 {args.anchors}, 안테나 높이 {args.antenna_offset:.2f} m. "
                      "기체는 지도 위쪽(+x)을 보게 놓기")
    import tkinter as tk
    root = tk.Tk()
    App(root, ctl, loop, args, console)
    try:
        root.mainloop()
    finally:
        loop.call_soon_threadsafe(loop.stop)
        console.close()


if __name__ == "__main__":
    main()
