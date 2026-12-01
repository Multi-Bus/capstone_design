/* 비행 제어기 연결: MAVLink 중계, 대본, 안전. 설명은 fcl.h */
#include "fcl.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "ttderg.h"
#include "ufuse.h"
#include "upos.h"

enum {
    MAV_V1 = 0xFE, MAV_V2 = 0xFD,
    MSG_HEARTBEAT = 0, MSG_ATTITUDE = 30, MSG_LOCAL_POSITION_NED = 32, MSG_COMMAND_LONG = 76, MSG_COMMAND_ACK = 77,
    MSG_SET_POSITION_TARGET_LOCAL_NED = 84,
    MSG_SYS_STATUS = 1, MSG_OPTICAL_FLOW = 100, MSG_DISTANCE_SENSOR = 132,
    CRC_HEARTBEAT = 50, CRC_ATTITUDE = 39, CRC_LOCAL_POSITION_NED = 185, CRC_COMMAND_LONG = 152, CRC_COMMAND_ACK = 143,
    CRC_SET_POSITION_TARGET = 143, CRC_SYS_STATUS = 124, CRC_OPTICAL_FLOW = 175, CRC_DISTANCE_SENSOR = 85,
    CMD_DO_SET_MODE = 176, CMD_COMPONENT_ARM_DISARM = 400, CMD_SET_MESSAGE_INTERVAL = 511,
    FORCE_DISARM_MAGIC = 21196,    /* ARM_DISARM 의 param2: 공중이어도 끈다 (팀 link_failsafe.h 와 같음) */
    SENSOR_ROTATION_DOWN = 25,     /* MAV_SENSOR_ROTATION_PITCH_270 = RNGFND1_ORIENT 25 */
    /* 노트북도 같은 포트에 간격을 요청해서 보드의 요청을 덮어쓴다. 기록 빈도를 지키려고 자세, 거리 센서, 광류,
     * 배터리는 가끔 다시 요청한다 (위치는 아래 SLOW_POSITIONS 가 맡는다). 노트북으로 넘기는 양은 따로 줄인다 */
    REASSERT_MS = 10000,
    MAV_FRAME_BODY_NED = 8,
    /* 위치와 가속도, 기수 방향은 무시하고 속도와 회전 속도(0)만 쓴다 -> 기수 방향이 그대로 유지된다 */
    TYPE_MASK_VELOCITY = 0x0007 | 0x01C0 | 0x0400,
    MAV_TYPE_GCS = 6, MAV_COMP_AUTOPILOT = 1, MAV_MODE_FLAG_ARMED = 0x80,
    FRAME_MAX = 280 + 13,
    STALL_MS = 50,                 /* 메시지가 중간에 이만큼 멈추면 버린다 */
    BLE_POSITION_MS = 190, BLE_ATTITUDE_MS = 490,
    POSITION_INTERVAL_US = 20000, ATTITUDE_INTERVAL_US = 100000,
    REQUEST_AFTER_MS = 1500, REQUEST_EVERY_MS = 2000,
    SLOW_POSITIONS = 3,            /* 위치 값이 이만큼 이어서 늦게 오면 50 Hz 를 다시 요청 */
    STOP_REPEATS = 5, LAND_REPEATS = 3, REPEAT_MS = 100,
    LINES = 16, LINE_MAX = 150,    /* v3.4: 8 -> 16 (제어 G 줄이 프레임마다 더해짐) */
    LOG_LINE_SPARE = LINES / 2,    /* 기록만 하는 A, O, B, H, M 줄은 줄 고리에 이만큼 넘게 비어 있을 때만 */
    READY_FRAMES = 100,            /* 시작 이만큼 전부터 "준비됨"을 본다 */
    /* UWB 위치 (tagf-v3.3, fcl.h 의 6) */
    MSG_DEBUG_FLOAT_ARRAY = 350, CRC_DEBUG_FLOAT_ARRAY = 232,
    CMD_UWB_CONFIG = 31010,        /* MAV_CMD_USER_1: 노트북 -> 이 보드 (target_system 251) */
    RESULT_ACCEPTED = 0, RESULT_DENIED = 2,
    UWB_BLE_MS = 200,              /* 노트북으로는 이 간격보다 자주 보내지 않는다 (BLE 여유, 약 4 Hz) */
    UWB_NOCONF_MS = 1000,          /* 앵커 좌표가 없으면 1 s 마다 "없음"을 알린다 (노트북이 다시 보냄) */
    UWB_DATA = 8,                  /* DEBUG_FLOAT_ARRAY 에 싣는 값 수 */
    UWB_BLE_SLOW_MS = 1000,        /* 점 이동 제어 중에는 UWB 원본을 1 s 마다만 (BLE 여유) */
    /* 점 이동 제어 (tagf-v3.4, fcl.h 의 7) */
    CMD_TGOTO = 31011,             /* MAV_CMD_USER_2: 노트북 -> 이 보드 */
    TG_PROTOCOL = 4,               /* COMMAND_ACK progress 칸에 싣는 판 번호 (2: 거절 이유를 result_param2 의 둘째 바이트에,
                                    * 3: 상태 메시지에 마지막 명령의 답(echo)과 노트북이 param7 에 넣은 번호(token) + op 2 오를 높이,
                                    * 4: tagf-v3.7 - op 11~14 (가상 장애물, 계단 응답, TT-D-ERG, 그 값) 와 "TTD" 메시지.
                                    *    v3.7b 도 4: 거절 이유 14, TGOTO 표시 524288·1048576·2097152, TTD 값 [12]·[13],
                                    *    이웃 상태 칸 3 은 더하기만 해서 v3.7 노트북도 그대로 읽는다) */
    TG_STATUS_MS = 250,            /* 노트북으로 상태: 제어 중 약 4 Hz */
    TG_STATUS_GROUND_MS = 500,     /* 제어 전(바닥)에는 약 2 Hz (v3.5: BLE 를 아낀다. 11-29 바닥에서 답의 절반이 사라졌다) */
    TG_BLE_POSITION_MS = 990,      /* 제어 중 또는 태그 모드(op 0 뒤)에는 FC 위치·자세·거리 센서를 노트북으로 1 Hz 만 넘긴다 */
    MSG_REQUEST_DATA_STREAM = 66,
    TG_POS_HOLD_MS = 300,          /* FC 위치가 이만큼 늦으면 속도 0 */
    TG_POS_LAND_MS = 1000,         /* 이만큼 늦으면 LAND */
    TG_HB_MS = 3000,               /* 제어 중 FC HEARTBEAT (1 Hz) 가 이만큼 없으면 LAND. 한두 번 빠지는 것은 견딘다 */
    TG_HB_START_MS = 1500,         /* 시작 자리·시작 명령을 받을 때는 더 엄하게 */
    TG_DESCEND_MAX_MS = 15000,     /* 정밀 착륙 내려오기의 최대 (실제 한도 = 0.5 m 까지 0.3 m/s, 그 아래 0.15 m/s 로 걸리는 시간
                                    * + 4 s, 이것보다 길지 않게. 옆으로 밀려 잠깐 멈추는 시간도 이 안에) */
    TG_DESCEND_GRACE_MS = 1000,    /* 내려오기 시작(또는 멈춤 뒤 다시)하고 이만큼은 멈춤 검사를 하지 않는다 */
    TG_ARRIVE_DWELL_MS = 500,      /* 도착 = 이만큼 이어서 목표 8 cm 안 + 느림 (11-29: 한 번만 보면 아직 밀려가는 중이었다) */
    TG_UWB_LOST_MS = 5000,         /* 날 때(FC 만 아님) 정상 UWB 가 이만큼 없으면 그 자리에 정밀 착륙 */
    TG_ALT_DISAGREE_MS = 500, TG_ALT_STUCK_MS = 1500,
    TG_CACHE_N = 8,                /* 다시 보낸 명령을 token 으로 알아보는 기억 칸 (v3.5 검토: 한 칸이면 op 3 재전송이 HOLD 를 덮었다) */
    TG_DESCEND_STALL_MS = 500,     /* 내려오라는데 이만큼 안 내려오면 (바닥에 닿음 / 높이 센서 이상) LAND */
    TG_HOME_WAIT_MS = 3000,        /* 시작 자리: 이 안에 UWB 3점 */
    TG_STEP_MIN_MS = 15,           /* 제어는 새 위치가 왔을 때, 이 간격 이상으로 (보통 20 ms) */
    TG_STALE_STEP_MS = 50,         /* FC 위치가 늦을 때는 이 간격으로 속도 0 을 보낸다 */
    TG_BRAKE_MS = 3500,            /* 그만(op 6) 뒤 속도 0 을 보내는 시간 (GUID_TIMEOUT 3 s 기체도 그 자리에 서게) */
    TG_BRAKE_EVERY_MS = 100,
    TG_LAND_RETRY_MS = 1000,       /* 보드가 LAND 를 냈는데 FC 가 아직 GUIDED 면 이 간격으로 다시 */
    TG_MAX_FLIGHT_MS = 300000,     /* 시작 뒤 이만큼 지나면 그 자리에 정밀 착륙 (n6_goto --max-time 과 같음) */
    TG_UWB_STALE_MS = 3000,        /* 정상 UWB 가 이만큼 없으면 밀림 앞먹임을 끈다 (표시 UWB_STALE) */
    TG_UWB_ADD_MS = 200,           /* 합치기에는 이 간격 이상으로만 넣는다 (약 4 Hz: 노트북에서 튜닝·비행한 빠르기와 같게) */
    TG_UWB_FENCE_N = 4,            /* UWB 원래 값이 구역 + 0.4 m 밖으로 이만큼 이어서 나오면 LAND */
    TG_START_UWB_MS = 2000,        /* 시작 명령 때 마지막 정상 UWB 가 이 안이어야 */
    TG_RETRY_MS = 5000,            /* 다시 보낸 명령(confirmation > 0)을 같은 것으로 보는 시간 */
    TG_DATA = 16,                  /* 상태 메시지 값 수 (v3.5: 14 -> 16, echo 와 token) */
    MAV_FRAME_LOCAL_NED = 1,
    MSG_SET_ATTITUDE_TARGET = 82, MSG_SET_POSITION_TARGET_GLOBAL_INT = 86,
    /* 위치(1|2|4), 가속(64|128|256), 회전 속도(2048) 무시 -> 속도 + 기수 방향 (n6_goto.py 와 같음) */
    TYPE_MASK_VEL_YAW = 0x0007 | 0x01C0 | 0x0800,
};

/* 점 이동 제어의 상수 (n6_goto.py 와 같음). LAG: 원하는 속도 = KP (오차 - 속도 x LAG), 멈출 자리를 미리 본다.
 * v3.5: 0.1 -> 0.3 s. 11-29 비행에서 FC 가 속도 명령을 따라가는 늦음이 약 0.6 s (dead time 0.36 + tau 0.24) 였고,
 * 0.1 s 로는 목표를 3~20 cm (평균 11 cm, 긴 이동 14~20 cm) 지나쳤다 */
#define TG_KP 1.0f
#define TG_ACCEL 1.0f
#define TG_LAG_S 0.30f
#define TG_KZ 1.0f                /* 높이 유지 (op 2 에 높이를 주면): 위아래 속도 = KZ x (높이 오차 - 오르는 속도 x KZ_LAG) */
#define TG_KZ_LAG 0.40f           /* (v3.5 검토: 빨리 오르는 중에 맡으면 넘어감. FC 의 오르는 속도로 미리 줄인다) */
#define TG_VZ_UP 0.40f            /* 오르는 최고 속도 (v3.5 검토: 태그가 멈추면 FC 는 GUID_TIMEOUT 동안 이 속도로 간다) */
#define TG_ALT_CEIL_M 0.30f       /* 높이 지키기: 목표 + 이만큼 넘으면 (두 높이 가운데 큰 것) 오르라는 명령을 안 낸다 */
#define TG_ALT_HARD_M 2.00f       /* 두 높이 가운데 큰 것이 이 위면 그 자리에 정밀 착륙 (앵커가 2.4~2.6 m) */
#define TG_ALT_DISAGREE_M 0.30f   /* 거리 센서와 FC 높이(시작 때 차이를 뺀 것)가 이만큼 0.5 s 넘게 다르면 높이 지키기를 그만둔다 */
#define TG_ALT_STUCK_M 0.02f      /* 0.2 m/s 넘게 오르라는데 1.5 s 동안 이만큼도 안 오르면 (높이 값이 붙음) 그만둔다 */
#define TG_VZ_DOWN 0.30f          /* 내려가는 최고 속도 (높이 유지 중) */
#define TG_Z_DEADBAND 0.03f
#define TG_ALT_MIN 0.30f
#define TG_ALT_MAX 1.50f          /* n6_goto 의 --alt 한도와 같음 */
#define TG_DESCEND_SLOW_V 0.15f   /* 정밀 착륙: 0.5 m 아래에서는 이 빠르기 (11-29 1번 비행: 바닥 근처에서 14 cm 밀림) */
#define TG_DESCEND_SLOW_H 0.50f
#define TG_DESCEND_PAUSE_M 0.07f  /* 정밀 착륙: 옆 오차가 이보다 크면 내려가기를 멈추고 자리부터 */
#define TG_DESCEND_RESUME_M 0.04f
#define TG_ARRIVE_M 0.08f
#define TG_ARRIVE_V 0.15f
#define TG_SPEED_MAX 0.8f
#define TG_SPEED_DEFAULT 0.3f     /* 노트북이 op 7 로 정하기 전 (GUID_TIMEOUT 을 모를 때 n6_goto 의 SPEED_SLOW 와 같음) */
#define TG_DESCEND_V 0.30f
#define TG_HANDOFF_M 0.20f
#define TG_ARRIVE_DWELL_V 0.10f
#define TG_DESCEND_STALL_V 0.05f  /* 이보다 느리게 내려오면 "안 내려옴" */
#define TG_UWB_FENCE_M 0.40f
#define TG_START_H_M 0.30f        /* 시작 명령은 이 높이 넘게 떠 있을 때만 */
#define TG_START_YAW_RAD 0.349f   /* 시작 명령 때 기수가 시작 자리 때와 20도 안 */

/* TT-D-ERG (fcl.h 의 9, tagf-v3.7) */
#ifndef TTD_OBS_MAX_CFG
#define TTD_OBS_MAX_CFG 8              /* 시뮬 빌드만 -DTTD_OBS_MAX_CFG=16 등으로 바꾼다 (실기는 8) */
#endif
enum {
    TTD_OFF = 0, TTD_WAIT = 1, TTD_RUN = 2,
    TTD_OBS_MAX = TTD_OBS_MAX_CFG, /* 가상 장애물 (op 11) */
    TTD_WAIT_MS = 5000,            /* op 13 b > 0: 이 안에 이웃 b 대의 관을 못 받으면 그만 (E ttd_wait_timeout) */
    TTD_FRESH_TUBE_MS = 1000,      /* 시작 조건: 이 안에 받은 관만 센다 */
    TTD_FORGET_MS = 10000,         /* op 13 으로 켤 때 이만큼 못 들은 이웃의 관은 잊는다 (도는 동안에는 나이로 버리지 않는다) */
    TTD_START_AHEAD_FRAMES = 1500, /* op 13 c: 지금 프레임 + 1 ~ + 1500 (30 s) */
    TTD_LOST_MS = 100,             /* TT-D-ERG 걸음이 이만큼 없으면 (앵커 1 Poll 끊김) 50 ms 마다 속도 0 */
    TTD_LOST_OFF_MS = 1000,        /* 이만큼 없으면 TT-D-ERG 를 그만두고 그 자리에 (E ttd_no_frame) */
    TTD_TUBE_MS = 100,             /* 방송할 관: 마지막 걸음이 이 안이어야 TT-D-ERG 관 (아니면 점 이동 관) */
    TTD_ARRIVE_DWELL_MS = 500,
    TTD_FROZEN_MS = 3000,          /* delta <= 0 이 이만큼 이어지면 E ttd_frozen (기록만) */
    TTD_STATUS_MS = 1000,          /* 노트북으로 "TTD" 1 Hz (v3.7 검토 E: 2 Hz 는 기체마다 +144 B/s. 끈 때 한 번은 바로) */
    /* 검토 B: 날고 있는 이웃이 있으면 TT-D-ERG 없는 op 3·12 를 거절 (이유 13). v3.7 은 2 s 안에 받은 기록만 봤다.
     * v3.7b 검토 1: 이웃마다 마지막 기록을 NBR_HEARD_MS (10 s) 동안 쥔다 (ttd_air_neighbor) */
    TTD_NOFRAME_AIR_MS = 200,      /* v3.7b 검토 1: 제어 계산 (앵커 1 Poll) 이 이만큼 없으면 10 s 안에 날던 이웃이 있어도 거절 */
    TTD_UNHELD_MS = 1000,          /* v3.7b 검토 4: TT-D-ERG 중 관 없이 나는 이웃이 이만큼 넘게 있으면 p^r = 지금 자리 */
    TTD_SETTLE_MS = 500,           /* v3.7b 검토 10: p^v 가 이만큼 멈춰 있으면 (걸음 < 1 mm) 선 자리 */
    TTD_DATA = 14,                 /* v3.7b: 12 -> 14 (|p^v - p^r|, 관 없이 나는 이웃 번호) */
    TTD_LINE_SPARE = 4,            /* T 줄은 줄 고리에 이만큼 넘게 비어 있을 때만 (G, E 줄 자리를 남긴다) */
    TTD_STAT_MS = 10000,
    TTD_FAIL_TICK = 1, TTD_FAIL_NAN = 2, TTD_FAIL_WALL = 3,
    TG_STEP_HOLD_MS = 2000,        /* op 12: 경사가 끝난 뒤 속도 0 을 이만큼 보낸 다음 그 자리에 멈춤 */
};
#define TTD_DT 0.02                /* TT-D-ERG 의 예측·기준점 걸음 = 앵커 1 프레임 (걸음은 프레임마다 한 번) */
#define TTD_ARRIVE_M 0.10f
#define TTD_ARRIVE_V 0.10f
#define TTD_START_INSET_M 0.05f   /* op 13: 지금 자리가 벽(구역)에서 R_a + 이만큼 안쪽이어야 (아니면 기준점이 처음부터 멈춤) */
#define TTD_BEGIN_INSET_M 0.02f   /* v3.7b 2차 검토: 시작 프레임 (ttd_begin) 은 R_a + 이만큼. op 13 과 같은 5 cm 로 보면 기다리는
                                   * 3 s 동안 떠 있으며 흔들려 경계 근처 기체가 시작 순간 떨어졌다 (ttd_fail 3, 이력 3 cm) */
#define TTD_POINT_R 0.10f          /* TT-D-ERG 를 안 돌리는 기체가 싣는 관의 반지름 (따라가기 오차, 멈추며 미끄러짐) */
#define TTD_SETTLE_M 0.001         /* v3.7b 검토 10: p^v 걸음이 이보다 작으면 멈춤 */
#define TTD_SETTLE_DELTA 0.5       /* 그리고 delta 가 이만큼 넘을 때만 '섰다' (장애물·이웃 옆에 서면 약 2 (= kappa 20 x 틈 0.1 /
                                    * zeta_a 1), 논문 값이면 약 1.25. 0 근처면 DSM 이 막아 거의 얼어붙은 것: 세 대가 맞물려 막힌
                                    * 모의시험에서 목표 1.7 m 앞에서 delta 0.001~0.5 로 기며 걸음 < 1 mm 였다. 도착이 아니다) */
#define TG_AIR_H_M 0.20f           /* v3.7b 검토 2: 시동 + 이 높이 넘으면 보드가 제어하지 않아도 '날고 있음' (상태 3, 관 AIR) */
#define TG_STEP_COAST_M 0.15f      /* op 12: 예상 이동 거리에 더하는 여유 (11-29: 멈춘 뒤 4~5 cm/s 로 1~2 s) */
#define TG_STEP_ACC_MAX 1.0f
#define TG_STEP_DUR_MAX 0.8f

struct parser {
    uint8_t data[FRAME_MAX];
    uint16_t have, need;
    uint32_t last_ms;
};

struct seg { int16_t forward_cm, right_cm; uint16_t hold_ms; };

/* 대본. 움직이는 줄은 거리만 적고, 걸리는 프레임 수는 속도로 정한다. 멈춰 있는 줄은 시간으로 적는다.
 *   1: 앞으로 2 m -> 5 s -> 원점 -> 5 s -> 오른쪽으로 2 m -> 5 s -> 원점 -> 5 s      (설계서 7.3 의 2, 3단계)
 *   2: 앞으로 4 m -> 5 s -> 원점 -> 5 s                                               (7.2 자: 직선 왕복)
 *   3: 앞으로 3 m -> 10 s -> 원점 -> 5 s                                              (7.2 차: 가다가 정지)
 *   4: 제자리 60 s                                                                    (7.3 의 1, 4단계)
 *   5: 십자 (2026-11-25): 앞 0.5 m -> 3 s -> 원점 -> 3 s -> 왼쪽 0.5 m -> 3 s -> 원점 -> 3 s, 두 번 (0.3 m/s 에서 약 37 s)
 *   6: 네모 (2026-11-25): 앞 2 m -> 2 s -> 오른쪽 2 m -> 2 s -> 뒤 2 m -> 2 s -> 왼쪽 2 m -> 2 s, 한 바퀴 (약 35 s)
 *      기체마다 출발 모서리가 다르다(fcl.h 의 FCL_SCRIPT_SQUARE). 위에서 보면 시계 방향으로 돈다.
 * 대본 5, 6 의 크기는 4 m x 6 m 방을 기준으로 정했다: 6대 2 x 3 (1.5 m 간격) 이 다 같이 십자를 해도 벽에서 0.6 m 넘게,
 * 네모(한 변 2 m) 를 4대가 돌 때 이웃 사이가 가장 가까울 때 1.41 m.
 * 대본의 맨 앞 "제자리 30 s"는 시작 프레임(앵커 1 을 켠 뒤 1500 프레임)으로 대신한다. */
static const struct seg script_1[] = { { 200, 0, 0 }, { 0, 0, 5000 }, { -200, 0, 0 }, { 0, 0, 5000 },
                                       { 0, 200, 0 }, { 0, 0, 5000 }, { 0, -200, 0 }, { 0, 0, 5000 } };
static const struct seg script_2[] = { { 400, 0, 0 }, { 0, 0, 5000 }, { -400, 0, 0 }, { 0, 0, 5000 } };
static const struct seg script_3[] = { { 300, 0, 0 }, { 0, 0, 10000 }, { -300, 0, 0 }, { 0, 0, 5000 } };
static const struct seg script_4[] = { { 0, 0, 60000 } };
static const struct seg script_5[] = { { 50, 0, 0 }, { 0, 0, 3000 }, { -50, 0, 0 }, { 0, 0, 3000 },
                                       { 0, -50, 0 }, { 0, 0, 3000 }, { 0, 50, 0 }, { 0, 0, 3000 },
                                       { 50, 0, 0 }, { 0, 0, 3000 }, { -50, 0, 0 }, { 0, 0, 3000 },
                                       { 0, -50, 0 }, { 0, 0, 3000 }, { 0, 50, 0 }, { 0, 0, 3000 } };
/* 변 하나 = 움직이는 줄 + 멈추는 줄. 출발 모서리를 바꿀 때는 이 두 줄씩 건너뛴다 */
static const struct seg script_6[] = { { 200, 0, 0 }, { 0, 0, 2000 }, { 0, 200, 0 }, { 0, 0, 2000 },
                                       { -200, 0, 0 }, { 0, 0, 2000 }, { 0, -200, 0 }, { 0, 0, 2000 } };
static const struct { const struct seg *segs; uint8_t count; } scripts[FCL_SCRIPTS] = {
    { script_1, sizeof(script_1) / sizeof(script_1[0]) }, { script_2, sizeof(script_2) / sizeof(script_2[0]) },
    { script_3, sizeof(script_3) / sizeof(script_3[0]) }, { script_4, sizeof(script_4) / sizeof(script_4[0]) },
    { script_5, sizeof(script_5) / sizeof(script_5[0]) }, { script_6, sizeof(script_6) / sizeof(script_6[0]) },
};
_Static_assert(sizeof(script_6) / sizeof(script_6[0]) == 2U * FCL_SQUARE_CORNERS, "네모는 변마다 두 줄");

/* 보드가 따로 요청해 기록하는 메시지 (위치와 자세는 아래 g 에서 따로 다룬다) */
enum { EXTRA_RANGE, EXTRA_FLOW, EXTRA_POWER, EXTRAS };
static const struct { uint8_t msg; uint32_t interval_us; uint16_t ble_ms; } extra_cfg[EXTRAS] = {
    { MSG_DISTANCE_SENSOR, 50000, 190 },   /* 20 Hz 기록, 노트북에는 5 Hz 까지 (n6_fly.py --floor-height 가 쓴다) */
    { MSG_OPTICAL_FLOW, 50000, 490 },      /* 20 Hz 기록 */
    { MSG_SYS_STATUS, 500000, 490 },       /* 2 Hz 기록 (배터리 전압) */
};

static struct {
    uint8_t id;
    uint32_t frame_us;
    struct fcl_io io;
    struct parser from_fc, from_ble;
    uint8_t tx_seq, ble_seq;       /* FC 쪽과 노트북 쪽 번호를 따로 (v3.5: 노트북이 빠진 수를 셀 수 있게) */
    /* 비행 제어기가 알려 준 것 */
    uint8_t fc_sysid, fc_compid;
    bool fc_seen, armed, have_position, have_attitude, position_new;
    uint32_t heartbeat_ms, mode, position_ms, attitude_ms, request_position_ms, request_attitude_ms;
    float x, y, z, vx, vy, vz, roll, pitch, yaw;
    uint32_t ble_position_ms, ble_attitude_ms;
    uint32_t position_fc_ms, attitude_fc_ms;    /* 비행 제어기의 time_boot_ms (FC 로그와 맞출 때) */
    struct { bool have; uint32_t rx_ms, request_ms, ble_ms; } extra[EXTRAS];
    uint8_t slow_positions;        /* 요청한 간격보다 늦게 온 위치 값이 이어진 수 */
    bool in_land;                  /* FC 가 LAND + 시동 (HEARTBEAT 로 본 것) */
    uint32_t land_since_ms;        /* 지금의 LAND + 시동이 시작된 때 (FC 가 바뀐 때부터 센다) */
    /* 아래 거리 센서 */
    bool have_range;
    uint16_t range_cm, range_max_cm, range_min_cm;
    uint32_t range_ms;
    /* 노트북 링크 (fcl.h 의 5) */
    bool gcs_seen, gcs_lost;
    uint32_t gcs_heartbeat_ms, gcs_command_ms, gcs_lands, gcs_disarms;
    /* 대본 */
    enum fcl_state state;
    bool have_control, latched;
    struct uwbf_control ctl;
    uint32_t frame, control_ms, last_command_frame, log_bad_ms;
    bool log_bad, command_valid;
    float x0, y0;
    int16_t command_vx, command_vy;
    uint16_t row;
    uint8_t stop_left, land_left;
    uint32_t repeat_ms;
    /* UWB 위치 */
    uint32_t uwb_ble_ms, uwb_fixes, uwb_good;
    /* 기록할 줄 */
    char lines[LINES][LINE_MAX];
    uint8_t line_head, line_tail;
    uint32_t lines_dropped, ble_dropped, fc_dropped, garbage;
} g;

/* 점 이동 제어 (fcl.h 의 7) */
enum tg_state { TGS_OFF = 0, TGS_FLY = 1, TGS_DESCEND = 2 };
enum tg_flag {
    TGF_BASE = 1, TGF_STARTED = 2, TGF_FROZEN = 4, TGF_TRIP_REJ = 8, TGF_TRIP_DRIFT = 16, TGF_ARRIVED = 32,
    TGF_POS_STALE = 64, TGF_HOME_FAIL = 128, TGF_FENCE = 256,
    TGF_TRIP_TOTAL = 512, TGF_UWB_STALE = 1024, TGF_LANDING = 2048, TGF_BRAKE = 4096, TGF_FC_ONLY = 8192,
    TGF_GCS_SP = 16384, TGF_ALT_BAD = 32768,
    TGF_TTD = 65536, TGF_TTD_WAIT = 131072, TGF_STEP = 262144,   /* v3.7: TT-D-ERG 도는 중, 시작 기다림, op 12 시험 중 */
    /* v3.7b: 내 번호를 쓰는 다른 보드를 10 s 안에 들음 (검토 5), 상태 기록이 없는 옛 이웃을 2 s 안에 들음 (검토 6),
     * TT-D-ERG 가 관 없이 나는 이웃 때문에 p^r 을 지금 자리에 멈춤 (검토 4) */
    TGF_OWN_ID = 524288, TGF_LEGACY_NBR = 1048576, TGF_TTD_UNHELD = 2097152,
    /* v3.7b 2차 검토: 받은 곧은 op 3 / op 12 를 날고 있는 이웃 때문에 그 자리에 멈췄음 (tg_straight_guard). 다음에 받은
     * op 2·3·4·5·6·12·13 켬까지 (노트북이 아는 목표와 실제 목표가 다름을 알게) */
    TGF_NBR_HOLD = 4194304,
};
/* 거절 이유 (COMMAND_ACK result_param2 = op | 이유 << 8) */
enum tg_deny {
    TGD_NONE = 0, TGD_STATE = 1, TGD_FC = 2, TGD_ARMED = 3, TGD_BASE = 4, TGD_UWB = 5, TGD_FENCE = 6,
    TGD_HEIGHT = 7, TGD_YAW = 8, TGD_LANDING = 9, TGD_SCRIPT = 10, TGD_VALUE = 11, TGD_UNKNOWN = 12,
    TGD_NEIGHBOR = 13,             /* v3.7 검토 B: 날고 있는 이웃이 있어 피하지 않는 이동(op 3·12)은 안 됨 (TT-D-ERG 로) */
    TGD_OWN_ID = 14,               /* v3.7b 검토 5: 내 번호를 쓰는 다른 보드가 10 s 안에 들림. op 1, op 2, op 13 켬은 안 됨
                                    * (op 1 은 v3.7b 2차 검토: 바닥에서 막아 노트북의 이륙 순서가 시동 전에 멈추게) */
};
static struct {
    uint8_t state;
    bool home_pending, home_failed, fence_set, arrived, stale;
    uint32_t home_ms, step_ms, descend_ms, status_ms, last_pos_ms;
    float tx, ty, vf, vr, speed, margin;
    float fmin, fmax, rmin, rmax;
    float x, y, vx, vy, h;           /* 마지막으로 계산한 지도 위치·속도, 높이 (상태와 기록용) */
    float cmd_vx, cmd_vy;
    /* v3.4 안전 (검토 뒤 더함) */
    bool fc_only;                    /* 시작 명령에서 UWB 없이 가기로 함 (param2 = 1) */
    bool land_latch;                 /* 보드가 LAND 를 냈다: FC 가 GUIDED 를 벗어날 때까지 1 s 마다 다시 */
    bool brake;                      /* 그만 뒤 속도 0 을 보내는 중 */
    bool boot_seen;                  /* 켠 뒤 FC HEARTBEAT 를 한 번 봤다 */
    bool orphan_land;                /* 켰을 때 이미 시동 + GUIDED 면 LAND (보드가 비행 중 다시 켜짐). 실제 보드만 켠다 */
    bool script_block;               /* 시작 자리를 한 번 잡은 뒤로는 앵커 1 대본을 돌리지 않는다 (다시 켤 때까지) */
    bool slow;                       /* 정밀 착륙 중 안 내려오는 중 */
    bool uwb_off;                    /* 노트북이 op 9 로 UWB 보정을 껐다 (시작 자리 op 1 뒤에도 그대로) */
    /* v3.5 (11-29 비행 분석 뒤) */
    bool tag_mode;                   /* 노트북이 op 0 (인사) 를 보냈다: 노트북으로 넘기는 양을 줄인다 (다시 켤 때까지) */
    bool near;                       /* 목표 8 cm 안 + 느림이 이어지는 중 (도착은 TG_ARRIVE_DWELL_MS 뒤) */
    bool paused;                     /* 정밀 착륙: 옆 오차가 커서 내려가기를 멈춘 중 */
    bool stream_logged;
    uint8_t last_used;               /* 마지막 UWB 풀이에 쓴 앵커 (비트) */
    float alt_target;                /* op 2 에서 받은 높이 (0 = 높이는 FC 에 맡김) */
    float alt_off, climb_h0;         /* 시작 때 (거리 센서 높이 - FC 높이), 오르기 시작 때 높이 */
    bool alt_bad, alt_dis, climbing; /* 높이 값을 못 믿어 높이 지키기를 그만둠 (FC 가 지킨다) */
    uint32_t alt_dis_ms, climb_ms;
    float start_a;                   /* 지금 제어를 시작한 op 2 의 param2 (FC 만) */
    bool straight;                   /* v3.7b 검토 3: 지금 목표는 TT-D-ERG 가 아닌 op 3 (곧은 이동). 멈춤 자리로 바뀌면 지움 */
    bool nbr_hold;                   /* v3.7b 2차 검토: 곧은 이동을 날고 있는 이웃 때문에 멈췄음 (TGF_NBR_HOLD) */
    uint8_t cache_head;
    struct { bool used; bool ok; uint8_t op; float token; uint32_t param2, ms; } cache[TG_CACHE_N];
    float max_token;
    float echo, token;               /* 마지막으로 처리한 명령 (op | 이유 << 8 | 받음 << 16) 과 노트북이 param7 에 넣은 번호 */
    uint32_t near_ms, go_ms, home_fixes, home_good;
    bool gcs_sp_logged;
    uint8_t trip_prev, uwb_out;
    uint32_t land_ms, brake_ms, brake_sent_ms, start_ms, uwb_add_ms, slow_ms, descend_max_ms, gcs_sp_drops;
    /* 다시 보낸 명령 (confirmation > 0) 에는 처음 답을 그대로 */
    bool have_last, last_ok;
    uint8_t last_p[28];
    uint32_t last_param2, last_cmd_ms;
} tg;
_Static_assert((LINES & (LINES - 1)) == 0 && LINES <= 128, "줄 고리는 2의 거듭제곱, uint8 머리·꼬리");

/* 기체끼리 위치 나누기 (fcl.h 의 8) */
enum {
    NBR_FRESH_MS = 300,            /* 보낼 위치: FC 위치(또는 UWB 풀이)가 이보다 새것이어야 VALID */
    NBR_LINE_MS = 250,             /* N 줄: 이웃마다 이 간격보다 자주 쓰지 않는다 */
    NBR_LINE_SPARE = LINES / 2,    /* N 줄은 줄 고리에 이만큼 넘게 비어 있을 때만 (G, E 줄 자리를 남긴다) */
    NBR_EVENT_SPARE = 6,           /* v3.7: 이웃·관 소식 E 줄 (nbr_new, nbr_bad, ttd_tube_new, ttd_tube_bad, 누계 넷) 도
                                    * 이만큼 넘게 비어 있을 때만. 못 쓰면 다음 기록 때 다시 (안전 E 줄과 G 줄 자리를 남긴다) */
    NBR_BLE_MS = 1000,             /* 노트북으로 NBR: 태그 모드(op 0 뒤)에서만, 이 간격마다 이웃 하나 (v3.7: 500 -> 1000, BLE 를 아낀다) */
    NBR_PIPE_FRAMES = 1,           /* 이웃 기록의 나이에 더하는 프레임 수: 보낸 쪽이 제어 계산에서 만든 기록이 다음 프레임에 나가고
                                    * 받은 쪽은 그 프레임의 제어 계산에서 넘겨받는다 (만든 때 -> 넘겨받은 때 = 한 프레임, fcl.h 의 8) */
    NBR_HEARD_MS = 10000,          /* 이 안에 들은 이웃만 NBR 로 보낸다. 이만큼 못 들었다 다시 들으면 E nbr_new */
    NBR_GET_MS = 500,              /* fcl_neighbor_get: 받은 지 이보다 오래되면 false */
    NBR_STAT_MS = 10000,           /* E nbr_stat, nbr_bad 의 간격 */
    NBR_DATA = 10,                 /* NBR 메시지의 값 수 */
    NBR_BAD_MAGIC = 1, NBR_BAD_CRC = 2, NBR_BAD_OWN = 3, NBR_BAD_ID = 4,
    NBR_OWN_MS = 10000,            /* v3.7b 검토 5: 내 번호를 쓰는 기록 (상태·관) 을 이 안에 들었으면 번호 겹침 (op 2, 13 거절) */
    NBR_LEGACY_MS = 2000,          /* v3.7b 검토 6: 상태 기록이 없는 방송을 이 안에 들었으면 옛 이웃 */
    NBR_LEGACY_RUN = 2,            /* 그런 방송이 그 번호에서 이만큼 이어져야 (v3.7 보드도 Poll 이 4 프레임 넘게 끊긴 뒤 한 번은
                                    * 빈 무늬를 보낸다: tag_f.c 의 STATE_MAX_FRAMES. 맞는 기록이 오면 처음부터) */
};
_Static_assert(UWBF_STATE_MAGIC == 0xA5 && UWBF_STATE_LEN == 32, "frames.h 의 3판 기록");
static struct {
    struct fcl_neighbor n[UWBF_TAGS];
    bool have[UWBF_TAGS], line_once[UWBF_TAGS];
    bool new_due[UWBF_TAGS];       /* E nbr_new 를 아직 못 씀 (줄 고리가 붐빔): 다음 기록 때 다시 */
    uint32_t line_ms[UWBF_TAGS];
    uint32_t ok, bad, lines_skipped, ble_ms, stat_ms, stat_ok, stat_bad, stat_skipped, bad_ms;
    bool bad_logged;
    uint8_t next, seq;
    /* 내 마지막 정상 UWB 풀이 (FC 를 못 본 보드는 이것을 보낸다) */
    bool have_fix;
    float fix_x, fix_y, fix_h;
    uint32_t fix_ms;
    float bench_h;                 /* 보드만 시험: 거리 센서도 FC 위치도 없을 때의 안테나 높이 (평소 0 = 바닥) */
    /* v3.7b 검토 1: 이웃이 날고 있다고 알린 마지막 기록 (상태 또는 관) 의 받은 때 (Poll 이 끊겼을 때 쓴다) */
    uint32_t air_ms[UWBF_TAGS];
    bool air_seen[UWBF_TAGS];
    /* v3.7b 검토 6: 상태 기록이 없는 방송 (머리·판 또는 CRC) 이 이어진 수, 마지막 때, 이유 */
    uint32_t legacy_ms[UWBF_TAGS];
    uint8_t legacy_run[UWBF_TAGS], legacy_why[UWBF_TAGS];
    /* v3.7b 검토 5: 내 번호를 쓰는 기록을 마지막으로 들은 때. own_on = 이번 겹침을 E nbr_own_id 로 남겼다 */
    uint32_t own_ms;
    bool own_seen, own_on;
} nb;

/* TT-D-ERG (fcl.h 의 9). 설정 (op 14): 방 크기 상수 다섯은 ttderg.c 의 ttd_param, 나머지는 여기 */
static struct {
    float R_a, a_max, v_max, lag; /* TT-D-ERG 입력 (v_max 는 op 7 최고 속도와 작은 쪽) */
    float t_lead, slew;           /* 명령 바꾸기: FC 속도 명령 = FC 가 보는 속도 + t_lead x u, 명령 변화 slew m/s^2 까지 */
} tc;
/* 이웃의 관 2 (받은 것 가운데 마지막, 나이로 버리지 않는다) */
static struct {
    float t[UWBF_TAGS][5];
    uint8_t flags[UWBF_TAGS], seq[UWBF_TAGS];
    uint32_t rx_ms[UWBF_TAGS];
    uint32_t rx_frame[UWBF_TAGS];  /* v3.7b 2차 검토: 받은 프레임 (상태와 같은 방송인지는 ms 가 아니라 이것으로 본다) */
    bool have[UWBF_TAGS];
    bool new_due[UWBF_TAGS];       /* E ttd_tube_new 를 아직 못 씀 (줄 고리가 붐빔): 다음 관 때 다시 */
    uint32_t ok, bad, stat_ok, stat_bad, bad_ms;
    bool bad_logged;
} tb;
/* 내 TT-D-ERG */
static struct {
    uint8_t mode;                  /* TTD_OFF, TTD_WAIT (op 13 뒤 시작 조건을 기다림, 점 이동으로 멈춰 있음), TTD_RUN */
    uint8_t need;                  /* op 13 b: 관을 받아야 할 이웃 수 */
    uint8_t need_mask;             /* op 13 d (검토 D): 관을 받아야 할 이웃 번호 (비트 k = 태그 k, 0 = 수만 봄). 내 번호는 뺀다 */
    bool wait_logged;              /* 시작을 막는 이웃 (E ttd_wait_mask, ttd_wait_nbr) 을 이번 기다림에 기록했다 */
    bool due;                     /* fcl_control 이 이번 프레임의 걸음을 맡겼다 (다음 fcl_tick 의 tg_step 이 한다) */
    bool have_goal, arrived, near, frozen, frozen_logged, have_out, final_status;
    uint32_t start_frame;          /* op 13 c (0 = 조건이 되면 바로) */
    uint32_t wait_ms, step_ms, near_ms, frozen_ms, out_ms, status_ms, stat_ms;
    uint32_t steps, fails, lines_skipped, stat_skipped;
    double pv[2], pr[2], a[2];     /* 기준점 p^v, 요청 목표 p^r, 지연 상태 */
    float goal[2];                 /* 기다리는 동안 op 3 으로 받은 목표 */
    float u[2], own[5], delta, min_gap;
    uint8_t binding, n_held, saturated, tube_seq;
    uint8_t n_obs;
    float obs[TTD_OBS_MAX][3];     /* 가상 장애물 x, y, R_o (방송하지 않는다) */
    /* v3.7b 검토 4: 관 없이 나는 이웃 (ttd_unheld_flyer) 이 보인 때부터, 1 s 넘어 p^r 을 멈췄음, 그 이웃 번호 */
    bool unheld_on, unheld_hold;
    int8_t unheld_id;
    uint32_t unheld_ms;
    /* v3.7b 2차 검토: 멈추기 전의 p^r (노트북 목표). 그 이웃이 관을 다시 보내거나 내려앉으면 되돌린다 (그사이 op 4 면 안 함) */
    bool unheld_resume;
    bool goal_dropped;             /* 막던 이웃이 10 s 조용해 되돌리지 않고 풀었음: 노트북의 다음 op 3·4 까지 도착을 세지 않음 */
    uint8_t unheld_mask;           /* 멈춘 동안 막았던 이웃 번호 (비트) */
    double unheld_goal[2];
    /* v3.7b 검토 10: p^v 가 멈춘 (걸음 < 1 mm, delta > 0) 때부터 */
    bool pv_still;
    uint32_t still_ms;
} td;
static struct ttd_in td_in;        /* 2.7 KB: 스택에 두지 않는다 */
static struct ttd_out td_out;
/* op 12 계단 응답 시험 */
static struct {
    bool on;
    uint8_t axis;                  /* 0 x (앞), 1 y (오른쪽) */
    float acc, dur, x0, y0, v;
    uint32_t t0_ms;
} st;

/* ------------------------------------------------------------------ 기록할 줄 */
static char *line_slot(void)
{
    if ((uint8_t)(g.line_head - g.line_tail) >= LINES) {
        ++g.lines_dropped;
        return NULL;
    }
    return g.lines[g.line_head++ % LINES];
}

/* 줄 고리에 keep 개 넘게 비어 있을 때만 자리를 준다 (자주 나는 줄이 G, E 줄 자리를 먹지 않게) */
static char *line_slot_spare(unsigned keep)
{
    if ((unsigned)(uint8_t)(g.line_head - g.line_tail) + keep >= LINES) {
        return NULL;
    }
    return line_slot();
}

static void event(const char *name, long a, long b)
{
    char *line = line_slot();
    if (line != NULL) {
        snprintf(line, LINE_MAX, "E,%lu,%s,%ld,%ld\r\n", (unsigned long)g.frame, name, a, b);
    }
}

/* 이웃·관 소식 E 줄 (v3.7): 줄 고리에 NBR_EVENT_SPARE 개 넘게 비어 있을 때만 쓴다. 썼으면 참 (못 썼으면 부른 쪽이 다음에 다시).
 * 이웃 다섯이 한 프레임에 처음 들려도 (nbr_new 5 + ttd_tube_new 5) 안전 E 줄과 G 줄 자리 6칸이 남는다 */
static bool event_spare(const char *name, long a, long b)
{
    char *line = line_slot_spare(NBR_EVENT_SPARE);
    if (line == NULL) {
        return false;
    }
    snprintf(line, LINE_MAX, "E,%lu,%s,%ld,%ld\r\n", (unsigned long)g.frame, name, a, b);
    return true;
}

unsigned fcl_take_line(char *out, unsigned size)
{
    if (g.line_head == g.line_tail) {
        return 0;
    }
    const char *line = g.lines[g.line_tail++ % LINES];
    const unsigned n = (unsigned)strlen(line);
    if (n >= size) {
        return 0;
    }
    memcpy(out, line, n);
    return n;
}

enum fcl_state fcl_state_now(void)
{
    return g.state;
}

/* ------------------------------------------------------------------ MAVLink */
static uint16_t crc_add(uint16_t crc, uint8_t byte)
{
    uint8_t t = (uint8_t)(byte ^ (uint8_t)crc);
    t = (uint8_t)(t ^ (t << 4));
    return (uint16_t)((crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4));
}

static uint16_t crc_of(const uint8_t *data, unsigned length, uint8_t extra)
{
    uint16_t crc = 0xFFFF;
    for (unsigned i = 0; i < length; ++i) {
        crc = crc_add(crc, data[i]);
    }
    return crc_add(crc, extra);
}

static void put_float(uint8_t *out, float value)
{
    memcpy(out, &value, 4);   /* 보드와 PC 모두 리틀 엔디언 */
}

static float get_float(const uint8_t *in)
{
    float value;
    memcpy(&value, in, 4);
    return value;
}

static void put_u32(uint8_t *out, uint32_t v)
{
    out[0] = (uint8_t)v;
    out[1] = (uint8_t)(v >> 8);
    out[2] = (uint8_t)(v >> 16);
    out[3] = (uint8_t)(v >> 24);
}

/* 보드가 보내는 MAVLink 2 메시지 (비행 제어기 쪽 또는 노트북 쪽) */
static bool send_message(bool to_fc, uint32_t message, const uint8_t *payload, uint8_t length, uint8_t extra)
{
    uint8_t frame[12 + 96];        /* v3.4: 64 -> 96 (TGOTO 상태가 76 바이트) */
    if (length > 96) {
        return false;
    }
    while (!to_fc && length > 1 && payload[length - 1] == 0) {
        --length;                 /* 노트북 쪽만: 끝의 0 은 잘라 보낸다 (MAVLink 2, BLE 를 아낌). FC 쪽은 v3.2 그대로 */
    }
    frame[0] = MAV_V2;
    frame[1] = length;
    frame[2] = 0;
    frame[3] = 0;
    frame[4] = to_fc ? g.tx_seq++ : g.ble_seq++;
    frame[5] = FCL_SYSID;
    frame[6] = FCL_COMPID;
    frame[7] = (uint8_t)message;
    frame[8] = (uint8_t)(message >> 8);
    frame[9] = (uint8_t)(message >> 16);
    memcpy(frame + 10, payload, length);
    const uint16_t crc = crc_of(frame + 1, 9U + length, extra);
    frame[10 + length] = (uint8_t)crc;
    frame[11 + length] = (uint8_t)(crc >> 8);
    if (to_fc ? !g.io.to_fc(frame, 12U + length) : !g.io.to_ble(frame, 12U + length)) {
        if (to_fc) {
            ++g.fc_dropped;
        } else {
            ++g.ble_dropped;
        }
        return false;
    }
    return true;
}

static bool send_to_fc(uint32_t message, const uint8_t *payload, uint8_t length, uint8_t extra)
{
    return send_message(true, message, payload, length, extra);
}

static void send_command(uint16_t command, float p1, float p2)
{
    uint8_t payload[33] = { 0 };
    put_float(payload, p1);
    put_float(payload + 4, p2);
    payload[28] = (uint8_t)command;
    payload[29] = (uint8_t)(command >> 8);
    payload[30] = g.fc_sysid;
    payload[31] = g.fc_compid;
    (void)send_to_fc(MSG_COMMAND_LONG, payload, sizeof(payload), CRC_COMMAND_LONG);
}

/* 기체 기준 속도 명령 (앞 +x, 오른쪽 +y, cm/s). 높이는 그대로, 기수 방향도 그대로 */
static void send_velocity(int16_t vx_cm, int16_t vy_cm, uint32_t now_ms)
{
    uint8_t payload[53] = { 0 };
    payload[0] = (uint8_t)now_ms;
    payload[1] = (uint8_t)(now_ms >> 8);
    payload[2] = (uint8_t)(now_ms >> 16);
    payload[3] = (uint8_t)(now_ms >> 24);
    put_float(payload + 16, (float)vx_cm * 0.01f);
    put_float(payload + 20, (float)vy_cm * 0.01f);
    payload[48] = (uint8_t)TYPE_MASK_VELOCITY;
    payload[49] = (uint8_t)(TYPE_MASK_VELOCITY >> 8);
    payload[50] = g.fc_sysid;
    payload[51] = g.fc_compid;
    payload[52] = MAV_FRAME_BODY_NED;
    (void)send_to_fc(MSG_SET_POSITION_TARGET_LOCAL_NED, payload, sizeof(payload), CRC_SET_POSITION_TARGET);
}

/* 점 이동 제어의 명령: FC 지역 좌표(북, 동, 아래) 속도 m/s + 기수 방향 rad (n6_goto.py 와 같은 메시지) */
static void send_velocity_ned(float vn, float ve, float vd, float yaw, uint32_t now_ms)
{
    uint8_t payload[53] = { 0 };
    payload[0] = (uint8_t)now_ms;
    payload[1] = (uint8_t)(now_ms >> 8);
    payload[2] = (uint8_t)(now_ms >> 16);
    payload[3] = (uint8_t)(now_ms >> 24);
    put_float(payload + 16, vn);
    put_float(payload + 20, ve);
    put_float(payload + 24, vd);
    put_float(payload + 40, yaw);
    payload[48] = (uint8_t)TYPE_MASK_VEL_YAW;
    payload[49] = (uint8_t)(TYPE_MASK_VEL_YAW >> 8);
    payload[50] = g.fc_sysid;
    payload[51] = g.fc_compid;
    payload[52] = MAV_FRAME_LOCAL_NED;
    (void)send_to_fc(MSG_SET_POSITION_TARGET_LOCAL_NED, payload, sizeof(payload), CRC_SET_POSITION_TARGET);
}

static void send_land(void)
{
    send_command(CMD_DO_SET_MODE, 1.0f, (float)FCL_MODE_LAND); /* n6_fly.py 의 킬과 같은 명령 */
}

static void tg_land(const char *why, long a, long b, uint32_t now_ms);

static uint32_t get_u32(const uint8_t *in)
{
    return (uint32_t)in[0] | ((uint32_t)in[1] << 8) | ((uint32_t)in[2] << 16) | ((uint32_t)in[3] << 24);
}

static uint16_t get_u16(const uint8_t *in)
{
    return (uint16_t)(in[0] | (in[1] << 8));
}

/* 기록용: 값 x 1000 을 정수로. 무한대, NaN, 아주 큰 값은 0 (기록 줄이 깨지지 않게) */
static long milli(float value)
{
    return (value > -2.0e6f && value < 2.0e6f) ? (long)(value * 1000.0f) : 0L;
}

/* 기록만 하는 줄 자리. 제어 줄(G, E 등)이 밀리지 않게, 자리가 모자라면 버리고 센다 */
static char *log_slot(void)
{
    char *line = line_slot_spare(LOG_LINE_SPARE);
    if (line == NULL) {
        ++g.lines_dropped;
    }
    return line;
}

/* 기록하는 메시지 (거리 센서, 광류, 배터리). 노트북으로 넘길지 돌려준다 */
static bool on_extra(unsigned which, const uint8_t *p, uint32_t now_ms)
{
    char *line = log_slot();
    if (line != NULL) {
        if (which == EXTRA_RANGE) {
            snprintf(line, LINE_MAX, "A,%lu,%lu,%u,%u,%u,%u,%u\r\n", (unsigned long)g.frame, (unsigned long)get_u32(p),
                     (unsigned)get_u16(p + 8), (unsigned)get_u16(p + 4), (unsigned)get_u16(p + 6), (unsigned)p[12],
                     (unsigned)p[38]);
        } else if (which == EXTRA_FLOW) {
            const uint64_t us = (uint64_t)get_u32(p) | ((uint64_t)get_u32(p + 4) << 32);
            snprintf(line, LINE_MAX, "O,%lu,%lu,%d,%d,%ld,%ld,%ld,%u,%ld,%ld\r\n", (unsigned long)g.frame,
                     (unsigned long)(us / 1000U), (int)(int16_t)get_u16(p + 20), (int)(int16_t)get_u16(p + 22),
                     milli(get_float(p + 8)), milli(get_float(p + 12)), milli(get_float(p + 16)), (unsigned)p[25],
                     milli(get_float(p + 26)), milli(get_float(p + 30)));
        } else {
            snprintf(line, LINE_MAX, "B,%lu,%u,%d,%d,%u,%u\r\n", (unsigned long)g.frame, (unsigned)get_u16(p + 14),
                     (int)(int16_t)get_u16(p + 16), (int)(int8_t)p[30], (unsigned)get_u16(p + 12),
                     (unsigned)get_u16(p + 18));
        }
    }
    g.extra[which].have = true;
    g.extra[which].rx_ms = now_ms;
    /* 태그 모드: 노트북은 상태 메시지로 본다. 1 Hz 만 넘긴다 */
    const uint32_t every = tg.tag_mode ? (uint32_t)TG_BLE_POSITION_MS : (uint32_t)extra_cfg[which].ble_ms;
    if ((uint32_t)(now_ms - g.extra[which].ble_ms) < every) {
        return false;
    }
    g.extra[which].ble_ms = now_ms;
    return true;
}

/* 노트북이 비행 제어기에 보낸 목표와 명령을 기록한다 (중계는 그대로). 줄 머리 H: G 는 제어 줄이 쓴다 */
static void on_gcs_message(const uint8_t *frame)
{
    const bool v2 = frame[0] == MAV_V2;
    const unsigned head = v2 ? 10U : 6U, length = frame[1];
    const uint32_t message = v2 ? (uint32_t)frame[7] | ((uint32_t)frame[8] << 8) | ((uint32_t)frame[9] << 16) : frame[5];
    if (message != MSG_SET_POSITION_TARGET_LOCAL_NED && message != MSG_COMMAND_LONG) {
        return;
    }
    const uint16_t crc = crc_of(frame + 1, head - 1U + length,
                                message == MSG_COMMAND_LONG ? CRC_COMMAND_LONG : CRC_SET_POSITION_TARGET);
    if (frame[head + length] != (uint8_t)crc || frame[head + length + 1U] != (uint8_t)(crc >> 8)) {
        return;
    }
    uint8_t p[64] = { 0 };
    memcpy(p, frame + head, length < sizeof(p) ? length : sizeof(p));
    const uint8_t src = frame[v2 ? 5 : 3];
    char *line = log_slot();
    if (line == NULL) {
        return;
    }
    if (message == MSG_SET_POSITION_TARGET_LOCAL_NED) {
        snprintf(line, LINE_MAX, "H,%lu,%u,%lu,%u,%04X,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n", (unsigned long)g.frame,
                 (unsigned)src, (unsigned long)get_u32(p), (unsigned)p[52], (unsigned)get_u16(p + 48),
                 milli(get_float(p + 4)), milli(get_float(p + 8)), milli(get_float(p + 12)), milli(get_float(p + 16)),
                 milli(get_float(p + 20)), milli(get_float(p + 24)), milli(get_float(p + 40) * 57.29578f) / 10,
                 milli(get_float(p + 44) * 57.29578f) / 10);
    } else {
        snprintf(line, LINE_MAX, "M,%lu,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n", (unsigned long)g.frame, (unsigned)src,
                 (unsigned)get_u16(p + 28), milli(get_float(p)), milli(get_float(p + 4)), milli(get_float(p + 8)),
                 milli(get_float(p + 12)), milli(get_float(p + 16)), milli(get_float(p + 20)), milli(get_float(p + 24)));
    }
}

/* 비행 제어기에서 온 메시지 하나. 노트북으로 넘길지 돌려준다 */
static bool on_fc_message(const uint8_t *frame, unsigned total, uint32_t now_ms)
{
    const bool v2 = frame[0] == MAV_V2;
    const unsigned head = v2 ? 10U : 6U, length = frame[1];
    const uint32_t message = v2 ? (uint32_t)frame[7] | ((uint32_t)frame[8] << 8) | ((uint32_t)frame[9] << 16) : frame[5];
    const uint8_t sysid = frame[v2 ? 5 : 3], compid = frame[v2 ? 6 : 4];
    uint8_t extra;
    (void)total;
    switch (message) {
    case MSG_HEARTBEAT: extra = CRC_HEARTBEAT; break;
    case MSG_ATTITUDE: extra = CRC_ATTITUDE; break;
    case MSG_LOCAL_POSITION_NED: extra = CRC_LOCAL_POSITION_NED; break;
    case MSG_COMMAND_ACK: extra = CRC_COMMAND_ACK; break;
    case MSG_DISTANCE_SENSOR: extra = CRC_DISTANCE_SENSOR; break;
    case MSG_SYS_STATUS: extra = CRC_SYS_STATUS; break;
    case MSG_OPTICAL_FLOW: extra = CRC_OPTICAL_FLOW; break;
    default: return true;
    }
    const uint16_t crc = crc_of(frame + 1, head - 1U + length, extra);
    if (frame[head + length] != (uint8_t)crc || frame[head + length + 1U] != (uint8_t)(crc >> 8)) {
        return true; /* 깨진 것은 읽지 않고 그대로 넘긴다(받는 쪽이 버린다) */
    }
    uint8_t p[64] = { 0 };   /* MAVLink 2 는 끝의 0 을 잘라 보낸다. 0 으로 채워 읽는다 */
    memcpy(p, frame + head, length < sizeof(p) ? length : sizeof(p));
    if (message == MSG_HEARTBEAT) {
        if (compid == MAV_COMP_AUTOPILOT && p[4] != MAV_TYPE_GCS) {
            if (!g.fc_seen) {
                g.fc_seen = true;
                event("fc_seen", sysid, p[4]);
            }
            g.fc_sysid = sysid;
            g.fc_compid = compid;
            g.heartbeat_ms = now_ms;
            g.mode = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
            g.armed = (p[6] & MAV_MODE_FLAG_ARMED) != 0;
            if (g.armed && g.mode == FCL_MODE_LAND) {
                if (!g.in_land) {
                    g.in_land = true;
                    g.land_since_ms = now_ms;
                }
            } else {
                g.in_land = false;
            }
            /* 켠 뒤 처음 본 FC 가 이미 시동 + GUIDED: 비행 중에 보드가 다시 켜졌다. 하던 제어를 모르니 LAND */
            if (!tg.boot_seen) {
                tg.boot_seen = true;
                if (tg.orphan_land && g.armed && g.mode == FCL_MODE_GUIDED) {
                    tg_land("tg_orphan_land", (long)g.mode, 0, now_ms);
                }
            }
        }
        return true;
    }
    if (message == MSG_SYS_STATUS || message == MSG_OPTICAL_FLOW) {
        return on_extra(message == MSG_SYS_STATUS ? EXTRA_POWER : EXTRA_FLOW, p, now_ms);
    }
    if (message == MSG_DISTANCE_SENSOR) {
        /* [4..5] min, [6..7] max, [8..9] current (cm), [12] orientation. 노트북 쪽으로는 5 Hz 까지 (on_extra) */
        if (p[12] == SENSOR_ROTATION_DOWN) {
            g.range_min_cm = (uint16_t)(p[4] | (p[5] << 8));
            g.range_max_cm = (uint16_t)(p[6] | (p[7] << 8));
            g.range_cm = (uint16_t)(p[8] | (p[9] << 8));
            g.have_range = true;
            g.range_ms = now_ms;
        }
        return on_extra(EXTRA_RANGE, p, now_ms);
    }
    if (message == MSG_LOCAL_POSITION_NED) {
        /* n6_fly 는 연결할 때 스트림을 끄고 위치를 5 Hz 로 다시 정한다. 같은 포트라 보드의 50 Hz 요청이 덮어써져
         * SD 의 C 줄이 5 Hz 가 됐다 (5호기 2026-11-25). 요청한 간격의 3배보다 늦게 오는 일이 이어지면 다시 요청한다 */
        if (g.have_position && (uint32_t)(now_ms - g.position_ms) > 3U * POSITION_INTERVAL_US / 1000U) {
            if (g.slow_positions < 255U) {
                ++g.slow_positions;
            }
        } else {
            g.slow_positions = 0;
        }
        float v[6];
        for (unsigned i = 0; i < 6U; ++i) {
            v[i] = get_float(p + 4 + 4 * i);
            if (!isfinite(v[i])) {
                return true;     /* 숫자가 아닌 값(NaN, inf)이 있으면 쓰지 않는다 (위치가 늦는 것으로 다뤄진다) */
            }
        }
        g.position_fc_ms = get_u32(p);
        g.x = v[0];
        g.y = v[1];
        g.z = v[2];
        g.vx = v[3];
        g.vy = v[4];
        g.vz = v[5];
        g.have_position = g.position_new = true;
        g.position_ms = now_ms;
        if ((uint32_t)(now_ms - g.ble_position_ms) <
            (uint32_t)(tg.state != TGS_OFF || tg.tag_mode ? TG_BLE_POSITION_MS : BLE_POSITION_MS)) {
            return false;
        }
        g.ble_position_ms = now_ms;
        return true;
    }
    if (message == MSG_ATTITUDE) {
        if (!isfinite(get_float(p + 4)) || !isfinite(get_float(p + 8)) || !isfinite(get_float(p + 12))) {
            return true;
        }
        g.attitude_fc_ms = get_u32(p);
        g.roll = get_float(p + 4);
        g.pitch = get_float(p + 8);
        g.yaw = get_float(p + 12);
        g.have_attitude = true;
        g.attitude_ms = now_ms;
        if ((uint32_t)(now_ms - g.ble_attitude_ms) < (uint32_t)(tg.tag_mode ? TG_BLE_POSITION_MS : BLE_ATTITUDE_MS)) {
            return false;
        }
        g.ble_attitude_ms = now_ms;
        return true;
    }
    /* COMMAND_ACK: 보드가 보낸 명령에 대한 답은 노트북에 넘기지 않는다. LAND·시동 끔의 답은 기록한다 */
    if (length >= 9U && p[8] == FCL_SYSID) {
        const uint16_t command = (uint16_t)(p[0] | (p[1] << 8));
        if (command == CMD_DO_SET_MODE || command == CMD_COMPONENT_ARM_DISARM) {
            event("fc_ack", command, p[2]);
        }
        return false;
    }
    return true;
}

/* 바이트를 모아 메시지 하나가 되면 참. 그때 p->data 에 p->need 바이트가 있다 */
static bool feed(struct parser *p, uint8_t byte, uint32_t now_ms)
{
    if (p->have != 0 && (uint32_t)(now_ms - p->last_ms) > STALL_MS) {
        p->have = 0;
        ++g.garbage;
    }
    p->last_ms = now_ms;
    if (p->have == 0) {
        if (byte != MAV_V1 && byte != MAV_V2) {
            ++g.garbage;
            return false;
        }
        p->need = 0;
    }
    p->data[p->have++] = byte;
    if (p->data[0] == MAV_V1 && p->have == 2) {
        p->need = (uint16_t)(8U + p->data[1]);
    } else if (p->data[0] == MAV_V2 && p->have == 3) {
        p->need = (uint16_t)(12U + p->data[1] + ((p->data[2] & 1U) ? 13U : 0U));
    }
    if (p->need != 0 && p->have == p->need) {
        p->have = 0;
        return true;
    }
    return false;
}

void fcl_from_fc(const uint8_t *data, unsigned length, uint32_t now_ms)
{
    for (unsigned i = 0; i < length; ++i) {
        if (feed(&g.from_fc, data[i], now_ms) && on_fc_message(g.from_fc.data, g.from_fc.need, now_ms) &&
            !g.io.to_ble(g.from_fc.data, g.from_fc.need)) {
            ++g.ble_dropped;
        }
    }
}

/* 이 보드에 온 명령에 대한 답 (COMMAND_ACK, 노트북 쪽으로). result_param2 = 어느 명령인지 */
static void send_ack(uint16_t command, bool ok, uint8_t progress, int param2, uint8_t gcs_sysid, uint8_t gcs_compid)
{
    uint8_t ack[10] = { 0 };
    ack[0] = (uint8_t)command;
    ack[1] = (uint8_t)(command >> 8);
    ack[2] = ok ? RESULT_ACCEPTED : RESULT_DENIED;
    ack[3] = progress;
    put_u32(ack + 4, (uint32_t)param2);
    ack[8] = gcs_sysid;
    ack[9] = gcs_compid;
    (void)send_message(false, MSG_COMMAND_ACK, ack, sizeof(ack), CRC_COMMAND_ACK);
}

/* 노트북이 이 보드에 보낸 UWB 설정 (fcl.h 의 6). COMMAND_ACK 로 답한다 */
static void uwb_config(const uint8_t *p, uint8_t gcs_sysid, uint8_t gcs_compid)
{
    const float p1 = get_float(p), p2 = get_float(p + 4), p3 = get_float(p + 8), p4 = get_float(p + 12);
    const int which = (p1 > -0.5f && p1 < 100.5f) ? (int)(p1 + 0.5f) : -1;   /* NaN, 음수는 -1 (거절) */
    bool ok;
    if (which < 0) {
        ok = false;
    } else if (which == 0) {
        ok = upos_set_options(p2, p3);
    } else {
        ok = upos_set_anchor((unsigned)which, p2, p3, p4);
    }
    event(ok ? "uwb_cfg" : "uwb_cfg_bad", which, which == 0 ? (long)(p2 * 1000.0f) : (long)upos_anchor_mask());
    send_ack(CMD_UWB_CONFIG, ok, 0, which, gcs_sysid, gcs_compid);
}

/* ------------------------------------------------------------------ 점 이동 제어 (fcl.h 의 7) */
static long to_mm(float m);

static bool fresh(bool have, uint32_t at_ms, uint32_t now_ms, uint32_t limit_ms)
{
    return have && (uint32_t)(now_ms - at_ms) < limit_ms;
}

static bool in_fence(float x, float y, float inset)
{
    return x >= tg.fmin + inset && x <= tg.fmax - inset && y >= tg.rmin + inset && y <= tg.rmax - inset;
}

/* 지금 FC 값으로 지도 위치·속도를 다시 계산해 tg.x 등에 둔다 */
static void tg_update_map(void)
{
    ufuse_to_map(g.x, g.y, &tg.x, &tg.y);
    ufuse_vel_to_map(g.vx, g.vy, &tg.vx, &tg.vy);
}

static float wrap_pi(float a)
{
    while (a > 3.14159265f) {
        a -= 6.2831853f;
    }
    while (a < -3.14159265f) {
        a += 6.2831853f;
    }
    return a;
}

/* 높이: 거리 센서가 살아 있고 범위 안(최소 이상, 최대 미만)이면 그 값, 아니면 FC 높이.
 * v3.5 검토: ArduPilot 은 최소보다 짧은 값(0 cm 등)도 보낸다. 그것을 높이로 쓰면 높이 지키기가 계속 오르게 했다 */
static bool tg_range_ok(uint32_t now_ms)
{
    return fresh(g.have_range, g.range_ms, now_ms, FCL_RANGE_FRESH_MS) && g.range_cm < g.range_max_cm &&
           g.range_cm >= g.range_min_cm;
}

static float tg_height(uint32_t now_ms)
{
    return tg_range_ok(now_ms) ? (float)g.range_cm * 0.01f : -g.z;
}

/* 지금 속도로 멈추는 데 드는 거리만큼 앞 (구역 여유 안으로). 늘 목표 (tg.tx, tg.ty) 를 바꿀 때 부른다:
 * v3.7b 검토 3 의 곧은 이동 표시도 지운다 (목표가 멈춤 자리가 됨) */
static void tg_hold_point(float *x, float *y)
{
    tg.straight = false;
    tg_update_map();
    const float sp = hypotf(tg.vx, tg.vy), k = sp / (2.0f * TG_ACCEL);
    float hx = tg.x + tg.vx * k, hy = tg.y + tg.vy * k;
    hx = hx < tg.fmin + tg.margin ? tg.fmin + tg.margin : (hx > tg.fmax - tg.margin ? tg.fmax - tg.margin : hx);
    hy = hy < tg.rmin + tg.margin ? tg.rmin + tg.margin : (hy > tg.rmax - tg.margin ? tg.rmax - tg.margin : hy);
    *x = hx;
    *y = hy;
}

/* 안전 규칙이나 노트북 명령으로 날기를 그만두거나 바꿀 때: TT-D-ERG 와 계단 시험을 끈다 (fcl.h 의 9).
 * why: 1 LAND, 2 그만(op 6), 3 정밀 착륙, 4 모드·시동, 5 UWB 보정 끔(op 9), 6 합치기 멈춤 */
static void tg_modes_off(int why)
{
    if (td.mode != TTD_OFF) {
        event("ttd_off", why, td.mode);
        td.mode = TTD_OFF;
        td.due = false;
        td.final_status = true;            /* 노트북에 꺼짐을 한 번 알린다 */
    }
    if (st.on) {
        event("tg_step_abort", why, 0);
        st.on = false;
    }
}

/* 보드가 LAND 를 낸다: 100 ms 간격 3번, 그 뒤에도 FC 가 시동 + GUIDED 면 1 s 마다 다시 (fcl_tick) */
static void tg_land(const char *why, long a, long b, uint32_t now_ms)
{
    event(why, a, b);
    tg_modes_off(1);
    tg.state = TGS_OFF;
    tg.brake = false;
    tg.land_latch = true;
    tg.land_ms = now_ms;
    if (g.land_left < LAND_REPEATS) {
        g.land_left = LAND_REPEATS;
    }
    g.stop_left = 0;                   /* 대본의 기체 기준 속도 0 과 섞이지 않게 */
    g.repeat_ms = now_ms - REPEAT_MS;
}

/* 제어를 놓되 FC 가 마지막 속도로 가지 않게 속도 0 을 얼마간 보낸다 (fcl_tick) */
static void tg_brake(uint32_t now_ms)
{
    tg_modes_off(2);
    tg.state = TGS_OFF;
    tg.brake = true;
    tg.brake_ms = now_ms;
    tg.brake_sent_ms = now_ms - TG_BRAKE_EVERY_MS;
}

/* 정밀 착륙 시작. at_target: 지금 목표로 가면서 내려온다. 아니면 그 자리에 멈추며 내려온다 */
static void tg_descend(bool at_target, uint32_t now_ms)
{
    if (td.mode != TTD_OFF || st.on) {
        at_target = false;                 /* TT-D-ERG·계단 시험 중이면 그만두고 그 자리에 멈추며 (fcl.h 의 9) */
    }
    tg_modes_off(3);
    if (!at_target) {
        tg_hold_point(&tg.tx, &tg.ty);
        tg.arrived = false;
    }
    tg.h = tg_height(now_ms);
    const float h = tg.h > 0.0f ? tg.h : 0.0f;
    /* 0.5 m 까지는 0.3 m/s, 그 아래는 0.15 m/s 로 걸리는 시간 + 4 s (옆으로 밀려 잠깐 멈추는 몫 포함) */
    const float fast = h > TG_DESCEND_SLOW_H ? h - TG_DESCEND_SLOW_H : 0.0f;
    const float slow = h < TG_DESCEND_SLOW_H ? h : TG_DESCEND_SLOW_H;
    const uint32_t max_ms = (uint32_t)((fast / TG_DESCEND_V + slow / TG_DESCEND_SLOW_V) * 1000.0f) + 4000U;
    tg.descend_max_ms = max_ms < TG_DESCEND_MAX_MS ? max_ms : TG_DESCEND_MAX_MS;
    tg.state = TGS_DESCEND;
    tg.descend_ms = tg.go_ms = now_ms;
    tg.slow = tg.paused = false;
    event("tg_descend", to_mm(tg.h), at_target);
}

/* ------------------------------------------------------------------ TT-D-ERG 의 도움 함수 (fcl.h 의 9) */
static void ttd_defaults(void)
{
    tc.R_a = 0.25f;
    tc.a_max = 1.0f;
    tc.v_max = 0.5f;
    tc.lag = 0.35f;
    tc.t_lead = 0.6f;
    tc.slew = 1.0f;
    ttd_param_room();
    (void)ttd_step_clamp_set(TTD_STEP_IMPLICIT);   /* 검토 A: 목표 근처에서 p^v 가 p^r 을 건너 뛰지 않게 (ttderg_impl.inc) */
}

/* op 14: 번호 idx 에 값 v. 범위 밖이면 false (바꾸지 않음) */
static bool ttd_set(int idx, float v)
{
    if (idx == 20) {
        ttd_param_paper();                 /* 다섯 값만 (step_clamp 는 그대로) */
        return true;
    }
    if (idx == 21) {
        ttd_defaults();
        return true;
    }
    if (idx == 22) {                       /* 검토 A: 2 목표 항 거꾸로 풂 (기본), 1 검토 쪽 안 B, 0 시뮬레이터 v2 그대로 (비교 시험용) */
        return (v == 0.0f || v == 1.0f || v == 2.0f) && ttd_step_clamp_set((int)v) == 0;
    }
    if (idx >= 4 && idx <= 8) {
        return isfinite(v) && ttd_param_set((unsigned)(idx - 4), (double)v) == 0;
    }
    static const float lo[] = { 0.10f, 0.2f, 0.05f, 0.02f, 0, 0, 0, 0, 0, 0.1f, 0.2f };
    static const float hi[] = { 1.0f, 1.5f, TG_SPEED_MAX, 1.0f, 0, 0, 0, 0, 0, 1.5f, 3.0f };
    if (idx < 0 || idx > 10 || !(v >= lo[idx] && v <= hi[idx])) {
        return false;                      /* NaN 도 여기서 */
    }
    float *const slot[] = { &tc.R_a, &tc.a_max, &tc.v_max, &tc.lag, NULL, NULL, NULL, NULL, NULL, &tc.t_lead, &tc.slew };
    *slot[idx] = v;
    return true;
}

/* v3.7b 검토 2: 날고 있음 (보내는 쪽). 보드가 제어 중 (날기, 내려오기), 보드가 LAND 를 냄, 또는 시동 + 높이 0.2 m 넘음
 * (op 6 뒤 GUIDED 로 떠 있음, 조종기 LOITER, FC 의 LAND 로 내려오는 중). v3.7 은 제어 중일 때만이라 이웃이 이런 기체를
 * 바닥으로 보고 곧게 지나갔다 (검토 probe_air). FC 가 끊기면 마지막 시동·높이로 본다 (날고 있다고 보는 쪽) */
static bool tg_airborne(uint32_t now_ms)
{
    return tg.state == TGS_FLY || tg.state == TGS_DESCEND || tg.land_latch ||
           (g.armed && tg_height(now_ms) > TG_AIR_H_M);
}

/* v3.7b 검토 2: 이웃 상태 기록이 날고 있음인가 (받는 쪽): CONTROL, LANDING, 상태 3, 또는 높이 > 200 mm.
 * v3.7b 2차 검토: 높이는 상태 3 을 모르는 v3.7 이전 보드 (기록 [22] 에 UWBF_SX_AIR 가 없음) 가 op 6 뒤·조종기로 떠 있을 때만
 * 쓴다. v3.7b 보드는 시동 + 0.2 m 넘음을 상태 3 으로 알리므로, 상태 3 이 아닌데 높이만 높은 것 (시동 꺼진 바닥 기체의
 * 거리 센서·EKF 밀림) 을 날고 있음으로 보면 도는 TT-D-ERG 가 모두 멈췄다 (검토 pGround). 보드만 시험 (RAW_UWB, 켠 뒤 FC 를
 * 못 본 보드) 의 높이는 잰 값이 아니라 정해 둔 안테나 높이 (TAGF_BENCH_HEIGHT_MM 1.0 m) 라 판과 상관없이 보지 않는다
 * (시험 보드 하나가 켜져 있으면 모든 기체의 TT-D-ERG 시작과 곧은 op 3 이 막혔다, 검토 bench1·bench2·benchapp2) */
static bool nbr_state_air(const struct uwbf_state *s)
{
    const bool by_height = !(s->ext & UWBF_SX_AIR) && !(s->flags & UWBF_ST_RAW_UWB) && s->h > UWBF_AIR_H_MM;
    return (s->flags & (UWBF_ST_CONTROL | UWBF_ST_LANDING)) != 0U || s->state == UWBF_SS_AIR || by_height;
}

/* 이웃 관 기록이 날고 있음인가: AIR 또는 LANDING */
static bool nbr_tube_air(uint8_t flags)
{
    return (flags & (UWBF_TB_AIR | UWBF_TB_LANDING)) != 0U;
}

/* v3.7b 검토 5: 내 번호를 쓰는 다른 보드를 10 s 안에 들었다 */
static bool nbr_own_conflict(uint32_t now_ms)
{
    return nb.own_seen && (int32_t)(now_ms - nb.own_ms) < (int32_t)NBR_OWN_MS;
}

/* v3.7b 검토 6: 상태 기록이 없는 방송 (v3.6 전 펌웨어의 빈 무늬, 깨진 기록) 을 2 s 안에, 이어서 2번 넘게 보낸 이웃 번호 (없으면 -1).
 * 그런 기체는 위치도 관도 없어 피할 수 없다: op 13 시작을 막는다 (op 3 은 막지 않음) */
static int nbr_legacy_id(uint32_t now_ms)
{
    for (unsigned id = 0; id < UWBF_TAGS; ++id) {
        if (id != g.id && nb.legacy_run[id] >= NBR_LEGACY_RUN &&
            (int32_t)(now_ms - nb.legacy_ms[id]) < (int32_t)NBR_LEGACY_MS) {
            return (int)id;
        }
    }
    return -1;
}

/* 받아 둔 이웃 관 가운데 within_ms 안에 받은 수 */
static unsigned ttd_fresh_tubes(uint32_t now_ms, uint32_t within_ms)
{
    unsigned n = 0;
    for (unsigned id = 0; id < UWBF_TAGS; ++id) {
        n += id != g.id && tb.have[id] && (int32_t)(now_ms - tb.rx_ms[id]) < (int32_t)within_ms;
    }
    return n;
}

/* 검토 D: within_ms 안에 관을 받은 이웃 번호 (비트 k = 태그 k) */
static unsigned ttd_fresh_mask(uint32_t now_ms, uint32_t within_ms)
{
    unsigned m = 0;
    for (unsigned id = 0; id < UWBF_TAGS; ++id) {
        if (id != g.id && tb.have[id] && (int32_t)(now_ms - tb.rx_ms[id]) < (int32_t)within_ms) {
            m |= 1U << id;
        }
    }
    return m;
}

/* 검토 D: 날고 있다고 알린 이웃 (상태 기록, 500 ms 안에 받음) 가운데 관을 1 s 안에 못 받은 것의 번호 (없으면 -1).
 * TT-D-ERG 는 관으로만 이웃을 피하므로 그런 이웃이 있으면 시작하지 않는다. VALID 가 아닌 이웃 (FC 만으로 나는 기체 등,
 * 지도 위치가 없음) 도 센다: 피할 수 없는 기체가 날고 있다. v3.7b 검토 2: '날고 있음' = nbr_state_air (전에는 CONTROL 만) */
static int ttd_unheld_flyer(uint32_t now_ms)
{
    const unsigned fresh = ttd_fresh_mask(now_ms, TTD_FRESH_TUBE_MS);
    for (unsigned id = 0; id < UWBF_TAGS; ++id) {
        if (id == g.id || !nb.have[id] || (int32_t)(now_ms - nb.n[id].rx_ms) > (int32_t)NBR_GET_MS) {
            continue;
        }
        if (nbr_state_air(&nb.n[id].s) && !(fresh & (1U << id))) {
            return (int)id;
        }
    }
    return -1;
}

/* 검토 B: 날고 있는 이웃의 번호 (없으면 -1), since_ms = 그 기록을 받은 지. 그런 이웃이 있으면 피하지 않는 이동
 * (TT-D-ERG 가 아닌 op 3, op 12) 을 받지 않는다.
 * v3.7b 검토 1: 이웃마다 마지막 기록 하나로 본다 (상태와 관 가운데 나중 것, 같은 방송 = 같은 받은 때 이면 둘 다). 그것이
 * 10 s (NBR_HEARD_MS) 안이고 날고 있다고 하면 날고 있음. 그 뒤로 기록이 안 와도 (앵커 1 Poll 이 끊기면 이웃 기록도 안 온다)
 * 10 s 는 쥔다 (v3.7 은 2 s 뒤 풀어서 Poll 이 끊긴 동안 떠 있는 이웃 옆으로 곧게 갔다, 검토 p1_a1loss).
 * 날고 있지 않다는 새 기록 (내려앉아 시동 꺼짐) 은 바로 푼다.
 * v3.7b 2차 검토: 같은 방송 = 받은 프레임이 같음 (받은 때 ms 는 보드에서 flight_neighbors / flight_tubes 가 따로 읽어 1 ms
 * 어긋날 수 있다: 그러면 관만 보아 v3.7 보드 (관에 AIR 없음) 의 높이 규칙을 놓쳤다) */
static int ttd_air_neighbor(uint32_t now_ms, uint32_t *since_ms)
{
    for (unsigned id = 0; id < UWBF_TAGS; ++id) {
        if (id == g.id || (!nb.have[id] && !tb.have[id])) {
            continue;
        }
        const int32_t skew = nb.have[id] && tb.have[id] ? (int32_t)(nb.n[id].rx_ms - tb.rx_ms[id]) : 0;
        const bool same = nb.have[id] && tb.have[id] && nb.n[id].rx_frame == tb.rx_frame[id] &&
                          (skew < 0 ? -skew : skew) < (int32_t)(g.frame_us / 1000U);
        const bool use_s = nb.have[id] && (!tb.have[id] || same || skew >= 0);
        const bool use_t = tb.have[id] && (!nb.have[id] || same || skew <= 0);
        const bool air = (use_s && nbr_state_air(&nb.n[id].s)) || (use_t && nbr_tube_air(tb.flags[id]));
        const int32_t ago = (int32_t)(now_ms - (use_s ? nb.n[id].rx_ms : tb.rx_ms[id]));
        if (air && ago < (int32_t)NBR_HEARD_MS) {
            *since_ms = (uint32_t)(ago > 0 ? ago : 0);
            return (int)id;
        }
    }
    return -1;
}

/* v3.7b 검토 1: 피하지 않는 이동 (op 3, op 12) 을 막을 이웃 (없으면 -1). ttd_air_neighbor 에 더해, 제어 계산 (앵커 1 Poll)
 * 이 200 ms 넘게 없으면 (이웃 소식도 안 옴) 10 s 안에 한 번이라도 날고 있다고 알린 이웃이 있으면 막는다 */
static int tg_straight_block(uint32_t now_ms, uint32_t *since_ms)
{
    const int air = ttd_air_neighbor(now_ms, since_ms);
    if (air >= 0 || (g.have_control && (uint32_t)(now_ms - g.control_ms) <= TTD_NOFRAME_AIR_MS)) {
        return air;
    }
    for (unsigned id = 0; id < UWBF_TAGS; ++id) {
        const int32_t ago = (int32_t)(now_ms - nb.air_ms[id]);
        if (id != g.id && nb.air_seen[id] && ago < (int32_t)NBR_HEARD_MS) {
            *since_ms = (uint32_t)(ago > 0 ? ago : 0);
            return (int)id;
        }
    }
    return -1;
}

/* v3.7b 검토 3: TT-D-ERG 가 아닌 곧은 이동 (op 3, op 12 계단 시험) 은 날고 있는 이웃이 없을 때만 받는다. 가는 중에 날고 있는
 * 이웃이 나타나면 (이웃이 이륙함, 들리기 시작함) 그 자리에 멈춘다 (E tg_goto_nbr_hold / tg_step_abort 8). tg_step 이 부른다 */
static void tg_straight_guard(uint32_t now_ms)
{
    if (td.mode != TTD_OFF || !(st.on || (tg.straight && !tg.arrived))) {
        return;
    }
    uint32_t ago = 0;
    const int air = ttd_air_neighbor(now_ms, &ago);
    if (air < 0) {
        return;
    }
    if (st.on) {
        st.on = false;
        event("tg_step_abort", 8, air);
    } else {
        event("tg_goto_nbr_hold", air, (long)ago);
    }
    tg_hold_point(&tg.tx, &tg.ty);
    tg.arrived = false;
    tg.near = false;
    tg.nbr_hold = true;                    /* v3.7b 2차 검토: TGOTO 표시 TGF_NBR_HOLD (노트북이 받은 목표와 달라졌음) */
}

/* v3.7b 검토 5: 내 번호를 쓰는 기록 (what 0 상태, 1 관) 을 들음. 겹침마다 E nbr_own_id 한 번 (10 s 안 들리면 다음 겹침).
 * 막기 (op 2, 13 거절, 표시) 는 바로. E 줄은 이웃 소식 E 줄처럼 줄 고리에 6칸 넘게 빌 때만 (못 쓰면 다음 기록 때, 30~120 ms) */
static void nbr_own_id(int what, uint32_t now_ms)
{
    nb.own_ms = now_ms;
    nb.own_seen = true;
    if (!nb.own_on && event_spare("nbr_own_id", what, 0)) {
        nb.own_on = true;
    }
}

/* TT-D-ERG 를 그만두고 점 이동 제어로 그 자리에 멈춘다 (날기는 그대로). why = E 줄 이름 */
static void ttd_leave(const char *why, long a, long b)
{
    if (td.mode == TTD_OFF) {
        return;
    }
    event(why, a, b);
    td.mode = TTD_OFF;
    td.due = false;
    td.final_status = true;
    if (tg.state == TGS_FLY) {
        tg_hold_point(&tg.tx, &tg.ty);
        tg.arrived = false;
        tg.near = false;
    }
}

/* 기다림 -> 돎 (fcl_control, 시작 조건이 된 프레임) */
static void ttd_begin(uint32_t frame, unsigned have, uint32_t now_ms)
{
    tg_update_map();
    /* v3.7b 2차 검토: op 13 (R_a + 5 cm) 보다 작은 R_a + 2 cm (이력). E ttd_fail 3 의 b = 걸린 축의 값: x mm (앞뒤 벽,
     * 또는 위치가 늦음), y 축이면 100000 + y mm (전에는 늘 x) */
    const float inset = tc.R_a + TTD_BEGIN_INSET_M;
    const bool pos_new = fresh(g.have_position, g.position_ms, now_ms, TG_POS_HOLD_MS);
    const bool x_ok = tg.x >= tg.fmin + inset && tg.x <= tg.fmax - inset;
    if (!pos_new || !in_fence(tg.x, tg.y, inset)) {
        ttd_leave("ttd_fail", TTD_FAIL_WALL, !pos_new || !x_ok ? to_mm(tg.x) : 100000L + to_mm(tg.y));
        return;
    }
    td.mode = TTD_RUN;
    td.pv[0] = tg.x;
    td.pv[1] = tg.y;
    td.a[0] = td.a[1] = 0.0;
    td.pr[0] = td.have_goal ? td.goal[0] : tg.x;
    td.pr[1] = td.have_goal ? td.goal[1] : tg.y;
    tg.tx = (float)td.pr[0];
    tg.ty = (float)td.pr[1];
    tg.arrived = td.arrived = td.near = td.frozen = false;
    td.have_out = false;
    td.unheld_on = td.unheld_hold = td.unheld_resume = td.goal_dropped = td.pv_still = false;   /* v3.7b 검토 4, 10 */
    td.unheld_id = -1;
    td.unheld_mask = 0;
    td.step_ms = now_ms - (uint32_t)(TTD_DT * 1000.0 + 0.5);   /* 첫 걸음의 간격 = 한 프레임 */
    td.due = true;
    event("ttd_start", (long)frame, (long)have);
    if (td.start_frame != 0U && frame != td.start_frame) {
        event("ttd_late", (long)(frame - td.start_frame), (long)td.start_frame);
    }
}

/* v3.7b 검토 4: TT-D-ERG 가 도는 중 관 없이 나는 이웃 (ttd_unheld_flyer: 상태는 들리고 날고 있는데 1 s 안에 관이 없음) 이
 * 1 s 넘게 이어지면 p^r = 지금 자리 (TT-D-ERG 중 op 4 처럼, 피하기는 계속). E ttd_unheld (번호, 그 이웃의 표시) 는 그때 한 번.
 * 그 이웃이 관을 다시 보내거나 날지 않게 될 때까지 TGOTO 표시 TGF_TTD_UNHELD, TT-D-ERG 의 op 3 은 거절 (이유 13).
 * v3.7b 2차 검토: 멈춘 동안은 도착을 세지 않는다 (ttd_compute: 전에는 멈춘 자리에서 E ttd_arrived, TGOTO 도착 32 가 나서
 * 노트북이 목표 1.2 m 앞을 도착으로 보았다). 풀리면 (그 이웃의 관이 1 s 안에 옴 / 날지 않는다는 새 기록) 멈추기 전 p^r
 * (노트북 목표) 로 되돌린다 (그사이 op 4 를 받았으면 그대로). 그 이웃이 조용해지면 (상태 기록이 500 ms 넘게 안 옴: 어디 있는지
 * 모름) 마지막 기록부터 10 s (NBR_HEARD_MS) 동안 멈춘 채로 있고, 그 뒤에는 표시만 풀고 되돌리지 않는다 (p^r = 멈춘 자리,
 * 노트북이 op 3 / op 4 를 보낼 때까지 도착을 세지 않음: td.goal_dropped).
 * E ttd_unheld_end (번호, 1 관이 옴 / 2 내려앉음 / 3 10 s 조용, 되돌렸으면 + 10) */
static void ttd_unheld_watch(uint32_t now_ms)
{
    const int fl = ttd_unheld_flyer(now_ms);
    if (fl < 0) {
        if (td.unheld_hold) {
            /* 멈춘 동안 막았던 이웃 (td.unheld_mask) 마다: 1 관이 옴, 2 내려앉음 (새 기록), 3 10 s 조용, 0 아직 조용 (10 s 안) */
            unsigned worst = 1U;
            int last = td.unheld_id;
            for (unsigned id = 0; id < UWBF_TAGS; ++id) {
                if (!(td.unheld_mask & (1U << id))) {
                    continue;
                }
                const bool tube = tb.have[id] && (int32_t)(now_ms - tb.rx_ms[id]) < (int32_t)TTD_FRESH_TUBE_MS;
                const int32_t since = nb.have[id] ? (int32_t)(now_ms - nb.n[id].rx_ms) : (int32_t)NBR_HEARD_MS;
                const bool ground = nb.have[id] && since <= (int32_t)NBR_GET_MS && !nbr_state_air(&nb.n[id].s);
                const unsigned how = tube ? 1U : ground ? 2U : since >= (int32_t)NBR_HEARD_MS ? 3U : 0U;
                if (how == 0U) {
                    return;                 /* 조용해짐: 10 s 동안 멈춘 채로 (표시, op 3 거절 그대로) */
                }
                if (how > worst) {
                    worst = how;
                    last = (int)id;
                }
            }
            const bool back = td.unheld_resume && worst < 3U;
            if (back) {
                td.pr[0] = td.unheld_goal[0];
                td.pr[1] = td.unheld_goal[1];
                tg.tx = (float)td.pr[0];
                tg.ty = (float)td.pr[1];
                td.arrived = td.near = tg.arrived = false;
            }
            td.goal_dropped = td.unheld_resume && !back;   /* 멈춘 자리는 노트북 목표가 아님: 도착이라 하지 않는다 */
            event("ttd_unheld_end", (long)last, (long)worst + (back ? 10L : 0L));
        }
        td.unheld_on = td.unheld_hold = td.unheld_resume = false;
        td.unheld_id = -1;
        td.unheld_mask = 0;
        return;
    }
    if (td.unheld_hold) {
        td.unheld_id = (int8_t)fl;          /* 지금 막는 이웃 (TTD [13]) */
        td.unheld_mask |= (uint8_t)(1U << fl);
        return;
    }
    if (!td.unheld_on) {
        td.unheld_on = true;
        td.unheld_ms = now_ms;
        return;
    }
    if ((uint32_t)(now_ms - td.unheld_ms) <= TTD_UNHELD_MS) {
        return;
    }
    td.unheld_hold = true;
    td.unheld_id = (int8_t)fl;
    td.unheld_mask = (uint8_t)(1U << fl);
    td.unheld_resume = true;
    td.unheld_goal[0] = td.pr[0];
    td.unheld_goal[1] = td.pr[1];
    tg_update_map();
    td.pr[0] = tg.tx = tg.x;
    td.pr[1] = tg.ty = tg.y;
    td.arrived = td.near = tg.arrived = false;
    event("ttd_unheld", fl, (long)nb.n[fl].s.flags);
}

/* 프레임마다 (fcl_control 끝): 기다리는 중이면 시작 조건을 보고, 도는 중이면 이번 프레임의 걸음을 맡긴다 */
static void ttd_frame(uint32_t frame, uint32_t now_ms)
{
    if (td.mode == TTD_OFF) {
        return;
    }
    if (tg.state != TGS_FLY) {
        tg_modes_off(4);
        return;
    }
    if (td.mode == TTD_WAIT) {
        const unsigned have = ttd_fresh_tubes(now_ms, TTD_FRESH_TUBE_MS);
        /* 검토 D: 수 (b) 에 더해 정한 이웃 (d 비트) 이 모두 1 s 안에 관을 보냈고, 날고 있다고 알린 이웃 가운데 관이 없는 것이
         * 없어야 시작 (다른 기체의 관으로 수를 채우거나, 피할 수 없는 기체 옆에서 시작하지 않게).
         * v3.7b 검토 6: 상태 기록이 없는 옛 이웃 (2 s 안) 도 관 없이 나는 이웃으로 친다 (날고 있는지 모름: 막는 쪽으로) */
        const unsigned missing = td.need_mask & ~ttd_fresh_mask(now_ms, TTD_FRESH_TUBE_MS);
        const int flyer = ttd_unheld_flyer(now_ms);
        const int legacy = flyer < 0 ? nbr_legacy_id(now_ms) : -1;
        const bool ready = have >= td.need && missing == 0U && flyer < 0 && legacy < 0;
        const bool frame_ok = td.start_frame == 0U || (int32_t)(frame - td.start_frame) >= 0;
        if (ready && frame_ok) {
            ttd_begin(frame, have, now_ms);
        } else if (!ready && (uint32_t)(now_ms - td.wait_ms) > TTD_WAIT_MS) {
            /* b = 모자란 수면 b, 정한 이웃이 없으면 2000 + 없는 비트, 관 없이 나는 이웃이면 3000 + 번호,
             * v3.7b: 옛 이웃이면 4000 + 번호 */
            ttd_leave("ttd_wait_timeout", (long)have,
                      have < td.need ? (long)td.need : missing != 0U ? 2000L + (long)missing
                      : flyer >= 0 ? 3000L + flyer : 4000L + legacy);
        } else if (!ready && have >= td.need && !td.wait_logged) {
            td.wait_logged = true;                  /* 수는 됐는데 막힘: 무엇이 막는지 한 번 남긴다 */
            if (missing != 0U) {
                event("ttd_wait_mask", (long)missing, (long)have);
            } else if (flyer >= 0) {
                event("ttd_wait_nbr", (long)flyer, (long)nb.n[flyer].s.flags);
            } else {
                event("ttd_wait_legacy", (long)legacy, (long)nb.legacy_why[legacy]);   /* 이유 1 머리·판, 2 CRC */
            }
        } else if (td.start_frame != 0U && (int32_t)(td.start_frame - frame) > (int32_t)TTD_START_AHEAD_FRAMES) {
            ttd_leave("ttd_wait_timeout", (long)have, 1000L + (long)td.need);   /* 앵커 1 이 다시 켜짐 (프레임 번호가 처음부터) */
        }
        return;
    }
    ttd_unheld_watch(now_ms);
    td.due = true;
}

/* 이웃(새 상태)과 가상 장애물까지 가장 작은 틈 m: 중심 거리 - 2 R_a, 장애물은 거리 - R_o - R_a. 없으면 99 */
static float ttd_min_gap(uint32_t now_ms)
{
    float best = 99.0f;
    for (unsigned id = 0; id < UWBF_TAGS; ++id) {
        struct fcl_neighbor n;
        if (id == g.id || !fcl_neighbor_get((uint8_t)id, &n, now_ms) || !(n.s.flags & UWBF_ST_VALID) ||
            !(n.s.flags & (UWBF_ST_FUSED | UWBF_ST_RAW_UWB))) {
            continue;
        }
        const float d = hypotf(tg.x - (float)n.s.x * 0.001f, tg.y - (float)n.s.y * 0.001f) - 2.0f * tc.R_a;
        best = d < best ? d : best;
    }
    for (unsigned k = 0; k < td.n_obs; ++k) {
        const float d = hypotf(tg.x - td.obs[k][0], tg.y - td.obs[k][1]) - td.obs[k][2] - tc.R_a;
        best = d < best ? d : best;
    }
    return best;
}

/* TT-D-ERG 한 걸음 (프레임마다 한 번, tg_step). 지도 좌표의 FC 속도 명령 (want, 자르기 전) 을 돌려준다. 실패면 false.
 * 명령 바꾸기 (fcl.h 의 9, 닫힌 고리 모의시험으로 고름): FC 명령 = FC 가 보는 속도 + t_lead x u (u 는 a_max 로 자름) */
static bool ttd_compute(uint32_t now_ms, float *want_f, float *want_r)
{
    const uint32_t dt_ms = now_ms - td.step_ms;
    const double dt_a = (double)(dt_ms < 10U ? 10U : dt_ms > 60U ? 60U : dt_ms) * 0.001;   /* 지연 상태는 실제 간격 */
    td.step_ms = now_ms;
    float rx = 0.0f, ry = 0.0f;
    ufuse_drift_rate(&rx, &ry);            /* tg.vx = FC 속도(지도로 돌림) + rx. FC 가 보는 속도 = tg.vx - rx */
    td_in.dt = TTD_DT;
    td_in.a_max = tc.a_max;
    td_in.lag = tc.lag;
    td_in.R_a = tc.R_a;
    td_in.v_max = tc.v_max < tg.speed ? tc.v_max : tg.speed;
    for (unsigned i = 0; i < 2U; ++i) {
        td_in.pv[i] = td.pv[i];
        td_in.pr[i] = td.pr[i];
        td_in.a[i] = td.a[i];
    }
    td_in.q[0] = tg.x;
    td_in.q[1] = tg.y;
    td_in.v[0] = tg.vx;
    td_in.v[1] = tg.vy;
    td_in.wall_lo[0] = tg.fmin;
    td_in.wall_hi[0] = tg.fmax;
    td_in.wall_lo[1] = tg.rmin;
    td_in.wall_hi[1] = tg.rmax;
    td_in.wall_mask = TTD_WALL_X_LO | TTD_WALL_X_HI | TTD_WALL_Y_LO | TTD_WALL_Y_HI;
    unsigned m = 0;
    for (unsigned id = 0; id < UWBF_TAGS && m < TTD_NMAX; ++id) {
        if (id != g.id && tb.have[id]) {
            for (unsigned k = 0; k < 5U; ++k) {
                td_in.held[m][k] = tb.t[id][k];
            }
            ++m;
        }
    }
    for (unsigned k = 0; k < td.n_obs && m < TTD_NMAX; ++k, ++m) {
        /* 가상 장애물 = 서 있는 이웃 {c, c, R_o - R_a} (시뮬레이터 쪽 1-4) */
        td_in.held[m][0] = td_in.held[m][2] = td.obs[k][0];
        td_in.held[m][1] = td_in.held[m][3] = td.obs[k][1];
        td_in.held[m][4] = (double)td.obs[k][2] - (double)tc.R_a;
    }
    td_in.n_held = m;
    if (ttd_tick_d(&td_in, &td_out) != 0) {
        ++td.fails;
        ttd_leave("ttd_fail", TTD_FAIL_TICK, (long)m);
        return false;
    }
    bool finite = isfinite(td_out.pv_next[0]) && isfinite(td_out.pv_next[1]) && isfinite(td_out.u[0]) &&
                  isfinite(td_out.u[1]) && !isnan(td_out.delta);
    for (unsigned k = 0; k < 5U; ++k) {
        finite = finite && isfinite(td_out.own[k]);
    }
    if (!finite) {
        ++td.fails;
        ttd_leave("ttd_fail", TTD_FAIL_NAN, (long)m);
        return false;
    }
    double ux = td_out.u[0], uy = td_out.u[1];
    const double un = hypot(ux, uy);
    if (un > tc.a_max) {
        ux *= tc.a_max / un;
        uy *= tc.a_max / un;
    }
    /* 지연 상태: a <- e^(-dt/lag) a + (1 - e^(-dt/lag)) u (자른 값) */
    const double k = exp(-dt_a / (double)tc.lag);
    td.a[0] = k * td.a[0] + (1.0 - k) * ux;
    td.a[1] = k * td.a[1] + (1.0 - k) * uy;
    /* v3.7b 검토 10: p^v 가 섰나 (걸음 < 1 mm 이고 delta > 0.5: 목표 쪽 끌림과 장애물·이웃·벽 항이 맞서 선 자리.
     * delta 가 0 근처라 (막혀) 얼어붙거나 기는 것은 선 것이 아님, TTD_SETTLE_DELTA) */
    if (td_out.delta > TTD_SETTLE_DELTA &&
        hypot(td_out.pv_next[0] - td.pv[0], td_out.pv_next[1] - td.pv[1]) < TTD_SETTLE_M) {
        if (!td.pv_still) {
            td.pv_still = true;
            td.still_ms = now_ms;
        }
    } else {
        td.pv_still = false;
    }
    td.pv[0] = td_out.pv_next[0];
    td.pv[1] = td_out.pv_next[1];
    td.u[0] = (float)ux;
    td.u[1] = (float)uy;
    for (unsigned i = 0; i < 5U; ++i) {
        td.own[i] = (float)td_out.own[i];
    }
    td.delta = (float)td_out.delta;
    td.binding = (uint8_t)td_out.binding;
    td.saturated = (uint8_t)td_out.saturated;
    td.n_held = (uint8_t)m;
    td.have_out = true;
    td.out_ms = now_ms;
    ++td.steps;
    td.min_gap = ttd_min_gap(now_ms);
    *want_f = (tg.vx - rx) + tc.t_lead * (float)ux;
    *want_r = (tg.vy - ry) + tc.t_lead * (float)uy;
    /* 도착: 0.1 m/s 아래가 0.5 s 이어지고, 그동안 (가) 요청 목표 p^r 10 cm 안, 또는 (나, v3.7b 검토 10) 기준점 p^v 10 cm 안
     * + p^v 가 0.5 s 넘게 섬 (장애물·이웃·벽 옆 목표: p^v 가 p^r 에서 약 0.1 m 떨어져 서서 (가) 로는 도착하지 못했다).
     * E ttd_arrived (|q - p^r| mm, |p^v - p^r| mm). v3.7 의 b 는 이어진 ms 였다.
     * v3.7b 2차 검토: 관 없이 나는 이웃 때문에 p^r 을 멈춘 동안 (td.unheld_hold), 그 이웃이 조용해져 되돌리지 않고 푼 뒤
     * 노트북의 다음 op 3·4 까지 (td.goal_dropped) 는 세지 않는다 (멈춘 자리는 노트북 목표가 아님) */
    const float dpr = hypotf((float)td.pr[0] - tg.x, (float)td.pr[1] - tg.y);
    if (td.unheld_hold || td.goal_dropped) {
        td.near = false;
    } else if (!td.arrived) {
        const bool at_goal = dpr < TTD_ARRIVE_M;
        const bool at_pv = td.pv_still && hypotf((float)td.pv[0] - tg.x, (float)td.pv[1] - tg.y) < TTD_ARRIVE_M;
        if ((at_goal || at_pv) && hypotf(tg.vx, tg.vy) < TTD_ARRIVE_V) {
            if (!td.near) {
                td.near = true;
                td.near_ms = now_ms;
            } else if ((uint32_t)(now_ms - td.near_ms) >= TTD_ARRIVE_DWELL_MS &&
                       (at_goal || (uint32_t)(now_ms - td.still_ms) >= TTD_SETTLE_MS)) {
                td.arrived = tg.arrived = true;
                event("ttd_arrived", to_mm(dpr),
                      to_mm(hypotf((float)(td.pv[0] - td.pr[0]), (float)(td.pv[1] - td.pr[1]))));
            }
        } else {
            td.near = false;
        }
    }
    /* 기준점이 오래 멈춤 (delta <= 0): 기록만 (노트북이 목표를 바꾸거나 멈춤) */
    if (!(td_out.delta > 0.0)) {
        if (!td.frozen) {
            td.frozen = true;
            td.frozen_logged = false;
            td.frozen_ms = now_ms;
        } else if (!td.frozen_logged && (uint32_t)(now_ms - td.frozen_ms) > TTD_FROZEN_MS) {
            td.frozen_logged = true;
            event("ttd_frozen", td.binding, td.n_held);
        }
    } else {
        td.frozen = false;
    }
    return true;
}

/* op 12 계단 응답 시험의 이번 걸음 속도 (지도, 축 하나). 끝났으면 false (그 자리에 멈춤으로 넘어감) */
static bool tg_step_test(uint32_t now_ms, float *want_f, float *want_r)
{
    const float t = (float)(uint32_t)(now_ms - st.t0_ms) * 0.001f;
    float v = 0.0f;
    if (t < st.dur) {
        v = st.acc * t;
    } else if (t < 2.0f * st.dur) {
        v = st.acc * (2.0f * st.dur - t);
    } else if (t >= 2.0f * st.dur + (float)TG_STEP_HOLD_MS * 0.001f) {
        st.on = false;
        const float moved = st.axis == 0 ? tg.x - st.x0 : tg.y - st.y0;
        event("tg_step_end", to_mm(moved), (long)(uint32_t)(now_ms - st.t0_ms));
        tg_hold_point(&tg.tx, &tg.ty);
        tg.arrived = false;
        tg.near = false;
        return false;
    }
    st.v = v;
    *want_f = st.axis == 0 ? v : 0.0f;
    *want_r = st.axis == 1 ? v : 0.0f;
    return true;
}

/* 노트북의 명령: COMMAND_LONG(target_system 251, command 31011), param1 = 무엇, param2~ = 값. COMMAND_ACK 로 답한다 */
static void tgoto_command(const uint8_t *p, uint8_t gcs_sysid, uint8_t gcs_compid, uint32_t now_ms)
{
    const float p1 = get_float(p);
    const int op = (p1 > -0.5f && p1 < 100.5f) ? (int)(p1 + 0.5f) : -1;   /* NaN, 음수는 -1 (모르는 명령) */
    const float a = get_float(p + 4), b = get_float(p + 8), c = get_float(p + 12), d = get_float(p + 16);
    const float e = get_float(p + 20);
    /* 답이 없어 노트북이 다시 보낸 것 (confirmation > 0): 다시 하지 않고 처음 답을 그대로.
     * 판 3 (param7 = token > 0): 최근 8개를 token 으로 알아본다 (다른 명령이 사이에 끼어도). token 없으면 마지막 하나와 값 비교 */
    const float tok = get_float(p + 24);
    const bool has_tok = isfinite(tok) && tok > 0.0f && tok < 16777216.0f;
    if (p[32] != 0) {
        if (has_tok) {
            for (unsigned i = 0; i < TG_CACHE_N; ++i) {
                if (tg.cache[i].used && tg.cache[i].token == tok && tg.cache[i].op == (uint8_t)(op & 0xFF) &&
                    (uint32_t)(now_ms - tg.cache[i].ms) < 2U * TG_RETRY_MS) {
                    event("tg_retry", op, p[32]);
                    send_ack(CMD_TGOTO, tg.cache[i].ok, TG_PROTOCOL, (int)tg.cache[i].param2, gcs_sysid, gcs_compid);
                    return;
                }
            }
            if (tok < tg.max_token) {
                /* 이미 지나간 명령의 늦은 재전송인데 기억에 없다: 다시 하지 않는다 (나중 명령을 덮지 않게) */
                event("tg_retry_old", op, p[32]);
                send_ack(CMD_TGOTO, false, TG_PROTOCOL, (int)((uint32_t)(op & 0xFF) | ((uint32_t)TGD_STATE << 8)),
                         gcs_sysid, gcs_compid);
                return;
            }
        } else if (tg.have_last && memcmp(tg.last_p, p, sizeof(tg.last_p)) == 0 &&
                   (uint32_t)(now_ms - tg.last_cmd_ms) < TG_RETRY_MS) {
            event("tg_retry", op, p[32]);
            send_ack(CMD_TGOTO, tg.last_ok, TG_PROTOCOL, (int)tg.last_param2, gcs_sysid, gcs_compid);
            return;
        }
    }
    const bool hb_ok = fresh(g.fc_seen, g.heartbeat_ms, now_ms, TG_HB_START_MS);
    const bool pos_ok = fresh(g.have_position, g.position_ms, now_ms, FCL_POSITION_FRESH_MS);
    const bool att_ok = fresh(g.have_attitude, g.attitude_ms, now_ms, 2000U);
    const struct ufuse_stats *s = ufuse_get();
    bool ok = false;
    unsigned why = TGD_NONE;
    switch (op) {
    case 0:                                         /* 인사: 이 기능이 있는 판인지 (progress = 판 번호) */
        ok = true;
        if (!tg.tag_mode) {
            tg.tag_mode = true;                     /* 태그 모드: 노트북으로 넘기는 양을 줄이고 상태 메시지를 바로 보낸다 */
            event("tg_mode", TG_PROTOCOL, 0);
        }
        break;
    case 1:                                         /* 시작 자리: 지금 FC 위치·기수를 원점으로, UWB 로 시작 자리를 잡기 시작 */
        /* v3.7b 2차 검토: 번호 겹침이면 op 1 도 거절 (이유 14). 바닥에서 막아야 노트북의 이륙 순서 (op 1 -> 시동 -> 이륙 ->
         * op 2) 가 시동 전에 멈춘다 (전에는 뜬 뒤 op 2 가 거절돼 공중에서 LAND) */
        why = tg.state != TGS_OFF ? TGD_STATE : (!hb_ok || !pos_ok || !att_ok) ? TGD_FC : g.armed ? TGD_ARMED
              : nbr_own_conflict(now_ms) ? TGD_OWN_ID : TGD_NONE;
        ok = why == TGD_NONE;
        if (ok) {
            ufuse_reset();
            ufuse_set_base(g.x, g.y, g.yaw);
            if (tg.uwb_off) {
                ufuse_set_use(false);           /* reset 이 켬으로 돌려 놓으므로 노트북이 끈 것을 다시 */
            }
            tg.home_pending = true;
            tg.home_failed = false;
            tg.home_ms = now_ms;
            tg.home_fixes = tg.home_good = 0;
            tg.script_block = true;             /* 이제부터 점 이동 제어를 쓴다: 앵커 1 대본은 막는다 */
            tg.land_latch = false;              /* 바닥: 지난 비행의 LAND 다시 보내기는 끝 */
            tg.fc_only = false;                 /* v3.7b 검토 7: 지난 비행이 FC 만이었어도 새 비행은 지도에 (상태 VALID, 관) */
            event("tg_home", to_mm(g.x), to_mm(g.y));
            /* 검토 C: 새 비행. 지난 비행의 가상 장애물과 op 14 값을 버린다 (노트북이 op 1 을 받은 뒤 장애물을 다시 보낸다).
             * 바닥 (op 1 은 시동 전에만) 이라 TT-D-ERG 는 꺼져 있다 */
            event("ttd_reset", td.n_obs, 0);
            td.n_obs = 0;
            ttd_defaults();
        }
        break;
    case 2: {                                       /* 시작: 지금 자리를 잡고 제어를 맡는다. a = 1: UWB 없이 (FC 만).
                                                     * b > 0: 그 높이(m)로 오르고 지킨다 (이륙 중 0.3 m 부터 맡을 수 있게) */
        const bool fc_only = a > 0.5f;
        const bool alt_ok = b == 0.0f || (b >= TG_ALT_MIN && b <= TG_ALT_MAX);   /* NaN 은 둘 다 거짓 */
        if (tg.state == TGS_FLY) {
            /* 이미 맡고 있다 (처음 답이 사라져 다시 보낸 것이거나 새 높이). v3.5 검토: 다른 값을 말없이 버리지 않는다.
             * v3.7b 검토 5: 번호 겹침 중에는 거절 (이유 14) */
            why = nbr_own_conflict(now_ms) ? TGD_OWN_ID : fc_only != tg.fc_only ? TGD_STATE : !alt_ok ? TGD_VALUE
                                                                                                    : TGD_NONE;
            ok = why == TGD_NONE;
            if (ok && b != tg.alt_target) {
                tg.alt_target = b;             /* 0 이면 높이를 FC 에 돌려준다. 높이 값을 못 믿게 됐으면(alt_bad) 그대로 FC */
                tg.climbing = tg.alt_dis = false;
                event("tg_alt", to_mm(b), to_mm(tg.h));
            }
            break;
        }
        const bool uwb_ok = fc_only || (s->started && !tg.home_pending && s->tripped == UF_TRIP_NONE &&
                                        fresh(true, s->last_ok_ms, now_ms, TG_START_UWB_MS));
        if (s->has_base && pos_ok) {
            tg_update_map();
        }
        const float h = tg_height(now_ms);
        why = tg.state != TGS_OFF ? TGD_STATE
              : nbr_own_conflict(now_ms) ? TGD_OWN_ID     /* v3.7b 검토 5: 내 번호를 쓰는 다른 보드가 들림 */
              : !alt_ok ? TGD_VALUE
              : (!hb_ok || !pos_ok || !att_ok) ? TGD_FC
              : (!g.armed || g.mode != FCL_MODE_GUIDED) ? TGD_ARMED
              : !s->has_base ? TGD_BASE
              : !uwb_ok ? TGD_UWB
              : (!tg.fence_set || !in_fence(tg.x, tg.y, 0.5f * tg.margin)) ? TGD_FENCE
              : !(h >= TG_START_H_M) ? TGD_HEIGHT
              : (b == 0.0f && fabsf(g.vz) > 0.2f) ? TGD_HEIGHT   /* 높이를 FC 에 맡기는데 아직 오르는 중: 이륙이 끝난 뒤에 */
              : !(fabsf(wrap_pi(g.yaw - ufuse_yaw0())) < TG_START_YAW_RAD) ? TGD_YAW
              : tg.land_latch ? TGD_LANDING
              : g.state == FCL_RUN ? TGD_SCRIPT
              : TGD_NONE;
        ok = why == TGD_NONE;
        if (ok) {
            tg.fc_only = fc_only;
            tg.alt_target = b;
            tg.alt_off = tg_range_ok(now_ms) ? h - (-g.z) : 0.0f;   /* 거리 센서 높이와 FC 높이의 시작 때 차이 */
            tg.alt_bad = tg.alt_dis = tg.climbing = false;
            tg.tx = tg.x;
            tg.ty = tg.y;
            tg.vf = tg.vr = 0.0f;
            tg.arrived = true;
            tg.near = false;
            tg.straight = false;
            tg.stale = false;
            tg.brake = false;
            tg.uwb_out = 0;
            tg.trip_prev = s->tripped;
            tg.state = TGS_FLY;
            tg.start_ms = now_ms;
            tg.step_ms = now_ms - TG_STEP_MIN_MS;
            tg.script_block = true;
            tg.gcs_sp_logged = false;
            tg.gcs_sp_drops = 0;
            tg.stream_logged = false;
            g.stop_left = 0;                    /* 대본의 남은 기체 기준 속도 0 과 섞이지 않게 */
            event("tg_start", to_mm(tg.x), to_mm(tg.y));
            if (b > 0.0f) {
                event("tg_alt", to_mm(b), to_mm(h));
            }
        }
        break;
    }
    case 3: {                                       /* 목표 (a, b) m */
        if (td.mode != TTD_OFF && tg.state == TGS_FLY) {
            /* TT-D-ERG: 요청 목표 p^r. 벽에서 R_a + zeta_w 안쪽이어야 (시뮬레이터 쪽 1-2: 아니면 벽 쪽에서 멈춤) */
            const float wall = tc.R_a + (float)ttd_param.zeta_w;
            why = !in_fence(a, b, wall > tg.margin ? wall : tg.margin) ? TGD_FENCE
                  : (td.mode == TTD_RUN && td.unheld_hold) ? TGD_NEIGHBOR   /* v3.7b 검토 4: 관 없이 나는 이웃 옆에서 멈춤 */
                  : TGD_NONE;
            ok = why == TGD_NONE;
            if (ok) {
                if (td.mode == TTD_WAIT) {
                    td.goal[0] = a;                 /* 기다리는 동안은 그 자리에 (시작할 때 p^r 이 된다) */
                    td.goal[1] = b;
                    td.have_goal = true;
                } else {
                    td.pr[0] = a;
                    td.pr[1] = b;
                    tg.tx = a;
                    tg.ty = b;
                    td.arrived = td.near = tg.arrived = false;
                    td.goal_dropped = false;        /* v3.7b 2차 검토: 노트북이 새 목표를 줌 */
                }
                event("ttd_goto", to_mm(a), to_mm(b));
            }
            break;
        }
        /* 검토 B: TT-D-ERG 가 아닌 점 이동은 피하지 않고 곧게 간다. 날고 있는 이웃이 있으면 받지 않는다
         * (TT-D-ERG 가 끝난 뒤 (ttd_no_frame, ttd_fail, 합치기 멈춤, op 9, op 13 끔) 이웃 옆에서 곧게 가지 않게.
         * op 4·5·6 과 op 13 으로 다시 켜기는 된다. 이웃이 모두 바닥이면 전과 같음).
         * v3.7b 검토 1: 이웃의 마지막 기록을 10 s 쥐고, 앵커 1 Poll 이 끊긴 동안은 10 s 안에 날던 이웃도 (tg_straight_block) */
        uint32_t ago = 0;
        const int air = tg_straight_block(now_ms, &ago);
        why = tg.state != TGS_FLY || st.on ? TGD_STATE : !in_fence(a, b, tg.margin) ? TGD_FENCE
              : air >= 0 ? TGD_NEIGHBOR : TGD_NONE;
        ok = why == TGD_NONE;
        if (why == TGD_NEIGHBOR) {
            event("tg_goto_nbr", air, (long)ago);
        }
        if (ok) {
            tg.tx = a;
            tg.ty = b;
            tg.arrived = false;
            tg.near = false;
            tg.straight = true;                     /* v3.7b 검토 3: 가는 중에 날고 있는 이웃이 나타나면 멈춘다 (tg_step) */
            event("tg_goto", to_mm(a), to_mm(b));
        }
        break;
    }
    case 4:                                         /* 그 자리에 멈춤 (내려오는 중에도: 옆으로만 멈춘다) */
        ok = tg.state == TGS_FLY || tg.state == TGS_DESCEND;
        why = ok ? TGD_NONE : TGD_STATE;
        if (ok && td.mode == TTD_RUN) {
            /* TT-D-ERG: p^r = 지금 자리 (기준점이 거기로 돌아온다. 피하기는 계속).
             * v3.7b 2차 검토: 관 없이 나는 이웃 때문에 멈춘 중이면, 풀려도 멈추기 전 목표로 되돌리지 않는다 */
            tg_update_map();
            td.pr[0] = tg.tx = tg.x;
            td.pr[1] = tg.ty = tg.y;
            td.arrived = td.near = tg.arrived = false;
            td.unheld_resume = td.goal_dropped = false;
            event("ttd_hold", to_mm(tg.x), to_mm(tg.y));
            break;
        }
        if (ok) {
            if (st.on) {
                st.on = false;                      /* 계단 시험을 그만두고 그 자리에 */
                event("tg_step_abort", 0, 0);
            }
            td.have_goal = false;                   /* 기다리는 중이면 받아 둔 목표를 버린다 */
            tg_hold_point(&tg.tx, &tg.ty);
            tg.arrived = false;
            tg.near = false;
            event("tg_hold", to_mm(tg.tx), to_mm(tg.ty));
        }
        break;
    case 5:                                         /* 정밀 착륙. a = 1: 지금 목표로 가면서, 아니면 그 자리에 멈추며 */
        if (tg.state == TGS_FLY) {
            tg_descend(a > 0.5f, now_ms);
            ok = true;
        } else if (tg.state == TGS_DESCEND) {
            ok = true;
        } else {
            why = TGD_STATE;
        }
        break;
    case 6:                                         /* 그만: 제어를 놓는다. 3.5 s 동안 속도 0 (FC 가 마지막 속도로 가지 않게) */
        if (tg.state != TGS_OFF) {
            event("tg_stop", tg.state, 0);
            tg_brake(now_ms);
        }
        ok = true;
        break;
    case 7:                                         /* 최고 속도 a m/s */
        ok = a >= 0.05f && a <= TG_SPEED_MAX;
        why = ok ? TGD_NONE : TGD_VALUE;
        if (ok) {
            tg.speed = a;
            event("tg_speed", to_mm(a), 0);
        }
        break;
    case 8:                                         /* 구역: 앞 a..b, 오른쪽 c..d, 찍을 수 있는 여유 e (m) */
        ok = a < b && c < d && b - a < 50.0f && d - c < 50.0f && e >= 0.0f && e < 1.0f &&
             b - a > 2.0f * e && d - c > 2.0f * e;
        why = !ok ? TGD_VALUE : tg.state != TGS_OFF ? TGD_STATE : TGD_NONE;
        ok = why == TGD_NONE;
        if (ok) {
            tg.fmin = a;
            tg.fmax = b;
            tg.rmin = c;
            tg.rmax = d;
            tg.margin = e;
            tg.fence_set = true;
            event("tg_fence_x", to_mm(a), to_mm(b));
            event("tg_fence_y", to_mm(c), to_mm(d));
        }
        break;
    case 9:                                         /* UWB 보정 켬(a = 1) / 끔(0). 시작 자리(op 1) 뒤에도 그대로 */
        if (!(a > 0.5f)) {
            ttd_leave("ttd_off", 5, td.mode);       /* 이웃과 같은 지도가 아니게 된다: TT-D-ERG 를 그만두고 그 자리에 */
        }
        tg.uwb_off = !(a > 0.5f);
        ufuse_set_use(a > 0.5f);
        event("tg_uwb_use", a > 0.5f, 0);
        ok = true;
        break;
    case 10:                                        /* UWB 다시 맞춤 (바닥에서만) */
        why = g.armed ? TGD_ARMED : !s->has_base ? TGD_BASE : TGD_NONE;
        if (why == TGD_NONE) {
            float dx, dy;
            ok = ufuse_start(now_ms, &dx, &dy);
            why = ok ? TGD_NONE : TGD_UWB;
            if (ok) {
                event("tg_realign", to_mm(dx), to_mm(dy));
            }
        }
        break;
    case 11:                                        /* 가상 장애물 (a, b) 반지름 c m. c <= 0 이면 모두 지움 (바닥·날 때 모두) */
        if (c <= 0.0f) {
            event("ttd_obs_clear", td.n_obs, 0);
            td.n_obs = 0;
            ok = true;
            break;
        }
        why = !(fabsf(a) < 50.0f && fabsf(b) < 50.0f && c <= 2.0f) ? TGD_VALUE   /* NaN 도 여기서 */
              : td.n_obs >= TTD_OBS_MAX ? TGD_VALUE : TGD_NONE;
        ok = why == TGD_NONE;
        if (ok) {
            td.obs[td.n_obs][0] = a;
            td.obs[td.n_obs][1] = b;
            td.obs[td.n_obs][2] = c;
            ++td.n_obs;
            event("ttd_obs", to_mm(a), to_mm(b));
            event("ttd_obs_r", td.n_obs, to_mm(c));
        }
        break;
    case 12: {                                      /* 계단 응답 시험: a 축 (0 x, 1 y), b 가속 m/s^2 (부호 = 방향), c 시간 s */
        const int axis = (a > -0.5f && a < 0.5f) ? 0 : (a >= 0.5f && a < 1.5f) ? 1 : -1;
        const float peak = fabsf(b) * c, travel = fabsf(b) * c * c + TG_STEP_COAST_M;
        if (s->has_base && pos_ok) {
            tg_update_map();
        }
        const float dir = b < 0.0f ? -travel : travel;
        uint32_t ago = 0;
        const int air = tg_straight_block(now_ms, &ago);  /* 검토 B: 피하지 않는 이동은 op 3 과 같이 (v3.7b 검토 1 포함) */
        why = tg.state != TGS_FLY || td.mode != TTD_OFF || st.on ? TGD_STATE
              : axis < 0 || !(fabsf(b) >= 0.05f && fabsf(b) <= TG_STEP_ACC_MAX) || !(c > 0.0f && c <= TG_STEP_DUR_MAX) ||
                        !(peak <= tg.speed + 1e-4f) ? TGD_VALUE
              : !pos_ok ? TGD_FC
              : hypotf(tg.vx, tg.vy) > 0.15f ? TGD_STATE   /* 멈춰 있을 때만 */
              : !in_fence(tg.x + (axis == 0 ? dir : 0.0f), tg.y + (axis == 1 ? dir : 0.0f), tg.margin) ? TGD_FENCE
              : air >= 0 ? TGD_NEIGHBOR
              : TGD_NONE;
        ok = why == TGD_NONE;
        if (why == TGD_NEIGHBOR) {
            event("tg_goto_nbr", air, (long)ago);
        }
        if (ok) {
            st.on = true;
            st.axis = (uint8_t)axis;
            st.acc = b;
            st.dur = c;
            st.v = 0.0f;
            st.x0 = tg.x;
            st.y0 = tg.y;
            st.t0_ms = now_ms;
            event("tg_step", axis, to_mm(b));
            event("tg_step_dur", to_mm(c), to_mm(travel));
        }
        break;
    }
    case 13: {                                      /* TT-D-ERG 켬 (a = 1) / 끔 (0). b = 관을 받아야 할 이웃 수, c = 시작 프레임 */
        if (!(a > 0.5f)) {
            ttd_leave("ttd_off", 0, td.mode);
            ok = true;
            break;
        }
        const long need = (b > -0.5f && b < (float)UWBF_TAGS - 0.5f) ? (long)(b + 0.5f) : -1L;
        /* 검토 D: d = 관을 받아야 할 이웃 번호 비트 (0 ~ 2^태그 수 - 1 의 정수, NaN 은 거절). 내 번호 비트는 뺀다 */
        const long mask = (d >= 0.0f && d <= (float)((1U << UWBF_TAGS) - 1U) && d == (float)(long)d)
                              ? (long)d & ~(1L << g.id) : -1L;
        uint32_t start = 0;
        bool c_ok = c == 0.0f;
        if (c >= 1.0f && c < 16777216.0f) {        /* float 로 정확한 정수 (2^24 프레임 = 93 시간) */
            start = (uint32_t)(c + 0.5f);
            c_ok = (int32_t)(start - g.frame) > 0 && start - g.frame <= TTD_START_AHEAD_FRAMES;
        }
        if (s->has_base && pos_ok) {
            tg_update_map();
        }
        if (td.mode != TTD_OFF) {
            /* 이미 켜짐: 같은 b, c 면 그냥 받음 (답이 사라져 다시 보낸 것). 다르면 거절 (끄고 다시).
             * v3.7b 검토 5: 번호 겹침 중에는 켬을 거절 (이유 14. 도는 것은 그대로, 끔 a = 0 은 늘 받음) */
            why = nbr_own_conflict(now_ms) ? TGD_OWN_ID
                  : need == (long)td.need && mask == (long)td.need_mask && (c == 0.0f || start == td.start_frame) ? TGD_NONE
                                                                                                                 : TGD_STATE;
            ok = why == TGD_NONE;
            break;
        }
        why = tg.state != TGS_FLY || st.on ? TGD_STATE
              : nbr_own_conflict(now_ms) ? TGD_OWN_ID      /* v3.7b 검토 5 */
              : !tg.fence_set ? TGD_FENCE
              : (tg.fc_only || !s->started || s->tripped != UF_TRIP_NONE || tg.uwb_off) ? TGD_UWB   /* 이웃과 같은 지도 */
              : !pos_ok ? TGD_FC
              : need < 0 || mask < 0 || !c_ok ? TGD_VALUE
              : !in_fence(tg.x, tg.y, tc.R_a + TTD_START_INSET_M) ? TGD_FENCE
              : TGD_NONE;
        ok = why == TGD_NONE;
        if (ok) {
            for (unsigned id = 0; id < UWBF_TAGS; ++id) {
                if (tb.have[id] && (int32_t)(now_ms - tb.rx_ms[id]) >= (int32_t)TTD_FORGET_MS) {
                    tb.have[id] = false;            /* 오래 못 들은 기체 (꺼짐, 치움) 의 관은 잊는다 */
                }
            }
            td.mode = TTD_WAIT;
            td.need = (uint8_t)need;
            td.need_mask = (uint8_t)mask;
            td.wait_logged = false;
            td.start_frame = start;
            td.wait_ms = now_ms;
            td.have_goal = false;
            td.status_ms = now_ms - TTD_STATUS_MS;  /* 상태를 바로 */
            tg_hold_point(&tg.tx, &tg.ty);         /* 시작할 때까지 그 자리에 (곧은 이동 표시도 지움) */
            tg.arrived = false;
            tg.near = false;
            event("ttd_on", need, (long)start);
            if (mask != 0) {
                event("ttd_on_mask", mask, 0);
            }
        }
        break;
    }
    case 14: {                                      /* TT-D-ERG 값: a = 번호, b = 값 (TT-D-ERG 가 꺼져 있을 때만) */
        const int idx = (a > -0.5f && a < 100.5f) ? (int)(a + 0.5f) : -1;
        why = td.mode != TTD_OFF ? TGD_STATE : !ttd_set(idx, b) ? TGD_VALUE : TGD_NONE;
        ok = why == TGD_NONE;
        if (ok) {
            event("ttd_param", idx, to_mm(b));
        }
        break;
    }
    default:
        why = TGD_UNKNOWN;
        break;
    }
    if (!ok) {
        event("tg_deny", op, (long)why);
    } else if ((op >= 2 && op <= 6) || op == 12 || (op == 13 && a > 0.5f)) {
        tg.nbr_hold = false;                        /* v3.7b 2차 검토: 노트북이 새로 정함 (TGF_NBR_HOLD 지움) */
    }
    const uint32_t param2 = (uint32_t)(op & 0xFF) | ((uint32_t)why << 8);
    memcpy(tg.last_p, p, sizeof(tg.last_p));
    tg.have_last = true;
    tg.last_ok = ok;
    tg.last_param2 = param2;
    tg.last_cmd_ms = now_ms;
    /* 상태 메시지에 실어 보낸다 (판 3): 답이 사라져도 노트북이 다음 상태로 알 수 있게. float 로 정확한 정수 (2^24 안) */
    tg.echo = (float)(param2 | (ok ? 0x10000U : 0U));
    tg.token = has_tok ? tok : (tok == 0.0f ? 0.0f : -1.0f);   /* param7 = 노트북이 붙인 명령 번호 */
    if (has_tok) {
        const unsigned k = tg.cache_head;
        tg.cache[k].used = true;
        tg.cache[k].ok = ok;
        tg.cache[k].op = (uint8_t)(op & 0xFF);
        tg.cache[k].token = tok;
        tg.cache[k].param2 = param2;
        tg.cache[k].ms = now_ms;
        tg.cache_head = (uint8_t)((k + 1U) % TG_CACHE_N);
        tg.max_token = tok;                  /* 마지막으로 처리한 번호 (노트북을 다시 켜면 작아질 수 있다) */
    }
    send_ack(CMD_TGOTO, ok, TG_PROTOCOL, (int)param2, gcs_sysid, gcs_compid);
}

static bool uwb_stale(uint32_t now_ms)
{
    const struct ufuse_stats *s = ufuse_get();
    return s->started && s->n_ok != 0 && !fresh(true, s->last_ok_ms, now_ms, TG_UWB_STALE_MS);
}

/* 점 이동 제어. 지키기(FC·모드·위치 나이·내려오기 시간)는 tick 마다, 제어 걸음은 새 FC 위치가 왔을 때 (보통 20 ms),
 * FC 위치가 0.3 s 넘게 늦으면 50 ms 마다 속도 0 */
static void tg_step(uint32_t now_ms)
{
    if (tg.state == TGS_OFF) {
        return;
    }
    if (!fresh(g.fc_seen, g.heartbeat_ms, now_ms, TG_HB_MS)) {
        /* FC HEARTBEAT 가 3 s 없음: 모드·시동을 모른다. 닿을지 몰라도 LAND (FC 의 GCS 페일세이프와 별도로) */
        tg_land("tg_land_fc", (long)(uint32_t)(now_ms - g.heartbeat_ms), g.fc_seen, now_ms);
        return;
    }
    if (!g.armed || g.mode != FCL_MODE_GUIDED) {
        event("tg_off_mode", (long)g.mode, g.armed);
        tg_modes_off(4);
        tg.state = TGS_OFF;               /* 노트북의 킬, FC 페일세이프, 조종기, 착지 등: 아무것도 더 보내지 않는다 */
        return;
    }
    const uint32_t pos_age = now_ms - g.position_ms;
    if (!g.have_position || pos_age > TG_POS_LAND_MS) {
        tg_land("tg_land_pos", g.have_position ? (long)pos_age : -1L, 0, now_ms);
        return;
    }
    if (tg.state == TGS_DESCEND && (uint32_t)(now_ms - tg.descend_ms) > tg.descend_max_ms) {
        tg_land("tg_handoff_time", to_mm(tg.h), (long)(uint32_t)(now_ms - tg.descend_ms), now_ms);
        return;
    }
    if (tg.state == TGS_FLY && (uint32_t)(now_ms - tg.start_ms) > TG_MAX_FLIGHT_MS) {
        event("tg_max_time", (long)(uint32_t)(now_ms - tg.start_ms), 0);
        tg_descend(false, now_ms);
    }
    /* v3.5: 날 때 정상 UWB 가 5 s 없음 (앵커 꺼짐, A1 다시 켜짐 등): FC 만으로 계속 날지 않고 그 자리에 정밀 착륙.
     * 여러 대일 때는 이웃 위치도 같이 낡는다 */
    if (tg.state == TGS_FLY && !tg.fc_only) {
        const struct ufuse_stats *s = ufuse_get();
        if (s->started && s->n_ok != 0 && !fresh(true, s->last_ok_ms, now_ms, TG_UWB_LOST_MS)) {
            event("tg_uwb_lost", (long)(uint32_t)(now_ms - s->last_ok_ms), (long)tg.last_used);
            tg_descend(false, now_ms);
        }
    }
    const bool stale = pos_age > TG_POS_HOLD_MS;
    const bool new_pos = g.position_ms != tg.last_pos_ms;
    const uint32_t dt_ms = now_ms - tg.step_ms;
    /* TT-D-ERG (fcl.h 의 9): 걸음은 fcl_control 이 맡긴 때만 (앵커 1 의 Poll 마다 한 번, 조용한 구간 맨 앞).
     * 맡긴 걸음이 100 ms 없으면 (Poll 끊김) 50 ms 마다 속도 0, 1 s 면 TT-D-ERG 를 그만두고 그 자리에 */
    bool ttd = td.mode == TTD_RUN && tg.state == TGS_FLY;
    if (ttd && !stale && (uint32_t)(now_ms - td.step_ms) >= TTD_LOST_OFF_MS) {
        ttd_leave("ttd_no_frame", (long)(uint32_t)(now_ms - td.step_ms), 0);
        ttd = false;
    }
    const bool ttd_lost = ttd && !td.due && (uint32_t)(now_ms - td.step_ms) >= TTD_LOST_MS;
    const bool zero = stale || ttd_lost;
    if (zero ? dt_ms < TG_STALE_STEP_MS : ttd ? !td.due : (dt_ms < TG_STEP_MIN_MS || !new_pos)) {
        return;
    }
    td.due = false;
    tg.step_ms = now_ms;
    tg.last_pos_ms = g.position_ms;
    if (stale && !tg.stale) {
        event("tg_pos_stale", (long)pos_age, 0);
    }
    tg.stale = stale;
    tg_update_map();
    tg.h = tg_height(now_ms);
    if (!in_fence(tg.x, tg.y, 0.0f)) {
        tg_land("tg_land_fence", to_mm(tg.x), to_mm(tg.y), now_ms);
        return;
    }
    float vd = 0.0f;
    bool ttd_done = false, exact = false;  /* 이번에 TT-D-ERG 를 풀었다 (T 줄) / 계단 시험 (가속 한도 없이 그대로) */
    if (zero) {
        tg.vf = tg.vr = 0.0f;             /* 위치를 모르면 바로 0 (FC 가 자기 가속 한도로 멈춘다), 높이도 그대로 */
        if (ttd) {
            td.a[0] = td.a[1] = 0.0;      /* 속도 0 을 보냈다: 지연 상태도 0 으로 (기준점은 그대로 둔다) */
        }
        if (st.on && stale) {
            st.on = false;
            event("tg_step_abort", 7, (long)pos_age);
            tg_hold_point(&tg.tx, &tg.ty);
            tg.arrived = false;
        }
    } else {
        float want_f = 0.0f, want_r = 0.0f;
        tg_straight_guard(now_ms);            /* v3.7b 검토 3: 곧은 이동 중 날고 있는 이웃이 나타나면 그 자리에 */
        if (st.on) {
            exact = tg_step_test(now_ms, &want_f, &want_r);   /* 끝났으면 false: 아래 점 이동으로 그 자리에 */
        }
        if (!exact && ttd) {
            ttd_done = ttd_compute(now_ms, &want_f, &want_r);
            if (!ttd_done) {
                want_f = want_r = 0.0f;       /* 풀지 못함 (E ttd_fail): 이번 걸음은 멈추는 쪽으로, 다음부터 점 이동 */
            }
        } else if (!exact) {
            const float ef = tg.tx - (tg.x + tg.vx * TG_LAG_S), er = tg.ty - (tg.y + tg.vy * TG_LAG_S);
            const float dist = hypotf(ef, er);
            const float k = dist > 1e-6f ? (TG_KP < tg.speed / dist ? TG_KP : tg.speed / dist) : 0.0f;
            float rx = 0.0f, ry = 0.0f;
            if (!uwb_stale(now_ms)) {
                ufuse_drift_rate(&rx, &ry);   /* FC 가 밀리는 만큼 미리 반대로 (UWB 가 3 s 넘게 없으면 하지 않는다) */
            }
            want_f = ef * k - rx;
            want_r = er * k - ry;
            const float now_dist0 = hypotf(tg.tx - tg.x, tg.ty - tg.y);
            /* 도착: 8 cm 안 + 느림이 0.5 s 이어질 때 (v3.5. 한 번만 보면 FC 가 아직 밀려가는 중일 때가 있었다) */
            if (!tg.arrived) {
                if (now_dist0 < TG_ARRIVE_M && hypotf(tg.vx, tg.vy) < TG_ARRIVE_DWELL_V) {
                    if (!tg.near) {
                        tg.near = true;
                        tg.near_ms = now_ms;
                    } else if ((uint32_t)(now_ms - tg.near_ms) >= TG_ARRIVE_DWELL_MS) {
                        tg.arrived = true;
                        tg.straight = false;          /* v3.7b 검토 3: 곧은 이동은 끝 */
                        event("tg_arrived", to_mm(now_dist0), (long)(uint32_t)(now_ms - tg.near_ms));
                    }
                } else {
                    tg.near = false;
                }
            }
        }
        const float now_dist = hypotf(tg.tx - tg.x, tg.ty - tg.y);
        if (tg.state == TGS_FLY && tg.alt_target > 0.0f && !tg.alt_bad) {
            /* 높이 지키기 (op 2 에 높이를 줬을 때): 이륙 중 0.3 m 에서 맡아 목표 높이까지 오르고, 날 때 처지는 것도 고친다.
             * 높이 값 하나만 믿지 않는다 (v3.5 검토: 거리 센서가 낮게 붙으면 5 m 넘게 올랐다):
             * FC 높이 + 시작 때 차이 와 비교, 천장, 오르라는데 안 오르면 그만둠 */
            const bool rok = tg_range_ok(now_ms);
            const float h_ekf = -g.z + tg.alt_off;
            const float h = rok ? tg.h : h_ekf;
            const float hmax = h > h_ekf ? h : h_ekf;
            const char *bad = NULL;
            if (rok && fabsf(tg.h - h_ekf) > TG_ALT_DISAGREE_M) {
                if (!tg.alt_dis) {
                    tg.alt_dis = true;
                    tg.alt_dis_ms = now_ms;
                } else if ((uint32_t)(now_ms - tg.alt_dis_ms) > TG_ALT_DISAGREE_MS) {
                    bad = "tg_alt_disagree";
                }
            } else {
                tg.alt_dis = false;
            }
            const float vup = -g.vz;          /* FC 가 보는 오르는 속도 */
            const float ez = tg.alt_target - h;
            float up = fabsf(ez) < TG_Z_DEADBAND ? 0.0f : TG_KZ * (ez - vup * TG_KZ_LAG);
            up = up > TG_VZ_UP ? TG_VZ_UP : (up < -TG_VZ_DOWN ? -TG_VZ_DOWN : up);
            if (up > 0.0f && hmax > tg.alt_target + TG_ALT_CEIL_M) {
                up = 0.0f;                    /* 천장: 어느 높이로 봐도 목표보다 0.3 m 넘게 높으면 오르지 않는다 */
            }
            if (up >= 0.2f) {
                if (!tg.climbing) {
                    tg.climbing = true;
                    tg.climb_ms = now_ms;
                    tg.climb_h0 = h;
                } else if ((uint32_t)(now_ms - tg.climb_ms) > TG_ALT_STUCK_MS && h - tg.climb_h0 < TG_ALT_STUCK_M) {
                    bad = "tg_alt_stuck";
                }
            } else {
                tg.climbing = false;
            }
            if (bad != NULL) {
                tg.alt_bad = true;            /* 이 비행 동안 높이는 FC 에 맡긴다 (vd 0) */
                event(bad, to_mm(tg.h), to_mm(h_ekf));
                up = 0.0f;
            }
            vd = -up;                         /* NED: 아래 + */
            if (hmax > TG_ALT_HARD_M) {
                event("tg_alt_high", to_mm(tg.h), to_mm(h_ekf));
                tg_descend(false, now_ms);
                vd = 0.0f;
            }
        }
        if (tg.state == TGS_DESCEND) {
            if (tg.h <= TG_HANDOFF_M) {
                tg_land("tg_handoff", to_mm(tg.h), (long)(uint32_t)(now_ms - tg.descend_ms), now_ms);
                return;
            }
            /* 옆으로 밀리면 (11-29 1번 비행: 바닥 근처에서 14 cm) 내려가기를 멈추고 자리부터 잡는다 */
            if (!tg.paused && now_dist > TG_DESCEND_PAUSE_M) {
                tg.paused = true;
                tg.slow = false;
                event("tg_descend_pause", to_mm(now_dist), to_mm(tg.h));
            } else if (tg.paused && now_dist < TG_DESCEND_RESUME_M) {
                tg.paused = false;
                tg.go_ms = now_ms;        /* 다시 내려가기 시작: 멈춤 검사는 grace 뒤부터 */
                tg.slow = false;
            }
            if (!tg.paused) {
                /* 내려오라는데 안 내려옴 (바닥에 닿았거나 높이 값이 높게 붙음): LAND 에 맡긴다 */
                if ((uint32_t)(now_ms - tg.go_ms) > TG_DESCEND_GRACE_MS && g.vz < TG_DESCEND_STALL_V) {
                    if (!tg.slow) {
                        tg.slow = true;
                        tg.slow_ms = now_ms;
                    } else if ((uint32_t)(now_ms - tg.slow_ms) > TG_DESCEND_STALL_MS) {
                        tg_land("tg_handoff_stall", to_mm(tg.h), to_mm(g.vz), now_ms);
                        return;
                    }
                } else {
                    tg.slow = false;
                }
                vd = tg.h > TG_DESCEND_SLOW_H ? TG_DESCEND_V : TG_DESCEND_SLOW_V;
            }
        }
        /* 가속 한도: 실제 걸음 간격으로 (위치가 5 Hz 로 와도 1 m/s^2), 벡터로 (v3.5: 축마다 자르면 1.41 m/s^2 까지 갔다).
         * TT-D-ERG 는 tc.slew (기본 1 m/s^2 = 같은 한도), 계단 시험은 정한 경사 그대로 (1 m/s^2 이하로만 받음).
         * 속도 한도: TT-D-ERG 가 명령을 정했으면 min(tc.v_max, op 7 최고 속도) = DSM 에 준 v_max (v3.7b 검토 8: 전에는 op 7
         * 만이라 op 7 0.8 이면 DSM 은 0.5 로 관을 만들고 기체는 0.55 m/s 까지 갔다), 아니면 op 7 최고 속도 */
        const float vlim = ttd_done && tc.v_max < tg.speed ? tc.v_max : tg.speed;
        if (exact) {
            tg.vf = want_f;
            tg.vr = want_r;
        } else {
            if (ttd_done) {
                /* 속도 한도를 먼저: 한도 안의 두 명령 사이라 가속 한도 뒤에도 한도 안 */
                const float wn = hypotf(want_f, want_r);
                if (wn > vlim) {
                    want_f *= vlim / wn;
                    want_r *= vlim / wn;
                }
            }
            const float dt = (float)(dt_ms > TG_POS_HOLD_MS ? TG_POS_HOLD_MS : dt_ms) * 0.001f;
            const float step = (ttd_done ? tc.slew : TG_ACCEL) * dt;
            float df = want_f - tg.vf, dr = want_r - tg.vr;
            const float dn = hypotf(df, dr);
            if (dn > step) {
                df *= step / dn;
                dr *= step / dn;
            }
            tg.vf += df;
            tg.vr += dr;
        }
        const float sp = hypotf(tg.vf, tg.vr);
        if (sp > vlim) {
            tg.vf *= vlim / sp;
            tg.vr *= vlim / sp;
        }
    }
    float vn, ve;
    ufuse_vel_to_ned(tg.vf, tg.vr, &vn, &ve);
    if (!isfinite(vn) || !isfinite(ve) || !isfinite(tg.x) || !isfinite(tg.y)) {
        tg.vf = tg.vr = 0.0f;
        tg_land("tg_land_nan", 0, 0, now_ms);
        return;
    }
    send_velocity_ned(vn, ve, vd, ufuse_yaw0(), now_ms);
    tg.cmd_vx = tg.vf;
    tg.cmd_vy = tg.vr;
    char *line = line_slot();
    if (line != NULL) {
        snprintf(line, LINE_MAX, "G,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%ld\r\n", (unsigned long)g.frame,
                 (unsigned long)now_ms, to_mm(tg.x), to_mm(tg.y), to_mm(tg.vx), to_mm(tg.vy), to_mm(tg.tx),
                 to_mm(tg.ty), to_mm(tg.vf), to_mm(tg.vr), (unsigned)tg.state, to_mm(tg.h));
    }
    if (ttd_done) {
        /* T 줄 (fcl.h 의 9): 줄 고리에 자리가 넉넉할 때만 (G, E 줄 먼저) */
        char *t = line_slot_spare(TTD_LINE_SPARE);
        if (t == NULL) {
            ++td.lines_skipped;
        } else {
            const float dl = td.delta > 999.0f ? 999.0f : td.delta < -999.0f ? -999.0f : td.delta;
            const float gap = td.min_gap > 32.0f ? 32.0f : td.min_gap;
            snprintf(t, LINE_MAX, "T,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%u,%ld,%u\r\n", (unsigned long)g.frame,
                     (unsigned long)now_ms, to_mm((float)td.pv[0]), to_mm((float)td.pv[1]), to_mm((float)td.pr[0]),
                     to_mm((float)td.pr[1]), to_mm(td.u[0]), to_mm(td.u[1]), to_mm(tg.vf), to_mm(tg.vr), to_mm(dl),
                     (unsigned)td.binding, (unsigned)td.n_held, to_mm(gap), (unsigned)td.saturated);
        }
    }
    if (exact) {
        /* J 줄 (op 12 계단 시험, 걸음마다): 명령 속도와 FC 가 보는 속도 */
        char *j = line_slot();
        if (j != NULL) {
            snprintf(j, LINE_MAX, "J,%lu,%lu,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n", (unsigned long)g.frame,
                     (unsigned long)now_ms, (unsigned)st.axis, to_mm(st.v), to_mm(tg.x), to_mm(tg.y), to_mm(tg.vx),
                     to_mm(tg.vy), to_mm(g.vx), to_mm(g.vy), (long)pos_age, to_mm(tg.h));
        }
    }
}

static unsigned tg_flags(uint32_t now_ms)
{
    const struct ufuse_stats *s = ufuse_get();
    return (s->has_base ? TGF_BASE : 0U) | (s->started ? TGF_STARTED : 0U) | (s->frozen ? TGF_FROZEN : 0U) |
           (s->tripped == UF_TRIP_REJECTS ? TGF_TRIP_REJ : 0U) | (s->tripped == UF_TRIP_DRIFT ? TGF_TRIP_DRIFT : 0U) |
           (tg.arrived ? TGF_ARRIVED : 0U) | (tg.stale ? TGF_POS_STALE : 0U) | (tg.home_failed ? TGF_HOME_FAIL : 0U) |
           (tg.fence_set ? TGF_FENCE : 0U) |
           (uwb_stale(now_ms) ? TGF_UWB_STALE : 0U) | (tg.land_latch ? TGF_LANDING : 0U) |
           (tg.brake ? TGF_BRAKE : 0U) | (tg.fc_only ? TGF_FC_ONLY : 0U) | (tg.gcs_sp_drops != 0 ? TGF_GCS_SP : 0U) |
           (tg.alt_bad ? TGF_ALT_BAD : 0U) | (td.mode == TTD_RUN ? TGF_TTD : 0U) | (td.mode == TTD_WAIT ? TGF_TTD_WAIT : 0U) |
           (st.on ? TGF_STEP : 0U) | (nbr_own_conflict(now_ms) ? TGF_OWN_ID : 0U) |
           (nbr_legacy_id(now_ms) >= 0 ? TGF_LEGACY_NBR : 0U) | (td.mode == TTD_RUN && td.unheld_hold ? TGF_TTD_UNHELD : 0U) |
           (tg.nbr_hold && tg.state != TGS_OFF ? TGF_NBR_HOLD : 0U);
}

/* 노트북으로 TT-D-ERG 상태 (켜져 있는 동안 1 Hz, 끈 뒤 한 번은 바로): DEBUG_FLOAT_ARRAY name "TTD", array_id = 태그 번호
 * data = 기준점 x, y, 요청 목표 x, y, delta, binding, n_held, 가장 작은 틈 (m, 없으면 99), 상태 (0 꺼짐, 1 기다림, 2 돎,
 *        3 돎 + 도착), 1 s 안에 받은 이웃 관 수, 실패 수, 가상 장애물 수,
 *        v3.7b: [12] |p^v - p^r| m (돌 때만, 아니면 -1; 장애물 옆 목표면 약 0.1 m 에 선다), [13] p^r 을 멈추게 한 관 없이 나는
 *        이웃 번호 (검토 4, 없으면 -1) (76 바이트) */
static void ttd_status(uint32_t now_ms)
{
    /* v3.7 검토 E: 2 Hz -> 1 Hz (BLE 답의 46 % 가 사라진 링크). 꺼짐은 1 s 를 기다리지 않는다 (노트북이 바로 알게) */
    if (td.mode == TTD_OFF ? !td.final_status : (uint32_t)(now_ms - td.status_ms) < TTD_STATUS_MS) {
        return;
    }
    td.status_ms = now_ms;
    td.final_status = false;
    uint8_t p[20 + 4 * TTD_DATA] = { 0 };
    const uint64_t usec = (uint64_t)g.frame * g.frame_us;
    put_u32(p, (uint32_t)usec);
    put_u32(p + 4, (uint32_t)(usec >> 32));
    p[8] = g.id;
    memcpy(p + 10, "TTD", 3);
    const bool run = td.mode == TTD_RUN;
    const float mode = run ? (td.arrived ? 3.0f : 2.0f) : (float)td.mode;
    const float v[TTD_DATA] = { run ? (float)td.pv[0] : tg.x, run ? (float)td.pv[1] : tg.y,
                                run ? (float)td.pr[0] : (td.have_goal ? td.goal[0] : tg.tx),
                                run ? (float)td.pr[1] : (td.have_goal ? td.goal[1] : tg.ty),
                                run ? td.delta : 0.0f, run ? (float)td.binding : -1.0f, (float)td.n_held,
                                run ? td.min_gap : 99.0f, mode, (float)ttd_fresh_tubes(now_ms, TTD_FRESH_TUBE_MS),
                                (float)td.fails, (float)td.n_obs,
                                run ? hypotf((float)(td.pv[0] - td.pr[0]), (float)(td.pv[1] - td.pr[1])) : -1.0f,
                                run && td.unheld_hold ? (float)td.unheld_id : -1.0f };
    for (unsigned i = 0; i < TTD_DATA; ++i) {
        put_float(p + 20 + 4 * i, v[i]);
    }
    (void)send_message(false, MSG_DEBUG_FLOAT_ARRAY, p, (uint8_t)sizeof(p), CRC_DEBUG_FLOAT_ARRAY);
}

/* 노트북으로 상태 (시작 자리를 잡은 뒤부터, 약 4 Hz): DEBUG_FLOAT_ARRAY name "TGOTO", array_id = 태그 번호
 * data = x, y, vx, vy, 목표 x, y, 높이, 상태, 표시(tg_flag), b x, b y, delta(도), 마지막 UWB 차이, 최고 속도 */
static void tg_status(uint32_t now_ms)
{
    const struct ufuse_stats *s = ufuse_get();
    /* 판 3: 태그 모드(op 0 뒤)면 시작 자리 전에도 보낸다 (명령의 답을 이것으로도 알 수 있게). 바닥 2 Hz, 제어 중 4 Hz */
    const uint32_t every = tg.state != TGS_OFF ? (uint32_t)TG_STATUS_MS : (uint32_t)TG_STATUS_GROUND_MS;
    if ((!s->has_base && !tg.tag_mode) || (uint32_t)(now_ms - tg.status_ms) < every) {
        return;
    }
    tg.status_ms = now_ms;
    if (tg.state == TGS_OFF && g.have_position) {
        tg_update_map();                  /* 제어 전(바닥)에도 지도 위치와 높이를 보여 준다 */
        tg.h = tg_height(now_ms);
    }
    uint8_t p[20 + 4 * TG_DATA] = { 0 };
    const uint64_t usec = (uint64_t)g.frame * g.frame_us;
    put_u32(p, (uint32_t)usec);
    put_u32(p + 4, (uint32_t)(usec >> 32));
    p[8] = g.id;
    memcpy(p + 10, "TGOTO", 5);
    const float v[TG_DATA] = { tg.x, tg.y, tg.vx, tg.vy, tg.tx, tg.ty, tg.h, (float)tg.state, (float)tg_flags(now_ms),
                               s->b_x, s->b_y, s->delta * 57.29578f, s->last_innov, tg.speed, tg.echo, tg.token };
    for (unsigned i = 0; i < TG_DATA; ++i) {
        put_float(p + 20 + 4 * i, v[i]);
    }
    (void)send_message(false, MSG_DEBUG_FLOAT_ARRAY, p, (uint8_t)sizeof(p), CRC_DEBUG_FLOAT_ARRAY);
}

/* 노트북에서 온 메시지 하나. 비행 제어기로 넘길지 돌려준다 (이 보드에 온 설정 명령만 넘기지 않는다) */
static bool on_ble_message(const uint8_t *frame, uint32_t now_ms)
{
    const bool v2 = frame[0] == MAV_V2;
    const unsigned head = v2 ? 10U : 6U, length = frame[1];
    const uint32_t message = v2 ? (uint32_t)frame[7] | ((uint32_t)frame[8] << 8) | ((uint32_t)frame[9] << 16) : frame[5];
    const uint8_t sysid = frame[v2 ? 5 : 3], compid = frame[v2 ? 6 : 4];
    if (message == MSG_COMMAND_LONG) {
        uint8_t p[33] = { 0 };
        memcpy(p, frame + head, length < sizeof(p) ? length : sizeof(p));
        const uint16_t command = (uint16_t)(p[28] | (p[29] << 8));
        if (p[30] != FCL_SYSID) {
            /* v3.5: 보드가 제어하는 동안 노트북이 FC 위치·자세 스트림 빠르기를 바꾸지 못하게 (n6_fly 가 다시 연결하면
             * 위치를 5 Hz 로 정한다: 50 Hz 제어가 0.3 s 멈춤·1 s LAND 로 갈 수 있다) */
            const float which = get_float(p);
            if (tg.state != TGS_OFF && command == CMD_SET_MESSAGE_INTERVAL &&
                (which == (float)MSG_LOCAL_POSITION_NED || which == (float)MSG_ATTITUDE)) {
                if (!tg.stream_logged) {
                    tg.stream_logged = true;
                    event("tg_block_stream", (long)which, sysid);
                }
                return false;
            }
            return true;                   /* 이 보드에 온 명령이 아니다: FC 로 */
        }
        const uint16_t crc = crc_of(frame + 1, head - 1U + length, CRC_COMMAND_LONG);
        if (frame[head + length] == (uint8_t)crc && frame[head + length + 1U] == (uint8_t)(crc >> 8)) {
            if (command == CMD_UWB_CONFIG) {
                uwb_config(p, sysid, compid);
            } else if (command == CMD_TGOTO) {
                tgoto_command(p, sysid, compid, now_ms);
            }
        }
        return false;                      /* 이 보드에 온 것은 FC 로 넘기지 않는다 */
    }
    if (tg.state != TGS_OFF && message == MSG_REQUEST_DATA_STREAM) {
        if (!tg.stream_logged) {             /* 위와 같은 까닭: 스트림을 모두 끄는 요청도 막는다 */
            tg.stream_logged = true;
            event("tg_block_stream", (long)message, sysid);
        }
        return false;
    }
    if ((tg.state != TGS_OFF || tg.brake) &&
        (message == MSG_SET_POSITION_TARGET_LOCAL_NED || message == MSG_SET_POSITION_TARGET_GLOBAL_INT ||
         message == MSG_SET_ATTITUDE_TARGET)) {
        /* 보드가 제어하는 동안 노트북의 위치·속도·자세 명령은 넘기지 않는다 (두 제어가 번갈아 들어가지 않게).
         * 모드 바꾸기(킬, LAND)와 시동 끔은 COMMAND_LONG 이라 그대로 간다 */
        if (!tg.gcs_sp_logged) {
            tg.gcs_sp_logged = true;
            event("tg_block_gcs_sp", (long)message, sysid);
        }
        ++tg.gcs_sp_drops;
        return false;
    }
    if (message != MSG_HEARTBEAT || sysid != FCL_GCS_SYSID) {
        return true;
    }
    const uint16_t crc = crc_of(frame + 1, head - 1U + length, CRC_HEARTBEAT);
    if (frame[head + length] != (uint8_t)crc || frame[head + length + 1U] != (uint8_t)(crc >> 8)) {
        return true;
    }
    if (g.gcs_lost) {
        g.gcs_lost = false;
        event("gcs_back", (long)(uint32_t)(now_ms - g.gcs_heartbeat_ms), 0);
    }
    g.gcs_seen = true;
    g.gcs_heartbeat_ms = now_ms;
    return true;
}

void fcl_from_ble(const uint8_t *data, unsigned length, uint32_t now_ms)
{
    for (unsigned i = 0; i < length; ++i) {
        if (feed(&g.from_ble, data[i], now_ms) && on_ble_message(g.from_ble.data, now_ms)) {
            if (!g.io.to_fc(g.from_ble.data, g.from_ble.need)) {
                ++g.fc_dropped;
            }
            on_gcs_message(g.from_ble.data);
        }
    }
}

/* ------------------------------------------------------------------ UWB 위치 (fcl.h 의 6) */
static long to_mm(float m)
{
    return (long)(m * 1000.0f + (m >= 0.0f ? 0.5f : -0.5f));
}

void fcl_uwb_ranges(uint32_t frame, const int32_t mm[3], uint8_t valid, uint32_t now_ms)
{
    /* 태그 안테나 높이: 거리 센서가 살아 있으면 그 값 + 안테나 높이, 아니면 FC 높이(EKF, 거리 센서 기준) + 안테나 높이,
     * 둘 다 없으면 바닥에 놓인 것으로 본다 (보드만 시험이면 정해 둔 높이, fcl_bench) */
    const bool range_ok = g.have_range && (uint32_t)(now_ms - g.range_ms) < FCL_RANGE_FRESH_MS &&
                          g.range_cm < g.range_max_cm;
    const bool pos_ok = g.have_position && (uint32_t)(now_ms - g.position_ms) < FCL_POSITION_FRESH_MS;
    float height = upos_antenna_offset();
    if (range_ok) {
        height += (float)g.range_cm * 0.01f;
    } else if (pos_ok) {
        height += g.z < 0.0f ? -g.z : 0.0f;
    } else {
        height += nb.bench_h;
    }
    const struct upos_fix f = upos_solve(mm, valid, height, now_ms);
    ++g.uwb_fixes;
    g.uwb_good += f.status == UPOS_OK;
    if (f.status == UPOS_OK) {             /* 방송에 실을 수 있게 (FC 를 못 본 보드, fcl.h 의 8) */
        nb.have_fix = true;
        nb.fix_x = f.x;
        nb.fix_y = f.y;
        nb.fix_h = f.height;
        nb.fix_ms = now_ms;
    }
    if (f.status != UPOS_NO_CONFIG) {
        tg.last_used = f.used;
    }
    if (tg.home_pending) {                 /* 이번 시작 자리 시도의 셈 (실패 때 어느 앵커가 빠졌는지 남긴다) */
        ++tg.home_fixes;
        tg.home_good += f.status == UPOS_OK;
    }
    /* 점 이동 제어의 위치 합치기 (fcl.h 의 7): 정상 UWB 와 같은 때의 FC 위치 (0.5 s 안).
     * 약 4 Hz 로만 넣는다 (UWB 는 8.3 Hz): 합치기의 몇몇 상수(돌림 이득, 버림 판정 개수)가 점 하나 기준이라
     * 노트북에서 튜닝하고 비행한 빠르기(약 4 Hz)와 같게 */
    if (f.status == UPOS_OK && pos_ok && ufuse_get()->has_base &&
        (int32_t)(now_ms - tg.uwb_add_ms) >= (int32_t)TG_UWB_ADD_MS) {
        tg.uwb_add_ms = now_ms;
        (void)ufuse_add(now_ms, f.x, f.y, g.x, g.y);
        float dx, dy;
        /* 시작 자리: op 1 뒤 3 s 안, 또는 그 안에 못 잡았어도 아직 바닥(시동 전)이면 UWB 가 오는 대로 늦게라도.
         * 날 때는 잡지 않는다 (목표와 지도가 갑자기 옮겨 가지 않게. 시작 명령이 거절된다) */
        if ((tg.home_pending || (tg.home_failed && !g.armed)) && ufuse_start(now_ms, &dx, &dy)) {
            event(tg.home_pending ? "tg_home_ok" : "tg_home_late", to_mm(ufuse_get()->b_x), to_mm(ufuse_get()->b_y));
            tg.home_pending = false;
            tg.home_failed = false;
        }
        /* 합치기가 스스로 멈췄다 (UWB 와 FC 가 안 맞음): 지도가 FC 만으로 간다. 가던 것을 멈추고 그 자리에 선다 */
        const uint8_t trip = ufuse_get()->tripped;
        if (trip != UF_TRIP_NONE && tg.trip_prev == UF_TRIP_NONE && (tg.state == TGS_FLY || tg.state == TGS_DESCEND)) {
            tg_modes_off(6);                /* v3.7: 이웃과 같은 지도가 아니게 됐다. TT-D-ERG 를 그만두고 그 자리에 */
            tg_hold_point(&tg.tx, &tg.ty);
            tg.arrived = false;
            event("tg_trip_hold", trip, to_mm(ufuse_get()->last_innov));
        }
        tg.trip_prev = trip;
    }
    /* 합치기와 상관없는 두 번째 울타리: UWB 원래 값이 구역 + 0.4 m 밖으로 4번 이어서 (약 0.5 s) 나오면 LAND.
     * 기체를 거꾸로 놓았거나 앵커 좌표가 뒤집혀 합친 지도가 틀렸을 때를 잡는다 (FC 만으로 가거나 시작 전이면 하지 않는다) */
    if (f.status == UPOS_OK && tg.state != TGS_OFF && !tg.fc_only && ufuse_get()->started) {
        if (in_fence(f.x, f.y, -TG_UWB_FENCE_M)) {
            tg.uwb_out = 0;
        } else if (++tg.uwb_out >= TG_UWB_FENCE_N) {
            tg_land("tg_land_uwb_fence", to_mm(f.x), to_mm(f.y), now_ms);
        }
    }
    if (f.status != UPOS_NO_CONFIG) {
        char *line = line_slot();
        if (line != NULL) {
            int n = snprintf(line, LINE_MAX, "Q,%lu,%ld,%ld,%ld,%u,%u,%ld,", (unsigned long)frame, to_mm(f.x),
                             to_mm(f.y), to_mm(f.residual), (unsigned)f.used, (unsigned)f.status, to_mm(f.height));
            if (g.have_position) {
                snprintf(line + n, (size_t)(LINE_MAX - n), "%ld,%ld,%ld\r\n", to_mm(g.x), to_mm(g.y),
                         (long)(uint32_t)(now_ms - g.position_ms));
            } else {
                snprintf(line + n, (size_t)(LINE_MAX - n), ",,-1\r\n");
            }
        }
    }
    /* 노트북으로: 약 4 Hz. 좌표가 없으면 1 s 마다 "없음" (노트북이 설정을 다시 보내게) */
    const uint32_t every = f.status == UPOS_NO_CONFIG ? UWB_NOCONF_MS
                           : (tg.state != TGS_OFF || tg.tag_mode ? UWB_BLE_SLOW_MS : UWB_BLE_MS);
    if ((uint32_t)(now_ms - g.uwb_ble_ms) < every) {
        return;
    }
    g.uwb_ble_ms = now_ms;
    /* DEBUG_FLOAT_ARRAY: time_usec = 프레임 x 프레임 길이, array_id = 태그 번호, name "UWBPOS",
     * data = [x, y, 잔차, FC x(북), FC y(동), FC 위치 나이 s (-1 = 없음), 안테나 높이, 상태 + 16 x 쓴 앵커] */
    uint8_t p[20 + 4 * UWB_DATA] = { 0 };
    const uint64_t usec = (uint64_t)frame * g.frame_us;
    put_u32(p, (uint32_t)usec);
    put_u32(p + 4, (uint32_t)(usec >> 32));
    p[8] = g.id;
    memcpy(p + 10, "UWBPOS", 6);
    put_float(p + 20, f.x);
    put_float(p + 24, f.y);
    put_float(p + 28, f.residual);
    put_float(p + 32, g.have_position ? g.x : 0.0f);
    put_float(p + 36, g.have_position ? g.y : 0.0f);
    put_float(p + 40, g.have_position ? (float)(uint32_t)(now_ms - g.position_ms) * 0.001f : -1.0f);
    put_float(p + 44, f.height);
    put_float(p + 48, (float)f.status + 16.0f * (float)f.used);
    (void)send_message(false, MSG_DEBUG_FLOAT_ARRAY, p, (uint8_t)sizeof(p), CRC_DEBUG_FLOAT_ARRAY);
}

/* ------------------------------------------------------------------ 기체끼리 위치 나누기 (fcl.h 의 8) */
/* m -> mm, int16 로 넘치면 끝값 (숫자가 아니면 0) */
static int16_t mm16(float m)
{
    if (!isfinite(m)) {
        return 0;
    }
    const float v = m * 1000.0f;
    if (v >= 32767.0f) {
        return 32767;
    }
    if (v <= -32768.0f) {
        return -32768;
    }
    return (int16_t)(long)(v + (v >= 0.0f ? 0.5f : -0.5f));
}

void fcl_state_record(uint8_t out[UWBF_STATE_LEN], uint32_t now_ms)
{
    const struct ufuse_stats *s = ufuse_get();
    float x = 0.0f, y = 0.0f, vx = 0.0f, vy = 0.0f, h = tg_height(now_ms);
    uint32_t age = 255;
    unsigned flags = 0;
    /* v3.7: 앵커 지도 위의 위치만 VALID (UWB 로 잡은 시작 자리 + FC 만으로 날지 않음, fcl_tube_record 와 같은 조건).
     * 전에는 시작 자리만 있으면 (UWB 로 못 잡았거나 FC 만이어도) VALID 라 이웃이 지도에 없는 자리를 받았다 */
    const bool on_map = s->has_base && s->started && !tg.fc_only;
    if (on_map && fresh(g.have_position, g.position_ms, now_ms, NBR_FRESH_MS)) {
        ufuse_to_map(g.x, g.y, &x, &y);
        ufuse_vel_to_map(g.vx, g.vy, &vx, &vy);
        age = now_ms - g.position_ms;
        flags = UWBF_ST_VALID | UWBF_ST_FUSED;
    } else if (!g.have_position && !tg.boot_seen && fresh(nb.have_fix, nb.fix_ms, now_ms, NBR_FRESH_MS)) {
        /* 켠 뒤 FC 를 한 번도 못 본 보드 (보드만 시험): UWB 풀이 그대로. 날던 기체의 FC 가 끊긴 때는 쓰지 않는다
         * (높이를 몰라 풀이가 틀린다) */
        x = nb.fix_x;
        y = nb.fix_y;
        h = nb.fix_h;
        age = now_ms - nb.fix_ms;
        flags = UWBF_ST_VALID | UWBF_ST_RAW_UWB;
    }
    const bool valid = (flags & UWBF_ST_VALID) != 0U;
    const bool control = tg.state == TGS_FLY || tg.state == TGS_DESCEND;
    flags |= (control ? UWBF_ST_CONTROL : 0U) | (s->frozen || s->tripped != UF_TRIP_NONE ? UWBF_ST_UWB_BAD : 0U) |
             (uwb_stale(now_ms) ? UWBF_ST_UWB_STALE : 0U) | (tg.land_latch ? UWBF_ST_LANDING : 0U) |
             (td.mode == TTD_RUN ? UWBF_ST_TTD : 0U);
    struct uwbf_state r;
    r.flags = (uint8_t)flags;
    /* v3.7b 검토 2: 보드가 제어하지 않는데 시동 + 0.2 m 넘게 떠 있으면 상태 3 (표시 바이트가 꽉 차서 상태 칸에. frames.h) */
    r.state = control ? tg.state : (g.armed && h > TG_AIR_H_M ? (uint8_t)UWBF_SS_AIR : (uint8_t)UWBF_SS_OFF);
    r.x = mm16(x);
    r.y = mm16(y);
    r.vx = mm16(vx);
    r.vy = mm16(vy);
    /* 목표: 제어 중이면 가는 곳, 아니면 지금 자리. VALID 가 아니면 0 (v3.7: 제어 중이어도. FC 만으로 날 때의 목표는
     * 그 기체의 시작 자리 기준이라 지도 좌표가 아니다) */
    r.tx = !valid ? 0 : control ? mm16(tg.tx) : r.x;
    r.ty = !valid ? 0 : control ? mm16(tg.ty) : r.y;
    r.h = mm16(h);
    r.stamp = (uint16_t)now_ms;
    r.age = (uint8_t)(age > 255U ? 255U : age);
    r.seq = ++nb.seq;
    r.ext = UWBF_SX_AIR;                   /* v3.7b 2차 검토: 날고 있음은 위 상태 칸으로 다 알린다 (받는 쪽은 높이로 보지 않음) */
    uwbf_put_state(out, &r);
}

/* 이웃 기록이 앵커 지도 위의 위치인가: VALID 에 FUSED 또는 RAW_UWB (v3.7 펌웨어는 VALID 이면 늘 그렇다.
 * 3판 v3.6 펌웨어는 FUSED 없는 VALID 를 보낼 수 있다 = 그 기체의 FC 시작 자리 기준) */
static bool nbr_on_map(uint8_t flags)
{
    return (flags & UWBF_ST_VALID) != 0U && (flags & (UWBF_ST_FUSED | UWBF_ST_RAW_UWB)) != 0U;
}

/* 이웃 기록의 위치 나이 ms = 지금 - 넘겨받은 때 + 보낸 쪽이 적은 나이 (만든 때 기준) + 만든 때 -> 넘겨받은 때.
 * 마지막 것: 보낸 쪽은 프레임 F 의 제어 계산 끝에 만들고 F+1 의 방송 슬롯에 보내며, 받은 쪽은 F+1 의 제어 계산 앞에서
 * 넘겨받는다 (받은 때 = 그때). 모든 보드의 제어 계산이 같은 무선 끝 시각 뒤에 돌므로 슬롯과 상관없이 거의 한 프레임
 * (20 ms 에서 제어 계산 안의 넘겨받기 -> 만들기 간격 약 0.1~0.7 ms 를 뺀 것). v3.6 은 이것을 빠뜨려 약 20 ms 적게 셌다 */
static uint32_t nbr_age(const struct fcl_neighbor *n, uint32_t now_ms)
{
    const int32_t since = (int32_t)(now_ms - n->rx_ms);
    return (uint32_t)(since > 0 ? since : 0) + n->s.age + (uint32_t)NBR_PIPE_FRAMES * (g.frame_us / 1000U);
}

void fcl_neighbor(uint8_t id, const uint8_t rec[UWBF_STATE_LEN], uint32_t frame, uint32_t now_ms)
{
    struct uwbf_state s;
    memset(&s, 0, sizeof(s));
    const int check = uwbf_state_check(rec);
    const int why = id >= UWBF_TAGS ? NBR_BAD_ID
                    : id == g.id ? NBR_BAD_OWN
                    : check == UWBF_STATE_BAD_MAGIC ? NBR_BAD_MAGIC
                    : check != UWBF_STATE_OK || !uwbf_get_state(rec, &s) ? NBR_BAD_CRC : 0;
    if (why != 0) {
        /* 2판 펌웨어의 빈 무늬(1), 깨진 것(2), 내 번호를 쓰는 다른 보드(3). E 줄은 처음과 그 뒤 10 s 마다
         * (v3.7: 줄 고리가 붐비면 다음 버림 때 다시) */
        ++nb.bad;
        if (why == NBR_BAD_OWN) {
            nbr_own_id(0, now_ms);              /* v3.7b 검토 5: 번호 겹침 (op 2, 13 거절, 표시 TGF_OWN_ID) */
        } else if (why == NBR_BAD_MAGIC || why == NBR_BAD_CRC) {
            /* v3.7b 검토 6: 상태 기록이 없는 방송 (v3.6 전 펌웨어). 이어서 NBR_LEGACY_RUN 번이면 옛 이웃 (nbr_legacy_id) */
            nb.legacy_run[id] = (uint8_t)(nb.legacy_run[id] < 255U ? nb.legacy_run[id] + 1U : 255U);
            nb.legacy_ms[id] = now_ms;
            nb.legacy_why[id] = (uint8_t)why;
        }
        if ((!nb.bad_logged || (uint32_t)(now_ms - nb.bad_ms) >= NBR_STAT_MS) && event_spare("nbr_bad", why, id)) {
            nb.bad_logged = true;
            nb.bad_ms = now_ms;
        }
        return;
    }
    ++nb.ok;
    nb.legacy_run[id] = 0;                  /* v3.7b: 맞는 기록 (3판) 을 보내는 이웃 */
    if (nbr_state_air(&s)) {
        nb.air_seen[id] = true;             /* v3.7b 검토 1: Poll 이 끊겼을 때 쓴다 (tg_straight_block) */
        nb.air_ms[id] = now_ms;
    }
    /* 받은 때는 넘긴 때에서 거꾸로 셈한 값이라(flight.c) 1~2 ms 앞뒤가 바뀔 수 있다: 부호 있는 차이로 본다 */
    const bool heard = nb.have[id] && (int32_t)(now_ms - nb.n[id].rx_ms) < (int32_t)NBR_HEARD_MS;
    nb.n[id].s = s;
    nb.n[id].rx_ms = now_ms;
    nb.n[id].rx_frame = frame;
    nb.n[id].age_ms = nbr_age(&nb.n[id], now_ms);
    nb.have[id] = true;
    if (!heard) {
        nb.new_due[id] = true;              /* 처음 또는 10 s 만에 들음 */
    }
    if (nb.new_due[id] && event_spare("nbr_new", id, s.flags)) {
        nb.new_due[id] = false;             /* 줄 고리가 붐비면 다음 기록 때 (이웃마다 약 30~120 ms 마다 온다) */
    }
    if (nb.line_once[id] && (int32_t)(now_ms - nb.line_ms[id]) < (int32_t)NBR_LINE_MS) {
        return;
    }
    char *line = line_slot_spare(NBR_LINE_SPARE);
    if (line == NULL) {
        ++nb.lines_skipped;                 /* 다음 기록 때 다시 (이웃마다 약 30 ms 마다 온다) */
        return;
    }
    nb.line_once[id] = true;
    nb.line_ms[id] = now_ms;
    snprintf(line, LINE_MAX, "N,%lu,%lu,%u,%d,%d,%d,%d,%d,%d,%u,%u,%d,%u,%u\r\n", (unsigned long)frame,
             (unsigned long)now_ms, (unsigned)id, (int)s.x, (int)s.y, (int)s.vx, (int)s.vy, (int)s.tx, (int)s.ty,
             (unsigned)s.state, (unsigned)s.flags, (int)s.h, (unsigned)s.seq, (unsigned)s.age);
}

bool fcl_neighbor_get(uint8_t id, struct fcl_neighbor *out, uint32_t now_ms)
{
    if (id >= UWBF_TAGS || !nb.have[id]) {
        return false;
    }
    *out = nb.n[id];
    const int32_t since = (int32_t)(now_ms - out->rx_ms);
    out->age_ms = nbr_age(out, now_ms);
    /* v3.7: 앵커 지도 위의 위치가 있는 기록만 참 (VALID 가 없거나 지도가 다른 기록은 위치로 쓰지 않는다. out 은 채운다) */
    return since <= (int32_t)NBR_GET_MS && nbr_on_map(out->s.flags);
}

void fcl_neighbor_stats(uint32_t out[3])
{
    out[0] = nb.ok;
    out[1] = nb.bad;
    out[2] = nb.lines_skipped;
}

/* ------------------------------------------------------------------ TT-D-ERG 관 2 나누기 (fcl.h 의 9) */
bool fcl_tube_record(uint8_t out[UWBF_TUBE_LEN], uint32_t now_ms)
{
    const struct ufuse_stats *s = ufuse_get();
    /* 이웃과 같은 지도여야 (UWB 로 잡은 시작 자리, FC 만으로 날지 않음), FC 위치가 새것 */
    if (!s->has_base || !s->started || tg.fc_only || !fresh(g.have_position, g.position_ms, now_ms, NBR_FRESH_MS)) {
        return false;
    }
    const bool control = tg.state == TGS_FLY || tg.state == TGS_DESCEND;
    const bool air = tg_airborne(now_ms);  /* v3.7b 검토 2: 보드가 제어하지 않아도 떠 있으면 AIR, 반지름 0.1 m */
    struct uwbf_tube t;
    unsigned flags = 0;
    if (td.mode == TTD_RUN && td.have_out && (uint32_t)(now_ms - td.out_ms) < TTD_TUBE_MS) {
        t.p0x = td.own[0];
        t.p0y = td.own[1];
        t.p1x = td.own[2];
        t.p1y = td.own[3];
        t.r = td.own[4];
        flags = UWBF_TB_TTD;
    } else {
        /* TT-D-ERG 가 아님: 지금 자리에서 가는 곳까지 (점 이동 제어의 목표, 계단 시험의 끝, 멈춰 있으면 지금 자리) */
        float x, y;
        ufuse_to_map(g.x, g.y, &x, &y);
        float ex = x, ey = y;
        if (st.on) {
            const float travel = fabsf(st.acc) * st.dur * st.dur + TG_STEP_COAST_M, d = st.acc < 0.0f ? -travel : travel;
            ex = st.axis == 0 ? st.x0 + d : x;
            ey = st.axis == 1 ? st.y0 + d : y;
            flags = UWBF_TB_STEP;
        } else if (control && !tg.arrived) {
            ex = tg.tx;
            ey = tg.ty;
        }
        t.p0x = ex;
        t.p0y = ey;
        t.p1x = x;
        t.p1y = y;
        t.r = air ? TTD_POINT_R : 0.0f;
        flags |= td.mode == TTD_WAIT ? UWBF_TB_WAIT : 0U;
    }
    flags |= (air ? UWBF_TB_AIR : 0U) | (s->frozen || s->tripped != UF_TRIP_NONE ? UWBF_TB_UWB_BAD : 0U) |
             (tg.land_latch ? UWBF_TB_LANDING : 0U);
    if (!uwbf_float_ok(t.p0x) || !uwbf_float_ok(t.p0y) || !uwbf_float_ok(t.p1x) || !uwbf_float_ok(t.p1y) ||
        !uwbf_float_ok(t.r)) {
        return false;
    }
    t.flags = (uint8_t)flags;
    t.seq = ++td.tube_seq;
    t.stamp = (uint16_t)now_ms;
    uwbf_put_tube(out, &t);
    return true;
}

void fcl_tube(uint8_t id, const uint8_t rec[UWBF_TUBE_LEN], uint32_t frame, uint32_t now_ms)
{
    struct uwbf_tube t;
    memset(&t, 0, sizeof(t));
    const int check = uwbf_tube_check(rec);
    /* 1 머리·판, 2 CRC, 3 값, 4 내 번호, 5 번호 밖 */
    const int why = id >= UWBF_TAGS ? 5 : id == g.id ? 4 : check != UWBF_TUBE_OK || !uwbf_get_tube(rec, &t) ? check : 0;
    if (why != 0) {
        ++tb.bad;
        if (why == 4) {
            nbr_own_id(1, now_ms);              /* v3.7b 검토 5: 내 번호의 관 = 번호 겹침 */
        }
        /* 처음과 그 뒤 10 s 마다 (v3.7: 줄 고리가 붐비면 다음 버림 때 다시) */
        if ((!tb.bad_logged || (uint32_t)(now_ms - tb.bad_ms) >= TTD_STAT_MS) && event_spare("ttd_tube_bad", why, id)) {
            tb.bad_logged = true;
            tb.bad_ms = now_ms;
        }
        return;
    }
    ++tb.ok;
    const bool heard = tb.have[id] && (int32_t)(now_ms - tb.rx_ms[id]) < (int32_t)NBR_HEARD_MS;
    tb.t[id][0] = t.p0x;
    tb.t[id][1] = t.p0y;
    tb.t[id][2] = t.p1x;
    tb.t[id][3] = t.p1y;
    tb.t[id][4] = t.r;
    tb.flags[id] = t.flags;
    tb.seq[id] = t.seq;
    tb.rx_ms[id] = now_ms;                  /* 받은 것 가운데 마지막 (나이로 버리지 않는다) */
    tb.rx_frame[id] = frame;                /* v3.7b 2차 검토: 상태와 같은 방송인지 (ttd_air_neighbor) */
    tb.have[id] = true;
    if (nbr_tube_air(t.flags)) {
        nb.air_seen[id] = true;             /* v3.7b 검토 1 */
        nb.air_ms[id] = now_ms;
    }
    if (!heard) {
        tb.new_due[id] = true;
    }
    if (tb.new_due[id] && event_spare("ttd_tube_new", id, t.flags)) {
        tb.new_due[id] = false;             /* 줄 고리가 붐비면 다음 관 때 */
    }
}

bool fcl_tube_get(uint8_t id, float out[5], uint32_t *rx_ms)
{
    if (id >= UWBF_TAGS || !tb.have[id]) {
        return false;
    }
    for (unsigned k = 0; k < 5U; ++k) {
        out[k] = tb.t[id][k];
    }
    *rx_ms = tb.rx_ms[id];
    return true;
}

void fcl_ttd_info(float out[16])
{
    const float v[16] = { (float)td.mode, (float)td.pv[0], (float)td.pv[1], (float)td.pr[0], (float)td.pr[1],
                          td.u[0], td.u[1], td.delta, (float)td.binding, (float)td.n_held, td.min_gap,
                          (float)td.steps, (float)td.fails, td.arrived ? 1.0f : 0.0f, (float)td.n_obs,
                          (float)td.lines_skipped };
    memcpy(out, v, sizeof(v));
}

/* E 줄: 관 받음·버림 누계, 건너뛴 T 줄 (10 s 마다, 바뀌었으면) */
static void ttd_stat_lines(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - td.stat_ms) < TTD_STAT_MS) {
        return;
    }
    td.stat_ms = now_ms;
    /* 누계라 줄 고리가 붐벼 못 쓰면 10 s 뒤에 (v3.7) */
    if ((tb.ok != tb.stat_ok || tb.bad != tb.stat_bad) && event_spare("ttd_tube_stat", (long)tb.ok, (long)tb.bad)) {
        tb.stat_ok = tb.ok;
        tb.stat_bad = tb.bad;
    }
    if (td.lines_skipped != td.stat_skipped && event_spare("ttd_line_skip", (long)td.lines_skipped, 0)) {
        td.stat_skipped = td.lines_skipped;
    }
}

/* 노트북으로 이웃 하나: DEBUG_FLOAT_ARRAY name "NBR", array_id = 이웃 번호. v3.7: 태그 모드(op 0 뒤)에서만, 1 s 마다,
 * 10 s 안에 들었고 마지막 기록이 지도 위의 위치(nbr_on_map)인 이웃을 돌아가며 (VALID 가 아닌 기록은 위치 0 이라 보내지 않는다:
 * n6_goto 는 표시를 보지 않고 그린다. 안 보내면 노트북에서 마지막 것이 나이로 흐려지고 지워진다) */
static void nbr_status(uint32_t now_ms)
{
    if (!tg.tag_mode || (uint32_t)(now_ms - nb.ble_ms) < NBR_BLE_MS) {
        return;
    }
    for (unsigned k = 0; k < UWBF_TAGS; ++k) {
        const unsigned id = (nb.next + k) % UWBF_TAGS;
        const struct fcl_neighbor *n = &nb.n[id];
        const int32_t since = (int32_t)(now_ms - n->rx_ms);
        if (!nb.have[id] || since >= (int32_t)NBR_HEARD_MS || !nbr_on_map(n->s.flags)) {
            continue;
        }
        nb.ble_ms = now_ms;
        nb.next = (uint8_t)((id + 1U) % UWBF_TAGS);
        uint8_t p[20 + 4 * NBR_DATA] = { 0 };
        const uint64_t usec = (uint64_t)n->rx_frame * g.frame_us;
        put_u32(p, (uint32_t)usec);
        put_u32(p + 4, (uint32_t)(usec >> 32));
        p[8] = (uint8_t)id;
        memcpy(p + 10, "NBR", 3);
        const float v[NBR_DATA] = { (float)n->s.x * 0.001f, (float)n->s.y * 0.001f, (float)n->s.vx * 0.001f,
                                    (float)n->s.vy * 0.001f, (float)n->s.tx * 0.001f, (float)n->s.ty * 0.001f,
                                    (float)n->s.h * 0.001f, (float)nbr_age(n, now_ms) * 0.001f,
                                    (float)n->s.state, (float)n->s.flags };
        for (unsigned i = 0; i < NBR_DATA; ++i) {
            put_float(p + 20 + 4 * i, v[i]);
        }
        (void)send_message(false, MSG_DEBUG_FLOAT_ARRAY, p, (uint8_t)sizeof(p), CRC_DEBUG_FLOAT_ARRAY);
        return;
    }
}

/* 받음·버림 누계와 건너뛴 N 줄 (10 s 마다, 바뀌었으면) */
static void nbr_stat_lines(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - nb.stat_ms) < NBR_STAT_MS) {
        return;
    }
    nb.stat_ms = now_ms;
    /* 누계라 줄 고리가 붐벼 못 쓰면 10 s 뒤에 (v3.7) */
    if ((nb.ok != nb.stat_ok || nb.bad != nb.stat_bad) && event_spare("nbr_stat", (long)nb.ok, (long)nb.bad)) {
        nb.stat_ok = nb.ok;
        nb.stat_bad = nb.bad;
    }
    if (nb.lines_skipped != nb.stat_skipped && event_spare("nbr_line_skip", (long)nb.lines_skipped, 0)) {
        nb.stat_skipped = nb.lines_skipped;
    }
}

/* 보드만 시험 (tag_f.c 의 TAGF_BENCH): 11-28 고정한 앵커 (실험/8_점이동_1대/앵커좌표_1128.csv). 노트북이 다시 보내면 그것을 쓴다 */
void fcl_bench(float height_m)
{
    static const float anchors[UPOS_ANCHORS][3] = {
        { 4.954f, 0.202f, 2.58f }, { -0.619f, -2.895f, 2.38f }, { -2.219f, 3.443f, 2.38f },
    };
    bool ok = upos_set_options(0.0f, 0.0f) && height_m >= 0.0f && height_m <= 2.5f;
    for (unsigned i = 0; i < UPOS_ANCHORS; ++i) {
        ok = upos_set_anchor(i + 1U, anchors[i][0], anchors[i][1], anchors[i][2]) && ok;
    }
    nb.bench_h = ok ? height_m : 0.0f;
    event(ok ? "bench" : "bench_bad", to_mm(height_m), (long)upos_anchor_mask());
}

/* ------------------------------------------------------------------ 대본 */
static uint32_t seg_frames(const struct seg *s, uint8_t speed_cm, uint32_t frame_us)
{
    if (s->forward_cm == 0 && s->right_cm == 0) {
        return (uint32_t)(((uint64_t)s->hold_ms * 1000U) / frame_us);
    }
    const uint32_t distance = (uint32_t)(s->forward_cm < 0 ? -s->forward_cm : s->forward_cm) +
                              (uint32_t)(s->right_cm < 0 ? -s->right_cm : s->right_cm);
    /* 거리 / 속도를 프레임 수로 (올림) */
    return (uint32_t)(((uint64_t)distance * 1000000U + (uint64_t)speed_cm * frame_us - 1U) / ((uint64_t)speed_cm * frame_us));
}

/* phase: 대본의 몇 번째 줄부터 시작할지 (끝까지 가면 처음으로 돌아가 count 줄을 다 한다). row 는 그 기체가 한 줄 수 */
static bool script_velocity(uint8_t script, uint8_t speed_cm, uint32_t frame_us, uint32_t step, unsigned phase,
                            int16_t *vx_cm, int16_t *vy_cm, uint16_t *row)
{
    *vx_cm = *vy_cm = 0;
    *row = 0;
    if (script < 1 || script > FCL_SCRIPTS || speed_cm == 0 || frame_us == 0) {
        return false;
    }
    const struct seg *segs = scripts[script - 1].segs;
    const unsigned count = scripts[script - 1].count;
    for (unsigned i = 0; i < count; ++i) {
        const struct seg *s = &segs[(i + phase) % count];
        const uint32_t frames = seg_frames(s, speed_cm, frame_us);
        if (step < frames) {
            *row = (uint16_t)i;
            *vx_cm = (int16_t)(s->forward_cm > 0 ? speed_cm : s->forward_cm < 0 ? -(int16_t)speed_cm : 0);
            *vy_cm = (int16_t)(s->right_cm > 0 ? speed_cm : s->right_cm < 0 ? -(int16_t)speed_cm : 0);
            return true;
        }
        step -= frames;
    }
    *row = (uint16_t)count;
    return false;
}

bool fcl_script_velocity(uint8_t script, uint8_t speed_cm, uint32_t frame_us, uint32_t step, int16_t *vx_cm,
                         int16_t *vy_cm, uint16_t *row)
{
    return script_velocity(script, speed_cm, frame_us, step, 0U, vx_cm, vy_cm, row);
}

/* 네모(대본 6): 이 기체의 출발 줄과, 네모에 끼지 않고 제자리에 있을지. fcl.h 의 FCL_SCRIPT_SQUARE */
static unsigned square_phase(const struct uwbf_control *ctl, bool *hold)
{
    const unsigned stride = (ctl->mover == UWBF_MOVER_ALL || ctl->mover == 0U) ? 1U : ctl->mover;
    const unsigned corner = (unsigned)g.id * stride;
    *hold = corner >= FCL_SQUARE_CORNERS;
    return (corner % FCL_SQUARE_CORNERS) * 2U;
}

uint32_t fcl_script_extent_cm(uint8_t script)
{
    if (script < 1 || script > FCL_SCRIPTS) {
        return 0;
    }
    int32_t forward = 0, right = 0, extent = 0;
    for (unsigned i = 0; i < scripts[script - 1].count; ++i) {
        forward += scripts[script - 1].segs[i].forward_cm;
        right += scripts[script - 1].segs[i].right_cm;
        const int32_t a = forward < 0 ? -forward : forward, b = right < 0 ? -right : right;
        extent = a > extent ? a : extent;
        extent = b > extent ? b : extent;
    }
    return (uint32_t)extent;
}

/* 그만둔다. hold: 속도 0 을 몇 번 보낸다. land: 착륙 명령을 몇 번 보낸다. 둘 다 아니면 아무것도 보내지 않는다 */
static void stop(const char *why, long a, long b, bool hold, bool land, uint32_t now_ms)
{
    event(why, a, b);
    g.state = FCL_STOPPED;
    g.latched = true;
    g.command_vx = g.command_vy = 0;
    g.stop_left = hold ? STOP_REPEATS : 0;
    if (land && g.land_left < LAND_REPEATS) {
        g.land_left = LAND_REPEATS;     /* 이미 남은 LAND (점 이동 제어가 낸 것)를 지우지 않는다 */
    }
    g.repeat_ms = now_ms - REPEAT_MS;   /* 첫 번째는 다음 tick 에서 바로 */
    if (land) {
        event("land_sent", 0, 0);
    }
}

static bool same_script(const struct uwbf_control *a, const struct uwbf_control *b)
{
    return a->script == b->script && a->command == b->command && a->start == b->start && a->mover == b->mover &&
           a->speed == b->speed && a->limit == b->limit;
}

static void emit_state_line(bool sent, uint32_t now_ms)
{
    char *line = line_slot();
    if (line == NULL) {
        return;
    }
    int n = snprintf(line, LINE_MAX, "C,%lu,", (unsigned long)g.frame);
    if (g.have_position) {
        n += snprintf(line + n, (size_t)(LINE_MAX - n), "%ld,%ld,%ld,%ld,%ld,%ld,", (long)(g.x * 1000.0f),
                      (long)(g.y * 1000.0f), (long)(g.z * 1000.0f), (long)(g.vx * 1000.0f), (long)(g.vy * 1000.0f),
                      (long)(g.vz * 1000.0f));
    } else {
        n += snprintf(line + n, (size_t)(LINE_MAX - n), ",,,,,,");
    }
    if (g.have_attitude) {
        n += snprintf(line + n, (size_t)(LINE_MAX - n), "%ld,%ld,%ld,", (long)(g.roll * 5729.578f),
                      (long)(g.pitch * 5729.578f), (long)(g.yaw * 5729.578f));
    } else {
        n += snprintf(line + n, (size_t)(LINE_MAX - n), ",,,");
    }
    snprintf(line + n, (size_t)(LINE_MAX - n), "%ld,%ld,%lu,%u,%u,%u,%d,%d,%u,%lu,%lu\r\n",
             g.have_position ? (long)(uint32_t)(now_ms - g.position_ms) : -1L,
             g.have_attitude ? (long)(uint32_t)(now_ms - g.attitude_ms) : -1L, (unsigned long)g.mode,
             (unsigned)g.armed, (unsigned)g.state, (unsigned)g.row, 10 * (int)g.command_vx, 10 * (int)g.command_vy,
             (unsigned)sent, (unsigned long)g.position_fc_ms, (unsigned long)g.attitude_fc_ms);
}

void fcl_control(uint32_t frame, const struct uwbf_control *ctl, bool log_ok, uint32_t now_ms)
{
    bool sent = false;
    const bool hb_ok = g.fc_seen && (uint32_t)(now_ms - g.heartbeat_ms) < FCL_HEARTBEAT_FRESH_MS;
    const bool pos_ok = g.have_position && (uint32_t)(now_ms - g.position_ms) < FCL_POSITION_FRESH_MS;
    const bool guided = hb_ok && g.armed && g.mode == FCL_MODE_GUIDED;

    /* 기록이 되는지: 안 되는 상태가 이어진 시간을 잰다 */
    if (log_ok) {
        g.log_bad = false;
    } else if (!g.log_bad) {
        g.log_bad = true;
        g.log_bad_ms = now_ms;
    }
    const bool log_dead = g.log_bad && (uint32_t)(now_ms - g.log_bad_ms) > FCL_LOG_TIMEOUT_MS;

    /* 대본이 바뀌었거나 앵커 1 이 다시 켜졌으면(프레임 번호가 뒤로 감) 처음부터 */
    if (!g.have_control || !same_script(ctl, &g.ctl) || frame < g.frame) {
        if (g.state == FCL_RUN) {
            g.frame = frame;
            stop("abort_ctl", ctl->script, (long)ctl->start, true, false, now_ms);
        }
        g.state = FCL_IDLE;
        g.latched = false;
        g.command_valid = false;
        g.ctl = *ctl;
        g.have_control = true;
    }
    g.frame = frame;
    g.control_ms = now_ms;

    const bool active = ctl->command == UWBF_CMD_RUN && ctl->script >= 1 && ctl->script <= FCL_SCRIPTS &&
                        ctl->speed != 0 && tg.state == TGS_OFF && !tg.script_block;
    /* 점 이동 제어를 쓰기 시작했으면(시작 자리를 잡음) 대본은 보드를 다시 켤 때까지 돌리지 않는다:
     * 그만(op 6) 뒤 앵커 1 의 RUN 이 그 자리에서 대본을 시작하지 않게 */
    const uint8_t limit = ctl->limit < FCL_HARD_LIMIT_CM ? ctl->limit : FCL_HARD_LIMIT_CM;
    const uint8_t speed = ctl->speed < limit ? ctl->speed : limit;

    if (!active) {
        if (g.state == FCL_RUN) {
            stop("abort_ctl", ctl->script, ctl->command, true, false, now_ms);
        } else if (!g.latched) {
            g.state = FCL_IDLE;
        }
    } else if (g.state == FCL_IDLE || g.state == FCL_READY) {
        if (frame < ctl->start) {
            g.state = (frame + READY_FRAMES >= ctl->start && guided && pos_ok && log_ok) ? FCL_READY : FCL_IDLE;
        } else if (frame - ctl->start > FCL_START_WINDOW_FRAMES || !guided || !pos_ok || !log_ok || speed == 0) {
            /* 늦게 왔거나 준비가 안 됐다. 이 대본에는 끼지 않는다 */
            g.state = FCL_SKIPPED;
            g.latched = true;
            event("skip_notready", (long)(frame - ctl->start),
                  (guided ? 0 : 1) | (pos_ok ? 0 : 2) | (log_ok ? 0 : 4) | (speed != 0 ? 0 : 8));
        } else {
            g.state = FCL_RUN;
            g.x0 = g.x;
            g.y0 = g.y;
            g.command_valid = false;
            event("start", ctl->script, speed);
        }
    }

    if (g.state == FCL_RUN) {
        const float zone_m = (float)(fcl_script_extent_cm(ctl->script) + FCL_ZONE_MARGIN_CM) * 0.01f;
        const float dx = g.x - g.x0, dy = g.y - g.y0;
        int16_t vx = 0, vy = 0;
        uint16_t row = 0;
        bool hold = false;
        const unsigned phase = ctl->script == FCL_SCRIPT_SQUARE ? square_phase(ctl, &hold) : 0U;
        if (!hb_ok) {
            stop("abort_stale", 1, (long)(uint32_t)(now_ms - g.heartbeat_ms), true, false, now_ms);
        } else if (!g.armed) {
            stop("abort_disarm", 0, 0, false, false, now_ms);
        } else if (g.mode != FCL_MODE_GUIDED) {
            stop("abort_mode", (long)g.mode, 0, false, false, now_ms);   /* 조종기나 노트북이 가져갔다 */
        } else if (!pos_ok) {
            stop("abort_stale", 2, (long)(uint32_t)(now_ms - g.position_ms), true, false, now_ms);
        } else if (dx > zone_m || dx < -zone_m || dy > zone_m || dy < -zone_m) {
            stop("abort_zone", (long)(dx * 1000.0f), (long)(dy * 1000.0f), false, true, now_ms);
        } else if (log_dead) {
            stop("abort_log", (long)(uint32_t)(now_ms - g.log_bad_ms), 0, false, true, now_ms);
        } else if (!script_velocity(ctl->script, speed, g.frame_us, frame - ctl->start, phase, &vx, &vy, &row)) {
            g.row = row;
            g.state = FCL_DONE;
            g.latched = true;
            g.command_vx = g.command_vy = 0;
            g.stop_left = STOP_REPEATS;
            g.repeat_ms = now_ms - REPEAT_MS;
            event("done", ctl->script, (long)(frame - ctl->start));
        } else {
            if (hold || (ctl->script != FCL_SCRIPT_SQUARE && ctl->mover != UWBF_MOVER_ALL && ctl->mover != g.id)) {
                vx = vy = 0;     /* 이번 대본에서 움직이는 기체가 아니다: 제자리 */
            }
            g.row = row;
            if (!g.command_valid || vx != g.command_vx || vy != g.command_vy ||
                frame - g.last_command_frame >= FCL_COMMAND_EVERY_FRAMES) {
                g.command_vx = vx;
                g.command_vy = vy;
                g.command_valid = true;
                g.last_command_frame = frame;
                send_velocity(vx, vy, now_ms);
                sent = true;
            }
        }
    }
    if (sent || g.position_new) {
        g.position_new = false;
        emit_state_line(sent, now_ms);
    }
    ttd_frame(frame, now_ms);              /* v3.7: TT-D-ERG 시작 조건, 이번 프레임의 걸음을 맡김 (fcl.h 의 9) */
}

/* 노트북 링크가 끊겼을 때: 먼저 착륙, 땅에 닿은 뒤 시동 끔 (fcl.h 의 5) */
static void gcs_watch(uint32_t now_ms)
{
    if (!g.gcs_seen) {
        return;                    /* 켠 뒤 노트북을 한 번도 못 봄: 아무것도 안 한다 */
    }
    const uint32_t quiet_ms = now_ms - g.gcs_heartbeat_ms;
    if (quiet_ms < FCL_GCS_LOST_MS) {
        return;
    }
    if (!g.gcs_lost) {
        g.gcs_lost = true;
        event("gcs_lost", (long)quiet_ms, (long)g.armed);
        if (tg.tag_mode && tg.state == TGS_OFF) {
            /* 노트북이 끊겼다 (바닥): 다음에 붙는 프로그램이 태그 모드가 아닐 수 있으니 예전처럼 넘긴다 (다시 op 0 이면 태그 모드) */
            tg.tag_mode = false;
            event("tg_mode_off", 0, 0);
        }
    }
    const bool fc_fresh = g.fc_seen && (uint32_t)(now_ms - g.heartbeat_ms) < FCL_GCS_FC_FRESH_MS;
    if (!fc_fresh || !g.armed || (uint32_t)(now_ms - g.gcs_command_ms) < FCL_GCS_RESEND_MS) {
        return;
    }
    if (g.mode != FCL_MODE_LAND) {
        /* 먼저 착륙. FC 의 GCS 페일세이프가 이미 LAND 로 바꿨으면 여기 오지 않는다 */
        g.gcs_command_ms = now_ms;
        ++g.gcs_lands;
        event("gcs_land", (long)g.mode, (long)quiet_ms);
        send_land();
        return;
    }
    if (!g.in_land) {
        return;
    }
    const uint32_t land_ms = now_ms - g.land_since_ms;
    if (land_ms < FCL_GCS_LAND_MS) {
        return;
    }
    /* 팀 규칙 그대로: LAND 9 s 면 거리 센서와 상관없이 끈다. 거리 센서 값은 사건 줄에 기록만 한다.
     * (11-25 5호기: 넘어진 기체를 손으로 들자 거리 센서가 높다고 해서 시동 끔이 미뤄졌다. 그래서 "높으면 기다림"을 뺐다) */
    const bool range_ok = g.have_range && (uint32_t)(now_ms - g.range_ms) < FCL_RANGE_FRESH_MS &&
                          g.range_cm < g.range_max_cm;
    g.gcs_command_ms = now_ms;
    ++g.gcs_disarms;
    event("gcs_disarm", (long)land_ms, range_ok ? 10L * g.range_cm : -1L);
    send_command(CMD_COMPONENT_ARM_DISARM, 0.0f, (float)FORCE_DISARM_MAGIC);
}

void fcl_tick(uint32_t now_ms)
{
    const bool hb_ok = g.fc_seen && (uint32_t)(now_ms - g.heartbeat_ms) < 3000U;
    if (g.fc_seen && !hb_ok) {
        g.fc_seen = false;
        g.have_position = g.have_attitude = false;
        for (unsigned i = 0; i < EXTRAS; ++i) {
            g.extra[i].have = false;
        }
        event("fc_lost", 0, 0);
    }
    /* 위치와 자세가 안 오면 다시 요청한다 (노트북이 스트림을 껐다 켜면 요청이 지워진다) */
    if (hb_ok) {
        const bool slow = g.slow_positions >= SLOW_POSITIONS;
        if ((!g.have_position || (uint32_t)(now_ms - g.position_ms) > REQUEST_AFTER_MS || slow) &&
            (uint32_t)(now_ms - g.request_position_ms) > REQUEST_EVERY_MS) {
            if (slow) {
                event("pos_slow", (long)g.slow_positions, 0);
            }
            g.slow_positions = 0;
            g.request_position_ms = now_ms;
            send_command(CMD_SET_MESSAGE_INTERVAL, (float)MSG_LOCAL_POSITION_NED, (float)POSITION_INTERVAL_US);
        }
        if ((!g.have_attitude || (uint32_t)(now_ms - g.attitude_ms) > REQUEST_AFTER_MS ||
             (uint32_t)(now_ms - g.request_attitude_ms) > REASSERT_MS) &&
            (uint32_t)(now_ms - g.request_attitude_ms) > REQUEST_EVERY_MS) {
            g.request_attitude_ms = now_ms;
            send_command(CMD_SET_MESSAGE_INTERVAL, (float)MSG_ATTITUDE, (float)ATTITUDE_INTERVAL_US);
        }
        /* 기록용 메시지: 한 tick 에 하나만 요청한다 (FC 쪽 UART 에 몰리지 않게) */
        for (unsigned i = 0; i < EXTRAS; ++i) {
            const uint32_t since = now_ms - g.extra[i].request_ms;
            if ((!g.extra[i].have || (uint32_t)(now_ms - g.extra[i].rx_ms) > REQUEST_AFTER_MS || since > REASSERT_MS) &&
                since > REQUEST_EVERY_MS) {
                g.extra[i].request_ms = now_ms;
                send_command(CMD_SET_MESSAGE_INTERVAL, (float)extra_cfg[i].msg, (float)extra_cfg[i].interval_us);
                break;
            }
        }
    }
    gcs_watch(now_ms);
    /* 점 이동 제어 (fcl.h 의 7) */
    if (tg.home_pending && (uint32_t)(now_ms - tg.home_ms) > TG_HOME_WAIT_MS) {
        tg.home_pending = false;
        tg.home_failed = true;
        /* 이번 시도의 정상/전체 풀이 수, 마지막에 쓴 앵커 (비트 1 = A1, 2 = A2, 4 = A3; 7 = 셋 다) */
        event("tg_home_fail", (long)tg.home_good, (long)tg.home_fixes);
        event("tg_home_used", (long)tg.last_used, 0);
    }
    tg_step(now_ms);
    tg_status(now_ms);
    /* 기체끼리 위치 나누기 (fcl.h 의 8) */
    nbr_status(now_ms);
    nbr_stat_lines(now_ms);
    if (nb.own_on && !nbr_own_conflict(now_ms)) {
        nb.own_on = false;                 /* v3.7b 검토 5: 10 s 안 들림. 다음 겹침은 다시 E nbr_own_id */
    }
    /* TT-D-ERG (fcl.h 의 9) */
    ttd_status(now_ms);
    ttd_stat_lines(now_ms);
    /* 앵커 1 의 Poll 이 끊겼다: 속도 0 을 보내고 그만둔다 */
    if (g.state == FCL_RUN && (uint32_t)(now_ms - g.control_ms) > FCL_LINK_TIMEOUT_MS) {
        stop("abort_link", (long)(uint32_t)(now_ms - g.control_ms), 0, true, false, now_ms);
    }
    if ((g.stop_left != 0 || g.land_left != 0) && (uint32_t)(now_ms - g.repeat_ms) >= REPEAT_MS) {
        g.repeat_ms = now_ms;
        if (g.land_left != 0) {
            --g.land_left;
            send_land();
        } else {
            --g.stop_left;
            /* 그사이 조종기가 가져갔거나 점 이동 제어가 맡았으면 보내지 않는다 */
            if (g.mode == FCL_MODE_GUIDED && tg.state == TGS_OFF && !tg.brake) {
                send_velocity(0, 0, now_ms);
            }
        }
    }
    const bool fc_fresh = fresh(g.fc_seen, g.heartbeat_ms, now_ms, TG_HB_MS);
    /* 그만(op 6) 뒤: FC 가 GUIDED 인 동안 3.5 s 속도 0 (지역 좌표, 기수 그대로) */
    if (tg.brake) {
        if (tg.state != TGS_OFF || (uint32_t)(now_ms - tg.brake_ms) > TG_BRAKE_MS ||
            (fc_fresh && (!g.armed || g.mode != FCL_MODE_GUIDED))) {
            tg.brake = false;
        } else if ((uint32_t)(now_ms - tg.brake_sent_ms) >= TG_BRAKE_EVERY_MS) {
            tg.brake_sent_ms = now_ms;
            send_velocity_ned(0.0f, 0.0f, 0.0f, ufuse_yaw0(), now_ms);
        }
    }
    /* 보드가 LAND 를 냈다: FC 가 GUIDED 를 벗어나거나 시동이 꺼질 때까지 1 s 마다 다시 */
    if (tg.land_latch) {
        if (fc_fresh && (!g.armed || g.mode != FCL_MODE_GUIDED)) {
            tg.land_latch = false;
            event("tg_land_ok", (long)g.mode, g.armed);
        } else if (g.land_left == 0 && (uint32_t)(now_ms - tg.land_ms) >= TG_LAND_RETRY_MS) {
            tg.land_ms = now_ms;
            send_land();
        }
    }
}

void fcl_set_orphan_land(bool on)
{
    tg.orphan_land = on;
}

void fcl_init(uint8_t tag_id, uint32_t frame_us, const struct fcl_io *io)
{
    memset(&g, 0, sizeof(g));
    g.id = tag_id;
    g.frame_us = frame_us;
    g.io = *io;
    g.fc_sysid = 1;
    g.fc_compid = MAV_COMP_AUTOPILOT;
    g.mode = 0xFFFFFFFFUL;
    /* 첫 요청은 HEARTBEAT 를 보자마자 나가게 */
    g.request_position_ms = g.request_attitude_ms = 0U - (uint32_t)REQUEST_EVERY_MS - 1U;
    for (unsigned i = 0; i < EXTRAS; ++i) {
        g.extra[i].request_ms = 0U - (uint32_t)REQUEST_EVERY_MS - 1U;
    }
    g.gcs_command_ms = 0U - (uint32_t)FCL_GCS_RESEND_MS - 1U;
    g.uwb_ble_ms = 0U - (uint32_t)UWB_NOCONF_MS - 1U;
    upos_reset();
    memset(&tg, 0, sizeof(tg));
    tg.speed = TG_SPEED_DEFAULT;
    ufuse_reset();
    memset(&nb, 0, sizeof(nb));
    nb.ble_ms = 0U - (uint32_t)NBR_BLE_MS - 1U;   /* 태그 모드에서 이웃을 처음 들으면 바로 NBR 하나 */
    nb.stat_ms = 0U;
    memset(&tb, 0, sizeof(tb));
    memset(&td, 0, sizeof(td));
    td.unheld_id = -1;
    memset(&st, 0, sizeof(st));
    ttd_defaults();                                /* 시험 방 값 (fcl.h 의 9) */
}
