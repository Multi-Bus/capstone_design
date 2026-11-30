/* UWB 위치 (보드와 상관없는 계산, 2026-11-28 tagf-v3.3): 앵커 세 대까지의 거리 + 태그 안테나 높이 -> (x, y).
 *
 * 좌표계: 앵커를 잰 바닥 좌표 (n6_goto 지도와 같음: 구역 가운데 (0,0), x 앞, y 오른쪽, z 바닥에서 위, m).
 * 앵커 좌표와 거리 보정은 노트북이 연결할 때 보낸다(fcl.c 의 UWB 설정 명령). 앵커가 옮겨져도 펌웨어를 다시 올리지 않는다.
 *
 * 풀이: 높이를 태그 안테나 높이로 고정하고 (x, y) 를 가우스-뉴턴으로 푼다. 거리 모형은 3차원 거리.
 *   앵커 셋이 거의 같은 천장 높이라 UWB 만으로는 높이가 잘 안 나온다 -> 높이는 거리 센서에서 받는다.
 *   처음 값: 2 s 안에 푼 위치가 있으면 그것, 없으면 앵커 셋의 가운데.
 *   잔차: 세 거리가 풀이 점과 안 맞는 정도 (rms). 11-26 위치 시험에서 평소 4~11 cm, 30 cm 넘으면 버린다.
 *   거리가 셋 다 있어야 푼다 (둘이면 답이 두 개).
 * 연산: 반복 한 번에 제곱근 3개와 곱셈 수십 개, 보통 3~5번이면 끝난다 (수 µs). 6 프레임(120 ms)에 한 번.
 */
#ifndef UWB_UPOS_H
#define UWB_UPOS_H

#include <stdbool.h>
#include <stdint.h>

#define UPOS_ANCHORS 3
#define UPOS_RESIDUAL_MAX_M 0.30f    /* 잔차가 이보다 크면 버림 */
#define UPOS_FAR_M 20.0f             /* 앵커 셋의 가운데에서 이보다 멀면 버림 (잘못 수렴) */
#define UPOS_KEEP_MS 2000U           /* 지난 위치를 처음 값으로 쓰는 시간 */

enum upos_status {
    UPOS_OK = 0,
    UPOS_NO_CONFIG = 1,   /* 앵커 좌표를 아직 못 받음 */
    UPOS_FEW = 2,         /* 거리가 셋이 안 됨 */
    UPOS_DIVERGED = 3,    /* 풀이가 수렴하지 않음 */
    UPOS_RESIDUAL = 4,    /* 세 거리가 너무 안 맞음 */
    UPOS_FAR = 5,         /* 엉뚱한 곳으로 풀림 */
};

struct upos_fix {
    float x, y;           /* m */
    float residual;       /* m, rms */
    float height;         /* 쓴 안테나 높이 m */
    uint8_t used;         /* 쓴 앵커 (비트 0 = 앵커 1) */
    uint8_t status;       /* enum upos_status */
    uint8_t iterations;
};

void upos_reset(void);
/* anchor 1..3. 좌표가 말이 안 되면 false */
bool upos_set_anchor(unsigned anchor, float x, float y, float z);
/* antenna_offset_m: 거리 센서 값에 더해 태그 안테나 높이로 쓴다. range_bias_m: 모든 거리에 더한다 (태그 보정) */
bool upos_set_options(float antenna_offset_m, float range_bias_m);
bool upos_configured(void);
uint8_t upos_anchor_mask(void);       /* 받은 앵커 (비트 0 = 앵커 1) */
float upos_antenna_offset(void);
/* mm[i] = 앵커 i+1 까지 거리 (mm), valid 비트 i 가 1 인 것만 쓴다. height_m = 태그 안테나의 바닥에서 높이 */
struct upos_fix upos_solve(const int32_t mm[UPOS_ANCHORS], uint8_t valid, float height_m, uint32_t now_ms);

#endif
