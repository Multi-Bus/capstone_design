/* UWB 로 FC 위치(광류)의 밀림을 고친다 (보드와 상관없는 계산, 2026-11-28 tagf-v3.4).
 * n6_goto.py 의 UwbFusion 을 그대로 C 로 옮겼다 (같은 상수, 같은 순서). PC 에서도 컴파일된다.
 *
 * 지도 위치 = Rot(delta) · q + b,   q = Rot(-yaw0) · (FC 위치 - 시작 때 FC 위치)
 *   b     : 시작 자리 + 지금까지의 밀림. UWB 와의 차이를 TAU 에 걸쳐 따라간다 (알파-베타, 밀림 빠르기 rate 도 잰다).
 *   delta : 기체를 놓은 방향 오차 + FC 기수의 밀림. 1~2 s 사이에 30 cm 넘게 움직인 구간들의 이동 방향을 비교해 고친다.
 * 버림: 예상 자리에서 GATE 넘게 벗어난 UWB. 앵커가 셋뿐이라 거리 하나가 틀리면 잔차로는 잘 안 보이고 위치가 튄다.
 * 안전장치: 최근 5 s 의 40 % 이상을 버리거나, b 가 10 s 안에 0.5 m 넘게 바뀌면 보정을 멈춘다(frozen, tripped).
 * 숫자가 아닌 입력(NaN, inf)은 넣지 않는다(UF_SKIP).
 *
 * 시간은 ms (uint32, 넘어가도 차이로만 쓴다). 모든 버퍼는 고정 크기 고리 (넘치면 가장 오래된 것을 버린다).
 */
#ifndef UWB_UFUSE_H
#define UWB_UFUSE_H

#include <stdbool.h>
#include <stdint.h>

enum ufuse_result { UF_SKIP = 0, UF_WAIT = 1, UF_REJECT = 2, UF_OK = 3 };
/* v3.5: 'b 가 모두 1 m 넘게 옮겨 감'(UF_TRIP_TOTAL, v3.4 검토 뒤 더했던 것)은 뺐다. 11-29 비행에서 b 는 FC 광류 밀림을
 * 따라 1.16 cm/s 로 꾸준히 옮겨 갔고(49 s 에 0.48 m), 2~3분 비행이면 멀쩡한 보정을 끄게 된다. 천천히 쌓이는 UWB 치우침은
 * FC 밀림과 구별되지 않는다 (남은 약점, fcl.h 의 7). 번호 3 은 쓰지 않는다 */
enum ufuse_trip { UF_TRIP_NONE = 0, UF_TRIP_REJECTS = 1, UF_TRIP_DRIFT = 2 };

struct ufuse_stats {
    float b_x, b_y, b0_x, b0_y;     /* 지금 b, 처음 잡은 b */
    float rate_x, rate_y;           /* 밀림 빠르기 (지도, m/s) */
    float delta;                    /* rad */
    float last_innov;               /* 마지막 UWB 와 예상 자리의 차이 m */
    uint32_t n_ok, n_rej, last_ok_ms;
    bool has_base, started, frozen;
    uint8_t tripped;                /* enum ufuse_trip */
};

void ufuse_reset(void);
/* 시작 때 FC 위치 (북, 동)와 기수 (rad). 지도 +x = 이때 기체 앞 */
void ufuse_set_base(float n0, float e0, float yaw0);
/* UWB 한 점 (태그가 정상이라 한 것만) + 같은 때 FC 위치. 돌려주는 것: enum ufuse_result */
int ufuse_add(uint32_t now_ms, float ux, float uy, float fc_n, float fc_e);
/* 최근 1.5 s 의 UWB 로 b 를 (다시) 잡는다. 3점 미만이면 false. *dx, *dy = 이전 가정에서 옮긴 양 */
bool ufuse_start(uint32_t now_ms, float *dx, float *dy);
/* FC 위치 -> 지도. ufuse_set_base 전이면 (0, 0) */
void ufuse_to_map(float n, float e, float *x, float *y);
/* FC 속도 -> 지도 속도 (밀림 빠르기 포함 = 실제 속도) */
void ufuse_vel_to_map(float vn, float ve, float *vx, float *vy);
/* 지도 속도 -> FC 속도 (명령용, 밀림 빠르기는 부르는 쪽이 따로 뺀다) */
void ufuse_vel_to_ned(float vx, float vy, float *vn, float *ve);
/* 밀림 빠르기 (지도). 보정이 멈췄거나 시작 전이면 0 */
void ufuse_drift_rate(float *rx, float *ry);
/* 사람이 켜고 끔. 켜면 스스로 끈 기록을 지운다 */
void ufuse_set_use(bool on);
float ufuse_yaw0(void);
const struct ufuse_stats *ufuse_get(void);

#endif
