/* 비행용 빌드에서만 쓰는 부분: UART 두 개(노트북 쪽 BLE, 비행 제어기)와 fcl.c 를 잇는다. 설명은 flight.c */
#ifndef UWB_FLIGHT_H
#define UWB_FLIGHT_H

#include <stdbool.h>
#include <stdint.h>
#include "frames.h"

void flight_init(uint8_t tag_id, uint32_t frame_us);
/* 조용한 구간에서 자주 부른다. UART 로 들어온 것을 조금씩(한 번에 96바이트까지) 넘긴다. 일을 했으면 참 */
bool flight_service(uint32_t now_us);
/* 프레임마다 한 번(제어 계산): 대본과 안전을 보고 속도 명령을 낸다 */
void flight_control(uint32_t frame, const struct uwbf_control *ctl, bool log_ok);
/* 내 차례의 거리 셋으로 UWB 위치 (fcl.h 의 6). 제어 계산과 같은 때 부른다 */
void flight_uwb(uint32_t frame, const int32_t mm[3], uint8_t valid);
/* 기록할 줄(C, E, U)을 하나 꺼낸다. 없으면 0 */
unsigned flight_take_line(char *out, unsigned size);

/* 기체끼리 위치 나누기 (fcl.h 의 8, tagf-v3.6) */
/* 받은 방송 조각에서 상태 바이트만 옮겨 둔 것 (무선 구간에서 채운다). 보낸 태그 번호가 칸 번호 */
struct flight_nbr_in {
    uint32_t frame;                 /* 받은 프레임 */
    uint8_t rec[UWBF_STATE_LEN];
    bool fresh;                     /* 아직 fcl 에 안 넘김 */
};
/* 제어 계산 때 부른다: fresh 인 칸을 fcl_neighbor 로 넘기고 fresh 를 지운다. frame = 지금 프레임 */
void flight_neighbors(struct flight_nbr_in *in, unsigned count, uint32_t frame);
/* 내 방송에 실을 상태 (UWBF_STATE_LEN 바이트). 제어 계산 때 부른다. 만들었으면 참 */
bool flight_state_record(uint8_t *out);
/* 보드만 시험 (TAGF_BENCH): 앵커 좌표와 FC 가 없을 때의 안테나 높이. flight_init 뒤에 */
void flight_bench(uint16_t height_mm);

/* TT-D-ERG (fcl.h 의 9, tagf-v3.7) */
/* 받은 둘째 조각의 관 기록 (struct flight_nbr_in 을 같이 쓴다). 제어 계산 때 fresh 인 칸을 fcl_tube 로 넘긴다 */
void flight_tubes(struct flight_nbr_in *in, unsigned count, uint32_t frame);
/* 제어 계산 끝 (이웃을 넘긴 뒤, 내 상태를 만들기 전): FC 에서 온 바이트를 다 읽고 fcl_tick (TT-D-ERG 한 걸음) */
void flight_after_control(void);
/* 내 방송 둘째 조각에 실을 관 (UWBF_TUBE_LEN 바이트). 보낼 것이 있으면 참 */
bool flight_tube_record(uint8_t *out);

#endif
