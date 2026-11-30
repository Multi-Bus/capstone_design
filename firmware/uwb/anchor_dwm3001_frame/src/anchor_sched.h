/* 앵커 2, 3 의 다음 Poll 프레임 번호와, 앵커 1 이 앵커 2, 3 의 Poll 이 제자리에 왔는지 보는 계산 (anchorf-v2e, 2026-11-26).
 * 보드와 상관없는 계산만 있다 (PC 에서 시험: tools/test_sched.c). */
#ifndef ANCHOR_SCHED_H
#define ANCHOR_SCHED_H

#include <stdbool.h>
#include <stdint.h>

/* 앵커 2, 3: 아직 안 보낸 프레임 가운데 가장 이른 것의 번호.
 * 보통은 기준 프레임(앵커 1 에서 들은 번호)이거나, 내가 마지막에 보낸 것 + 1 이다. 기준을 잠깐 못 들어도(HOLD 동안)
 * 나는 혼자 앞서 나가므로 last_sent 가 ref 보다 hold_frames 만큼까지 앞설 수 있다.
 * 그보다 더 앞서 있으면 앵커 1 이 다시 켜져 번호를 처음부터 센 것이다. 그때는 기준 번호를 따른다.
 * (2026-11-26 실험 2~5: 이 처리가 없어서 앵커 2, 3 이 옛 번호(약 48만)를 계속 쓰고, 번호 차이 x 프레임 길이가
 *  32비트를 넘쳐 Poll 이 엉뚱한 때 나갔다. 태그는 앵커 2, 3 과 거리를 하나도 못 쟀다.) */
static inline uint32_t anchor_next_frame(uint32_t ref_frame, uint32_t last_sent, uint32_t hold_frames, bool *renumbered)
{
    *renumbered = false;
    if (ref_frame > last_sent) {
        return ref_frame;
    }
    if (last_sent - ref_frame > hold_frames + 2U) {
        *renumbered = true;
        return ref_frame;
    }
    return last_sent + 1U;
}

/* 앵커 1: 앵커 k (2, 3) 의 Poll 이 제자리에 왔는가.
 * 프레임 번호가 내 지금 프레임과 같고, 내 Poll 뒤 (k-1) x S 에서 tol_us 안에 왔으면 참.
 * dt_dtu = 받은 시각 - 내 Poll 을 보낸 시각 (DW 시계 아래 32비트끼리 뺀 값. 67 ms 마다 한 바퀴라 한 프레임 안이면 맞다) */
static inline bool anchor_poll_in_place(uint32_t poll_frame, uint32_t my_frame, uint32_t dt_dtu, uint32_t k,
                                        uint32_t slot_us, uint32_t tol_us, uint32_t dtu_per_us)
{
    if (poll_frame != my_frame || k < 2U) {
        return false;
    }
    const int64_t want = (int64_t)(k - 1U) * (int64_t)slot_us * (int64_t)dtu_per_us;
    const int64_t err = (int64_t)dt_dtu - want;
    const int64_t tol = (int64_t)tol_us * (int64_t)dtu_per_us;
    return err <= tol && err >= -tol;
}

#endif
