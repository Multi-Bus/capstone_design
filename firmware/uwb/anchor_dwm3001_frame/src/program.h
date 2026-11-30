/* 실험 차례 (앵커 1, 2026-11-26). build.py --program N 으로 고른다.
 *
 * 앵커 1 을 켠 때부터 센 프레임 번호에 따라 Poll 에 싣는 제어(추가 슬롯 수, 교환, 일정, 대본)를 바꾼다.
 * 태그는 프레임마다 앵커 1 의 Poll 에 실린 제어를 그대로 따르므로(tag_f.c 의 fs.ctl = info->ctl), 태그를 다시 올리지
 * 않고 실험이 차례로 바뀐다. 단계가 바뀔 때마다 제어의 seq 를 하나 올려서 태그 SD 에 K 줄이 남게 한다(구간 나누기).
 * 무선 시각과 패킷 모양은 바꾸지 않는다: 각 단계의 설정은 따로 빌드해 쓰던 판(k3, k5, d1, x3, s3…m0)과 같다.
 *
 *   PROG_LINE (1) 실험 1: 드론 1대(태그 번호 = --program-mover)가 3 m 직선(대본 3)을 0.3 -> 0.5 -> 0.7 -> 1.0 m/s 로 차례로.
 *                 앵커 1 을 켠 뒤 60 s 에 첫 번째가 시작한다(그 안에 이륙해서 GUIDED 로 호버). 하나가 끝나면 2 s 쉬고
 *                 다음 속도의 제어를 싣고, 그 8 s 뒤에 시작한다. 끝나면 대본 없음(제자리)으로 남는다.
 *   PROG_COMM (2) 실험 2~5: 6대를 사람이 들고. 30 s 준비 뒤 2분씩: 기본(추가 슬롯 1) -> 추가 슬롯 3 -> 추가 슬롯 5
 *                 -> 일정을 드론 0번이 -> 교환(추가 슬롯 3) -> 끝(기본).
 *   PROG_POS  (3) 위치 오차 시험 (11-26 준비): 드론 3대를 카트로 밀어서. 처음부터 끝까지 추가 슬롯 3 (K3, 운용 설정).
 *                 준비 120 s -> A 정지 120 s -> B 나란히 이동 220 s -> C 자리 옮김 30 s -> C 다가가기 80 s -> 끝 (9:30).
 *                 단계 안에서 언제 움직이는지는 PC 의 pos_schedule.py 에 있다 (cue_pos.py 가 앵커 1 프레임 번호로 알려 줌).
 *                 POS_* 값을 바꾸면 pos_schedule.py 의 PHASES 도 같이 바꾼다.
 *
 * 보드와 상관없는 계산만 있다(PC 에서 시험: tools/test_sched.c, 태그 쪽 test_program_fcl.py).
 */
#ifndef ANCHOR_PROGRAM_H
#define ANCHOR_PROGRAM_H

#include <stddef.h>   /* frames.h 가 NULL 을 쓴다 */
#include <stdint.h>
#include "frames.h"

enum { PROG_NONE = 0, PROG_LINE = 1, PROG_COMM = 2, PROG_POS = 3, PROG_STEPS_MAX = 8 };

/* PROG_POS 단계가 시작하는 때 (앵커 1 을 켠 뒤 초). pos_schedule.py 의 PHASES 와 같아야 한다 */
enum { POS_A_S = 120, POS_B_S = 240, POS_C_SETUP_S = 460, POS_C_S = 490, POS_DONE_S = 570 };

struct prog_step {
    uint32_t from;          /* 이 프레임부터 이 단계 */
    uint8_t extra, flags;   /* 추가 슬롯 수, UWBF_FLAG_EXCHANGE | UWBF_FLAG_COORD_DRONE */
    uint8_t script, speed, limit, mover;
    uint32_t start;         /* 대본이 시작하는 프레임 (script 가 0 이 아니면) */
    uint32_t end;           /* 대본이 끝나는 프레임 (어림, 기록용) */
    const char *name;       /* 영문 (로그 줄에 쓴다) */
};

/* 대본 3 (앞 3 m -> 10 s -> 원점 -> 5 s) 이 걸리는 프레임 수. tag/fcl.c 의 seg_frames 와 같은 식 */
static inline uint32_t prog_script3_frames(uint32_t speed_cm, uint32_t frame_us)
{
    const uint32_t move = (uint32_t)((300ULL * 1000000ULL + (uint64_t)speed_cm * frame_us - 1U) /
                                     ((uint64_t)speed_cm * frame_us));
    return 2U * move + (uint32_t)((10000ULL * 1000U) / frame_us) + (uint32_t)((5000ULL * 1000U) / frame_us);
}

static inline uint32_t prog_seconds(uint32_t s, uint32_t frame_us)
{
    return (uint32_t)(((uint64_t)s * 1000000U) / frame_us);
}

/* steps 를 채우고 단계 수를 돌려준다. 없는 차례면 0.
 * mover: 실험 1 에서 움직일 태그 번호 (build.py --program-mover). 기체 k번 = 태그 k-1 이라 5번 기체는 4 */
static inline unsigned prog_build(unsigned program, uint32_t frame_us, uint8_t mover, struct prog_step *steps)
{
    unsigned n = 0;
    if (program == PROG_LINE) {
        static const uint8_t speeds[4] = { 30, 50, 70, 100 };
        static const char *const names[4] = { "line_v30", "line_v50", "line_v70", "line_v100" };
        uint32_t from = 0, start = prog_seconds(60, frame_us);
        for (unsigned i = 0; i < 4; ++i) {
            const uint32_t end = start + prog_script3_frames(speeds[i], frame_us);
            steps[n++] = (struct prog_step){ from, 1, 0, 3, speeds[i], 100, mover, start, end, names[i] };
            from = end + prog_seconds(2, frame_us);
            start = from + prog_seconds(8, frame_us);
        }
        steps[n++] = (struct prog_step){ from, 1, 0, 0, 30, 50, 255, 0, 0, "done_hold" };
    } else if (program == PROG_COMM) {
        const uint32_t phase = prog_seconds(120, frame_us);
        uint32_t from = prog_seconds(30, frame_us);
        steps[n++] = (struct prog_step){ 0, 1, 0, 0, 30, 50, 255, 0, 0, "ready" };
        steps[n++] = (struct prog_step){ from, 1, 0, 0, 30, 50, 255, 0, 0, "exp2_base_k1" };
        steps[n++] = (struct prog_step){ from += phase, 3, 0, 0, 30, 50, 255, 0, 0, "exp3a_k3" };
        steps[n++] = (struct prog_step){ from += phase, 5, 0, 0, 30, 50, 255, 0, 0, "exp3b_k5" };
        steps[n++] = (struct prog_step){ from += phase, 1, UWBF_FLAG_COORD_DRONE, 0, 30, 50, 255, 0, 0, "exp4_sched_drone0" };
        steps[n++] = (struct prog_step){ from += phase, 3, UWBF_FLAG_EXCHANGE, 0, 30, 50, 255, 0, 0, "exp5_exchange_x3" };
        steps[n++] = (struct prog_step){ from += phase, 1, 0, 0, 30, 50, 255, 0, 0, "done_base" };
    } else if (program == PROG_POS) {
        /* 모든 단계가 추가 슬롯 3, 대본 없음. 단계마다 seq 만 올라가서 태그 SD 의 K 줄로 구간이 나뉜다 */
        steps[n++] = (struct prog_step){ 0, 3, 0, 0, 30, 50, 255, 0, 0, "pos_ready" };
        steps[n++] = (struct prog_step){ prog_seconds(POS_A_S, frame_us), 3, 0, 0, 30, 50, 255, 0, 0, "posA_static" };
        steps[n++] = (struct prog_step){ prog_seconds(POS_B_S, frame_us), 3, 0, 0, 30, 50, 255, 0, 0, "posB_move" };
        steps[n++] = (struct prog_step){ prog_seconds(POS_C_SETUP_S, frame_us), 3, 0, 0, 30, 50, 255, 0, 0, "posC_setup" };
        steps[n++] = (struct prog_step){ prog_seconds(POS_C_S, frame_us), 3, 0, 0, 30, 50, 255, 0, 0, "posC_approach" };
        steps[n++] = (struct prog_step){ prog_seconds(POS_DONE_S, frame_us), 3, 0, 0, 30, 50, 255, 0, 0, "pos_done" };
    }
    return n;
}

/* frame 이 속한 단계 (from 이 frame 이하인 마지막 단계). count 가 0 이면 0 */
static inline unsigned prog_step_at(const struct prog_step *steps, unsigned count, uint32_t frame)
{
    unsigned k = 0;
    for (unsigned i = 1; i < count; ++i) {
        if (steps[i].from <= frame) {
            k = i;
        }
    }
    return k;
}

/* 단계의 제어. base 의 구간 시각(post, frag, xchg)은 그대로 두고 단계의 값만 바꾼다 */
static inline void prog_apply(const struct prog_step *s, struct uwbf_control *c, uint8_t *flags)
{
    c->extra = s->extra;
    c->script = s->script;
    c->command = s->script != 0 ? UWBF_CMD_RUN : UWBF_CMD_IDLE;
    c->speed = s->speed;
    c->limit = s->limit;
    c->mover = s->mover;
    c->start = s->start;
    *flags = s->flags;
}

#endif
