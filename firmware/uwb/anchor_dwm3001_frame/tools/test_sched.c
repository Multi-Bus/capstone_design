/* PC 시험: anchor_sched.h (v2e 번호 다시 맞추기, Poll 제자리 확인) 와 program.h 의 PROG_POS.
 *   zig cc -std=c11 -Wall -Wextra -I src tools/test_sched.c -o test_sched.exe && test_sched.exe */
#include <stdio.h>
#include <string.h>
#include "anchor_sched.h"
#include "program.h"

static int failures, checks;

static void check(int ok, const char *what)
{
    ++checks;
    if (!ok) {
        ++failures;
        printf("FAIL: %s\n", what);
    }
}

enum { HOLD = 100, DTU = 63898, SLOT = 600 };

/* 앵커 2 를 흉내: 프레임마다 앵커 1 의 번호(ref)를 듣고, 다음 Poll 프레임을 정하고, 보낸다.
 * 돌려주는 값: 보낸 프레임 - 들은 프레임 (0 이면 그 프레임에 제때). 시각 계산의 (frame - ref) 와 같다 */
static uint32_t a2_step(uint32_t ref, uint32_t *last_sent, int *renumbers)
{
    bool r;
    const uint32_t frame = anchor_next_frame(ref, *last_sent, HOLD, &r);
    *renumbers += r;
    *last_sent = frame;
    return frame - ref;
}

int main(void)
{
    bool r;
    /* 1. 한 번씩 */
    check(anchor_next_frame(100, 99, HOLD, &r) == 100 && !r, "기준이 앞서면 기준 번호");
    check(anchor_next_frame(100, 100, HOLD, &r) == 101 && !r, "같은 프레임을 이미 보냈으면 다음");
    check(anchor_next_frame(100, 150, HOLD, &r) == 151 && !r, "기준을 잠깐 못 들어 앞서 나간 것은 그대로");
    check(anchor_next_frame(100, 202, HOLD, &r) == 203 && !r, "HOLD + 2 까지는 그대로");
    check(anchor_next_frame(100, 203, HOLD, &r) == 100 && r, "그보다 앞서면 다시 맞춤");
    check(anchor_next_frame(5, 482000, HOLD, &r) == 5 && r, "앵커 1 재시작 (11-26 실험 2~5 상황)");
    check(anchor_next_frame(482000, 0, HOLD, &r) == 482000 && !r, "앵커 2 를 새로 켬");
    check(anchor_next_frame(0, 0, HOLD, &r) == 1 && !r, "처음");

    /* 2. 흐름: 48만 프레임 돌다가 앵커 1 이 다시 켜짐 (번호 1 부터) */
    uint32_t last = 0;
    int renumbers = 0, late_after = 0, off_before = 0;
    for (uint32_t f = 481900; f < 482000; ++f) {
        off_before += a2_step(f, &last, &renumbers) != 0;
    }
    for (uint32_t f = 1; f < 3000; ++f) {
        late_after += a2_step(f, &last, &renumbers) != 0;
    }
    check(off_before == 0, "재시작 전: 프레임마다 제때");
    check(renumbers == 1, "재시작 때 한 번만 다시 맞춤");
    check(late_after == 0, "재시작 뒤: 첫 프레임부터 제때 (옛 판은 3000 프레임 모두 어긋남)");
    /* 옛 판의 식으로 같은 흐름 (비교용): 재시작 뒤 frame - ref 가 48만 근처 -> x 프레임 길이(DW 시각)가 32비트를 넘친다 */
    uint32_t old_last = 482000, worst = 0;
    for (uint32_t f = 1; f < 10; ++f) {
        const uint32_t frame = f > old_last ? f : old_last + 1U;
        old_last = frame;
        worst = frame - f > worst ? frame - f : worst;
    }
    check(worst > 400000U, "옛 식은 재시작 뒤 48만 프레임 어긋남 (재현)");

    /* 3. 기준을 2초(HOLD) 못 들었다가 다시 들음: 다시 맞추지 않음 */
    last = 0;
    renumbers = 0;
    for (uint32_t f = 1000; f < 1100; ++f) {
        (void)a2_step(f, &last, &renumbers);
    }
    for (int i = 0; i < 90; ++i) {        /* 혼자 90 프레임 앞서 나감 (기준 없음) */
        ++last;
    }
    const uint32_t gap = a2_step(1100, &last, &renumbers);
    check(renumbers == 0 && gap == 90U, "HOLD 안에서 다시 들으면 하던 번호대로");

    /* 4. Poll 제자리 */
    check(anchor_poll_in_place(77, 77, 1U * SLOT * DTU, 2, SLOT, 50, DTU), "앵커 2 제자리");
    check(anchor_poll_in_place(77, 77, 2U * SLOT * DTU, 3, SLOT, 50, DTU), "앵커 3 제자리");
    check(anchor_poll_in_place(77, 77, (SLOT + 40U) * DTU, 2, SLOT, 50, DTU), "40 us 어긋남은 정상");
    check(!anchor_poll_in_place(77, 77, (SLOT + 60U) * DTU, 2, SLOT, 50, DTU), "60 us 어긋나면 제자리 아님");
    check(!anchor_poll_in_place(77, 77, (SLOT - 60U) * DTU, 2, SLOT, 50, DTU), "60 us 이르면 제자리 아님");
    check(!anchor_poll_in_place(482001, 77, 1U * SLOT * DTU, 2, SLOT, 50, DTU), "번호가 다르면 제자리 아님");
    check(!anchor_poll_in_place(77, 77, 1U * SLOT * DTU, 3, SLOT, 50, DTU), "앵커 3 이 앵커 2 자리에 오면 아님");
    check(!anchor_poll_in_place(77, 77, 0xFFFFF000U, 2, SLOT, 50, DTU), "내 Poll 보다 앞(음수)이면 아님");
    /* DW 시계 아래 32비트가 한 바퀴 넘어간 경우: 뺄셈이 맞게 된다 */
    const uint32_t poll_tx = 0xFFFF0000U, rx = poll_tx + 1U * SLOT * DTU;
    check(anchor_poll_in_place(9, 9, rx - poll_tx, 2, SLOT, 50, DTU), "시계 한 바퀴 넘어감");

    /* 5. PROG_POS */
    struct prog_step steps[PROG_STEPS_MAX];
    const unsigned n = prog_build(PROG_POS, 20000U, 0, steps);
    check(n == 6, "PROG_POS 단계 6개");
    static const uint32_t want_from[6] = { 0, 6000, 12000, 23000, 24500, 28500 };
    static const char *const want_name[6] = { "pos_ready", "posA_static", "posB_move", "posC_setup", "posC_approach",
                                              "pos_done" };
    const struct uwb7_timing t = { 600, 900, 700 };
    for (unsigned i = 0; i < n && i < 6; ++i) {
        struct uwbf_control c = uwbf_control_default();
        uint8_t f = 0xFF;
        prog_apply(&steps[i], &c, &f);
        char what[96];
        snprintf(what, sizeof(what), "PROG_POS %u: %s 프레임 %u, K3, 대본 없음, 무선 끝 %u us", i, want_name[i],
                 (unsigned)want_from[i], (unsigned)uwbf_radio_end_us(t, &c, f));
        check(steps[i].from == want_from[i] && strcmp(steps[i].name, want_name[i]) == 0 && c.extra == 3 &&
              f == 0 && c.script == 0 && c.command == UWBF_CMD_IDLE && uwbf_radio_end_us(t, &c, f) <= 12000U, what);
        printf("  %s\n", what);
    }
    check(prog_step_at(steps, n, 5999) == 0 && prog_step_at(steps, n, 6000) == 1 && prog_step_at(steps, n, 99999) == 5,
          "단계 찾기");
    /* 다른 차례가 그대로인지 */
    check(prog_build(PROG_COMM, 20000U, 0, steps) == 7 && steps[2].extra == 3, "PROG_COMM 그대로");
    check(prog_build(PROG_LINE, 20000U, 4, steps) == 5 && steps[0].mover == 4, "PROG_LINE 그대로");

    printf("%d / %d 통과\n", checks - failures, checks);
    return failures != 0;
}
