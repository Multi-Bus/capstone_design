/* PC 시험용: 앵커 1 의 실험 차례(anchorf_v3/src/program.h)를 test_program_fcl.py 가 부르게 한다. 보드에는 들어가지 않는다. */
#include "program.h"

static struct prog_step steps[PROG_STEPS_MAX];

unsigned shim_prog_build(unsigned program, unsigned frame_us, unsigned mover)
{
    return prog_build(program, frame_us, (uint8_t)mover, steps);
}

void shim_prog_step(unsigned i, unsigned *out)
{
    out[0] = steps[i].from;
    out[1] = steps[i].extra;
    out[2] = steps[i].flags;
    out[3] = steps[i].script;
    out[4] = steps[i].speed;
    out[5] = steps[i].limit;
    out[6] = steps[i].mover;
    out[7] = steps[i].start;
    out[8] = steps[i].end;
}

unsigned shim_prog_step_at(unsigned count, unsigned frame)
{
    return prog_step_at(steps, count, frame);
}

/* 그 단계의 무선이 끝나는 때 (µs). 기본 S/D1/D2 와 구간 시각 */
unsigned shim_prog_radio_end(unsigned i)
{
    struct uwbf_control c = uwbf_control_default();
    uint8_t f = 0;
    const struct uwb7_timing t = { 600, 900, 700 };
    prog_apply(&steps[i], &c, &f);
    return uwbf_radio_end_us(t, &c, f);
}

unsigned shim_prog_command(unsigned i)
{
    struct uwbf_control c = uwbf_control_default();
    uint8_t f = 0;
    prog_apply(&steps[i], &c, &f);
    return c.command;
}
