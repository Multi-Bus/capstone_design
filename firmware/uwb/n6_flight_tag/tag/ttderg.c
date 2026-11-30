/* double and float builds of the TT-D-ERG tick (see ttderg_impl.inc) */
#include <math.h>
#include <string.h>
#include "ttderg.h"

/* tagf-v3.7: 방 크기에 따른 상수 다섯 (ttderg.h). 기본 = 시험 방 값, step_clamp 2 (검토 A, 목표 항 거꾸로 풂) */
struct ttd_param ttd_param = { 1.0, 0.1, 0.4, 1.0, 0.3, TTD_STEP_IMPLICIT };

static void param_five(double zeta_a, double delta_a, double s_perp, double s_par, double zeta_w)
{
    ttd_param.zeta_a = zeta_a;      /* step_clamp 는 건드리지 않는다 */
    ttd_param.delta_a = delta_a;
    ttd_param.s_perp = s_perp;
    ttd_param.s_par = s_par;
    ttd_param.zeta_w = zeta_w;
}

void ttd_param_room(void)
{
    param_five(1.0, 0.1, 0.4, 1.0, 0.3);
}

void ttd_param_paper(void)
{
    param_five(4.0, 0.25, 1.0, 4.0, 1.0);
}

int ttd_step_clamp_set(int mode)
{
    if (mode != TTD_STEP_V2 && mode != TTD_STEP_B && mode != TTD_STEP_IMPLICIT) {
        return -1;
    }
    ttd_param.step_clamp = mode;
    return 0;
}

int ttd_step_clamp_get(void)
{
    return ttd_param.step_clamp;
}

/* 나누는 값이 0 이 되지 않게: zeta_a > delta_a >= 0, s_perp, s_par > 0, zeta_w > delta_w (0.01). 모두 10 m 까지 */
int ttd_param_set(unsigned which, double value)
{
    if (!(value >= 0.0 && value <= 10.0)) {
        return -1;                                   /* NaN 도 여기서 */
    }
    switch (which) {
    case TTD_P_ZETA_A:
        if (!(value > ttd_param.delta_a + 0.01)) return -1;
        ttd_param.zeta_a = value;
        return 0;
    case TTD_P_DELTA_A:
        if (!(value + 0.01 < ttd_param.zeta_a)) return -1;
        ttd_param.delta_a = value;
        return 0;
    case TTD_P_S_PERP:
        if (!(value >= 0.01)) return -1;
        ttd_param.s_perp = value;
        return 0;
    case TTD_P_S_PAR:
        if (!(value >= 0.01)) return -1;
        ttd_param.s_par = value;
        return 0;
    case TTD_P_ZETA_W:
        if (!(value >= 0.02)) return -1;             /* DELTA_W 0.01 보다 커야 */
        ttd_param.zeta_w = value;
        return 0;
    default:
        return -1;
    }
}

double ttd_param_get(unsigned which)
{
    switch (which) {
    case TTD_P_ZETA_A: return ttd_param.zeta_a;
    case TTD_P_DELTA_A: return ttd_param.delta_a;
    case TTD_P_S_PERP: return ttd_param.s_perp;
    case TTD_P_S_PAR: return ttd_param.s_par;
    case TTD_P_ZETA_W: return ttd_param.zeta_w;
    default: return NAN;
    }
}

#define REAL double
#define SQRT sqrt
#define SUF _d
#include "ttderg_impl.inc"
#undef REAL
#undef SQRT
#undef SUF

#define REAL float
#define SQRT sqrtf
#define SUF _f
#include "ttderg_impl.inc"
