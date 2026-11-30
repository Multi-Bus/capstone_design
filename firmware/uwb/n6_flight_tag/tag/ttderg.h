/* TT-D-ERG (Convens et al., RA-L 2022), planar port of sim/fill/ttderg/ttderg.py (drone-team-navi), version 2 (2026-11-28).
 * One drone, one controller tick: prediction -> Tube 2 -> DSMs -> navigation field -> new reference -> command.
 * The same source is compiled in double (ttd_*_d) and float (ttd_*_f).
 * Changes from the 11-27 version (algo_bench_20261127/ttderg), all requested by the flight side:
 *   - dt is an input (0.02 s for the tag's one call per 20 ms frame; 0.01 s is the paper's 100 Hz), prediction 3 s / dt steps
 *   - speed limit as a DSM term (v_max <= 0: off, as before)
 *   - four walls x_lo, x_hi, y_lo, y_hi (wall_mask), instead of the two y walls
 *   - ttd_out.binding: which DSM term is the smallest */
#ifndef TTDERG_H
#define TTDERG_H
#include <stdint.h>

#define TTD_NMAX 64          /* neighbours (and fixed virtual obstacles) held */
#define TTD_NPRED_MAX 300    /* largest H / dt: 3 s / 10 ms */

#define TTD_WALL_X_LO 1u     /* wall x = wall_lo[0], drone stays at x >= wall_lo[0] + R_a */
#define TTD_WALL_X_HI 2u     /* wall x = wall_hi[0] */
#define TTD_WALL_Y_LO 4u     /* wall y = wall_lo[1] */
#define TTD_WALL_Y_HI 8u     /* wall y = wall_hi[1] */

/* Input of one tick, always given as double (the float build converts on entry). */
struct ttd_in {
    double dt;                        /* controller and prediction step [s]: 0.02 or 0.01 */
    double a_max, lag, R_a, v_max;    /* acceleration limit, acceleration lag, radius, speed limit (<= 0: off) */
    double pv[2], pr[2];              /* applied reference p^v, requested reference (goal) p^r */
    double q[2], v[2], a[2];          /* position and velocity estimates, lag state */
    double wall_lo[2], wall_hi[2];    /* (x, y) wall positions, used where wall_mask has the bit */
    uint32_t wall_mask, n_held;       /* TTD_WALL_* bits; n_held neighbour Tubes 2 */
    double held[TTD_NMAX][5];         /* h0x h0y h1x h1y r */
};

struct ttd_out {
    double pv_next[2], u[2];          /* new reference, command computed with the old reference */
    double delta;                     /* min of the DSMs */
    double own[5];                    /* own Tube 2: p0x p0y p1x p1y r (broadcast payload) */
    uint32_t saturated;               /* the prediction needed the saturated re-simulation */
    uint32_t binding;                 /* smallest DSM term: 0 saturation, 1 Tube 1, 2 neighbours, 3 walls, 4 speed */
};

/* return 0, or -1 if dt gives more than TTD_NPRED_MAX prediction steps (out is not written) */
int ttd_tick_d(const struct ttd_in *in, struct ttd_out *out);
int ttd_tick_f(const struct ttd_in *in, struct ttd_out *out);

/* ---- 실물 쪽에서 바꾼 것 (tagf-v3.7, 2026-11-29): 방 크기에 따른 상수 다섯을 실행 중에 바꾸는 값으로 ----
 * ttderg_impl.inc 의 ZETA_A, DELTA_A, S_PERP, S_PAR, ZETA_W 가 이 값을 읽는다. 나머지 상수와 식은 v2 그대로.
 * 기본값 = 시험 방 (2.4 x 3 m) 값: zeta_a 1.0, delta_a 0.1, s_perp 0.4, s_par 1.0, zeta_w 0.3 (시험 방에서만 씀).
 * ttd_param_paper() = 논문 값 (4.0, 0.25, 1.0, 4.0, 1.0) = 시뮬레이터 v2 와 같은 계산 (검증값은 이것으로, step_clamp 0 과 같이).
 * step_clamp (v3.7 검토 A, ttderg_impl.inc 의 "실물 쪽에서 바꾼 것"): 목표 근처에서 p^v 가 p^r 을 건너 뛰며 떨지 않게.
 *   2 (기본, 보드·모의시험) = |er| <= ETA + DT delta 에서 목표 항을 거꾸로 (backward Euler) 풂, 1 = 검토 쪽 안 B
 *   (나누는 값 max(|er|, ETA, DT delta)), 0 = v2 그대로 (검증값 비교). ttd_param_room/paper 는 이것을 바꾸지 않는다.
 * 전역 하나라 ttd_tick_* 와 같이 한 곳에서만 부른다. */
enum { TTD_STEP_V2 = 0, TTD_STEP_B = 1, TTD_STEP_IMPLICIT = 2 };
struct ttd_param { double zeta_a, delta_a, s_perp, s_par, zeta_w; int step_clamp; };
extern struct ttd_param ttd_param;
enum { TTD_P_ZETA_A = 0, TTD_P_DELTA_A = 1, TTD_P_S_PERP = 2, TTD_P_S_PAR = 3, TTD_P_ZETA_W = 4, TTD_P_COUNT = 5 };
void ttd_param_room(void);                         /* 시험 방 값 (기본). step_clamp 는 그대로 */
void ttd_param_paper(void);                        /* 논문 값. step_clamp 는 그대로 */
int ttd_param_set(unsigned which, double value);   /* 0 받음, -1 값이 틀림 (바꾸지 않음) */
double ttd_param_get(unsigned which);              /* 없는 번호면 NaN */
int ttd_step_clamp_set(int mode);                  /* TTD_STEP_*. 0 받음, -1 없는 값 (바꾸지 않음) */
int ttd_step_clamp_get(void);
#endif
