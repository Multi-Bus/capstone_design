/* Included twice: REAL = double (SUF = _d) and REAL = float (SUF = _f). Mirrors ttderg.py line by line;
 * numpy where() branches are written as if/else with the same conditions. */
#define CAT2(a, b) a##b
#define CAT(a, b) CAT2(a, b)
#define FN(name) CAT(name, SUF)

typedef struct { REAL a_max, lag; double dt; int n, ready; REAL Apow[TTD_NPRED_MAX + 1][3][3]; REAL Phi[3][3], Gam[3]; } FN(ttd_model_t);
static FN(ttd_model_t) FN(model);

/* published parameters (ttderg.Params defaults) */
#define KP ((REAL)3.0)
#define KD ((REAL)2.0)
#define H_PRED 3.0
#define NPRED (FN(model).n)
#define ETA ((REAL)0.10)
#define KAPPA_S ((REAL)20.0)
#define ZETA_A ((REAL)ttd_param.zeta_a)     /* tagf-v3.7: 방에 따라 바꾸는 값 (ttderg.h). 논문 4.0 */
#define DELTA_A ((REAL)ttd_param.delta_a)   /* 논문 0.25 */
#define ALPHA_A ((REAL)0.05)
#define S_PERP ((REAL)ttd_param.s_perp)     /* 논문 1.0 */
#define S_PAR ((REAL)ttd_param.s_par)       /* 논문 4.0 */
#define KAPPA_A ((REAL)20.0)
#define ZETA_W ((REAL)ttd_param.zeta_w)     /* 논문 1.0 */
#define DELTA_W ((REAL)0.01)
#define KAPPA_W ((REAL)20.0)
#define KAPPA_V ((REAL)20.0)   /* speed DSM gain: kappa_a reused (SPEC.md C17) */

static REAL FN(nrm2)(REAL x, REAL y) { return SQRT(x * x + y * y); }
static REAL FN(clip01)(REAL s) { return s < (REAL)0 ? (REAL)0 : (s > (REAL)1 ? (REAL)1 : s); }

static void FN(build_model)(REAL a_max, REAL lag, double dt_in, int n)
{
    FN(ttd_model_t) *m = &FN(model);
    /* phi_gam(dt, tau) in double, as numpy, then rounded to REAL */
    const double dt = dt_in, tau = (double)lag;
    const double om = -expm1(-dt / tau), cv = tau * om, cq = tau * (dt - cv);
    const double Phi[3][3] = {{1, dt, cq}, {0, 1, cv}, {0, 0, 1 - om}};
    const double Gam[3] = {.5 * dt * dt - cq, dt - cv, om};
    double A[3][3], P[3][3], Nx[3][3];
    const double k[3] = {3.0, 2.0, 0.0};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
            A[r][c] = Phi[r][c] - Gam[r] * k[c];
            P[r][c] = r == c;
            m->Phi[r][c] = (REAL)Phi[r][c];
        }
    for (int r = 0; r < 3; ++r) m->Gam[r] = (REAL)Gam[r];
    for (int i = 0; i <= n; ++i) {
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) m->Apow[i][r][c] = (REAL)P[r][c];
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) Nx[r][c] = A[r][0] * P[0][c] + A[r][1] * P[1][c] + A[r][2] * P[2][c];
        memcpy(P, Nx, sizeof(P));
    }
    m->a_max = a_max; m->lag = lag; m->dt = dt_in; m->n = n; m->ready = 1;
}

/* prediction (Predictor.predict): positions pos[k] = pv + e_k, pre-saturation command norms, speed norms */
static REAL FN(pos)[TTD_NPRED_MAX + 1][2];
static REAL FN(un)[TTD_NPRED_MAX + 1];
static REAL FN(vn)[TTD_NPRED_MAX + 1];

static int FN(predict)(const REAL pv[2], const REAL q[2], const REAL v[2], const REAL a[2], REAL a_max)
{
    FN(ttd_model_t) *m = &FN(model);
    REAL x0[2][3];
    for (int x = 0; x < 2; ++x) { x0[x][0] = q[x] - pv[x]; x0[x][1] = v[x]; x0[x][2] = a[x]; }
    REAL umax = (REAL)0;
    for (int k = 0; k <= NPRED; ++k) {
        REAL e[2], vv[2];
        for (int x = 0; x < 2; ++x) {
            const REAL (*Ak)[3] = m->Apow[k];
            e[x] = Ak[0][0] * x0[x][0] + Ak[0][1] * x0[x][1] + Ak[0][2] * x0[x][2];
            vv[x] = Ak[1][0] * x0[x][0] + Ak[1][1] * x0[x][1] + Ak[1][2] * x0[x][2];
        }
        const REAL ux = -KP * e[0] - KD * vv[0], uy = -KP * e[1] - KD * vv[1];
        FN(un)[k] = FN(nrm2)(ux, uy);
        FN(vn)[k] = FN(nrm2)(vv[0], vv[1]);
        umax = FN(un)[k] > umax ? FN(un)[k] : umax;
        FN(pos)[k][0] = pv[0] + e[0]; FN(pos)[k][1] = pv[1] + e[1];
    }
    if (!(umax > a_max)) return 0;
    /* _saturated: re-simulate with the 2-norm saturation */
    REAL xs[2][3];
    memcpy(xs, x0, sizeof(xs));
    for (int k = 0; k <= NPRED; ++k) {
        const REAL ux = -KP * xs[0][0] - KD * xs[0][1], uy = -KP * xs[1][0] - KD * xs[1][1];
        const REAL nu = FN(nrm2)(ux, uy);
        FN(pos)[k][0] = pv[0] + xs[0][0]; FN(pos)[k][1] = pv[1] + xs[1][0];
        FN(un)[k] = nu;
        FN(vn)[k] = FN(nrm2)(xs[0][1], xs[1][1]);
        if (k == NPRED) break;
        const REAL den = nu > (REAL)1e-12 ? nu : (REAL)1e-12;
        const REAL sc = a_max / den < (REAL)1 ? a_max / den : (REAL)1;
        const REAL us[2] = {ux * sc, uy * sc};
        for (int x = 0; x < 2; ++x) {
            REAL n0 = m->Phi[0][0] * xs[x][0] + m->Phi[0][1] * xs[x][1] + m->Phi[0][2] * xs[x][2];
            REAL n1 = m->Phi[1][0] * xs[x][0] + m->Phi[1][1] * xs[x][1] + m->Phi[1][2] * xs[x][2];
            REAL n2 = m->Phi[2][0] * xs[x][0] + m->Phi[2][1] * xs[x][1] + m->Phi[2][2] * xs[x][2];
            xs[x][0] = n0 + us[x] * m->Gam[0]; xs[x][1] = n1 + us[x] * m->Gam[1]; xs[x][2] = n2 + us[x] * m->Gam[2];
        }
    }
    return 1;
}

/* tube2(pos, q, pv, include_terminal=True) */
static void FN(tube2)(const REAL q[2], const REAL pv[2], REAL own[5])
{
    const REAL eP[2] = {pv[0] - q[0], pv[1] - q[1]};
    const REAL nrm = FN(nrm2)(eP[0], eP[1]);
    REAL ax[2];
    if (nrm > (REAL)1e-6) { ax[0] = eP[0] / nrm; ax[1] = eP[1] / nrm; }
    else {
        int best = 0; REAL bn = (REAL)-1;
        for (int k = 0; k <= NPRED; ++k) {
            const REAL d = FN(nrm2)(FN(pos)[k][0] - q[0], FN(pos)[k][1] - q[1]);
            if (d > bn) { bn = d; best = k; }       /* argmax: first maximum, as numpy */
        }
        const REAL fx = FN(pos)[best][0] - q[0], fy = FN(pos)[best][1] - q[1], fn = FN(nrm2)(fx, fy);
        if (fn > (REAL)1e-9) { ax[0] = fx / fn; ax[1] = fy / fn; } else { ax[0] = (REAL)1; ax[1] = (REAL)0; }
    }
    REAL smax = (REAL)-1e30, smin = (REAL)1e30, lmax = (REAL)0;
    for (int k = 0; k <= NPRED + 1; ++k) {
        const REAL rx = k <= NPRED ? FN(pos)[k][0] - q[0] : pv[0] - q[0];
        const REAL ry = k <= NPRED ? FN(pos)[k][1] - q[1] : pv[1] - q[1];
        const REAL s = rx * ax[0] + ry * ax[1];
        const REAL lat = FN(nrm2)(rx - s * ax[0], ry - s * ax[1]);
        smax = s > smax ? s : smax; smin = s < smin ? s : smin; lmax = lat > lmax ? lat : lmax;
    }
    own[0] = q[0] + smax * ax[0]; own[1] = q[1] + smax * ax[1];
    own[2] = q[0] + smin * ax[0]; own[3] = q[1] + smin * ax[1];
    own[4] = lmax;
}

/* segment_segment (Ericson 5.1.9) as written in ttderg.py; returns distance and closest points */
static REAL FN(segseg)(const REAL p1[2], const REAL q1[2], const REAL p2[2], const REAL q2[2], REAL c1[2], REAL c2[2])
{
    const REAL d1[2] = {q1[0] - p1[0], q1[1] - p1[1]}, d2[2] = {q2[0] - p2[0], q2[1] - p2[1]};
    const REAL r[2] = {p1[0] - p2[0], p1[1] - p2[1]};
    const REAL a = d1[0] * d1[0] + d1[1] * d1[1], e = d2[0] * d2[0] + d2[1] * d2[1];
    const REAL f = d2[0] * r[0] + d2[1] * r[1], c = d1[0] * r[0] + d1[1] * r[1], b = d1[0] * d2[0] + d1[1] * d2[1];
    const REAL eps = (REAL)1e-18, denom = a * e - b * b;
    REAL s = denom > eps ? FN(clip01)((b * f - c * e) / denom) : (REAL)0;
    REAL t = e > eps ? (b * s + f) / e : (REAL)0;
    if (t < (REAL)0) s = a > eps ? FN(clip01)(-c / a) : (REAL)0;
    else if (t > (REAL)1) s = a > eps ? FN(clip01)((b - c) / a) : (REAL)0;
    t = FN(clip01)(t);
    if (!(e > eps)) { s = a > eps ? FN(clip01)(-c / a) : (REAL)0; t = (REAL)0; }
    c1[0] = p1[0] + s * d1[0]; c1[1] = p1[1] + s * d1[1];
    c2[0] = p2[0] + t * d2[0]; c2[1] = p2[1] + t * d2[1];
    return FN(nrm2)(c1[0] - c2[0], c1[1] - c2[1]);
}

int FN(ttd_tick)(const struct ttd_in *in, struct ttd_out *out)
{
    const REAL a_max = (REAL)in->a_max, R_a = (REAL)in->R_a, v_max = (REAL)in->v_max, DT_CTRL = (REAL)in->dt;
    if (!(in->dt > 0) || !(H_PRED / in->dt < TTD_NPRED_MAX + 0.5)) return -1;
    const int n = (int)(H_PRED / in->dt + 0.5);              /* int(round(H / dt_pred)) as in Params.n_pred */
    if (n < 1) return -1;
    if (!FN(model).ready || FN(model).a_max != a_max || FN(model).lag != (REAL)in->lag || FN(model).dt != in->dt)
        FN(build_model)(a_max, (REAL)in->lag, in->dt, n);
    const REAL pv[2] = {(REAL)in->pv[0], (REAL)in->pv[1]}, pr[2] = {(REAL)in->pr[0], (REAL)in->pr[1]};
    const REAL q[2] = {(REAL)in->q[0], (REAL)in->q[1]}, v[2] = {(REAL)in->v[0], (REAL)in->v[1]};
    const REAL a[2] = {(REAL)in->a[0], (REAL)in->a[1]};
    const int sat = FN(predict)(pv, q, v, a, a_max);
    REAL own[5];
    FN(tube2)(q, pv, own);
    /* dsm_saturation */
    REAL d_s = (REAL)1e30;
    for (int k = 0; k <= NPRED; ++k) { const REAL g = (a_max - FN(un)[k]) / a_max; d_s = g < d_s ? g : d_s; }
    d_s *= KAPPA_S;
    /* dsm_tube1 */
    REAL d_t1;
    {
        const REAL eP[2] = {pv[0] - q[0], pv[1] - q[1]};
        const REAL n = FN(nrm2)(eP[0], eP[1]);
        const REAL ax[2] = {n > (REAL)1e-9 ? eP[0] / n : (REAL)0, n > (REAL)1e-9 ? eP[1] / n : (REAL)0};
        const REAL ps[2] = {pv[0] - S_PAR * ax[0], pv[1] - S_PAR * ax[1]};
        const REAL ab[2] = {pv[0] - ps[0], pv[1] - ps[1]};
        const REAL L2 = ab[0] * ab[0] + ab[1] * ab[1];
        REAL best = (REAL)1e30;
        for (int k = 0; k <= NPRED; ++k) {
            const REAL px = FN(pos)[k][0] - ps[0], py = FN(pos)[k][1] - ps[1];
            REAL s = L2 > (REAL)1e-18 ? (px * ab[0] + py * ab[1]) / (L2 > (REAL)1e-18 ? L2 : (REAL)1e-18) : (REAL)0;
            s = FN(clip01)(s);
            const REAL dist = FN(nrm2)(FN(pos)[k][0] - (ps[0] + s * ab[0]), FN(pos)[k][1] - (ps[1] + s * ab[1]));
            const REAL g = (S_PERP - dist) / S_PERP;
            best = g < best ? g : best;
        }
        d_t1 = KAPPA_A * best;
    }
    /* agent_terms */
    REAL gmin = (REAL)INFINITY, rho_a[2] = {(REAL)0, (REAL)0}, circ[2] = {(REAL)0, (REAL)0};
    const REAL p0[2] = {own[0], own[1]}, p1[2] = {own[2], own[3]};
    for (uint32_t k = 0; k < in->n_held && k < TTD_NMAX; ++k) {
        const REAL h0[2] = {(REAL)in->held[k][0], (REAL)in->held[k][1]}, h1[2] = {(REAL)in->held[k][2], (REAL)in->held[k][3]};
        const REAL hr = (REAL)in->held[k][4];
        REAL ci[2], ck[2];
        const REAL dist = FN(segseg)(p1, p0, h1, h0, ci, ck);
        const REAL gap = dist - own[4] - hr - (REAL)2 * R_a;
        const REAL vec[2] = {ck[0] - ci[0], ck[1] - ci[1]}, vn = FN(nrm2)(vec[0], vec[1]);
        const REAL fb[2] = {(REAL)0.5 * (h0[0] + h1[0]) - (REAL)0.5 * (p0[0] + p1[0]),
                            (REAL)0.5 * (h0[1] + h1[1]) - (REAL)0.5 * (p0[1] + p1[1])};
        const REAL fbn = FN(nrm2)(fb[0], fb[1]);
        REAL n[2];
        if (vn > (REAL)1e-9) { n[0] = vec[0] / vn; n[1] = vec[1] / vn; }
        else if (fbn > (REAL)1e-9) { n[0] = fb[0] / fbn; n[1] = fb[1] / fbn; }
        else { n[0] = (REAL)1; n[1] = (REAL)0; }
        gmin = gap < gmin ? gap : gmin;
        REAL w = (ZETA_A - gap) / (ZETA_A - DELTA_A);
        w = w > (REAL)0 ? w : (REAL)0;
        rho_a[0] -= w * n[0]; rho_a[1] -= w * n[1];
        if (gap <= ZETA_A) { circ[0] += n[1]; circ[1] += -n[0]; }
    }
    const REAL d_t2 = KAPPA_A * gmin / ZETA_A;
    rho_a[0] += ALPHA_A * circ[0]; rho_a[1] += ALPHA_A * circ[1];
    /* walls: rows in the order x_lo, x_hi, y_lo, y_hi (walls_rows, 4-tuple form) */
    REAL d_w = (REAL)INFINITY, nfw[2] = {(REAL)0, (REAL)0};
    REAL C[4][2], d[4];
    int nw = 0;
    if (in->wall_mask & TTD_WALL_X_LO) { C[nw][0] = (REAL)-1; C[nw][1] = (REAL)0; d[nw++] = -(REAL)in->wall_lo[0]; }
    if (in->wall_mask & TTD_WALL_X_HI) { C[nw][0] = (REAL)1;  C[nw][1] = (REAL)0; d[nw++] = (REAL)in->wall_hi[0]; }
    if (in->wall_mask & TTD_WALL_Y_LO) { C[nw][0] = (REAL)0; C[nw][1] = (REAL)-1; d[nw++] = -(REAL)in->wall_lo[1]; }
    if (in->wall_mask & TTD_WALL_Y_HI) { C[nw][0] = (REAL)0; C[nw][1] = (REAL)1;  d[nw++] = (REAL)in->wall_hi[1]; }
    if (nw > 0) {
        REAL m = (REAL)1e30;
        for (int k = 0; k <= NPRED; ++k)
            for (int j = 0; j < nw; ++j) {
                const REAL clr = d[j] - R_a - (FN(pos)[k][0] * C[j][0] + FN(pos)[k][1] * C[j][1]);
                m = clr < m ? clr : m;
            }
        d_w = KAPPA_W * m / ZETA_W;
        for (int j = 0; j < nw; ++j) {
            const REAL dist = d[j] - R_a - (pv[0] * C[j][0] + pv[1] * C[j][1]);
            REAL w = (ZETA_W - dist) / (ZETA_W - DELTA_W);
            w = w > (REAL)0 ? w : (REAL)0;
            nfw[0] -= w * C[j][0]; nfw[1] -= w * C[j][1];
        }
    }
    /* dsm_speed (C17) */
    REAL d_v = (REAL)INFINITY;
    if (v_max > (REAL)0) {
        REAL best = (REAL)1e30;
        for (int k = 0; k <= NPRED; ++k) { const REAL g = (v_max - FN(vn)[k]) / v_max; best = g < best ? g : best; }
        d_v = KAPPA_V * best;
    }
    REAL delta = d_s;
    uint32_t binding = 0;
    if (d_t1 < delta) { delta = d_t1; binding = 1; }
    if (d_t2 < delta) { delta = d_t2; binding = 2; }
    if (d_w < delta) { delta = d_w; binding = 3; }
    if (d_v < delta) { delta = d_v; binding = 4; }
    const REAL er[2] = {pr[0] - pv[0], pr[1] - pv[1]}, en = FN(nrm2)(er[0], er[1]);
    const REAL dpos = delta > (REAL)0 ? delta : (REAL)0;
    /* ---- 실물 쪽에서 바꾼 것 (tagf-v3.7, 2026-11-29 검토 A; 시뮬레이터 쪽에 알릴 것, 논문 값 그대로에서도 생김) ----
     * v2 그대로: pv += h (er / max(|er|, ETA) + rho_o), h = DT delta, rho_o = rho_a + nfw (이웃·벽). 목표 근처 (|er| < ETA)
     * 에서 목표 쪽 한 걸음의 이득 h / ETA 가 2 를 넘으면 p^v 가 p^r 을 건너 뛰며 떤다. dt 0.02 에 delta 약 20 (kappa 20) 이면
     * 약 4: p^v 가 걸음마다 p^r 을 약 ±0.15 m 건너 뛰고 기체가 도착한 뒤에도 0.1 m 흔들렸다 (dt 0.01 이면 2, 경계).
     * step_clamp (ttderg.h):
     *   0 = v2 그대로 (검증값 check_vectors_v2.json 비교용).
     *   1 = 검토 쪽 안 B: 나누는 값 max(|er|, ETA, h). 목표만 있으면 p^v 가 p^r 에 딱 서지만, 이웃·벽 항이 있으면
     *       p^v = p^r + h rho_o 에 선다 (h 약 0.4 m 라 연속 식의 ETA rho_o 보다 4배 멀리: 모의시험에서 목표에서 0.1 m 까지).
     *   2 = 기본: 이웃·벽 항을 먼저 한 걸음 간 자리 w = e + h rho_o (e = pv - pr) 가 |w| <= ETA + h 이면 목표 항만
     *       거꾸로 (backward Euler) 푼다: e' = w / (1 + h / ETA). 그러면 |e'| <= ETA (목표 항이 선형인 곳) 라 거꾸로 푼 식과
     *       연속 식이 같은 것을 푼다: 목표 쪽은 e 를 줄이기만 하고 건너 뛰지 않으며 (계수 0~1), 서는 자리도 연속 식과 같다
     *       (|rho_o| <= 1 이면 e = ETA rho_o, 목표가 장애물·이웃의 막는 띠 안이라 |rho_o| > 1 이면 |rho_o| = 1 인 곳 =
     *       틈 delta_a (시험 방 0.1 m) 에 선다). |w| > ETA + h 이면 v2 와 똑같다 (경계에서 목표 쪽 값이 이어진다).
     *       v3.7b 검토 fixA: v3.7 은 |e| <= ETA + h 로 갈랐다. 이웃·벽 항이 크면 (|rho_o| > 1) 거꾸로 푼 자리 e = ETA rho_o 가
     *       |e| > ETA 라 연속 식에 없는 자리에 섰다 (장애물 2 cm 안 목표에서 틈 0.082 m, 연속 식 0.100 m).
     *       h 는 delta 에 따라 0 ~ 0.4 m (delta <= kappa_s 20): 이웃·장애물이 없을 때 가장 크고 (ETA + h 약 0.5 m),
     *       장애물 옆에 서면 delta 가 작아 h 도 작다. 모의시험 (test_ttd.py 8) 비교 (v3.7, 이웃·벽 항이 작은 목표):
     *       도착 뒤 흔들림 v2 0.14 / 안 B 0.043 / 이것 0.016 m, 목표에서 떨어짐 0.146 / 0.104 / 0.041 m, 도착 시간은 같거나 빠름 */
    const REAL hstep = DT_CTRL * dpos;
    const REAL den0 = en > ETA ? en : ETA;
    const REAL dstep = ttd_param.step_clamp == 1 ? hstep : (REAL)0;
    const REAL den = den0 > dstep ? den0 : dstep;
    const REAL wv[2] = {(pv[0] - pr[0]) + hstep * (rho_a[0] + nfw[0]), (pv[1] - pr[1]) + hstep * (rho_a[1] + nfw[1])};
    if (ttd_param.step_clamp == 2 && FN(nrm2)(wv[0], wv[1]) <= ETA + hstep) {   /* v3.7b 검토 fixA: |e + h rho_o| 로 가름 */
        const REAL kk = (REAL)1 / ((REAL)1 + hstep / ETA);
        out->pv_next[0] = (double)(pr[0] + kk * wv[0]);
        out->pv_next[1] = (double)(pr[1] + kk * wv[1]);
    } else {
        const REAL rho[2] = {er[0] / den + rho_a[0] + nfw[0], er[1] / den + rho_a[1] + nfw[1]};
        out->pv_next[0] = (double)(pv[0] + DT_CTRL * rho[0] * dpos);
        out->pv_next[1] = (double)(pv[1] + DT_CTRL * rho[1] * dpos);
    }
    out->u[0] = (double)(KP * (pv[0] - q[0]) - KD * v[0]);
    out->u[1] = (double)(KP * (pv[1] - q[1]) - KD * v[1]);
    out->delta = (double)delta;
    for (int i = 0; i < 5; ++i) out->own[i] = (double)own[i];
    out->saturated = (uint32_t)sat;
    out->binding = binding;
    return 0;
}

#undef KP
#undef KD
#undef H_PRED
#undef NPRED
#undef ETA
#undef KAPPA_S
#undef ZETA_A
#undef DELTA_A
#undef ALPHA_A
#undef S_PERP
#undef S_PAR
#undef KAPPA_A
#undef ZETA_W
#undef DELTA_W
#undef KAPPA_W
#undef KAPPA_V
