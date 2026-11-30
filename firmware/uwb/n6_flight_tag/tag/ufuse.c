/* UWB 로 FC 위치의 밀림을 고친다. 설명은 ufuse.h. n6_goto.py UwbFusion 과 줄마다 같게 옮겼다 */
#include "ufuse.h"

#include <math.h>
#include <string.h>

#define GATE_M 0.30f
#define TAU_S 2.0f
#define RATE_MAX 0.10f
#define WINDOW_MS 30000U        /* 방향 비교 구간을 모아 두는 시간 */
#define PAIR_MIN_MS 800U
#define PAIR_MAX_MS 2000U
#define PAIR_MIN_M 0.30f
#define MIN_PAIRS 5U
#define ROT_GAIN 0.30f
#define MAX_ROT (20.0f * 3.14159265f / 180.0f)
#define INIT_MS 1500U
#define RAW_KEEP_MS 3000U
#define TRIP_WINDOW_MS 5000U
#define TRIP_MIN_N 8U
#define TRIP_REJECT_FRAC 0.40f
#define TRIP_DRIFT_M 0.50f
#define TRIP_DRIFT_MS 10000U

enum { RAW_N = 64, WIN_N = 48, PAIR_N = 320, RES_N = 96, BH_N = 160 };

struct pt { uint32_t t; float qx, qy, ux, uy; };
struct pair { uint32_t t; float dqx, dqy, dux, duy; };
struct res { uint32_t t; uint8_t ok; };
struct bh { uint32_t t; float bx, by; };

/* 고리 버퍼: first = 가장 오래된 것, n = 개수 */
#define RING(type, name, size) static struct { type v[size]; uint16_t first, n; } name
#define AT(r, i, size) ((r).v[((r).first + (i)) % (size)])
#define PUSH(r, size, item) do { if ((r).n == (size)) { (r).first = (uint16_t)(((r).first + 1U) % (size)); --(r).n; } \
                                 (r).v[((r).first + (r).n) % (size)] = (item); ++(r).n; } while (0)
#define POP(r, size) do { (r).first = (uint16_t)(((r).first + 1U) % (size)); --(r).n; } while (0)

RING(struct pt, raw, RAW_N);
RING(struct pt, window, WIN_N);
RING(struct pair, pairs, PAIR_N);
RING(struct res, results, RES_N);
RING(struct bh, bhist, BH_N);

static struct {
    bool has_base;
    float n0, e0, th;             /* th = -yaw0 */
    float delta;
    bool has_b, has_b0;
    float bx, by, b0x, b0y;
    float rx, ry;                 /* rate */
    bool has_last_add;
    uint32_t last_add_ms;
    struct ufuse_stats st;
} f;

static void rot(float th, float a, float b, float *x, float *y)
{
    const float c = cosf(th), s = sinf(th);
    *x = a * c - b * s;
    *y = a * s + b * c;
}

static float wrap_pi(float a)
{
    while (a > 3.14159265f) {
        a -= 6.2831853f;
    }
    while (a < -3.14159265f) {
        a += 6.2831853f;
    }
    return a;
}

void ufuse_reset(void)
{
    memset(&f, 0, sizeof(f));
    raw.n = window.n = pairs.n = results.n = bhist.n = 0;
    raw.first = window.first = pairs.first = results.first = bhist.first = 0;
}

void ufuse_set_base(float n0, float e0, float yaw0)
{
    f.has_base = true;
    f.n0 = n0;
    f.e0 = e0;
    f.th = -yaw0;
}

float ufuse_yaw0(void)
{
    return -f.th;
}

static void q_of(float n, float e, float *qx, float *qy)
{
    rot(f.th, n - f.n0, e - f.e0, qx, qy);
}

static void predict(float qx, float qy, float *x, float *y)
{
    rot(f.delta, qx, qy, x, y);
    if (f.has_b) {
        *x += f.bx;
        *y += f.by;
    }
}

void ufuse_to_map(float n, float e, float *x, float *y)
{
    if (!f.has_base) {
        *x = *y = 0.0f;
        return;
    }
    float qx, qy;
    q_of(n, e, &qx, &qy);
    predict(qx, qy, x, y);
}

void ufuse_drift_rate(float *rx, float *ry)
{
    const bool on = !f.st.frozen && f.has_b;
    *rx = on ? f.rx : 0.0f;
    *ry = on ? f.ry : 0.0f;
}

void ufuse_vel_to_map(float vn, float ve, float *vx, float *vy)
{
    float rx, ry;
    rot(f.delta + f.th, vn, ve, vx, vy);
    ufuse_drift_rate(&rx, &ry);
    *vx += rx;
    *vy += ry;
}

void ufuse_vel_to_ned(float vx, float vy, float *vn, float *ve)
{
    rot(-(f.delta + f.th), vx, vy, vn, ve);
}

static void check_trip(uint32_t now, bool accepted)
{
    if (f.st.frozen) {
        return;
    }
    const struct res r = { now, (uint8_t)accepted };
    PUSH(results, RES_N, r);
    while (results.n && (uint32_t)(now - AT(results, 0, RES_N).t) > TRIP_WINDOW_MS) {
        POP(results, RES_N);
    }
    unsigned rej = 0;
    for (unsigned i = 0; i < results.n; ++i) {
        rej += AT(results, i, RES_N).ok ? 0U : 1U;
    }
    if (f.has_b) {
        const struct bh h = { now, f.bx, f.by };
        PUSH(bhist, BH_N, h);
        while (bhist.n && (uint32_t)(now - AT(bhist, 0, BH_N).t) > TRIP_DRIFT_MS) {
            POP(bhist, BH_N);
        }
    }
    if (results.n >= TRIP_MIN_N && (float)rej / (float)results.n >= TRIP_REJECT_FRAC) {
        f.st.tripped = UF_TRIP_REJECTS;
    } else if (bhist.n && f.has_b &&
               hypotf(f.bx - AT(bhist, 0, BH_N).bx, f.by - AT(bhist, 0, BH_N).by) > TRIP_DRIFT_M) {
        f.st.tripped = UF_TRIP_DRIFT;
    }
    if (f.st.tripped) {
        f.st.frozen = true;
    }
}

static void update_rotation(uint32_t now, float qx, float qy, float ux, float uy)
{
    int best = -1;
    float best_d = 0.0f;
    for (unsigned i = 0; i < window.n; ++i) {
        const struct pt *p = &AT(window, i, WIN_N);
        const uint32_t age = now - p->t;
        if (age >= PAIR_MIN_MS && age <= PAIR_MAX_MS) {
            const float d = hypotf(qx - p->qx, qy - p->qy);
            if (d >= PAIR_MIN_M && (best < 0 || d > best_d)) {
                best = (int)i;
                best_d = d;
            }
        }
    }
    struct pt bp = { 0, 0, 0, 0, 0 };
    if (best >= 0) {
        bp = AT(window, (unsigned)best, WIN_N);
    }
    const struct pt cur = { now, qx, qy, ux, uy };
    PUSH(window, WIN_N, cur);
    while (window.n && (uint32_t)(now - AT(window, 0, WIN_N).t) > PAIR_MAX_MS + 500U) {
        POP(window, WIN_N);
    }
    if (best >= 0) {
        const float dt = (float)(uint32_t)(now - bp.t) * 0.001f;   /* 그 사이 밀린 만큼(rate) UWB 이동에서 뺀다 */
        const struct pair pr = { now, qx - bp.qx, qy - bp.qy, ux - bp.ux - f.rx * dt, uy - bp.uy - f.ry * dt };
        PUSH(pairs, PAIR_N, pr);
    }
    while (pairs.n && (uint32_t)(now - AT(pairs, 0, PAIR_N).t) > WINDOW_MS) {
        POP(pairs, PAIR_N);
    }
    if (pairs.n < MIN_PAIRS || best < 0) {
        return;
    }
    float sdot = 0.0f, scross = 0.0f;
    for (unsigned i = 0; i < pairs.n; ++i) {
        const struct pair *p = &AT(pairs, i, PAIR_N);
        sdot += p->dqx * p->dux + p->dqy * p->duy;
        scross += p->dqx * p->duy - p->dqy * p->dux;
    }
    const float want = atan2f(scross, sdot);
    float nd = f.delta + ROT_GAIN * wrap_pi(want - f.delta);
    nd = nd > MAX_ROT ? MAX_ROT : (nd < -MAX_ROT ? -MAX_ROT : nd);
    /* 지금 자리에서 위치가 튀지 않게 b 를 같이 옮긴다 (돌림은 원점 기준) */
    float ox, oy, nx, ny;
    rot(f.delta, qx, qy, &ox, &oy);
    rot(nd, qx, qy, &nx, &ny);
    f.bx += ox - nx;
    f.by += oy - ny;
    f.delta = nd;
}

int ufuse_add(uint32_t now, float ux, float uy, float fc_n, float fc_e)
{
    if (!f.has_base || !isfinite(ux) || !isfinite(uy) || !isfinite(fc_n) || !isfinite(fc_e)) {
        return UF_SKIP;
    }
    float qx, qy;
    q_of(fc_n, fc_e, &qx, &qy);
    const struct pt p = { now, qx, qy, ux, uy };
    PUSH(raw, RAW_N, p);
    while (raw.n && (uint32_t)(now - AT(raw, 0, RAW_N).t) > RAW_KEEP_MS) {
        POP(raw, RAW_N);
    }
    if (!f.has_b) {
        return UF_WAIT;
    }
    float dt = 0.25f;
    if (f.has_last_add) {
        const int32_t d = (int32_t)(now - f.last_add_ms);   /* 시계가 뒤로 가면 0 (파이썬과 같음) */
        dt = d <= 0 ? 0.0f : (float)d * 0.001f;
        dt = dt > 1.0f ? 1.0f : dt;
    }
    float bpx = f.bx, bpy = f.by;
    if (!f.st.frozen) {                    /* 지난 점 뒤로 밀린 만큼 b 를 먼저 옮겨 놓는다 */
        bpx += f.rx * dt;
        bpy += f.ry * dt;
    }
    float dx, dy;
    rot(f.delta, qx, qy, &dx, &dy);
    const float ix = ux - (dx + bpx), iy = uy - (dy + bpy);
    f.st.last_innov = hypotf(ix, iy);
    if (f.st.last_innov > GATE_M && !f.st.frozen) {
        ++f.st.n_rej;
        check_trip(now, false);
        return UF_REJECT;
    }
    check_trip(now, true);
    ++f.st.n_ok;
    f.st.last_ok_ms = now;
    f.has_last_add = true;
    f.last_add_ms = now;
    if (f.st.frozen) {
        return UF_OK;
    }
    const float a = dt / TAU_S < 1.0f ? dt / TAU_S : 1.0f;
    const float beta = a * a / (2.0f - a);   /* 알파-베타 (임계 감쇠) */
    f.bx = bpx + a * ix;
    f.by = bpy + a * iy;
    if (dt > 0.0f) {
        float rx = f.rx + beta * ix / dt, ry = f.ry + beta * iy / dt;
        const float r = hypotf(rx, ry);
        if (r > RATE_MAX) {
            rx *= RATE_MAX / r;
            ry *= RATE_MAX / r;
        }
        f.rx = rx;
        f.ry = ry;
    }
    update_rotation(now, qx, qy, ux, uy);
    return UF_OK;
}

static void sort_f(float *v, unsigned n)
{
    for (unsigned i = 1; i < n; ++i) {
        const float x = v[i];
        unsigned j = i;
        while (j > 0 && v[j - 1] > x) {
            v[j] = v[j - 1];
            --j;
        }
        v[j] = x;
    }
}

bool ufuse_start(uint32_t now, float *dx, float *dy)
{
    static float xs[RAW_N], ys[RAW_N];   /* 스택을 아낀다 (부르는 곳은 한 곳씩, 끼어들기 없음) */
    unsigned n = 0;
    for (unsigned i = 0; i < raw.n; ++i) {
        const struct pt *p = &AT(raw, i, RAW_N);
        if ((int32_t)(now - p->t) <= (int32_t)INIT_MS) {   /* now 보다 늦은 점도 넣는다 (파이썬과 같음) */
            float rx, ry;
            rot(f.delta, p->qx, p->qy, &rx, &ry);
            xs[n] = p->ux - rx;
            ys[n] = p->uy - ry;
            ++n;
        }
    }
    if (n < 3) {
        return false;
    }
    sort_f(xs, n);
    sort_f(ys, n);
    const float bx = xs[n / 2], by = ys[n / 2];   /* 파이썬과 같은 가운데값 (짝수면 위쪽) */
    *dx = bx - (f.has_b ? f.bx : 0.0f);
    *dy = by - (f.has_b ? f.by : 0.0f);
    f.bx = bx;
    f.by = by;
    f.has_b = true;
    if (!f.has_b0) {
        f.b0x = bx;
        f.b0y = by;
        f.has_b0 = true;
    }
    window.n = window.first = 0;
    results.n = results.first = 0;
    bhist.n = bhist.first = 0;
    f.rx = f.ry = 0.0f;
    f.has_last_add = false;
    return true;
}

void ufuse_set_use(bool on)
{
    f.st.frozen = !on;
    if (on) {
        f.st.tripped = UF_TRIP_NONE;
        results.n = results.first = 0;
        bhist.n = bhist.first = 0;
    }
}

const struct ufuse_stats *ufuse_get(void)
{
    f.st.b_x = f.bx;
    f.st.b_y = f.by;
    f.st.b0_x = f.b0x;
    f.st.b0_y = f.b0y;
    f.st.rate_x = f.rx;
    f.st.rate_y = f.ry;
    f.st.delta = f.delta;
    f.st.has_base = f.has_base;
    f.st.started = f.has_b;
    return &f.st;
}
