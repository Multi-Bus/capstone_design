/* UWB 위치. 설명은 upos.h */
#include "upos.h"

#include <math.h>

enum { MAX_ITER = 15 };

static struct {
    float ax[UPOS_ANCHORS], ay[UPOS_ANCHORS], az[UPOS_ANCHORS];
    uint8_t have;                 /* 받은 앵커 비트 */
    float offset, bias;
    bool have_last;
    float lx, ly;
    uint32_t last_ms;
} u;

void upos_reset(void)
{
    u.have = 0;
    u.offset = 0.0f;
    u.bias = 0.0f;
    u.have_last = false;
}

static bool sane(float v, float limit)
{
    return v == v && v > -limit && v < limit;   /* NaN 이 아니고 범위 안 */
}

bool upos_set_anchor(unsigned anchor, float x, float y, float z)
{
    if (anchor < 1 || anchor > UPOS_ANCHORS || !sane(x, 100.0f) || !sane(y, 100.0f) || !(z >= 0.0f && z < 20.0f)) {
        return false;
    }
    u.ax[anchor - 1] = x;
    u.ay[anchor - 1] = y;
    u.az[anchor - 1] = z;
    u.have |= (uint8_t)(1U << (anchor - 1));
    u.have_last = false;
    return true;
}

bool upos_set_options(float antenna_offset_m, float range_bias_m)
{
    if (!sane(antenna_offset_m, 2.0f) || !sane(range_bias_m, 1.0f)) {
        return false;
    }
    u.offset = antenna_offset_m;
    u.bias = range_bias_m;
    return true;
}

bool upos_configured(void)
{
    return u.have == (1U << UPOS_ANCHORS) - 1U;
}

uint8_t upos_anchor_mask(void)
{
    return u.have;
}

float upos_antenna_offset(void)
{
    return u.offset;
}

struct upos_fix upos_solve(const int32_t mm[UPOS_ANCHORS], uint8_t valid, float height_m, uint32_t now_ms)
{
    struct upos_fix f = { 0.0f, 0.0f, 0.0f, height_m, 0, UPOS_OK, 0 };
    float r[UPOS_ANCHORS];
    unsigned n = 0;
    if (!upos_configured()) {
        f.status = UPOS_NO_CONFIG;
        return f;
    }
    for (unsigned i = 0; i < UPOS_ANCHORS; ++i) {
        if ((valid & (1U << i)) != 0U && mm[i] > 0 && mm[i] < 60000) {
            r[i] = (float)mm[i] * 0.001f + u.bias;
            f.used |= (uint8_t)(1U << i);
            ++n;
        }
    }
    if (n < UPOS_ANCHORS) {
        f.status = UPOS_FEW;
        return f;
    }
    const float cx = (u.ax[0] + u.ax[1] + u.ax[2]) / 3.0f, cy = (u.ay[0] + u.ay[1] + u.ay[2]) / 3.0f;
    float x = cx, y = cy;
    if (u.have_last && (uint32_t)(now_ms - u.last_ms) < UPOS_KEEP_MS) {
        x = u.lx;
        y = u.ly;
    }
    bool converged = false;
    for (unsigned it = 0; it < MAX_ITER; ++it) {
        float a11 = 0.0f, a12 = 0.0f, a22 = 0.0f, b1 = 0.0f, b2 = 0.0f;
        for (unsigned i = 0; i < UPOS_ANCHORS; ++i) {
            const float dx = x - u.ax[i], dy = y - u.ay[i], dz = height_m - u.az[i];
            float d = sqrtf(dx * dx + dy * dy + dz * dz);
            if (d < 1e-3f) {
                d = 1e-3f;
            }
            const float jx = dx / d, jy = dy / d, e = r[i] - d;
            a11 += jx * jx;
            a12 += jx * jy;
            a22 += jy * jy;
            b1 += jx * e;
            b2 += jy * e;
        }
        const float det = a11 * a22 - a12 * a12;
        f.iterations = (uint8_t)(it + 1U);
        if (fabsf(det) < 1e-6f) {
            break;   /* 앵커와 한 줄 위 등: 풀 수 없음 */
        }
        float sx = (a22 * b1 - a12 * b2) / det, sy = (a11 * b2 - a12 * b1) / det;
        const float step = sqrtf(sx * sx + sy * sy);
        if (step > 2.0f) {           /* 한 번에 2 m 넘게 뛰지 않게 */
            sx *= 2.0f / step;
            sy *= 2.0f / step;
        }
        x += sx;
        y += sy;
        if (step < 1e-4f) {
            converged = true;
            break;
        }
    }
    float sum = 0.0f;
    for (unsigned i = 0; i < UPOS_ANCHORS; ++i) {
        const float dx = x - u.ax[i], dy = y - u.ay[i], dz = height_m - u.az[i];
        const float e = r[i] - sqrtf(dx * dx + dy * dy + dz * dz);
        sum += e * e;
    }
    f.x = x;
    f.y = y;
    f.residual = sqrtf(sum / (float)UPOS_ANCHORS);
    if (!converged || !sane(x, 1000.0f) || !sane(y, 1000.0f)) {
        f.status = UPOS_DIVERGED;
    } else if ((x - cx) * (x - cx) + (y - cy) * (y - cy) > UPOS_FAR_M * UPOS_FAR_M) {
        f.status = UPOS_FAR;
    } else if (f.residual > UPOS_RESIDUAL_MAX_M) {
        f.status = UPOS_RESIDUAL;
    }
    if (f.status == UPOS_OK) {
        u.lx = x;
        u.ly = y;
        u.have_last = true;
        u.last_ms = now_ms;
    }
    return f;
}
