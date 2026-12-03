/*
 * rg_policy.c - Tier-1 AI (quantized MLP) and Tier-2 PD policies.
 * Portable C11, no allocation, bounded time:
 *   MLP:  8*48 + 48*48 + 48*3 = 2,832 int8 MACs + 96 tanhf  (~5-20 us)
 *   PD:   one analytic IK + a handful of flops             (<2 us)
 */
#include <math.h>
#include <string.h>
#include "rg_policy.h"
#include "rg_model.h"
#include "rg_mlp_weights.h"

void rg_ai_features(const rg_arm_state_t *s, float f[RG_AI_FEATURES])
{
    float x, y;
    rg_fk(s->q, &x, &y);
    f[0] = s->q[0] / (float)M_PI;
    f[1] = s->q[1] / (float)M_PI;
    f[2] = s->dq[0] / RG_VMAX;
    f[3] = s->dq[1] / RG_VMAX;
    f[4] = (s->target[0] - x) / RG_FEAT_E_NORM;
    f[5] = (s->target[1] - y) / RG_FEAT_E_NORM;
    f[6] = rg_clampf(s->obstacle_m / RG_FEAT_PROX_NORM, 0.0f, 1.0f) * 2.0f - 1.0f;
    f[7] = s->grip_req_n / RG_GRIP_MAX * 2.0f - 1.0f;
    for (int i = 0; i < RG_AI_FEATURES; i++)
        f[i] = rg_clampf(f[i], -1.0f, 1.0f);   /* NaN passes through; q8() maps it to 0 */
}

/* int8 activation quantizer: scale 1/127, round-half-up, saturating.
 * Mirrors qact() in tools/train_policy.py exactly. */
static inline int32_t q8(float x)
{
    if (!(x == x)) return 0;                 /* NaN -> 0 (never feed NaN to ints) */
    float r = floorf(x * 127.0f + 0.5f);
    if (r > 127.0f) r = 127.0f;
    if (r < -127.0f) r = -127.0f;
    return (int32_t)r;
}

static void dense_q(const int32_t *in, int n_in, const int8_t *w, float s,
                    const float *b, int n_out, float *z)
{
    const float k = s * (1.0f / 127.0f);
    for (int o = 0; o < n_out; o++) {
        int32_t acc = 0;
        const int8_t *row = w + o * n_in;
        for (int i = 0; i < n_in; i++)
            acc += (int32_t)row[i] * in[i];
        z[o] = (float)acc * k + b[o];
    }
}

void rg_mlp_forward(const float in[RG_AI_FEATURES], float out[3])
{
    int32_t a0[RG_MLP_IN], a1[RG_MLP_H], a2[RG_MLP_H];
    float   z[RG_MLP_H];

    for (int i = 0; i < RG_MLP_IN; i++) a0[i] = q8(in[i]);
    dense_q(a0, RG_MLP_IN, rg_mlp_w1, rg_mlp_s1, rg_mlp_b1, RG_MLP_H, z);
    for (int i = 0; i < RG_MLP_H; i++) a1[i] = q8(tanhf(z[i]));
    dense_q(a1, RG_MLP_H, rg_mlp_w2, rg_mlp_s2, rg_mlp_b2, RG_MLP_H, z);
    for (int i = 0; i < RG_MLP_H; i++) a2[i] = q8(tanhf(z[i]));
    dense_q(a2, RG_MLP_H, rg_mlp_w3, rg_mlp_s3, rg_mlp_b3, RG_MLP_OUT, out);
}

void rg_ai_policy(const rg_arm_state_t *s, rg_cmd_t *out)
{
    float f[RG_AI_FEATURES], y[3];
    rg_ai_features(s, f);
    rg_mlp_forward(f, y);
    out->v[0]   = y[0] * RG_VMAX;
    out->v[1]   = y[1] * RG_VMAX;
    out->grip_n = (y[2] + 1.0f) * 0.5f * RG_GRIP_MAX;
}

void rg_pd_policy(const rg_arm_state_t *s, rg_cmd_t *out)
{
    float qd[2];
    rg_ik(s->target[0], s->target[1], qd);
    for (int j = 0; j < 2; j++) {
        /* shortest angular error, wrapped to (-pi, pi] */
        float e = qd[j] - s->q[j];
        while (e >  (float)M_PI) e -= 2.0f * (float)M_PI;
        while (e < -(float)M_PI) e += 2.0f * (float)M_PI;
        out->v[j] = RG_PD_KP * e - RG_PD_KD * s->dq[j];
    }
    /* conservative: PD scales speed by human distance too (but coarsely) */
    if (s->obstacle_m < RG_PROX_SLOW) {
        float k = rg_clampf((s->obstacle_m - RG_PROX_STOP) / (RG_PROX_SLOW - RG_PROX_STOP), 0.0f, 1.0f);
        out->v[0] *= k; out->v[1] *= k;
    }
    /* uniform scaling keeps the joint-space direction */
    float m = fmaxf(fabsf(out->v[0]), fabsf(out->v[1])) / (0.8f * RG_VMAX);
    if (m > 1.0f) { out->v[0] /= m; out->v[1] /= m; }
    out->grip_n = rg_clampf(s->grip_req_n, 0.0f, RG_GRIP_MAX);
}

void rg_expert_policy(const rg_arm_state_t *s, rg_cmd_t *out)
{
    float x, y, J[2][2];
    rg_fk(s->q, &x, &y);
    rg_jacobian(s->q, J);
    float ex = s->target[0] - x, ey = s->target[1] - y;
    float a = J[0][0], b = J[0][1], c = J[1][0], d = J[1][1];
    const float lam2 = 0.04f * 0.04f, K = 8.0f;
    float m00 = a * a + b * b + lam2, m01 = a * c + b * d, m11 = c * c + d * d + lam2;
    float det = m00 * m11 - m01 * m01;
    float ux = K * ex, uy = K * ey;
    float wx = ( m11 * ux - m01 * uy) / det;
    float wy = (-m01 * ux + m00 * uy) / det;
    float v1 = a * wx + c * wy - 0.15f * s->dq[0];
    float v2 = b * wx + d * wy - 0.15f * s->dq[1];
    float k = rg_clampf((s->obstacle_m - 0.05f) / 0.15f, 0.0f, 1.0f);
    v1 *= k; v2 *= k;
    float n = fmaxf(fmaxf(fabsf(v1), fabsf(v2)) / 1.2f, 1.0f);
    out->v[0] = v1 / n; out->v[1] = v2 / n;
    float en = sqrtf(ex * ex + ey * ey);
    out->grip_n = s->grip_req_n * (0.4f + 0.6f * expf(-(en / 0.03f) * (en / 0.03f)));
}

void rg_fault_apply_output(const rg_fault_t *f, rg_cmd_t *cmd)
{
#ifndef RG_NO_FAULT_INJECTION
    if (f->mode == RG_FAULT_NAN) {
        cmd->v[0] = NAN; cmd->v[1] = NAN;
    } else if (f->mode == RG_FAULT_DIVERGE) {
        cmd->v[0] = 25.0f; cmd->v[1] = -25.0f; cmd->grip_n = 120.0f;
    }
#else
    (void)f; (void)cmd;
#endif
}
