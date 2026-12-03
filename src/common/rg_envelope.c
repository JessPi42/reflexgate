/* rg_envelope.c - see rg_envelope.h. Portable C11. */
#include <math.h>
#include "rg_envelope.h"
#include "rg_model.h"

static int fin(float x) { return isfinite(x) != 0; }

int rg_env_state_valid(const rg_arm_state_t *s)
{
    for (int j = 0; j < 2; j++) {
        if (!fin(s->q[j]) || fabsf(s->q[j]) > 2.0f * (float)M_PI) return 0;
        if (!fin(s->dq[j]) || fabsf(s->dq[j]) > 20.0f) return 0;
        if (!fin(s->tau[j]) || fabsf(s->tau[j]) > 500.0f) return 0;
        if (!fin(s->target[j]) || fabsf(s->target[j]) > 5.0f) return 0;
    }
    for (int k = 0; k < 3; k++)
        if (!fin(s->cmd_prev[k])) return 0;
    if (!fin(s->obstacle_m) || s->obstacle_m < 0.0f) return 0;
    if (!fin(s->grip_req_n) || s->grip_req_n < 0.0f || s->grip_req_n > 500.0f) return 0;
    if (!fin(s->grip_meas_n) || s->grip_meas_n < 0.0f || s->grip_meas_n > 500.0f) return 0;
    if (!fin(s->dt_s) || s->dt_s <= 0.0f || s->dt_s > 1.0f) return 0;
    return 1;
}

uint32_t rg_env_interlock(const rg_arm_state_t *s)
{
    if (s->estop) return RG_SF_ESTOP;
    if (fabsf(s->tau[0]) > RG_TAU_MAX || fabsf(s->tau[1]) > RG_TAU_MAX) return RG_SF_TORQUE_LIMIT;
    if (s->obstacle_m < RG_PROX_STOP) return RG_SF_PROX_STOP;
    return RG_SF_NONE;
}

int rg_env_reject(const rg_cmd_t *c)
{
    const float vbad = RG_DIVERGE_FACTOR * RG_VMAX;
    if (!fin(c->v[0]) || !fin(c->v[1]) || !fin(c->grip_n)) return 1;
    if (fabsf(c->v[0]) > vbad || fabsf(c->v[1]) > vbad) return 1;
    if (c->grip_n < -1.0f || c->grip_n > 2.0f * RG_GRIP_MAX) return 1;
    return 0;
}

static float prox_scale(float d)
{
    if (d >= RG_PROX_SLOW) return 1.0f;
    return rg_clampf((d - RG_PROX_STOP) / (RG_PROX_SLOW - RG_PROX_STOP), 0.0f, 1.0f);
}

uint32_t rg_env_shield(const rg_arm_state_t *s, rg_cmd_t *c)
{
    uint32_t fl = 0;

    /* 1. grip force */
    float g = rg_clampf(c->grip_n, 0.0f, RG_GRIP_MAX);
    if (g != c->grip_n) { c->grip_n = g; fl |= RG_CLAMP_GRIP; }

    /* 2. joint speed, direction preserving */
    float m = fmaxf(fabsf(c->v[0]), fabsf(c->v[1]));
    if (m > RG_VMAX) {
        float k = RG_VMAX / m;
        c->v[0] *= k; c->v[1] *= k;
        fl |= RG_CLAMP_VEL;
    }

    /* 3. speed & separation monitoring */
    float k = prox_scale(s->obstacle_m);
    if (k < 1.0f) {
        c->v[0] *= k; c->v[1] *= k;
        fl |= RG_CLAMP_PROX;
    }

    /* 4. joint limits: never move further INTO a limit */
    static const float qmin[2] = { RG_Q1_MIN, RG_Q2_MIN };
    static const float qmax[2] = { RG_Q1_MAX, RG_Q2_MAX };
    for (int j = 0; j < 2; j++) {
        if ((s->q[j] >= qmax[j] - RG_QLIM_MARGIN && c->v[j] > 0.0f) ||
            (s->q[j] <= qmin[j] + RG_QLIM_MARGIN && c->v[j] < 0.0f)) {
            c->v[j] = 0.0f;
            fl |= RG_CLAMP_JLIM;
        }
    }

    /* 5. acceleration limit vs. the command actually applied last cycle.
     *    Gives bumpless AI<->PD handover; deceleration is never limited. */
    float dt = rg_clampf(s->dt_s, RG_DT_MIN, RG_DT_MAX);
    float dv = RG_AMAX * dt;
    for (int j = 0; j < 2; j++) {
        float vp = s->cmd_prev[j], vn = c->v[j], out = vn;
        if (vn * vp < 0.0f) {                       /* reversal: stop, then ramp */
            if (fabsf(vn) > dv) out = vn > 0.0f ? dv : -dv;
        } else if (fabsf(vn) > fabsf(vp) && fabsf(vn - vp) > dv) {
            out = vp + (vn > vp ? dv : -dv);        /* speeding up: limited      */
        }
        if (out != vn) { c->v[j] = out; fl |= RG_CLAMP_ACC; }
    }
    return fl;
}

void rg_env_safe_stop(const rg_arm_state_t *s, rg_cmd_t *c)
{
    c->v[0] = 0.0f;
    c->v[1] = 0.0f;
    float g = fin(s->grip_meas_n) ? s->grip_meas_n : 0.0f;
    c->grip_n = rg_clampf(g, 0.0f, RG_GRIP_HOLD);
}

uint32_t rg_env_verify(const rg_arm_state_t *s, const rg_cmd_t *c, int must_stop)
{
    const float eps = 1e-4f;
    uint32_t bad = 0;
    if (!fin(c->v[0]) || !fin(c->v[1]) || !fin(c->grip_n)) return RG_CLAMP_VEL | RG_CLAMP_GRIP;
    if (must_stop || rg_env_interlock(s) != RG_SF_NONE) {
        if (c->v[0] != 0.0f || c->v[1] != 0.0f) bad |= RG_CLAMP_STOP;
        if (c->grip_n > RG_GRIP_HOLD + eps) bad |= RG_CLAMP_GRIP;
        return bad;
    }
    float vlim = RG_VMAX * prox_scale(s->obstacle_m) + eps;
    if (fabsf(c->v[0]) > vlim || fabsf(c->v[1]) > vlim)
        bad |= (s->obstacle_m < RG_PROX_SLOW) ? RG_CLAMP_PROX : RG_CLAMP_VEL;
    if (c->grip_n < -eps || c->grip_n > RG_GRIP_MAX + eps) bad |= RG_CLAMP_GRIP;
    if ((s->q[0] >= RG_Q1_MAX - RG_QLIM_MARGIN && c->v[0] > 0.0f) ||
        (s->q[0] <= RG_Q1_MIN + RG_QLIM_MARGIN && c->v[0] < 0.0f) ||
        (s->q[1] >= RG_Q2_MAX - RG_QLIM_MARGIN && c->v[1] > 0.0f) ||
        (s->q[1] <= RG_Q2_MIN + RG_QLIM_MARGIN && c->v[1] < 0.0f))
        bad |= RG_CLAMP_JLIM;
    float dv = RG_AMAX * rg_clampf(s->dt_s, RG_DT_MIN, RG_DT_MAX) + eps;
    for (int j = 0; j < 2; j++) {
        float vp = s->cmd_prev[j], vn = c->v[j];
        int speeding_up = (vn * vp < 0.0f) ? (fabsf(vn) > dv)
                                           : (fabsf(vn) > fabsf(vp) && fabsf(vn - vp) > dv);
        if (speeding_up) bad |= RG_CLAMP_ACC;
    }
    return bad;
}
