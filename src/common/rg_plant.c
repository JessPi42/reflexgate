/* rg_plant.c - see rg_plant.h. Portable C11. */
#include <math.h>
#include <string.h>
#include "rg_plant.h"
#include "rg_model.h"

#define ACT_TAU   0.015f            /* s, drive velocity-loop lag          */
#define GRIP_TAU  0.050f
#define TRAJ_T   10.0f              /* s, suturing figure-8 period          */
static const float INERTIA[2] = { 0.060f, 0.020f };  /* kg m^2 effective */
static const float DAMP[2]    = { 0.30f, 0.15f };     /* N m s/rad        */

static void target_at(float t, float out[2])
{
    const float w = 2.0f * (float)M_PI / TRAJ_T;
    out[0] = 0.42f + 0.16f * sinf(w * t);
    out[1] = 0.12f + 0.09f * sinf(2.0f * w * t);
}

void rg_plant_init(rg_plant_t *p)
{
    memset(p, 0, sizeof *p);
    target_at(0.0f, p->target);
    rg_ik(p->target[0], p->target[1], p->q);     /* start on the path */
    p->q[0] -= 0.25f;                            /* ...slightly off it */
    p->grip_req_n = 22.0f;
    p->hand[0] = 0.95f; p->hand[1] = 0.75f;
    float x, y; rg_fk(p->q, &x, &y);
    for (int i = 0; i < RG_TRAIL_N; i++) { p->trail[i][0] = x; p->trail[i][1] = y; }
}

void rg_plant_ee(const rg_plant_t *p, float *x, float *y) { rg_fk(p->q, x, y); }

float rg_plant_obstacle(const rg_plant_t *p)
{
    return rg_arm_obstacle_dist(p->q, p->hand[0], p->hand[1]);
}

float rg_plant_tracking_err(const rg_plant_t *p)
{
    float x, y;
    rg_fk(p->q, &x, &y);
    return sqrtf((p->target[0] - x) * (p->target[0] - x) + (p->target[1] - y) * (p->target[1] - y));
}

void rg_plant_sense(const rg_plant_t *p, float dt, rg_arm_state_t *s)
{
    memset(s, 0, sizeof *s);
    for (int j = 0; j < 2; j++) {
        s->q[j] = p->q[j]; s->dq[j] = p->dq[j]; s->tau[j] = p->tau[j];
        s->target[j] = p->target[j];
    }
    s->obstacle_m  = rg_plant_obstacle(p);
    s->grip_req_n  = p->grip_req_n;
    s->grip_meas_n = p->grip_n;
    s->cmd_prev[0] = p->cmd[0]; s->cmd_prev[1] = p->cmd[1]; s->cmd_prev[2] = p->cmd[2];
    s->dt_s        = dt;
    s->estop       = (uint32_t)p->estop;
}

void rg_plant_step(rg_plant_t *p, const rg_cmd_t *cmd, float dt)
{
    static const float qmin[2] = { RG_Q1_MIN, RG_Q2_MIN };
    static const float qmax[2] = { RG_Q1_MAX, RG_Q2_MAX };
    p->cmd[0] = cmd->v[0]; p->cmd[1] = cmd->v[1]; p->cmd[2] = cmd->grip_n;

    for (int j = 0; j < 2; j++) {
        float v = isfinite(cmd->v[j]) ? cmd->v[j] : 0.0f;    /* drives ignore garbage */
        p->ddq[j] = (v - p->dq[j]) / ACT_TAU;
        p->dq[j] += p->ddq[j] * dt;
        p->q[j]  += p->dq[j] * dt;
        if (p->q[j] > qmax[j]) { p->q[j] = qmax[j]; p->dq[j] = 0.0f; }   /* hard stop */
        if (p->q[j] < qmin[j]) { p->q[j] = qmin[j]; p->dq[j] = 0.0f; }
        p->tau[j] = INERTIA[j] * p->ddq[j] + DAMP[j] * p->dq[j];
    }
    if (p->collision_s > 0.0f) {                 /* arm hit something */
        p->tau[0] += 18.0f; p->tau[1] -= 9.0f;
        p->collision_s -= dt;
    }
    float g = isfinite(cmd->grip_n) ? cmd->grip_n : 0.0f;
    p->grip_n += (g - p->grip_n) * (dt / GRIP_TAU);
    if (p->grip_n < 0.0f) p->grip_n = 0.0f;

    /* scene */
    p->t += dt;
    target_at(p->t, p->target);
    p->hand_phase += (p->hand_in ? dt / 3.0f : -dt / 1.5f);
    p->hand_phase = rg_clampf(p->hand_phase, 0.0f, 1.0f);
    {
        /* the hand reaches toward the instrument tip from the upper right */
        float ex, ey;
        rg_fk(p->q, &ex, &ey);
        const float dx = 0.64f, dy = 0.77f;        /* unit approach direction */
        float s = 0.75f * (1.0f - p->hand_phase) + 0.025f;
        p->hand[0] = ex + dx * s;
        p->hand[1] = ey + dy * s;
    }
    p->trail_acc += dt;
    if (p->trail_acc >= 0.04f) {
        p->trail_acc = 0.0f;
        float x, y; rg_fk(p->q, &x, &y);
        p->trail[p->trail_head % RG_TRAIL_N][0] = x;
        p->trail[p->trail_head % RG_TRAIL_N][1] = y;
        p->trail_head++;
    }
}
