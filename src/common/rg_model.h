/*
 * rg_model.h - ReflexGate robot model: 2-DOF planar surgical / collaborative
 * arm, its kinematics and the PHYSICAL SAFETY ENVELOPE every actuator command
 * must satisfy before it reaches the drives.
 *
 * Portable C11 (no QNX dependency) so the same numbers are used by the
 * QNX resource manager, both policy workers, the plant simulator and the
 * host unit tests.
 *
 *          y
 *          ^        (x,y) end effector / gripper
 *          |       @
 *          |      /  L2 = 0.30 m
 *          |     * elbow (theta2 relative to link 1)
 *          |    /  L1 = 0.40 m
 *          O---------> x      base, theta1 from +x
 */
#ifndef RG_MODEL_H
#define RG_MODEL_H

#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ---- geometry ---------------------------------------------------------- */
#define RG_L1               0.40f     /* m, upper link                        */
#define RG_L2               0.30f     /* m, forearm + instrument              */

/* ---- safety envelope (ISO 10218 / ISO/TS 15066 inspired) ---------------- */
#define RG_VMAX             1.50f     /* rad/s  joint speed limit              */
#define RG_AMAX             25.0f     /* rad/s^2 joint acceleration limit      */
#define RG_DIVERGE_FACTOR   3.0f      /* |v| > 3*VMAX = AI output is garbage   */
#define RG_TAU_MAX          12.0f     /* N*m measured joint torque -> collision*/
#define RG_PROX_STOP        0.05f     /* m  human/obstacle closer: protective stop */
#define RG_PROX_SLOW        0.20f     /* m  speed & separation monitoring band */
#define RG_Q1_MIN          (-2.60f)   /* rad joint limits                      */
#define RG_Q1_MAX           2.60f
#define RG_Q2_MIN          (-2.50f)
#define RG_Q2_MAX           2.50f
#define RG_QLIM_MARGIN      0.05f     /* rad: stop motion INTO a limit here    */
#define RG_GRIP_MAX         40.0f     /* N  gripper force limit (tissue safe)  */
#define RG_GRIP_HOLD        15.0f     /* N  max hold force during safe-stop    */
#define RG_DT_MIN           0.0002f   /* s  sane control period bounds         */
#define RG_DT_MAX           0.0500f

static inline float rg_clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Forward kinematics: joint angles -> end-effector position. */
static inline void rg_fk(const float q[2], float *x, float *y)
{
    float c1 = cosf(q[0]), s1 = sinf(q[0]);
    float c12 = cosf(q[0] + q[1]), s12 = sinf(q[0] + q[1]);
    *x = RG_L1 * c1 + RG_L2 * c12;
    *y = RG_L1 * s1 + RG_L2 * s12;
}

/* Elbow position (for obstacle distance to link 1 / link 2). */
static inline void rg_elbow(const float q[2], float *x, float *y)
{
    *x = RG_L1 * cosf(q[0]);
    *y = RG_L1 * sinf(q[0]);
}

/* Jacobian d(x,y)/d(q1,q2), row-major J[0]=dx/dq, J[1]=dy/dq. */
static inline void rg_jacobian(const float q[2], float J[2][2])
{
    float s1 = sinf(q[0]), c1 = cosf(q[0]);
    float s12 = sinf(q[0] + q[1]), c12 = cosf(q[0] + q[1]);
    J[0][0] = -RG_L1 * s1 - RG_L2 * s12;  J[0][1] = -RG_L2 * s12;
    J[1][0] =  RG_L1 * c1 + RG_L2 * c12;  J[1][1] =  RG_L2 * c12;
}

/*
 * Analytic inverse kinematics, elbow-down (theta2 >= 0) branch.
 * Targets outside the annular workspace are projected onto its boundary.
 * Returns 1 if the target was reachable unmodified, 0 if projected.
 */
static inline int rg_ik(float x, float y, float q[2])
{
    const float rmax = RG_L1 + RG_L2 - 1e-3f;
    const float rmin = fabsf(RG_L1 - RG_L2) + 1e-3f;
    float r = sqrtf(x * x + y * y);
    int ok = 1;
    if (r > rmax || r < rmin) {
        float rr = rg_clampf(r, rmin, rmax);
        if (r < 1e-6f) { x = rr; y = 0.0f; }
        else { x *= rr / r; y *= rr / r; }
        r = rr;
        ok = 0;
    }
    float c2 = (r * r - RG_L1 * RG_L1 - RG_L2 * RG_L2) / (2.0f * RG_L1 * RG_L2);
    c2 = rg_clampf(c2, -1.0f, 1.0f);
    q[1] = acosf(c2);
    q[0] = atan2f(y, x) - atan2f(RG_L2 * sinf(q[1]), RG_L1 + RG_L2 * c2);
    return ok;
}

/* Distance from point p to segment a-b. */
static inline float rg_seg_dist(float px, float py, float ax, float ay, float bx, float by)
{
    float vx = bx - ax, vy = by - ay;
    float wx = px - ax, wy = py - ay;
    float l2 = vx * vx + vy * vy;
    float t = l2 > 0.0f ? rg_clampf((wx * vx + wy * vy) / l2, 0.0f, 1.0f) : 0.0f;
    float dx = px - (ax + t * vx), dy = py - (ay + t * vy);
    return sqrtf(dx * dx + dy * dy);
}

/* Minimum distance from an obstacle point to the whole arm (both links). */
static inline float rg_arm_obstacle_dist(const float q[2], float ox, float oy)
{
    float ex, ey, tx, ty;
    rg_elbow(q, &ex, &ey);
    rg_fk(q, &tx, &ty);
    float d1 = rg_seg_dist(ox, oy, 0.0f, 0.0f, ex, ey);
    float d2 = rg_seg_dist(ox, oy, ex, ey, tx, ty);
    return d1 < d2 ? d1 : d2;
}

#endif /* RG_MODEL_H */
