/*
 * rg_protocol.h - ReflexGate wire contract.
 *
 *   client (control loop, rg_sim_demo, rg_bench, rg_ctl)
 *      --devctl(RG_DEVCTL_SUBMIT, rg_devctl_t)-->  /dev/reflexgate   (reflexgate_d)
 *   reflexgate_d
 *      --MsgSend(rg_worker_msg_t) + TimerTimeout-->  /dev/name/local/reflexgate_ai (rg_policy_ai)
 *      --MsgSend(rg_worker_msg_t) + TimerTimeout-->  /dev/name/local/reflexgate_pd (rg_policy_pd)
 *
 * Every struct is fixed-size POD: one kernel copy per hop, no MsgRead loops.
 * The data model and enums are portable; only the devctl command encodings
 * need <devctl.h> and are therefore guarded by __QNX__.
 */
#ifndef RG_PROTOCOL_H
#define RG_PROTOCOL_H

#include <stdint.h>

#define RG_PROTOCOL_VERSION   0x0102u           /* v1.2 */
#define RG_RESMGR_PATH        "/dev/reflexgate"
#define RG_WORKER_AI          "reflexgate_ai"    /* -> /dev/name/local/reflexgate_ai */
#define RG_WORKER_PD          "reflexgate_pd"    /* -> /dev/name/local/reflexgate_pd */

/* ---- worker message types: user types must be > _IO_MAX (0..511 = system) */
#ifdef __QNX__
#include <sys/neutrino.h>    /* same include order as qnx-skeleton protocol.h */
#include <sys/iomsg.h>      /* _IO_MAX */
#define RG_MSG_BASE           (_IO_MAX + 0x200)
#else
#define RG_MSG_BASE           (511 + 0x200)
#endif
#define RG_MSG_WORK           (RG_MSG_BASE + 1)   /* reflexgate_d -> worker   */
#define RG_MSG_PING           (RG_MSG_BASE + 2)   /* health probe, empty reply */

/* ---- authority tiers ---------------------------------------------------- */
typedef enum {
    RG_TIER_NONE      = 0,
    RG_TIER_AI        = 1,   /* Tier 1: quantized MLP policy (untrusted)       */
    RG_TIER_PD        = 2,   /* Tier 2: classical PD/impedance controller      */
    RG_TIER_SAFE_STOP = 3    /* Tier 3: hardware-envelope safe-stop (in router)*/
} rg_tier_t;
#define RG_N_TIERS 4

/* Why a lower tier served (first reason seen, for the audit trail). */
typedef enum {
    RG_FO_NONE           = 0,
    RG_FO_AI_TIMEOUT     = 1,   /* TimerTimeout -> ETIMEDOUT                   */
    RG_FO_AI_DEAD        = 2,   /* ESRCH / EBADF / ENOENT: crashed / restarting */
    RG_FO_AI_ERROR       = 3,   /* bad reply                                    */
    RG_FO_AI_ENVELOPE    = 4,   /* NaN/Inf or wildly out-of-envelope proposal   */
    RG_FO_AI_QUARANTINE  = 5,   /* AI in post-fault quarantine (cool-down)      */
    RG_FO_AI_PROBATION   = 6,   /* AI healthy again but earning trust (shadow)  */
    RG_FO_PD_TIMEOUT     = 7,
    RG_FO_PD_DEAD        = 8,
    RG_FO_PD_ERROR       = 9,
    RG_FO_PD_ENVELOPE    = 10,
    RG_FO_NO_BUDGET      = 11,  /* deadline too short to try any worker         */
    RG_FO_INTERLOCK      = 12   /* safety interlock: workers not consulted      */
} rg_failover_t;

/* Auditable safety fault codes (Tier 3 reasons). */
typedef enum {
    RG_SF_NONE            = 0x00,
    RG_SF_ESTOP           = 0x10,  /* E-stop circuit open (latched)               */
    RG_SF_PROX_STOP       = 0x11,  /* human/obstacle inside protective distance   */
    RG_SF_TORQUE_LIMIT    = 0x12,  /* measured joint torque = collision (latched) */
    RG_SF_SENSOR_INVALID  = 0x13,  /* NaN/Inf/implausible sensor frame            */
    RG_SF_LATCHED         = 0x14,  /* earlier latched fault not yet acknowledged  */
    RG_SF_BOTH_TIERS_FAIL = 0x20,  /* AI and PD both missed / crashed / violated  */
    RG_SF_NO_BUDGET       = 0x21,  /* request deadline below router reserve       */
    RG_SF_BAD_REQUEST     = 0x30
} rg_safety_fault_t;

/* Envelope shield actions applied to the accepted command. */
#define RG_CLAMP_VEL     0x01u   /* |v| > VMAX                                   */
#define RG_CLAMP_ACC     0x02u   /* acceleration (jerk-free handover) limit      */
#define RG_CLAMP_PROX    0x04u   /* speed & separation monitoring scale-down     */
#define RG_CLAMP_JLIM    0x08u   /* motion into a joint limit removed            */
#define RG_CLAMP_GRIP    0x10u   /* grip force limited                           */
#define RG_CLAMP_STOP    0x80u   /* safe-stop output                             */

/* AI authority state machine (circuit breaker with hysteresis). */
typedef enum {
    RG_AI_ACTIVE     = 0,   /* AI has authority                                 */
    RG_AI_QUARANTINE = 1,   /* recently faulted: not consulted until cool-down  */
    RG_AI_PROBATION  = 2    /* consulted in shadow; PD keeps authority until N
                               consecutive on-time, in-envelope proposals       */
} rg_ai_state_t;

/* ---- domain model ------------------------------------------------------- */
typedef struct {
    float    q[2];          /* joint angles, rad                              */
    float    dq[2];         /* joint velocities, rad/s                        */
    float    tau[2];        /* measured joint torques, N*m                    */
    float    target[2];     /* desired end-effector position (x,y), m         */
    float    obstacle_m;    /* min distance human/obstacle <-> arm, m         */
    float    grip_req_n;    /* requested gripper force, N                     */
    float    grip_meas_n;   /* measured gripper force, N                      */
    float    cmd_prev[3];   /* last command applied to the drives             */
    float    dt_s;          /* control period, s                              */
    uint32_t estop;         /* 1 = E-stop circuit open                        */
} rg_arm_state_t;

typedef struct {
    float v[2];             /* v_theta1, v_theta2: joint velocity cmds, rad/s */
    float grip_n;           /* gripper force cmd, N                           */
} rg_cmd_t;

/* ---- fault injection (demo / test only; compile out: -DRG_NO_FAULT_INJECTION) */
typedef enum {
    RG_FAULT_NONE    = 0,
    RG_FAULT_JITTER  = 1,   /* random inference latency spikes (param_us, pct) */
    RG_FAULT_HANG    = 2,   /* worker stalls param_us on every request         */
    RG_FAULT_CRASH   = 3,   /* worker dies (SIGKILL) on next request, one-shot */
    RG_FAULT_NAN     = 4,   /* NaN outputs (numerical blow-up)                 */
    RG_FAULT_DIVERGE = 5    /* adversarial / OOD: 25 rad/s proposals           */
} rg_fault_mode_t;

typedef struct {
    uint32_t mode;          /* rg_fault_mode_t                                */
    uint32_t param_us;      /* JITTER spike size / HANG stall                  */
    uint32_t pct;           /* JITTER spike probability, percent              */
    uint32_t reserved;
} rg_fault_t;

#define RG_TARGET_AI 0
#define RG_TARGET_PD 1

typedef struct {
    uint32_t   target;      /* RG_TARGET_AI / RG_TARGET_PD                    */
    uint32_t   reserved;
    rg_fault_t fault;
} rg_fault_req_t;

/* ---- client <-> reflexgate_d ------------------------------------------- */
#define RG_REQ_F_NONE 0u

typedef struct {
    uint16_t       version;
    uint16_t       flags;
    uint32_t       seq;
    uint32_t       deadline_us;   /* hard end-to-end budget                    */
    uint32_t       reserved;
    uint64_t       t_submit_ns;   /* client CLOCK_MONOTONIC at submit          */
    rg_arm_state_t state;
} rg_request_t;

typedef struct {
    uint16_t version;
    uint16_t tier;                /* rg_tier_t that produced cmd                */
    uint32_t seq;
    uint32_t failover;            /* rg_failover_t                              */
    uint32_t safety_fault;        /* rg_safety_fault_t                          */
    uint32_t clamp_flags;         /* RG_CLAMP_*                                 */
    uint32_t latency_us;          /* router-measured service time               */
    uint32_t deadline_met;
    uint32_t worker_us;           /* compute time reported by serving worker    */
    uint32_t ai_state;            /* rg_ai_state_t after this request           */
    uint32_t ai_probation;        /* consecutive good shadow proposals          */
    uint32_t latched;             /* 1 = latched safety fault awaiting ack      */
    uint32_t reserved;
    rg_cmd_t cmd;                 /* FINAL command, safe to send to the drives  */
    rg_cmd_t proposed;            /* what the serving tier proposed (pre-shield)*/
} rg_response_t;

typedef union {
    rg_request_t  req;
    rg_response_t resp;
} rg_devctl_t;

typedef struct {
    uint64_t requests;
    uint64_t served[RG_N_TIERS];  /* index = rg_tier_t                         */
    uint64_t ai_timeouts, ai_deaths, ai_envelope, ai_errors, ai_quarantined;
    uint64_t pd_timeouts, pd_deaths, pd_envelope, pd_errors;
    uint64_t safety_stops;
    uint64_t clamped;
    uint64_t deadline_misses;
    uint64_t readmissions;        /* AI regained authority after probation     */
    uint32_t max_latency_us;
    uint32_t last_latency_us;
} rg_stats_t;

#define RG_AUDIT_N 32
typedef struct {
    uint64_t t_ns;
    uint32_t seq;
    uint16_t tier;
    uint16_t failover;
    uint16_t safety_fault;
    uint16_t clamp_flags;
    uint32_t latency_us;
} rg_audit_entry_t;

typedef struct {
    uint64_t         total;       /* events ever recorded (ring may have wrapped) */
    rg_audit_entry_t e[RG_AUDIT_N];
} rg_audit_t;

/* ---- reflexgate_d <-> workers: raw QNX message passing ------------------ */
typedef struct {
    uint16_t       type;          /* RG_MSG_WORK / RG_MSG_PING                 */
    uint16_t       subtype;
    uint32_t       budget_us;     /* informational: time the worker is allowed */
    uint32_t       seq;
    uint32_t       reserved;
    rg_fault_t     fault;         /* demo fault injection for this request     */
    rg_arm_state_t state;
} rg_worker_msg_t;

typedef struct {
    uint32_t status;              /* 0 = OK                                    */
    uint32_t worker_us;           /* compute time inside the worker            */
    rg_cmd_t cmd;
} rg_worker_reply_t;

/* ---- devctl command codes (QNX only) ------------------------------------ */
#ifdef __QNX__
#include <devctl.h>
#define RG_DCMD_CODE          0x60
#define RG_DEVCTL_SUBMIT      __DIOTF(_DCMD_MISC, RG_DCMD_CODE + 0, rg_devctl_t)
#define RG_DEVCTL_STATS       __DIOF (_DCMD_MISC, RG_DCMD_CODE + 1, rg_stats_t)
#define RG_DEVCTL_AUDIT       __DIOF (_DCMD_MISC, RG_DCMD_CODE + 2, rg_audit_t)
#define RG_DEVCTL_FAULT       __DIOT (_DCMD_MISC, RG_DCMD_CODE + 3, rg_fault_req_t)
#define RG_DEVCTL_ACK         __DION (_DCMD_MISC, RG_DCMD_CODE + 4)  /* ack latch */
#define RG_DEVCTL_RESET_STATS __DION (_DCMD_MISC, RG_DCMD_CODE + 5)
#endif

/* ---- names for logs / UI ------------------------------------------------ */
static inline const char *rg_tier_name(uint32_t t)
{
    switch (t) {
    case RG_TIER_AI:        return "AI_PRIMARY";
    case RG_TIER_PD:        return "PD_BACKUP";
    case RG_TIER_SAFE_STOP: return "SAFE_STOP";
    default:                return "-";
    }
}

static inline const char *rg_failover_name(uint32_t f)
{
    static const char *n[] = { "none", "ai_timeout", "ai_dead", "ai_error", "ai_envelope",
                               "ai_quarantine", "ai_probation", "pd_timeout", "pd_dead",
                               "pd_error", "pd_envelope", "no_budget", "interlock" };
    return f < sizeof n / sizeof n[0] ? n[f] : "?";
}

static inline const char *rg_safety_name(uint32_t s)
{
    switch (s) {
    case RG_SF_NONE:            return "none";
    case RG_SF_ESTOP:           return "ESTOP";
    case RG_SF_PROX_STOP:       return "PROX_STOP";
    case RG_SF_TORQUE_LIMIT:    return "TORQUE_LIMIT";
    case RG_SF_SENSOR_INVALID:  return "SENSOR_INVALID";
    case RG_SF_LATCHED:         return "LATCHED";
    case RG_SF_BOTH_TIERS_FAIL: return "BOTH_TIERS_FAIL";
    case RG_SF_NO_BUDGET:       return "NO_BUDGET";
    case RG_SF_BAD_REQUEST:     return "BAD_REQUEST";
    default:                    return "?";
    }
}

static inline const char *rg_fault_name(uint32_t m)
{
    static const char *n[] = { "none", "jitter", "hang", "crash", "nan", "diverge" };
    return m < sizeof n / sizeof n[0] ? n[m] : "?";
}

static inline const char *rg_ai_state_name(uint32_t s)
{
    switch (s) {
    case RG_AI_ACTIVE:     return "ACTIVE";
    case RG_AI_QUARANTINE: return "QUARANTINE";
    case RG_AI_PROBATION:  return "PROBATION";
    default:               return "?";
    }
}

#endif /* RG_PROTOCOL_H */
