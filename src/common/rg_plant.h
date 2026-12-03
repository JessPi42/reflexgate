/*
 * rg_plant.h - simulated 2-DOF arm + operating-room scene for the demo,
 * benchmark and tests: joint drives with actuator lag, measured torque,
 * gripper, a suturing-pattern target trajectory, a human hand that can
 * reach into the workspace, a collision event and an E-stop circuit.
 * Client-side only: on a real cell this is replaced by the drive / sensor I/O.
 */
#ifndef RG_PLANT_H
#define RG_PLANT_H
#include <stdint.h>
#include "rg_protocol.h"

#define RG_TRAIL_N 48

typedef struct {
    float    t;                 /* sim time, s                               */
    float    q[2], dq[2], ddq[2], tau[2];
    float    grip_n;            /* measured gripper force                    */
    float    target[2];
    float    grip_req_n;
    float    hand[2];           /* human hand position                       */
    float    hand_phase;        /* 0 = outside the cell, 1 = fully reached in */
    int      hand_in;           /* 1 = hand moving in                        */
    float    collision_s;       /* remaining time of an injected collision   */
    int      estop;             /* E-stop circuit open                       */
    float    cmd[3];            /* last command applied to the drives        */
    float    trail[RG_TRAIL_N][2];
    uint32_t trail_head;
    float    trail_acc;
} rg_plant_t;

void  rg_plant_init(rg_plant_t *p);
/* Fill a sensor frame for the router. */
void  rg_plant_sense(const rg_plant_t *p, float dt, rg_arm_state_t *s);
/* Apply a command for dt seconds and advance the scene. */
void  rg_plant_step(rg_plant_t *p, const rg_cmd_t *cmd, float dt);
float rg_plant_obstacle(const rg_plant_t *p);
void  rg_plant_ee(const rg_plant_t *p, float *x, float *y);
float rg_plant_tracking_err(const rg_plant_t *p);

#endif
