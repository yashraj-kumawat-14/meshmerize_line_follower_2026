#ifndef NAVIGATOR_H
#define NAVIGATOR_H
#include "config.h"
#include "sensors.h"
#include "control.h"
#include "maze.h"

typedef enum { NS_LEAVE_START, NS_FOLLOW, NS_CLASSIFY, NS_ADVANCE, NS_BRAKE,
               NS_PIVOT, NS_SETTLE, NS_RECOVER, NS_DONE, NS_FAULT } nav_state_t;

typedef enum { F_NONE, F_LINE_LOST, F_TURN_TIMEOUT, F_MISMATCH, F_MISSED_NODE,
               F_EARLY_FINISH, F_GRAPH_FULL, F_MAP_CONFLICT, F_NO_FINISH,
               F_BAD_ROUTE, F_START_BOX, F_TOO_LONG, F_TIMEOUT, F_USER_STOP,
               F_LOW_BATTERY, F_SENSOR, F_COUNT } fault_t;

typedef struct {
    /* fixed for one run */
    bool dry;
    profile_t prof;
    robot_params_t rp;
    maze_t *maze;
    route_t *route;
    uint16_t enabled, z_left, z_right, z_ahead;
    int finish_need;
    float classify_mm;
    /* live */
    nav_state_t state;
    fault_t fault;
    pid_ctl_t pid;
    float speed, cmd_l, cmd_r;
    bool brake;
    float vl, vr;                 /* modelled wheel speeds, mm/s */
    float seg;                    /* arc apex distance from last node/corner */
    float leg;                    /* corridor length before the last corner */
    float px, py;
    int heading, node, port, step;
    float fin_mm, lost_mm, steady_pos, trig_seg, straight_mm, stable_mm, left_mm;
    uint16_t seen;                /* union of sensors during classification */
    // float adv_target;
    float adv_target, adv_full;
    float pivot_extra;
    float clear_mm, judge_mm, ahead_mm;
    bool  cls_passed;
    float rec_ms;
    uint8_t rec_phase;
    bool rec_dead_ok;
    bool adv_follow, finish_found, leave_box;
    int turn_rel;
    float t_ms, run_s;
    int good;
} nav_t;

void nav_init(nav_t *n, bool dry, const profile_t *p, const robot_params_t *rp,
              maze_t *maze, route_t *route, uint16_t enabled);
void nav_step(nav_t *n, const frame_t *f, sensor_state_t *s, float dt);
void nav_abort(nav_t *n, fault_t why);
const char *nav_fault_text(fault_t f);
#endif
