#include <math.h>
#include <string.h>
#include "navigator.h"

#define OFF_SIDE_MM     45.0f   /* line lost further out than this slid off the side */
// #define ALIGN_MM        16.0f
#define SETTLE_MM       25.0f
#define MAX_CORRIDOR_MM 5000.0f
#define BRAKE_MS        25.0f
#define SPINUP_MS       20.0f
#define STRAIGHT_MM     46.0f   /* after a junction, any line this central is "straight" */
#define SPEED_BOOST_PWM 18.0f

#define ALIGN_MM          12.0f
#define SIDE_CLEAR_MM     6.0f
#define STRAIGHT_JUDGE_MM 10.0f
#define DEAD_CENTRE_MM    40.0f
#define DEAD_ADV_MM       10.0f
#define DEAD_AXLE_LEFT_MM 40.0f

static const int DX[4] = { 0, 1, 0, -1 }, DY[4] = { 1, 0, -1, 0 };

const char *nav_fault_text(fault_t f) {
    static const char *t[F_COUNT] = { "NONE", "LINE LOST", "TURN TIMEOUT",
        "ROUTE MISMATCH", "MISSED NODE", "EARLY FINISH", "GRAPH FULL", "MAP CONFLICT",
        "NO FINISH FOUND", "BAD ROUTE", "STUCK IN START", "PATH TOO LONG",
        "RUN TIMEOUT", "STOPPED BY USER", "LOW BATTERY", "SENSOR FAULT" };
    return ((unsigned)f < F_COUNT) ? t[f] : "UNKNOWN";
}

static void go(nav_t *n, nav_state_t s) { n->state = s; n->t_ms = 0; n->good = 0; }

static void stop_cmd(nav_t *n, bool brake) { n->cmd_l = n->cmd_r = 0; n->brake = brake; }

void nav_abort(nav_t *n, fault_t why) { n->fault = why; stop_cmd(n, true); go(n, NS_FAULT); }

static void drive(nav_t *n, float l, float r) {
    l *= n->rp.left_trim / 100.0f; r *= n->rp.right_trim / 100.0f;
    n->cmd_l = l > PWM_MAX ? PWM_MAX : (l < -PWM_MAX ? -PWM_MAX : l);
    n->cmd_r = r > PWM_MAX ? PWM_MAX : (r < -PWM_MAX ? -PWM_MAX : r);
    n->brake = false;
}

static int pick_lsrb_rel(uint8_t exits_rel) {
    if (exits_rel & (1u << REL_L)) return REL_L;
    if (exits_rel & (1u << REL_S)) return REL_S;
    if (exits_rel & (1u << REL_R)) return REL_R;
    return REL_B;
}

/* PID steering with error/curvature based speed reduction and slew limiting. */
static void follow(nav_t *n, float pos, bool steer, float target, float dt) {
    float boosted = target + SPEED_BOOST_PWM;
    if (boosted > PWM_MAX) boosted = PWM_MAX;
    float ratio = steer ? fabsf(pos) / 35.0f : 0;
    if (ratio > 1) ratio = 1;
    float floor_pwm = n->prof.min_pwm < boosted ? n->prof.min_pwm : boosted;
    n->speed = slew(n->speed, boosted - (boosted - floor_pwm) * ratio,
                    n->prof.accel * 1.4f, n->prof.decel * 1.4f, dt);
    float corr = 0;
    if (steer) corr = pid_step(&n->pid, &n->prof, pos, dt);
    else pid_reset(&n->pid);
    float l = n->speed + corr, r = n->speed - corr;
    if (l < -MAX_REVERSE_PWM) l = -MAX_REVERSE_PWM;
    if (r < -MAX_REVERSE_PWM) r = -MAX_REVERSE_PWM;
    drive(n, l, r);
}

void nav_init(nav_t *n, bool dry, const profile_t *p, const robot_params_t *rp,
              maze_t *maze, route_t *route, uint16_t enabled) {
    memset(n, 0, sizeof(*n));
    n->dry = dry; n->prof = *p; n->rp = *rp; n->maze = maze; n->route = route;
    n->enabled = enabled;
    n->speed = n->prof.min_pwm;
    n->z_left   = sensors_zone(-1000, -NAV.branch_zone_mm, enabled);
    n->z_right  = sensors_zone(NAV.branch_zone_mm, 1000, enabled);
    n->z_ahead  = sensors_zone(-STRAIGHT_MM, STRAIGHT_MM, enabled);
    n->finish_need = (int)ceilf(NAV.finish_fraction * (float)bits16(enabled));
    float sag = 0;
    for (int i = 0; i < SENSOR_COUNT; i++)
        if ((enabled & (1u << i)) && -SENSOR_Y_MM[i] > sag) sag = -SENSOR_Y_MM[i];
    n->classify_mm = sag + NAV.line_width_mm + 10;
    n->speed = p->min_pwm + SPEED_BOOST_PWM;
    if (dry) { maze_reset(maze); memset(route, 0, sizeof(*route)); }
    else if (!maze_check_route(maze, route)) { nav_abort(n, F_BAD_ROUTE); return; }
    go(n, NS_LEAVE_START);
}

static float wheel_model(const nav_t *n, float pwm) {
    float a = fabsf(pwm) - n->rp.deadband_pwm;
    if (a <= 0) return 0;
    return (pwm > 0 ? a : -a) * n->rp.mm_s_per_pwm;
}

static void odometry(nav_t *n, float dt) {
    float k = dt / ((n->brake ? 0.015f : 0.040f) + dt);
    n->vl += k * ((n->brake ? 0 : wheel_model(n, n->cmd_l)) - n->vl);
    n->vr += k * ((n->brake ? 0 : wheel_model(n, n->cmd_r)) - n->vr);
    if (n->state != NS_PIVOT && n->state != NS_RECOVER) n->seg += 0.5f * (n->vl + n->vr) * dt;
}

static float expected_mm(const nav_t *n) {
    return n->step < n->route->n ? n->route->step[n->step].dist : n->route->final_mm;
}

static void finish_dry(nav_t *n) {
    stop_cmd(n, true);
    if (maze_build_route(n->maze, n->route)) go(n, NS_DONE);
    else nav_abort(n, F_BAD_ROUTE);
}

/* Carry out a decision. c = distance from the last reference to this decision
- point, measured by the arc apex. */
// static void execute(nav_t *n, int rel, float c, bool line_ahead) {
//     n->fin_mm = n->lost_mm = 0;
//     if (rel == REL_S) { n->seg -= c; n->steady_pos = 0; go(n, NS_FOLLOW); return; }
//     n->turn_rel = rel;
//     n->adv_target = c + n->rp.sensor_to_axle_mm;   /* put the AXLE on the node */
//     n->adv_follow = line_ahead;
//     go(n, NS_ADVANCE);
// }


static void execute(nav_t *n, int rel, float c, bool line_ahead, bool quick) {
    n->fin_mm = n->lost_mm = 0;
    if (rel == REL_S) { n->seg -= c; n->steady_pos = 0; go(n, NS_FOLLOW); return; }
    n->turn_rel = rel;
    n->adv_full = c + n->rp.sensor_to_axle_mm;
    n->adv_target = n->adv_full;
    if (quick) {   /* dead end: axle poora node tak nahi, par agla node arc se door rahe */
        float t = n->adv_full - DEAD_AXLE_LEFT_MM;
        n->adv_target = t > n->seg + DEAD_ADV_MM ? t : n->seg + DEAD_ADV_MM;
        if (n->adv_target > n->adv_full) n->adv_target = n->adv_full;
    }
    n->adv_follow = line_ahead;
    go(n, NS_ADVANCE);
}

static void move_reference(nav_t *n, float c) {
    n->px += DX[n->heading] * c;
    n->py += DY[n->heading] * c;
    n->leg += c;
}

/* A junction, dead end or finish box has been confirmed. */
static void node_event(nav_t *n, uint8_t exits_rel, float c, int type) {
    float total = n->leg + c;
    move_reference(n, c);
    int rel = pick_lsrb_rel(exits_rel);

    if (n->dry) {
        float x = n->px, y = n->py, g = n->rp.grid_mm;
        if (g > 1) { x = roundf(x / g) * g; y = roundf(y / g) * g; }
        int id = 0;
        maze_err_t e = maze_arrive(n->maze, n->node, n->port, n->heading,
                                   (int)lroundf(x), (int)lroundf(y),
                                   maze_rel_to_abs(exits_rel, n->heading), type,
                                   (int)lroundf(total), NAV.node_match_mm, &id);
        if (e == MAZE_FULL) { nav_abort(n, F_GRAPH_FULL); return; }
        if (e != MAZE_OK) {
            n->leg = 0;
            n->port = (n->heading + rel) & 3;
            n->leave_box = false;
            execute(n, rel, c, (exits_rel & (1u << REL_S)) != 0);
            return;
        }
        n->node = id;
        n->px = n->maze->node[id].x; n->py = n->maze->node[id].y;   /* drift reset */
        n->leg = 0;
        if (n->maze->finish != NONE) n->finish_found = true;
        if (n->finish_found && n->rp.full_map < 0.5f) { finish_dry(n); return; }
        int port = maze_explore_next(n->maze, id, n->heading);
        if (port < 0) {
            if (n->finish_found) { finish_dry(n); return; }
            rel = REL_B;
            n->port = (n->heading + REL_B) & 3;
        } else {
            int cand_rel = (port - n->heading) & 3;
            if (exits_rel & (1u << rel)) {
                n->port = (n->heading + rel) & 3;
            } else {
                rel = cand_rel;
                n->port = port;
            }
        }
    } else {
        float exp = expected_mm(n);
        bool early = total < 0.6f * exp - 80;
        if (type == NODE_FINISH) {
            if (n->step != n->route->n || early) { nav_abort(n, F_EARLY_FINISH); return; }
            stop_cmd(n, true); go(n, NS_DONE); return;
        }
        if (type == NODE_DEAD) { rel = REL_B; n->leg = 0; }
        else if (n->step >= n->route->n || early || n->route->step[n->step].exits != exits_rel) {
            nav_abort(n, F_MISMATCH); return;
        } else {
            rel = n->route->step[n->step++].turn;
            n->leg = 0;
        }
    }
    n->leave_box = (type == NODE_FINISH);   /* U-turn inside the finish box */
    execute(n, rel, c, (exits_rel & (1u << REL_S)) != 0);
}

/* Count distance with "nearly everything white". */
static bool finish_confirmed(nav_t *n, const frame_t *f, float ds) {
    /* A short dropout (glare, dirt on the box) takes distance back instead of
- starting again from zero. */
    if (f->count >= n->finish_need) n->fin_mm += ds > 0 ? ds : 0;
    else if (ds > 0) n->fin_mm = n->fin_mm > 2 * ds ? n->fin_mm - 2 * ds : 0;
    return n->fin_mm >= NAV.finish_confirm_mm;
}

static void classify_done(nav_t *n, const frame_t *f) {
    int need_l = bits16(n->z_left),  need_r = bits16(n->z_right);
    if (need_l > NAV.branch_min_hits) need_l = NAV.branch_min_hits;
    if (need_r > NAV.branch_min_hits) need_r = NAV.branch_min_hits;
    bool L = bits16(n->seen & n->z_left)  >= need_l;
    bool R = bits16(n->seen & n->z_right) >= need_r;
    bool S = n->straight_mm >= 5 && (f->mask & n->z_ahead);
    float c = n->trig_seg + n->rp.turn_offset_mm;
    bool S = n->cls_passed ? n->straight_mm >= 5 : (n->ahead_mm >= 5 && (f->mask & n->z_ahead));

    if (!L && !R) { n->lost_mm = 0; go(n, NS_FOLLOW); return; }   /* false alarm */
    if (!S && (L != R)) {                 /* forced 90-degree corner: not a node */
        move_reference(n, c);
        execute(n, L ? REL_L : REL_R, c, false);
        return;
    }
    uint8_t exits = 1u << REL_B;
    if (L) exits |= 1u << REL_L;
    if (S) exits |= 1u << REL_S;
    if (R) exits |= 1u << REL_R;
    node_event(n, exits, c, NODE_JUNCTION);
}

static void pivot(nav_t *n, bool right, float pwm) {
    float boosted = pwm + 12.0f;
    if (boosted > PWM_MAX) boosted = PWM_MAX;
    drive(n, right ? boosted : -boosted, right ? -boosted : boosted);
}

/* Time to pivot a given angle from standstill (turn90_ms is measured that way). */
static float turn_time(const nav_t *n, float deg) {
    float scaled_deg = deg > 120.0f ? deg * 0.72f : deg;
    return SPINUP_MS + scaled_deg / 90.0f * (n->prof.turn90_ms - SPINUP_MS);
}
static void start_recover(nav_t *n, sensor_state_t *s, bool from_follow) {
    sensors_reset_track(s);
    go(n, NS_RECOVER);
    n->rec_phase = 0; n->rec_ms = 0; n->rec_dead_ok = from_follow;
}
void nav_step(nav_t *n, const frame_t *f, sensor_state_t *s, float dt) {
    if (n->state == NS_DONE || n->state == NS_FAULT) { stop_cmd(n, true); return; }
    float before = n->seg;
    odometry(n, dt);
    float ds = n->seg - before;
    n->t_ms += dt * 1000.0f;
    n->run_s += dt;
    if (n->run_s > RUN_TIMEOUT_S) { nav_abort(n, F_TIMEOUT); return; }
    if (n->leg + n->seg > MAX_CORRIDOR_MM) { nav_abort(n, F_TOO_LONG); return; }
    if (f->has_line && (n->state == NS_FOLLOW || n->state == NS_SETTLE) &&
        fabsf(f->pos - n->steady_pos) < 45)
        n->steady_pos += (f->pos - n->steady_pos) * (dt / (0.02f + dt));

    switch (n->state) {
    case NS_LEAVE_START: {
        /* Leave only when the trailing outer sensors are off the start box.
- Steer on a narrow, central blob only, so box edges cannot yank us. */
        if (n->t_ms < 20) { stop_cmd(n, true); break; }
        bool side = (f->mask & (n->z_left | n->z_right)) != 0;
        if (side) n->left_mm = 0; else n->left_mm += ds > 0 ? ds : 0;
        follow(n, f->pos, f->has_line && fabsf(f->pos) < 25 && f->span < NAV.wide_mm,
               n->prof.node_pwm, dt);
        sensors_reset_track(s);
        if (n->left_mm >= 25) go(n, NS_FOLLOW);
        else if (n->seg > 450) nav_abort(n, F_START_BOX);
        break;
    }
    case NS_FOLLOW: {
        bool armed = n->seg >= NAV.rearm_mm;
        if (armed && finish_confirmed(n, f, ds)) { node_event(n, 1u << REL_B, n->seg, NODE_FINISH); break; }
        bool side = (f->mask & (n->z_left | n->z_right)) != 0;
        bool wide = f->has_line && f->span >= NAV.wide_mm;
        /* A side sensor counts only if it is not just our own line drifting. */
        bool centred = f->has_line ? fabsf(f->pos) < 20 : fabsf(n->steady_pos) < 20;
        if (armed && ((side && centred) || wide)) {
            n->trig_seg = n->seg; n->seen = f->mask; n->straight_mm = 0; n->lost_mm = 0;
            n->clear_mm = n->judge_mm = n->ahead_mm = 0;
            go(n, NS_CLASSIFY);
            break;
        }

        
        float target = n->prof.base_pwm;
        if (!n->dry) {
            float exp = expected_mm(n), gone = n->leg + n->seg;
            target = (exp - gone > NAV.brake_before_node_mm) ? n->prof.sprint_pwm : n->prof.node_pwm;
            if (gone > 1.5f * exp + 250) { nav_abort(n, F_MISSED_NODE); break; }
        }
        if (f->has_line) {
            n->lost_mm = 0;
            /* A blob wider than the tape is a branch starting: do not chase it. */
            follow(n, f->pos, f->span <= NAV.line_width_mm, target, dt);
        } else {
            n->lost_mm += ds > 0 ? ds : 0;
            follow(n, 0, false, n->prof.node_pwm, dt);
            if (n->lost_mm >= NAV.deadend_confirm_mm) {
                node_event(n, 1u << REL_B, n->seg - n->lost_mm, NODE_DEAD);
            }
        }
        break;
    }
    case NS_CLASSIFY: {
        /* Steer only on a narrow central blob: branches must not pull us. */
        bool own = f->has_line && fabsf(f->pos) < 22 && f->span < 30;
        follow(n, f->pos, own, n->prof.node_pwm, dt);
        n->seen |= f->mask;
        
        float run = n->seg - n->trig_seg;
        if (f->mask & (n->z_left | n->z_right)) n->clear_mm = 0;
        else if (ds > 0) n->clear_mm += ds;
        bool passed = n->clear_mm >= SIDE_CLEAR_MM &&
                      ((n->seen & (n->z_left | n->z_right)) != 0 || run >= 0.75f * n->classify_mm);
        if (passed) {
            n->judge_mm += ds > 0 ? ds : 0;
            if ((f->mask & n->z_ahead) && f->count <= 5) n->straight_mm += ds > 0 ? ds : 0;
            else n->straight_mm = n->straight_mm > ds ? n->straight_mm - (ds > 0 ? ds : 0) : 0;
        } else n->judge_mm = n->straight_mm = 0;
        if (run > n->classify_mm - 15 && (f->mask & n->z_ahead) && f->count <= 5) n->ahead_mm += ds > 0 ? ds : 0;
        else n->ahead_mm = 0;
        n->cls_passed = passed;
        if (finish_confirmed(n, f, ds)) { node_event(n, 1u << REL_B, n->seg, NODE_FINISH); break; }
        bool done = (passed && n->judge_mm >= STRAIGHT_JUDGE_MM) || run >= 1.7f * n->classify_mm;
        if (done && n->fin_mm <= 0) classify_done(n, f);
        break;
        
    }

    case NS_ADVANCE:
        follow(n, f->pos, n->adv_follow && f->has_line && fabsf(f->pos) < 25 &&
                          f->span < NAV.wide_mm, n->prof.node_pwm, dt);
        if (n->seg >= n->adv_target) { stop_cmd(n, true); go(n, NS_BRAKE); }
        else if (n->t_ms > 12000) nav_abort(n, F_TIMEOUT);
        break;

    case NS_BRAKE:
        stop_cmd(n, true);
        if (n->t_ms >= BRAKE_MS) { sensors_reset_track(s); go(n, NS_PIVOT); }
        break;

    case NS_PIVOT: {
        float angle = n->turn_rel == REL_B ? 180.0f : 90.0f;
        bool right = n->turn_rel != REL_L;
        pivot(n, right, n->t_ms < turn_time(n, angle - 40) ? n->prof.turn_fast_pwm
                                                          : n->prof.turn_slow_pwm);
        sensors_reset_track(s);          /* lines sweep across during a pivot */
        /* Time only rejects early lines; the SENSORS end the turn. */
        bool on_line = f->has_line && fabsf(f->pos) <= ALIGN_MM && f->span < NAV.wide_mm;
        bool on_box = f->count >= n->finish_need;  /* finish box right after a turn */
        if (n->t_ms >= turn_time(n, angle - 30) && (on_line || on_box)) n->good++;
        else n->good = 0;
        if (n->good >= 2) {
            n->heading = (n->heading + n->turn_rel) & 3;
            n->seg = n->rp.sensor_to_axle_mm;
            n->vl = n->vr = 0; n->stable_mm = n->lost_mm = 0;
            n->steady_pos = f->pos; n->speed = n->prof.min_pwm + SPEED_BOOST_PWM;
            stop_cmd(n, true); pid_reset(&n->pid);
            if (n->leave_box) { n->leave_box = false; n->left_mm = 0; go(n, NS_LEAVE_START); }
            else go(n, NS_SETTLE);
        } else if (n->t_ms > 5.0f * turn_time(n, angle) + 1500) nav_abort(n, F_TURN_TIMEOUT);
        break;
    }
    case NS_SETTLE:
        if (n->t_ms < 20) { stop_cmd(n, true); break; }
        follow(n, f->pos, f->has_line, n->prof.node_pwm, dt);
        if (f->has_line) {
            n->lost_mm = 0;
            if (fabsf(f->pos) < 16) n->stable_mm += ds > 0 ? ds : 0; else n->stable_mm = 0;
        } else n->lost_mm += ds > 0 ? ds : 0;
        if (n->stable_mm >= SETTLE_MM || (f->mask & (n->z_left | n->z_right))) go(n, NS_FOLLOW);
        else if (n->lost_mm > NAV.deadend_confirm_mm && fabsf(f->pos) < OFF_SIDE_MM)
            go(n, NS_FOLLOW);        /* short dead end right after a turn */
        else if (n->lost_mm > 60 || n->t_ms > 1500) { sensors_reset_track(s); go(n, NS_RECOVER); }
        break;

    case NS_RECOVER:
        sensors_reset_track(s);
        pivot(n, n->steady_pos > 0, n->prof.turn_slow_pwm);
        if (f->has_line && fabsf(f->pos) < 16) n->good++; else n->good = 0;
        if (n->good >= 2) {
            n->steady_pos = f->pos; n->vl = n->vr = 0; n->stable_mm = n->lost_mm = 0;
            go(n, NS_SETTLE);
        } else if (n->t_ms > 4.0f * n->prof.turn90_ms + 800) nav_abort(n, F_LINE_LOST);
        break;

    default: break;
    }
}