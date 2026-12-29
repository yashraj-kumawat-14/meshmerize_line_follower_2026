/* Menus, calibration, monitors and the fixed-period run loop. */
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hal.h"
#include "oled.h"
#include "navigator.h"
#include "storage.h"
#include "ui.h"

static persist_t P;                       /* everything that is saved        */
static maze_t    work_maze;               /* dry run in progress / last seen */
static route_t   work_route;
static nav_t     nav;
static bool      have_work, unsaved;

/* ---------------------------------------------------------------- helpers */
static uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

static key_evt_t wait_key(void) {
    for (;;) { key_evt_t k = keys_poll(); if (k != KEY_NONE) return k; sleep_ms(5); }
}

static void message(const char *title, const char *a, const char *b, const char *c) {
    oled_clear();
    oled_printf(0, "%s", title); oled_printf(2, "%s", a);
    oled_printf(3, "%s", b); oled_printf(4, "%s", c);
    oled_printf(6, "SELECT = OK");
    oled_show();
    while (wait_key() != KEY_SELECT) { }
}

static bool save(void) {
    motors_stop();
    store_t r = storage_save(&P);
    if (r == STORE_OK) { unsaved = false; return true; }
    leds_set(true, false);
    message("SAVE FAILED", r == STORE_NO_ROOM ? "FIRMWARE TOO BIG" :
            r == STORE_FLASH_ERR ? "FLASH BUSY/ERROR" : "VERIFY ERROR", "", "");
    return false;
}

static uint16_t active_mask(void) { return sensors_compiled_mask() & P.runtime_mask; }

/* ------------------------------------------------------------- parameters */
typedef struct { const char *name; uint16_t off; float lo, hi, step; } param_t;
#define PR(n, f, lo, hi, st) { n, (uint16_t)offsetof(persist_t, f), lo, hi, st }

static const param_t pid_params[] = {
    PR("DRY KP", dry.kp, 0.1f, 6, 0.1f),    PR("DRY KI", dry.ki, 0, 3, 0.05f),
    PR("DRY KD", dry.kd, 0, 0.5f, 0.01f),   PR("RUN KP", actual.kp, 0.1f, 6, 0.1f),
    PR("RUN KI", actual.ki, 0, 3, 0.05f),   PR("RUN KD", actual.kd, 0, 0.5f, 0.01f),
};
static const param_t dry_params[] = {
    PR("BASE", dry.base_pwm, 15, 200, 5),   PR("MIN", dry.min_pwm, 30, 150, 5),
    PR("NODE", dry.node_pwm, 30, 150, 5),   PR("ACCEL", dry.accel, 50, 2000, 50),
    PR("DECEL", dry.decel, 100, 4000, 100),
};
static const param_t run_params[] = {
    PR("SPRINT", actual.sprint_pwm, 40, 255, 5),
    PR("MIN", actual.min_pwm, 30, 200, 5),    PR("NODE", actual.node_pwm, 30, 180, 5),
    PR("ACCEL", actual.accel, 50, 3000, 50),  PR("DECEL", actual.decel, 100, 4000, 100),
};
static const param_t turn_params[] = {
    PR("DRY FAST", dry.turn_fast_pwm, 35, 180, 5),    PR("DRY SLOW", dry.turn_slow_pwm, 30, 120, 2),
    PR("DRY T90MS", dry.turn90_ms, 80, 1500, 10),     PR("RUN FAST", actual.turn_fast_pwm, 35, 220, 5),
    PR("RUN SLOW", actual.turn_slow_pwm, 30, 140, 2), PR("RUN T90MS", actual.turn90_ms, 80, 1500, 10),
    PR("TURN OFFSET", rp.turn_offset_mm, -60, 60, 2),
};
static const param_t robot_params[] = {
    PR("AXLE MM", rp.sensor_to_axle_mm, 50, 250, 5),  PR("MM/S/PWM", rp.mm_s_per_pwm, 1, 30, 0.25f),
    PR("DEADBAND", rp.deadband_pwm, 0, 80, 1),        PR("L TRIM %", rp.left_trim, 70, 115, 1),
    PR("R TRIM %", rp.right_trim, 70, 115, 1),        PR("GRID MM", rp.grid_mm, 0, 600, 10),
    PR("FULL MAP", rp.full_map, 0, 1, 1),
};
#define COUNT(a) ((int)(sizeof(a) / sizeof(a[0])))

static float *param_ptr(const param_t *p) { return (float *)((uint8_t *)&P + p->off); }

static void clamp_table(const param_t *t, int n) {
    for (int i = 0; i < n; i++) {
        float *v = param_ptr(&t[i]);
        if (!isfinite(*v) || *v < t[i].lo) *v = t[i].lo;
        if (*v > t[i].hi) *v = t[i].hi;
    }
}

static void edit_params(const char *title, const param_t *t, int n) {
    int sel = 0; bool editing = false;
    for (;;) {
        oled_clear();
        oled_printf(0, "%s %s", title, editing ? "EDIT" : "");
        for (int r = 0, i = sel / 6 * 6; r < 6 && i < n; r++, i++)
            oled_printf(r + 1, "%c%-11s %.2f", i == sel ? (editing ? '*' : '>') : ' ',
                        t[i].name, (double)*param_ptr(&t[i]));
        oled_show();
        key_evt_t k = wait_key();
        if (k == KEY_BACK) { if (editing) editing = false; else return; }
        else if (k == KEY_SELECT) editing = !editing;
        else if (!editing) sel = (sel + (k == KEY_UP ? n - 1 : 1)) % n;
        else {
            *param_ptr(&t[sel]) += (k == KEY_UP ? t[sel].step : -t[sel].step);
            clamp_table(t, n);
            unsaved = true;
        }
    }
}

/* ------------------------------------------------------- load / defaults */
static void factory_defaults(void) {
    memset(&P, 0, sizeof P);
    P.dry = DEFAULT_DRY; P.actual = DEFAULT_ACTUAL; P.rp = DEFAULT_ROBOT;
    P.runtime_mask = 0x3FFF;
    maze_reset(&P.maze);
}

/* A turn value edited in the code wins over the one saved in flash. */
static void apply_code_turn_values(void) {
    const float code[5] = { DEFAULT_DRY.turn_fast_pwm, DEFAULT_DRY.turn90_ms,
                            DEFAULT_ACTUAL.turn_fast_pwm, DEFAULT_ACTUAL.turn90_ms,
                            DEFAULT_ROBOT.turn_offset_mm };
    float *live[5] = { &P.dry.turn_fast_pwm, &P.dry.turn90_ms,
                       &P.actual.turn_fast_pwm, &P.actual.turn90_ms, &P.rp.turn_offset_mm };
    for (int i = 0; i < 5; i++)
        if (P.code_turn[i] != code[i]) { *live[i] = code[i]; P.code_turn[i] = code[i]; }
}

static void load(void) {
    factory_defaults();
    if (!storage_load(&P)) { factory_defaults(); apply_code_turn_values(); return; }
    clamp_table(pid_params, COUNT(pid_params));
    clamp_table(dry_params, COUNT(dry_params));
    clamp_table(run_params, COUNT(run_params));
    clamp_table(turn_params, COUNT(turn_params));
    clamp_table(robot_params, COUNT(robot_params));
    apply_code_turn_values();
    if (!maze_is_sane(&P.maze) || !maze_check_route(&P.maze, &P.route)) {
        maze_reset(&P.maze);
        memset(&P.route, 0, sizeof P.route);
    }
}

/* ------------------------------------------------------------ calibration */
static void calibrate(void) {
    motors_stop();
    oled_clear();
    oled_printf(0, "CALIBRATION");
    oled_printf(2, "SELECT = BY HAND");
    oled_printf(3, "UP     = AUTO ROCK");
    oled_printf(4, "(PUT ARRAY ON LINE)");
    oled_printf(6, "HOLD SELECT = BACK");
    oled_show();
    key_evt_t k;
    do k = wait_key(); while (k == KEY_DOWN);
    if (k == KEY_BACK) return;
    bool spin = (k == KEY_UP);

    cal_t c;
    for (int i = 0; i < SENSOR_COUNT; i++) { c.white[i] = 4095; c.black[i] = 0; }
    oled_clear();
    oled_printf(0, "CALIBRATING...");
    oled_printf(2, spin ? "KEEP CLEAR" : "SWEEP EVERY SENSOR");
    oled_printf(3, spin ? "" : "OVER LINE + FLOOR");
    oled_show();
    sleep_ms(600);

    float t90 = P.dry.turn90_ms;                /* rock about +/-25 deg */
    uint32_t dur = spin ? (uint32_t)(t90 * 3.6f) : 8000, start = now_ms();
    while (now_ms() - start < dur) {
        uint16_t raw[SENSOR_COUNT];
        sensors_read(raw);
        for (int i = 0; i < SENSOR_COUNT; i++) {
            if (raw[i] < c.white[i]) c.white[i] = raw[i];
            if (raw[i] > c.black[i]) c.black[i] = raw[i];
        }
        if (spin) {
            float x = (float)(now_ms() - start) / (float)dur;
            float s = P.dry.turn_slow_pwm;
            bool right = x < 0.17f || (x >= 0.5f && x < 0.83f);
            motors_set(right ? s : -s, right ? -s : s);
        }
        if (keys_poll() == KEY_BACK) { motors_stop(); return; }
        sleep_ms(1);
    }
    motors_stop();

    uint16_t bad = sensors_cal_bad(&c, active_mask());
    if (bad) {
        char list[24] = ""; int n = 0;
        for (int i = 0; i < SENSOR_COUNT && n < 18; i++)
            if (bad & (1u << i)) n += snprintf(list + n, sizeof(list) - n, "%d ", i);
        leds_set(true, false);
        message("CALIBRATION FAILED", "LOW CONTRAST ON:", list, "OLD VALUES KEPT");
        leds_set(false, false);
        return;
    }
    c.valid = 1;
    P.cal = c;
    if (save()) message("CALIBRATION OK", "SAVED", "CHECK MONITOR", "");
}

/* --------------------------------------------------------------- monitors */
static void sensor_monitor(void) {
    sensor_state_t st; sensors_init(&st, active_mask());
    int page = 0;
    uint32_t next_draw = 0;
    for (;;) {
        uint16_t raw[SENSOR_COUNT]; frame_t f;
        sensors_read(raw);
        sensors_process(&st, &P.cal, raw, &f);
        key_evt_t k = keys_poll();
        if (k == KEY_SELECT || k == KEY_BACK) return;
        if (k == KEY_UP || k == KEY_DOWN) page ^= 1;
        if (now_ms() < next_draw) { sleep_ms(1); continue; }
        next_draw = now_ms() + 100;
        oled_clear();
        if (page == 0) {                            /* raw ADC values */
            oled_printf(0, "RAW  (W=WHITE !=BAD)");
            for (int i = 0; i < SENSOR_COUNT; i++) {
                char s[12];
                char flag = (st.suspect & (1u << i)) ? '!' : ((f.mask & (1u << i)) ? 'W' : ' ');
                if (st.enabled & (1u << i)) snprintf(s, sizeof s, "%2d:%4u%c", i, raw[i], flag);
                else snprintf(s, sizeof s, "%2d: OFF", i);
                oled_text(i < 7 ? 0 : 66, 9 + (i % 7) * 8, s);
            }
        } else {                                    /* whiteness bars */
            if (f.has_line) oled_printf(0, "LINE %+.0f MM  N=%d", (double)f.pos, f.count);
            else oled_printf(0, "NO LINE");
            for (int i = 0; i < SENSOR_COUNT; i++) {
                int x = 2 + i * 9;
                if (!(st.enabled & (1u << i))) { oled_line(x, 55, x + 6, 63); continue; }
                int h = (int)(sensors_whiteness(&P.cal, i, raw[i]) * 44.0f);
                oled_box(x, 62 - h, 7, h + 1);
            }
            oled_text(0, 10, "L"); oled_text(120, 10, "R");
        }
        oled_show();
    }
}

static void sensor_toggle(void) {
    int sel = 0;
    for (;;) {
        oled_clear();
        oled_printf(0, "SENSOR ON/OFF");
        for (int r = 0, i = sel / 6 * 6; r < 6 && i < SENSOR_COUNT; r++, i++)
            oled_printf(r + 1, "%cS%-2d X%+4.0f  %s", i == sel ? '>' : ' ', i, (double)SENSOR_X_MM[i],
                        !SENSOR_ENABLED[i] ? "OFF(CODE)" : (P.runtime_mask & (1u << i)) ? "ON" : "OFF");
        oled_show();
        key_evt_t k = wait_key();
        if (k == KEY_BACK) return;
        if (k == KEY_SELECT && SENSOR_ENABLED[sel]) { P.runtime_mask ^= (uint16_t)(1u << sel); unsaved = true; }
        if (k == KEY_UP) sel = (sel + SENSOR_COUNT - 1) % SENSOR_COUNT;
        if (k == KEY_DOWN) sel = (sel + 1) % SENSOR_COUNT;
    }
}

static void battery_monitor(void) {
    for (;;) {
        float v = battery_volts();
        oled_clear();
        oled_printf(0, "BATTERY (3S)");
        oled_printf(2, "PACK: %.2f V", (double)v);
        oled_printf(3, "CELL: %.2f V", (double)(v / 3.0f));
        oled_printf(4, "%s", v < BATTERY_STOP_V ? "TOO LOW TO RUN" : v < BATTERY_WARN_V ? "CHARGE SOON" : "OK");
        oled_printf(6, "SELECT = BACK");
        oled_show();
        for (int i = 0; i < 25; i++) {
            key_evt_t k = keys_poll();
            if (k == KEY_SELECT || k == KEY_BACK) return;
            sleep_ms(10);
        }
    }
}

/* ------------------------------------------------------------- map/route */
static void show_maze(void) {
    const maze_t *m = have_work ? &work_maze : &P.maze;
    int page = 0, pages = 2 + (m->n_nodes + 5) / 6;
    for (;;) {
        oled_clear();
        if (page == 0) {
            int x0 = 0, x1 = 0, y0 = 0, y1 = 0;
            for (int i = 0; i < m->n_nodes; i++) {
                if (m->node[i].x < x0) x0 = m->node[i].x;
                if (m->node[i].x > x1) x1 = m->node[i].x;
                if (m->node[i].y < y0) y0 = m->node[i].y;
                if (m->node[i].y > y1) y1 = m->node[i].y;
            }
            float sx = 120.0f / (float)(x1 - x0 + 1), sy = 56.0f / (float)(y1 - y0 + 1);
            float k = sx < sy ? sx : sy;
#define MX(n) (4 + (int)((m->node[n].x - x0) * k))
#define MY(n) (59 - (int)((m->node[n].y - y0) * k))
            for (int e = 0; e < m->n_edges; e++)
                oled_line(MX(m->edge[e].a), MY(m->edge[e].a), MX(m->edge[e].b), MY(m->edge[e].b));
            for (int i = 0; i < m->n_nodes; i++) {
                int s = (i == m->finish) ? 5 : 3;
                oled_box(MX(i) - s / 2, MY(i) - s / 2, s, s);
            }
            oled_text(MX(0) + 3, MY(0) - 3, "S");
#undef MX
#undef MY
        } else if (page == 1) {
            oled_printf(0, "MAZE SUMMARY");
            oled_printf(2, "NODES:  %d", m->n_nodes);
            oled_printf(3, "PATHS:  %d", m->n_edges);
            oled_printf(4, "UNEXPLORED: %d", maze_unexplored(m));
            oled_printf(5, "FINISH: %s", m->finish == NONE ? "NOT FOUND" : "FOUND");
        } else {
            oled_printf(0, "NODE  X     Y    MM");
            for (int r = 0, i = (page - 2) * 6; r < 6 && i < m->n_nodes; r++, i++)
                oled_printf(r + 1, "%c%-3d %5d %5d",
                            "SJDF"[m->node[i].type & 3], i, m->node[i].x, m->node[i].y);
        }
        oled_show();
        key_evt_t k = wait_key();
        if (k == KEY_SELECT || k == KEY_BACK) return;
        page = (page + (k == KEY_UP ? pages - 1 : 1)) % pages;
    }
}

static void show_route(void) {
    const route_t *r = &P.route;
    if (!r->valid) { message("NO ROUTE", "COMPLETE A", "DRY RUN FIRST", ""); return; }
    int page = 0, pages = r->n / 60 + 1;
    for (;;) {
        oled_clear();
        oled_printf(0, "ROUTE %d TURNS", r->n);
        oled_printf(1, "%lu MM", (unsigned long)r->total_mm);
        for (int i = page * 60, k = 0; k < 60 && i < r->n; i++, k++) {
            char s[2] = { "SRBL"[r->step[i].turn & 3], 0 };
            oled_text((k % 20) * 6, 27 + (k / 20) * 10, s);
        }
        oled_printf(6, "DRY %.0fS RUN %.1fS", (double)P.dry_time_s, (double)P.run_time_s);
        oled_show();
        key_evt_t k = wait_key();
        if (k == KEY_SELECT || k == KEY_BACK) return;
        page = (page + 1) % pages;
    }
}

/* ------------------------------------------------------------------- runs */
static bool preflight(bool dry) {
    uint16_t en = active_mask();
    if (!P.cal.valid || sensors_cal_bad(&P.cal, en)) { message("NOT READY", "CALIBRATE FIRST", "", ""); return false; }
    if (!sensors_layout_ok(en)) { message("NOT READY", "TOO MANY SENSORS", "DISABLED", ""); return false; }
    if (!dry && !maze_check_route(&P.maze, &P.route)) { message("NO VALID ROUTE", "COMPLETE A", "DRY RUN FIRST", ""); return false; }
    if (BATTERY_CHECK && battery_volts() < BATTERY_STOP_V) { message("LOW BATTERY", "CHARGE THE PACK", "", ""); return false; }
    return true;
}

/* Live check of line position; the robot cannot sense its compass heading, so
 * the person must point it into the maze. */
static bool ready_and_countdown(bool dry) {
    sensor_state_t st; sensors_init(&st, active_mask());
    uint32_t next = 0; frame_t f = {0};
    for (;;) {
        uint16_t raw[SENSOR_COUNT];
        sensors_read(raw); sensors_process(&st, &P.cal, raw, &f);
        sensors_reset_track(&st);
        key_evt_t k = keys_poll();
        if (k == KEY_BACK) return false;
        bool ok = f.has_line && (fabsf(f.pos) < 20 || f.count > 9);
        if (k == KEY_SELECT && ok) break;
        if (now_ms() >= next) {
            next = now_ms() + 150;
            oled_clear();
            oled_printf(0, "%s", dry ? "DRY RUN" : "ACTUAL RUN");
            oled_printf(2, "PUT AT MAZE START");
            oled_printf(3, "FACING INTO MAZE");
            oled_printf(4, "%s", ok ? "LINE OK" : "CENTRE ON LINE");
            oled_printf(6, "SELECT=GO HOLD=BACK");
            oled_show();
        }
        sleep_ms(2);
    }
    for (int i = 2; i > 0; i--) {
        oled_clear(); oled_printf(3, "     STARTING %d", i); oled_show();
        for (int t = 0; t < 70; t++) { if (keys_poll() == KEY_BACK) return false; sleep_ms(10); }
    }
    while (key_select_down()) sleep_ms(5);
    return true;
}

static void do_run(bool dry) {
    if (!preflight(dry) || !ready_and_countdown(dry)) return;
    uint16_t en = active_mask();
    sensor_state_t st; sensors_init(&st, en);
    nav_init(&nav, dry, dry ? &P.dry : &P.actual, &P.rp,
             dry ? &work_maze : &P.maze, dry ? &work_route : &P.route, en);
    if (dry) have_work = true;

    oled_clear(); oled_printf(3, "RUNNING  SEL=STOP"); oled_show();   /* no OLED in loop */
    leds_set(false, dry);

    float volts = battery_volts();
    uint32_t low_ms = 0, ticks = 0, overruns = 0, max_us = 0; uint64_t sum_us = 0;
    int stop_count = 0;
    absolute_time_t last = get_absolute_time(), next = last;
    while (nav.state != NS_DONE && nav.state != NS_FAULT) {
        absolute_time_t t0 = get_absolute_time();
        float dt = (float)absolute_time_diff_us(last, t0) * 1e-6f;
        last = t0;
        if (dt > 0.02f) dt = 0.02f;
        if (ticks == 0) dt = CONTROL_PERIOD_US * 1e-6f;

        uint16_t raw[SENSOR_COUNT]; frame_t f;
        sensors_read(raw);
        sensors_process(&st, &P.cal, raw, &f);

        stop_count = key_select_down() ? stop_count + 1 : 0;
        if (stop_count >= 3) nav_abort(&nav, F_USER_STOP);
        if (BATTERY_CHECK && (ticks % 100) == 99) {
            volts += 0.2f * (battery_volts() - volts);
            motors_set_supply(volts);
            low_ms = volts < BATTERY_STOP_V ? low_ms + 100 : 0;
            if (low_ms >= 1500) nav_abort(&nav, F_LOW_BATTERY);
        }
        if (bits16(st.suspect) >= 3) nav_abort(&nav, F_SENSOR);

        if (nav.state != NS_FAULT) nav_step(&nav, &f, &st, dt);
        if (nav.brake || nav.state == NS_FAULT || nav.state == NS_DONE) motors_brake();
        else motors_set(nav.cmd_l, nav.cmd_r);

        uint32_t used = (uint32_t)absolute_time_diff_us(t0, get_absolute_time());
        sum_us += used; ticks++;
        if (used > max_us) max_us = used;
        next = delayed_by_us(next, CONTROL_PERIOD_US);
        if (time_reached(next)) { overruns++; next = get_absolute_time(); }
        else busy_wait_until(next);
    }
    motors_brake(); sleep_ms(150); motors_stop();

    bool ok = nav.state == NS_DONE, saved = false;
    leds_set(!ok, ok);
    if (ok && dry) {
        P.maze = work_maze; P.route = work_route;   /* commit only on success */
        P.dry_time_s = nav.run_s; P.run_time_s = 0;
        saved = save();
    } else if (ok) {
        P.run_time_s = nav.run_s;
        save();
    }
    while (key_select_down()) sleep_ms(5);      /* do not let an e-stop press */
    for (int i = 0; i < 10; i++) { keys_poll(); sleep_ms(5); }  /* close screen */
    int page = 0;
    for (;;) {
        oled_clear();
        if (page == 0) {
            oled_printf(0, "%s", ok ? "RUN COMPLETE" : "RUN STOPPED");
            oled_printf(1, "%s", ok ? (dry ? (saved ? "ROUTE SAVED" : "NOT SAVED") : "FINISH REACHED")
                                    : nav_fault_text(nav.fault));
            oled_printf(3, "TIME %.1f S", (double)nav.run_s);
            if (dry) oled_printf(4, "NODES %d", work_maze.n_nodes);
            else oled_printf(4, "STEP %d/%d", nav.step, P.route.n);
            if (ok) oled_printf(5, "ROUTE %lu MM", (unsigned long)P.route.total_mm);
            if (st.suspect) oled_printf(6, "BAD SENSOR MASK %04X", st.suspect);
        } else {
            oled_printf(0, "CONTROL LOOP");
            oled_printf(2, "AVG %lu US", (unsigned long)(ticks ? sum_us / ticks : 0));
            oled_printf(3, "MAX %lu US", (unsigned long)max_us);
            oled_printf(4, "OVERRUN %lu", (unsigned long)overruns);
            oled_printf(5, "OF %lu TICKS", (unsigned long)ticks);
        }
        oled_show();
        key_evt_t k = wait_key();
        if (k == KEY_SELECT) break;
        if (k != KEY_BACK) page ^= 1;
    }
    leds_set(false, false);
}

/* ------------------------------------------------------------ tuning aids */
static void drive_test(void) {
    float k_old = P.rp.mm_s_per_pwm, pwm = P.dry.base_pwm;
    message("DRIVE TEST", "DRIVES 1.5 S AT DRY", "BASE. CLEAR SPACE.", "");
    sleep_ms(800);
    uint32_t start = now_ms();
    while (now_ms() - start < 1500) {
        motors_set(pwm * P.rp.left_trim / 100, pwm * P.rp.right_trim / 100);
        if (key_select_down()) break;
        sleep_ms(2);
    }
    motors_brake(); sleep_ms(200); motors_stop();
    float model = (pwm - P.rp.deadband_pwm) * k_old * 1.5f, measured = model;
    for (;;) {
        oled_clear();
        oled_printf(0, "MEASURE DISTANCE");
        oled_printf(2, "MODEL    %.0f MM", (double)model);
        oled_printf(3, "MEASURED %.0f MM", (double)measured);
        oled_printf(5, "UP/DN SET  SEL=APPLY");
        oled_printf(6, "HOLD = CANCEL");
        oled_show();
        key_evt_t k = wait_key();
        if (k == KEY_BACK) return;
        if (k == KEY_UP) measured += 10;
        if (k == KEY_DOWN && measured > 20) measured -= 10;
        if (k == KEY_SELECT) break;
    }
    if (model > 1) P.rp.mm_s_per_pwm = k_old * measured / model;
    clamp_table(robot_params, COUNT(robot_params));
    unsaved = true;
}

static void turn_test(profile_t *pr, const char *name) {
    for (;;) {
        oled_clear();
        oled_printf(0, "TURN TEST %s", name);
        oled_printf(2, "T90: %.0f MS", (double)pr->turn90_ms);
        oled_printf(3, "UP/DN ADJUST");
        oled_printf(4, "SELECT = SPIN 90");
        oled_printf(6, "HOLD = BACK");
        oled_show();
        key_evt_t k = wait_key();
        if (k == KEY_BACK) return;
        if (k == KEY_UP && pr->turn90_ms < 1500) { pr->turn90_ms += 5; unsaved = true; }
        if (k == KEY_DOWN && pr->turn90_ms > 80) { pr->turn90_ms -= 5; unsaved = true; }
        if (k == KEY_SELECT) {
            sleep_ms(600);
            float s = pr->turn_fast_pwm;
            motors_set(s, -s);
            sleep_ms((uint32_t)pr->turn90_ms);
            motors_brake(); sleep_ms(200); motors_stop();
        }
    }
}

/* -------------------------------------------------------------- main menu */
void ui_run(void) {
    static const char *const item[] = {
        "DRY RUN", "ACTUAL RUN", "CALIBRATE", "SENSOR MONITOR", "SENSOR ON/OFF",
        "SHOW MAZE", "SHOW ROUTE", "PID SETTINGS", "DRY SPEED", "ACTUAL SPEED",
        "TURN SETTINGS", "ROBOT SETUP", "DRIVE TEST", "TURN TEST DRY",
        "TURN TEST RUN", "BATTERY", "SAVE SETTINGS", "RESET MAZE" };
    const int n = COUNT(item);
    int sel = 0;
    oled_init();
    load();
    for (;;) {
        oled_clear();
        oled_printf(0, "MAZE LFR %s", unsaved ? "*UNSAVED" : "");
        for (int r = 0, i = sel / 6 * 6; r < 6 && i < n; r++, i++)
            oled_printf(r + 1, "%c%s", i == sel ? '>' : ' ', item[i]);
        oled_show();
        key_evt_t k = wait_key();
        if (k == KEY_UP) sel = (sel + n - 1) % n;
        if (k == KEY_DOWN) sel = (sel + 1) % n;
        if (k != KEY_SELECT) continue;
        switch (sel) {
        case 0:  do_run(true); break;
        case 1:  do_run(false); break;
        case 2:  calibrate(); break;
        case 3:  sensor_monitor(); break;
        case 4:  sensor_toggle(); break;
        case 5:  show_maze(); break;
        case 6:  show_route(); break;
        case 7:  edit_params("PID", pid_params, COUNT(pid_params)); break;
        case 8:  edit_params("DRY SPEED", dry_params, COUNT(dry_params)); break;
        case 9:  edit_params("RUN SPEED", run_params, COUNT(run_params)); break;
        case 10: edit_params("TURN", turn_params, COUNT(turn_params)); break;
        case 11: edit_params("ROBOT", robot_params, COUNT(robot_params)); break;
        case 12: drive_test(); break;
        case 13: turn_test(&P.dry, "DRY"); break;
        case 14: turn_test(&P.actual, "RUN"); break;
        case 15: battery_monitor(); break;
        case 16: if (save()) message("SAVED", "SETTINGS STORED", "", ""); break;
        case 17:
            oled_clear(); oled_printf(1, "ERASE SAVED MAZE?");
            oled_printf(3, "HOLD SELECT = YES"); oled_printf(4, "SELECT = NO"); oled_show();
            do k = wait_key(); while (k == KEY_UP || k == KEY_DOWN);
            if (k == KEY_BACK) {
                maze_reset(&P.maze); memset(&P.route, 0, sizeof P.route);
                have_work = false;
                save();
            }
            break;
        }
    }
}
