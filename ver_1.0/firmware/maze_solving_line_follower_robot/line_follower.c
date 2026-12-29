/*
 * 14 IR maze solver - Pico + CD74HC4067 + TB6612FNG - WHITE line on BLACK
 * LSRB : Left -> Straight -> Right -> Back (U-turn at dead end)
 * Finish: all-white 20 x 20 cm box
 *
 * Power on -> GREEN -> tap SELECT = RUN 1 (explore). Tap again = RUN 2 (shortest path).
 * Hold SELECT > 1.5 s when stopped = wipe path.  Press during run = stop.
 * Hold SELECT while powering on = sensor test (USB serial).
 * LED at junction: RED = left, GREEN = right, BOTH = U-turn.
 *
 * v2: - corner/curve: turns to the side where the line was LAST SEEN (side memory)
 *     - faster U-turn, slows down only when the new line is close
 *     - after every turn: reverse kick (stops the spin) + fine centering on the line
 */
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/adc.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"

/* ---------- PINS ---------- */
#define IR_EN       14
#define MUX_S0      2
#define MUX_S1      3
#define MUX_S2      4
#define MUX_S3      5
#define MUX_SIG     26
#define BAT_PIN     27
#define L_IN1       6
#define L_IN2       7
#define L_PWM       8
#define R_PWM       10
#define R_IN1       11
#define R_IN2       12
#define STBY        13
#define BTN         20
#define RED_LED     21
#define GREEN_LED   22

/* ---------- SENSOR THRESHOLD (white 150..700, black 1000..4000) ---------- */
#define TH_WHITE    800
#define TH_BLACK    900

/* ---------- SPEED (0..255) and PID ---------- */
#define BASE_SPD    100         /* raise only after the full maze works */
#define CREEP_SPD   80
#define TURN_SPD    90          /* normal L / R turn spin speed */
#define UTURN_SPD   140         /* U-turn spin speed (was 90). too much overshoot -> 120 */
#define KP          2.2f        /* per mm of error */
#define KD          0.10f       /* per mm/s */
#define D_MAX       50.0f       /* limit of the D correction */
#define SOFT_SPD    75          /* speed just after a turn ... */
#define SOFT_MS     250         /* ... ramping up to BASE_SPD in this time */
#define TURN_SLOW   75          /* speed while catching the new line */

/* ---------- TURN FINISH (stop spin + centre) ---------- */
#define KICK_MS         15      /* reverse pulse after L/R turn (stops the spin) */
#define UKICK_MS        25      /* reverse pulse after U-turn */
#define CENTER_MM       2.5f    /* line must be within +-this of the middle */
#define CENTER_SPD      70      /* tiny correction spin speed */
#define CENTER_MS       400     /* max time for centering */
#define PRE_MASK        0x0FFC  /* S2..S11 : new line is close -> slow down (U-turn) */

/* ---------- JUNCTION TUNING ---------- */
#define CREEP_RATIO     0.15f   /* MAIN KNOB: turns too early -> raise, overshoots -> 0.0 */
#define JUNC_CLEAR      1       /* wing sensors clear samples needed in phase 1 (1..3) */
#define TURN_GUARD_MS   60      /* blind spin before looking for the new line */
#define UTURN_GUARD_MS  200     /* was 350: U-turn is faster now, so shorter blind time */
#define TURN_TIMEOUT_MS 3000
#define LOST_MS         25      /* all black this long = dead end / corner */
#define HINT_MS         400     /* side memory is valid for this long after line was seen */
#define EDGE_MM         34.0f   /* line lost at the edge = curve, not dead end */
#define REARM_MS        60
#define FINISH_COUNT    12      /* sensors white = finish box */
#define FINISH_HOLD_MS  200

#define DEBUG_STOP_MS   0       /* 1500 = stop at each junction and show decision */

#define N           14
#define LEFT_MASK   0x0007      /* S0..S2   */
#define RIGHT_MASK  0x3800      /* S11..S13 */
#define STR_MASK    0x03F0      /* S4..S9   */
#define MID_MASK    0x00C0      /* S6, S7   */
#define WING_MASK   0x3003      /* S0, S1, S12, S13 */
#define LHINT_MASK  0x000F      /* S0..S3   : line on the left  */
#define RHINT_MASK  0x3C00      /* S10..S13 : line on the right */

static const float SX[N] = { -48,-46,-40,-32,-22,-12,-4, 4, 12, 22, 32, 40, 46, 48 };

static uint16_t raw[N], white;
static float nrm[N], comp = 1.0f;

static uint32_t now_ms(void) { return time_us_32() / 1000u; }
static bool btn_down(void)   { return !gpio_get(BTN); }
static void leds(bool r, bool g) { gpio_put(RED_LED, r); gpio_put(GREEN_LED, g); }
static int  popc(uint16_t m) { return __builtin_popcount(m); }
static bool side(uint16_t m, uint16_t mask) { return popc(m & mask) >= 2; }

static bool stop_pressed(void) {
    if (!btn_down()) return false;
    sleep_ms(20);
    return btn_down();
}

/* ---------- MOTORS ---------- */
static uint16_t wrap;

static void one_motor(uint pwm, uint in1, uint in2, int v) {
    v = (int)(v * comp);
    if (v > 255) v = 255;
    if (v < -255) v = -255;
    gpio_put(in1, v >= 0);
    gpio_put(in2, v <= 0);              /* v == 0 -> brake */
    if (v < 0) v = -v;
    pwm_set_gpio_level(pwm, (uint16_t)((uint32_t)v * wrap / 255u));
}
static void drive(int l, int r) {
    one_motor(L_PWM, L_IN1, L_IN2, l);
    one_motor(R_PWM, R_IN1, R_IN2, r);
}
static void brake(void) { drive(0, 0); }

/* ---------- SENSORS ---------- */
static uint16_t read_mux(int ch) {
    gpio_put(MUX_S0, ch & 1);
    gpio_put(MUX_S1, (ch >> 1) & 1);
    gpio_put(MUX_S2, (ch >> 2) & 1);
    gpio_put(MUX_S3, (ch >> 3) & 1);
    sleep_us(8);
    adc_select_input(0);
    (void)adc_read();
    uint32_t a = adc_read(), b = adc_read();
    return (uint16_t)((a + b) / 2);
}

static uint16_t read_mask(void) {
    for (int i = 0; i < N; i++) {
        raw[i] = read_mux(i);
        if (raw[i] < TH_WHITE)      white |=  (1u << i);
        else if (raw[i] > TH_BLACK) white &= ~(1u << i);
        float n = (1000.0f - raw[i]) / 700.0f;
        nrm[i] = n < 0 ? 0 : (n > 1 ? 1 : n);
    }
    return white;
}

/* line position in mm; only sensors near the last position, so a branch does not pull it */
static float position(float last) {
    for (int pass = 0; pass < 2; pass++) {
        float s = 0, w = 0;
        for (int i = 0; i < N; i++) {
            if (pass == 0 && fabsf(SX[i] - last) > 25.0f) continue;
            s += SX[i] * nrm[i];
            w += nrm[i];
        }
        if (w > 0.2f) return s / w;
    }
    return last;
}

/* ---------- PATH (LSRB + shortest) ---------- */
static char path[256], run_log[2048];
static int  plen, pidx, llen;
static bool solved;

static void path_reset(void) { plen = 0; pidx = 0; solved = false; path[0] = 0; }

static void record(char t) {
    if (solved || plen >= 255) return;
    path[plen++] = t;
    while (plen >= 3 && path[plen - 2] == 'B') {
        /* angles: L=270, S=0, R=90, B=180 ; three moves become one */
        int sum = 0;
        for (int k = plen - 3; k < plen; k++)
            sum += path[k] == 'R' ? 90 : path[k] == 'B' ? 180 : path[k] == 'L' ? 270 : 0;
        path[plen - 3] = "SRBL"[(sum % 360) / 90];
        plen -= 2;
    }
    path[plen] = 0;
}

static void note(int L, int S, int R, char t) {
    if (llen < (int)sizeof(run_log) - 40)
        llen += snprintf(run_log + llen, 40, "L=%d S=%d R=%d -> %c\n", L, S, R, t);
}

/* ---------- CENTER: tiny pulsed spin until the line is exactly in the middle ---------- */
static void center(void) {
    uint32_t t0 = now_ms();
    int ok = 0;
    while (now_ms() - t0 < CENTER_MS) {
        read_mask();
        float e = position(0);                  /* e > 0 : line is on the right */
        if (fabsf(e) <= CENTER_MM) {
            brake();
            if (++ok >= 3) break;
            sleep_ms(5);
            continue;
        }
        ok = 0;
        int v = e > 0 ? CENTER_SPD : -CENTER_SPD;
        drive(v, -v);
        sleep_ms(6);
        brake();
        sleep_ms(12);
    }
    brake();
}

/* ---------- TURN: dir -1 = left, +1 = right ---------- */
static bool turn(int dir, uint32_t guard_ms, int spin) {
    drive(dir * spin, -dir * spin);
    uint32_t t0 = now_ms();
    int off = 0, hit = 0;
    bool slow = false;
    while (hit < 2) {
        if (stop_pressed() || now_ms() - t0 > TURN_TIMEOUT_MS) { brake(); return false; }
        uint16_t m = read_mask();
        if (off < 5)                            /* 1) first LEAVE the straight line */
            off = (m & STR_MASK) ? 0 : off + 1;
        else if (now_ms() - t0 >= guard_ms) {   /* 2) then catch the side line */
            if (!slow && (spin <= TURN_SPD || (m & PRE_MASK))) slow = true;
            if (slow) drive(dir * TURN_SLOW, -dir * TURN_SLOW);
            hit = (m & MID_MASK) ? hit + 1 : 0;
        }
        sleep_us(500);
    }
    /* 3) kill the spin with a short reverse pulse, then centre on the line */
    drive(-dir * TURN_SLOW, dir * TURN_SLOW);
    sleep_ms(spin > TURN_SPD ? UKICK_MS : KICK_MS);
    brake();
    sleep_ms(40);
    center();
    return true;
}

/* ---------- JUNCTION ----------  return 0 = continue, 1 = finish, 2 = stopped */
static int junction(int lc, int rc) {
    uint16_t m;
    uint32_t t0 = now_ms(), all_t = 0;
    int clear = 0;
    drive(CREEP_SPD, CREEP_SPD);
    /* 1) until the cross line leaves the rear wing sensors (this measures the real speed) */
    while (clear < JUNC_CLEAR && now_ms() - t0 < 1500) {
        if (stop_pressed()) return 2;
        m = read_mask();
        lc += side(m, LEFT_MASK);
        rc += side(m, RIGHT_MASK);
        clear = (m & WING_MASK) ? 0 : clear + 1;
        if (popc(m) < FINISH_COUNT) all_t = 0;          /* long all-white = finish box */
        else if (!all_t) all_t = now_ms();
        else if (now_ms() - all_t >= FINISH_HOLD_MS) return 1;
        sleep_us(1000);
    }
    /* 2) remaining distance to the wheel axle, in proportion to the time just measured */
    uint32_t extra = (uint32_t)((now_ms() - t0) * CREEP_RATIO);
    t0 = now_ms();
    while (now_ms() - t0 < extra) {
        if (stop_pressed()) return 2;
        m = read_mask();
        lc += side(m, LEFT_MASK);
        rc += side(m, RIGHT_MASK);
        sleep_us(1000);
    }
    brake();
    sleep_ms(80);

    int sv = 0;
    for (int i = 0; i < 5; i++) { sv += (read_mask() & STR_MASK) != 0; sleep_ms(2); }
    bool L = lc >= 3, R = rc >= 3, S = sv >= 3;

    /* nothing is clear but one side did show white: go to that side, not a U-turn */
    if (!L && !S && !R && (lc || rc)) {
        if (rc > lc) R = true;
        else         L = true;
    }

    /* ===== LSRB RULE ===== */
    bool decision = (L + S + R) >= 2;
    char t;
    if (decision && solved && pidx < plen) t = path[pidx++];
    else {
        if      (L) t = 'L';
        else if (S) t = 'S';
        else if (R) t = 'R';
        else        t = 'B';
        if (decision) record(t);
    }
    note(L, S, R, t);

#if DEBUG_STOP_MS                               /* RED=left GREEN=right BOTH=U, BLINK=straight */
    for (int i = 0; i < 6; i++) {
        bool on = (t != 'S') || !(i & 1);
        leds(on && t != 'R', on && t != 'L');
        sleep_ms(DEBUG_STOP_MS / 6);
    }
    leds(0, 0);
#endif

    bool ok = true;
    if      (t == 'L') { leds(1, 0); ok = turn(-1, TURN_GUARD_MS,  TURN_SPD); }
    else if (t == 'R') { leds(0, 1); ok = turn(+1, TURN_GUARD_MS,  TURN_SPD); }
    else if (t == 'B') { leds(1, 1); ok = turn(-1, UTURN_GUARD_MS, UTURN_SPD); }
#if DEBUG_STOP_MS
    if (ok && t != 'S') sleep_ms(1000);         /* robot should now face the new road */
#endif
    leds(0, 0);
    return ok ? 0 : 2;
}

/* ---------- RUN ---------- */
static int run(void) {
    float last = 0, dfil = 0;
    bool armed = false, started = false;
    int trig = 0, nl = 0, nr = 0;
    int side_hint = 0;                          /* -1 = line was last seen on the left, +1 = right */
    uint32_t side_t = 0;
    bool fresh = true;                          /* first PID sample: no D term */
    uint32_t soft_t = now_ms(), seen_l = 0, seen_r = 0;
    uint32_t clear_t = now_ms(), lost_t = 0, white_t = 0, prev = time_us_32();

    for (;;) {
        if (stop_pressed()) return 2;
        uint16_t m = read_mask();
        uint32_t now = now_ms();
        int cnt = popc(m);

        if (started && cnt >= FINISH_COUNT) {
            if (!white_t) white_t = now;
            else if (now - white_t >= FINISH_HOLD_MS) return 1;
        } else white_t = 0;

        bool jl = side(m, LEFT_MASK), jr = side(m, RIGHT_MASK);
        nl = (m & LHINT_MASK) ? nl + 1 : 0;
        nr = (m & RHINT_MASK) ? nr + 1 : 0;
        if (nl >= 5) seen_l = now;
        if (nr >= 5) seen_r = now;

        /* SIDE MEMORY: remember which side the outer sensors saw white most recently */
        int lo = popc(m & LHINT_MASK), ro = popc(m & RHINT_MASK);
        if (cnt < FINISH_COUNT && (lo >= 2 || ro >= 2) && lo != ro) {
            side_hint = ro > lo ? 1 : -1;
            side_t = now;
        }

        if (!armed) {                           /* wait until the last junction is behind */
            if (jl || jr) clear_t = now;
            else if (now - clear_t >= REARM_MS) armed = started = true;
        } else if (jl || jr) {
            if (++trig >= 3) {
                int r = junction(jl ? 3 : 0, jr ? 3 : 0);
                if (r) return r;
                armed = false; trig = 0; lost_t = 0; last = 0; dfil = 0; fresh = true; soft_t = now_ms(); seen_l = seen_r = 0;
                side_t = 0;
                clear_t = now_ms(); prev = time_us_32();
                continue;
            }
        } else trig = 0;

        if (cnt == 0) {
            if (!lost_t) lost_t = now;
            bool at_edge = fabsf(last) > EDGE_MM;
            int hint = 0;
            if (side_t && now - side_t < HINT_MS) {
                hint = side_hint;               /* newest information: last side that showed white */
            } else {                            /* older hints (long side line seen) */
                bool hl = seen_l && now - seen_l < 500;
                bool hr = seen_r && now - seen_r < 500;
                if (hl && hr) hint = (seen_r > seen_l + 150) ? 1 : -1;
                else if (hl) hint = -1;
                else if (hr) hint = 1;
            }
            if (at_edge || now - lost_t >= LOST_MS) {
                brake();
                sleep_ms(60);
                if (hint || at_edge) {          /* corner or curve: turn to that side */
                    int dir = hint ? hint : (last > 0 ? 1 : -1);
                    leds(dir < 0, dir > 0);
                    if (!turn(dir, 0, TURN_SPD)) return 2;
                    leds(0, 0);
                } else {                        /* dead end: U-turn */
                    record('B');
                    note(0, 0, 0, 'B');
                    leds(1, 1);
                    if (!turn(-1, UTURN_GUARD_MS, UTURN_SPD)) return 2;
                    leds(0, 0);
                }
                armed = false; trig = 0; lost_t = 0; last = 0; dfil = 0; fresh = true; soft_t = now_ms(); seen_l = seen_r = 0;
                side_t = 0;
                clear_t = now_ms(); prev = time_us_32();
                continue;
            }
            drive(CREEP_SPD, CREEP_SPD);
        } else {
            lost_t = 0;
            float err = position(last);
            uint32_t t = time_us_32();
            float dt = (t - prev) * 1e-6f;
            prev = t;
            if (fresh) { fresh = false; dfil = 0; }
            else if (dt > 0.0005f) dfil += 0.2f * ((err - last) / dt - dfil);
            last = err;
            float d = KD * dfil;
            if (d > D_MAX) d = D_MAX;
            if (d < -D_MAX) d = -D_MAX;
            int corr = (int)(KP * err + d);
            int top = BASE_SPD;
            if (now - soft_t < SOFT_MS)         /* soft start after a junction */
                top = SOFT_SPD + (int)((BASE_SPD - SOFT_SPD) * (now - soft_t) / SOFT_MS);
            int base = top - (int)(0.5f * fabsf(err));
            int l = base + corr, r = base - corr;
            if (l > top + 60) l = top + 60;
            if (l < -60) l = -60;
            if (r > top + 60) r = top + 60;
            if (r < -60) r = -60;
            drive(l, r);
        }
        sleep_us(1500);
    }
}

/* ---------- SETUP ---------- */
static void init(void) {
    const uint outs[] = { IR_EN, MUX_S0, MUX_S1, MUX_S2, MUX_S3, L_IN1, L_IN2,
                          R_IN1, R_IN2, STBY, RED_LED, GREEN_LED };
    for (int i = 0; i < 12; i++) {
        gpio_init(outs[i]);
        gpio_set_dir(outs[i], GPIO_OUT);
        gpio_put(outs[i], 0);
    }
    gpio_put(IR_EN, 1);
    gpio_put(STBY, 1);
    gpio_init(BTN);
    gpio_set_dir(BTN, GPIO_IN);
    gpio_pull_up(BTN);

    gpio_set_function(L_PWM, GPIO_FUNC_PWM);
    gpio_set_function(R_PWM, GPIO_FUNC_PWM);
    wrap = (uint16_t)(clock_get_hz(clk_sys) / 20000u - 1u);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_wrap(&cfg, wrap);
    pwm_config_set_clkdiv(&cfg, 1.0f);
    pwm_init(pwm_gpio_to_slice_num(L_PWM), &cfg, true);
    pwm_init(pwm_gpio_to_slice_num(R_PWM), &cfg, true);

    adc_init();
    adc_gpio_init(MUX_SIG);
    adc_gpio_init(BAT_PIN);
}

static void battery(void) {
    adc_select_input(1);
    (void)adc_read();
    float v = adc_read() * 3.3f / 4095.0f * 5.7f;
    comp = 1.0f;
    if (v > 7.5f && v < 13.5f) {
        comp = 11.4f / v;
        if (comp < 0.85f) comp = 0.85f;
        if (comp > 1.20f) comp = 1.20f;
    }
    printf("Battery %.2f V\n", v);
}

static void sensor_test(void) {                 /* power-cycle to exit */
    for (;;) {
        uint16_t m = read_mask();
        for (int i = 0; i < N; i++) printf("%4u ", raw[i]);
        printf("| ");
        for (int i = 0; i < N; i++) putchar((m >> i & 1) ? 'W' : '.');
        printf("\n");
        sleep_ms(200);
    }
}

static void wait_start(void) {
    for (;;) {
        while (btn_down())  sleep_ms(10);
        while (!btn_down()) sleep_ms(10);
        uint32_t t0 = now_ms();
        while (btn_down() && now_ms() - t0 < 1500) sleep_ms(10);
        if (now_ms() - t0 < 1500) return;
        path_reset();
        for (int i = 0; i < 6; i++) { leds(i & 1, 0); sleep_ms(100); }
        leds(0, 1);
    }
}

int main(void) {
    stdio_init_all();
    init();
    sleep_ms(100);
    if (btn_down()) sensor_test();
    path_reset();
    leds(0, 1);

    for (;;) {
        wait_start();
        leds(0, 0);
        sleep_ms(1000);
        battery();
        if (!solved) path_reset();
        pidx = 0; llen = 0; run_log[0] = 0; white = 0;

        int r = run();
        brake();
        if (r == 1) solved = true;
        printf("\n%s%s | path = %s\n", run_log, r == 1 ? "FINISH" : "STOPPED", path);
        if (r == 1) for (int i = 0; i < 12; i++) { leds(0, i & 1); sleep_ms(150); }
        leds(r != 1, 1);
    }
}