/*
 * maze_solving_line_follower_robot.c
 * Pure LSRB (Left > Straight > Right > Back)
 * Optimized for sharp corners + reduced speed
 */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/adc.h"
#include "hardware/pwm.h"
#include "hardware/timer.h"
#include "hardware/i2c.h"

#include "config.h"
#include "oled.h"

// =====================================================
// CONFIGURATION
// =====================================================

#define SENSOR_COUNT 14

// CD74HC4067 MUX
#define MUX_S0 2
#define MUX_S1 3
#define MUX_S2 4
#define MUX_S3 5
#define MUX_SIG 26
#define MUX_ADC 0

// LEFT MOTOR
#define LEFT_IN1  6
#define LEFT_IN2  7
#define LEFT_PWM  8

// RIGHT MOTOR
#define RIGHT_IN1  11
#define RIGHT_IN2  12
#define RIGHT_PWM 10

#define MOTOR_STBY 13

// LEDs / BUTTON
#define RED_LED    21
#define GREEN_LED  22
#define BTN_SELECT 20

// ---------------- sensor ----------------
#define WHITE_IS_HIGH       0
#define WHITE_THRESHOLD     380

// ---------------- auto calibration ----------------
#define AUTO_CAL            1
#define CAL_MARGIN          70
#define CAL_THR_MIN         180
#define CAL_THR_MAX         550
#define CAL_MIN_CONTRAST    400
#define CAL_SPIN_SPEED      75
#define CAL_MIN_SWEEP_MS    180
#define CAL_SWEEP_MAX_MS    2200

// ---------------- motor (lower for sharp corners) ----------------
#define PWM_WRAP            6249
#define MAX_PWM             255

#define BASE_SPEED          55
#define MIN_BASE_SPEED      40

#define TURN_SPEED          55
#define TURN_SEARCH_SPEED   48

#define RECOVERY_SPEED      48
#define JUNCTION_APPROACH_SPEED 48
#define RECOVERY_CONFIRM    5

// ---------------- PID ----------------
float Kp = 15.0f;
float Ki = 0.0f;
float Kd = 8.0f;

#define ERROR_DEADBAND      0.15f
#define MAX_CORRECTION      65.0f
#define DERIVATIVE_FILTER   0.30f
#define CORRECTION_FILTER   0.50f
#define INTEGRAL_LIMIT      60.0f

float previous_error = 0.0f;
float integral = 0.0f;
float filtered_derivative = 0.0f;
float filtered_correction = 0.0f;

// ---------------- junction ----------------
#define JUNCTION_CONFIRM        2
#define JUNCTION_LOCKOUT_MS     300

#define JUNCTION_CREEP_MIN_MS   30
#define JUNCTION_CREEP_MAX_MS   160
#define JUNCTION_CLEAR_CONFIRM  2
#define JUNCTION_EXTRA_MS       6
#define JUNCTION_STRAIGHT_MS    35

// ---------------- turn ----------------
#define TURN_LOST_CONFIRM           2
#define TURN_FOUND_CONFIRM          3
#define TURN_LOST_TIMEOUT_MS        400
#define TURN_REACQUIRE_TIMEOUT_MS   1000

// ---------------- recovery ----------------
#define RECOVERY_TIMEOUT_MS     650
#define LINE_LOST_CONFIRM       6

// ---------------- white finish box ----------------
#define BOX_SENSOR_COUNT        12
#define BOX_CONFIRM_COUNT       5

// =====================================================
// GLOBALS
// =====================================================

uint left_pwm_slice;
uint right_pwm_slice;

int junction_counter = 0;
int box_counter = 0;
absolute_time_t junction_lockout_until;

float last_line_error = 0.0f;
bool line_was_found = false;

static bool     g_oled = false;
static uint16_t white_thr[SENSOR_COUNT];
static bool     cal_fallback[SENSOR_COUNT];
static uint16_t cal_lo[SENSOR_COUNT], cal_hi[SENSOR_COUNT];

// Sensor 0 = LEFTMOST
const float sensor_weights[SENSOR_COUNT] = {
    -6.5f, -5.5f, -4.5f, -3.5f,
    -2.5f, -1.5f, -0.5f,  0.5f,
     1.5f,  2.5f,  3.5f,  4.5f,
     5.5f,  6.5f
};

// =====================================================
// MOTOR
// =====================================================

void motor_init(void)
{
    gpio_init(LEFT_IN1);  gpio_set_dir(LEFT_IN1, GPIO_OUT);
    gpio_init(LEFT_IN2);  gpio_set_dir(LEFT_IN2, GPIO_OUT);
    gpio_init(RIGHT_IN1); gpio_set_dir(RIGHT_IN1, GPIO_OUT);
    gpio_init(RIGHT_IN2); gpio_set_dir(RIGHT_IN2, GPIO_OUT);
    gpio_init(MOTOR_STBY); gpio_set_dir(MOTOR_STBY, GPIO_OUT);
    gpio_put(MOTOR_STBY, 1);

    gpio_set_function(LEFT_PWM, GPIO_FUNC_PWM);
    gpio_set_function(RIGHT_PWM, GPIO_FUNC_PWM);

    left_pwm_slice  = pwm_gpio_to_slice_num(LEFT_PWM);
    right_pwm_slice = pwm_gpio_to_slice_num(RIGHT_PWM);

    pwm_config config = pwm_get_default_config();
    pwm_config_set_wrap(&config, PWM_WRAP);
    pwm_config_set_clkdiv(&config, 1.0f);

    pwm_init(left_pwm_slice, &config, true);
    if (right_pwm_slice != left_pwm_slice)
        pwm_init(right_pwm_slice, &config, true);

    pwm_set_gpio_level(LEFT_PWM, 0);
    pwm_set_gpio_level(RIGHT_PWM, 0);
}

int constrain_speed(int speed)
{
    if (speed > MAX_PWM)  speed = MAX_PWM;
    if (speed < -MAX_PWM) speed = -MAX_PWM;
    return speed;
}

void set_motor(int left_speed, int right_speed)
{
    left_speed  = constrain_speed(left_speed);
    right_speed = constrain_speed(right_speed);

    if (left_speed >= 0) {
        gpio_put(LEFT_IN1, 1); gpio_put(LEFT_IN2, 0);
    } else {
        gpio_put(LEFT_IN1, 0); gpio_put(LEFT_IN2, 1);
        left_speed = -left_speed;
    }

    if (right_speed >= 0) {
        gpio_put(RIGHT_IN1, 1); gpio_put(RIGHT_IN2, 0);
    } else {
        gpio_put(RIGHT_IN1, 0); gpio_put(RIGHT_IN2, 1);
        right_speed = -right_speed;
    }

    pwm_set_gpio_level(LEFT_PWM,  (left_speed  * PWM_WRAP) / MAX_PWM);
    pwm_set_gpio_level(RIGHT_PWM, (right_speed * PWM_WRAP) / MAX_PWM);
}

void stop_motors(void)
{
    pwm_set_gpio_level(LEFT_PWM, 0);
    pwm_set_gpio_level(RIGHT_PWM, 0);
    gpio_put(LEFT_IN1, 0);  gpio_put(LEFT_IN2, 0);
    gpio_put(RIGHT_IN1, 0); gpio_put(RIGHT_IN2, 0);
}

// =====================================================
// LED / BUTTON
// =====================================================

static void leds(bool r, bool g)
{
    gpio_put(RED_LED, r);
    gpio_put(GREEN_LED, g);
}

void led_init(void)
{
    gpio_init(RED_LED);   gpio_set_dir(RED_LED, GPIO_OUT);
    gpio_init(GREEN_LED); gpio_set_dir(GREEN_LED, GPIO_OUT);
    leds(false, true);
}

static void button_init(void)
{
    gpio_init(BTN_SELECT);
    gpio_set_dir(BTN_SELECT, GPIO_IN);
    gpio_pull_up(BTN_SELECT);
}

static bool btn_down(void) { return !gpio_get(BTN_SELECT); }

static void countdown(int seconds)
{
    for (int i = 0; i < seconds * 4; i++) {
        leds((i & 1) == 0, (i & 1) != 0);
        sleep_ms(250);
    }
    leds(false, false);
}

// =====================================================
// MUX / SENSORS
// =====================================================

void mux_init(void)
{
    const uint pins[] = { MUX_S0, MUX_S1, MUX_S2, MUX_S3 };
    for (int i = 0; i < 4; i++) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_OUT);
        gpio_put(pins[i], 0);
    }
    adc_init();
    adc_gpio_init(MUX_SIG);
    adc_select_input(MUX_ADC);
}

void mux_select(uint8_t channel)
{
    gpio_put(MUX_S0, (channel >> 0) & 1);
    gpio_put(MUX_S1, (channel >> 1) & 1);
    gpio_put(MUX_S2, (channel >> 2) & 1);
    gpio_put(MUX_S3, (channel >> 3) & 1);
}

uint16_t read_sensor(uint8_t channel)
{
    mux_select(channel);
    sleep_us(15);
    adc_read();                     // discard first
    uint32_t sum = 0;
    for (int i = 0; i < 4; i++) sum += adc_read();
    return (uint16_t)(sum / 4);
}

void read_all_sensors(uint16_t readings[])
{
    for (int i = 0; i < SENSOR_COUNT; i++)
        readings[i] = read_sensor(i);
}

static void thresholds_default(void)
{
    for (int i = 0; i < SENSOR_COUNT; i++) {
        white_thr[i] = WHITE_THRESHOLD;
        cal_fallback[i] = true;
    }
}

// =====================================================
// WHITE DETECTION
// =====================================================

static inline bool is_white(int i, uint16_t value)
{
#if WHITE_IS_HIGH
    return value >= white_thr[i];
#else
    return value <= white_thr[i];
#endif
}

static inline float sensor_strength(int i, uint16_t value)
{
#if WHITE_IS_HIGH
    if (value <= white_thr[i]) return 0.0f;
    return (float)(value - white_thr[i]);
#else
    if (value >= white_thr[i]) return 0.0f;
    return (float)(white_thr[i] - value);
#endif
}

int count_white(uint16_t readings[], int start, int end)
{
    int count = 0;
    for (int i = start; i <= end; i++)
        if (is_white(i, readings[i])) count++;
    return count;
}

bool detect_white_box(uint16_t readings[])
{
    int white_count = count_white(readings, 0, SENSOR_COUNT - 1);
    if (white_count >= BOX_SENSOR_COUNT) box_counter++;
    else box_counter = 0;
    return box_counter >= BOX_CONFIRM_COUNT;
}

bool calculate_line_error(uint16_t readings[], float *error)
{
    float weighted_sum = 0.0f;
    float total = 0.0f;

    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (is_white(i, readings[i])) {
            float strength = sensor_strength(i, readings[i]);
            weighted_sum += sensor_weights[i] * strength;
            total += strength;
        }
    }

    if (total < 1.5f) return false;
    *error = weighted_sum / total;
    return true;
}

// =====================================================
// PID
// =====================================================

void reset_pid(void)
{
    previous_error = 0.0f;
    integral = 0.0f;
    filtered_derivative = 0.0f;
    filtered_correction = 0.0f;
}

float calculate_pid(float error)
{
    if (fabsf(error) < ERROR_DEADBAND) error = 0.0f;

    integral += error;
    if (integral >  INTEGRAL_LIMIT) integral =  INTEGRAL_LIMIT;
    if (integral < -INTEGRAL_LIMIT) integral = -INTEGRAL_LIMIT;

    float raw_derivative = error - previous_error;
    filtered_derivative += DERIVATIVE_FILTER * (raw_derivative - filtered_derivative);

    float correction = Kp * error + Ki * integral + Kd * filtered_derivative;

    if (correction >  MAX_CORRECTION) correction =  MAX_CORRECTION;
    if (correction < -MAX_CORRECTION) correction = -MAX_CORRECTION;

    filtered_correction += CORRECTION_FILTER * (correction - filtered_correction);
    previous_error = error;
    return filtered_correction;
}

int calculate_base_speed(float error)
{
    float deviation = fabsf(error);
    int speed = BASE_SPEED - (int)(deviation * 8.0f);
    if (speed < MIN_BASE_SPEED) speed = MIN_BASE_SPEED;
    return speed;
}

// =====================================================
// BRANCH DETECTION
// =====================================================

bool center_line_detected(uint16_t readings[]) { return count_white(readings, 5, 8) >= 2; }
bool left_available(uint16_t readings[])       { return count_white(readings, 0, 4) >= 2; }
bool straight_available(uint16_t readings[])   { return count_white(readings, 5, 8) >= 2; }
bool right_available(uint16_t readings[])      { return count_white(readings, 9, 13) >= 2; }

bool detect_junction(uint16_t readings[])
{
    bool left  = left_available(readings);
    bool right = right_available(readings);
    int center_count = count_white(readings, 5, 8);
    int total_count  = count_white(readings, 0, SENSOR_COUNT - 1);

    return (left || right) && (center_count >= 1) && (total_count >= 3);
}

// =====================================================
// TURNS
// =====================================================

bool execute_turn(int direction)
{
    int left_speed  = (direction < 0) ? -TURN_SPEED :  TURN_SPEED;
    int right_speed = (direction < 0) ?  TURN_SPEED : -TURN_SPEED;

    // Start spinning
    set_motor(left_speed, right_speed);

    // Wait until old centre line is lost
    absolute_time_t lost_timeout = make_timeout_time_ms(TURN_LOST_TIMEOUT_MS);
    int lost_cnt = 0;
    bool left_old = false;

    while (!time_reached(lost_timeout)) {
        uint16_t r[SENSOR_COUNT];
        read_all_sensors(r);

        if (!center_line_detected(r)) {
            if (++lost_cnt >= TURN_LOST_CONFIRM) {
                left_old = true;
                break;
            }
        } else {
            lost_cnt = 0;
        }
        sleep_ms(2);
    }

    // Search for new line
    absolute_time_t search_timeout = make_timeout_time_ms(TURN_REACQUIRE_TIMEOUT_MS);
    int found_cnt = 0;
    bool acquired = false;

    while (!time_reached(search_timeout)) {
        uint16_t r[SENSOR_COUNT];
        read_all_sensors(r);

        if (center_line_detected(r)) {
            if (++found_cnt >= TURN_FOUND_CONFIRM) {
                acquired = true;
                break;
            }
        } else {
            found_cnt = 0;
        }

        set_motor(left_speed, right_speed);
        sleep_ms(2);
    }

    stop_motors();
    sleep_ms(15);
    reset_pid();

    if (!acquired) return false;

    // Short forward to settle
    set_motor(50, 50);
    sleep_ms(22);
    stop_motors();
    reset_pid();

    return true;
}

bool turn_left(void)  { return execute_turn(-1); }
bool turn_right(void) { return execute_turn( 1); }

bool turn_back(void)
{
    set_motor(TURN_SPEED, -TURN_SPEED);
    sleep_ms(420);

    absolute_time_t timeout = make_timeout_time_ms(TURN_REACQUIRE_TIMEOUT_MS);
    int found = 0;

    while (!time_reached(timeout)) {
        uint16_t r[SENSOR_COUNT];
        read_all_sensors(r);
        if (center_line_detected(r)) {
            if (++found >= TURN_FOUND_CONFIRM) break;
        } else found = 0;
        sleep_ms(2);
    }

    stop_motors();
    reset_pid();
    return found >= TURN_FOUND_CONFIRM;
}

// =====================================================
// DECISION (pure LSRB)
// =====================================================

static char decide_turn(bool L, bool S, bool Rt)
{
    if (L)  return 'L';
    if (S)  return 'S';
    if (Rt) return 'R';
    return 'B';
}

// =====================================================
// JUNCTION (improved for sharp corners)
// =====================================================

bool confirm_junction(uint16_t readings[])
{
    int conf = 0;
    for (int i = 0; i < JUNCTION_CONFIRM; i++) {
        read_all_sensors(readings);
        if (detect_junction(readings)) conf++;
        sleep_ms(3);
    }
    return conf >= JUNCTION_CONFIRM;
}

void handle_junction(uint16_t readings[])
{
    stop_motors();
    sleep_ms(8);

    read_all_sensors(readings);

    bool L  = left_available(readings);
    bool Rt = right_available(readings);
    bool S  = straight_available(readings);

    // Controlled short creep
    set_motor(JUNCTION_APPROACH_SPEED, JUNCTION_APPROACH_SPEED);

    absolute_time_t t_min = make_timeout_time_ms(JUNCTION_CREEP_MIN_MS);
    absolute_time_t t_max = make_timeout_time_ms(JUNCTION_CREEP_MAX_MS);
    int clear_cnt = 0;

    while (!time_reached(t_max)) {
        read_all_sensors(readings);

        if (left_available(readings))  L  = true;
        if (right_available(readings)) Rt = true;

        if (time_reached(t_min)) {
            bool sides_clear = !left_available(readings) && !right_available(readings);

            if (sides_clear) {
                if (++clear_cnt >= JUNCTION_CLEAR_CONFIRM) break;
            } else {
                clear_cnt = 0;
            }

            // Early exit for pure corners
            if ((L && !Rt) || (Rt && !L)) {
                if (time_reached(make_timeout_time_ms(JUNCTION_CREEP_MIN_MS + 20)))
                    break;
            }
        }
        sleep_us(300);
    }

    if (JUNCTION_EXTRA_MS > 0) sleep_ms(JUNCTION_EXTRA_MS);

    read_all_sensors(readings);
    S = straight_available(readings);
    stop_motors();
    sleep_ms(6);

    char direction = decide_turn(L, S, Rt);
    printf("JUNCTION  L=%d S=%d R=%d  → %c\n", L, S, Rt, direction);

    bool ok = true;

    switch (direction) {
        case 'L': ok = turn_left();  break;
        case 'R': ok = turn_right(); break;
        case 'S':
            set_motor(JUNCTION_APPROACH_SPEED, JUNCTION_APPROACH_SPEED);
            sleep_ms(JUNCTION_STRAIGHT_MS);
            stop_motors();
            reset_pid();
            break;
        case 'B': ok = turn_back();  break;
    }

    if (!ok) {
        stop_motors();
        sleep_ms(25);
    }

    junction_counter = 0;
    junction_lockout_until = make_timeout_time_ms(JUNCTION_LOCKOUT_MS);
}

// =====================================================
// RECOVERY
// =====================================================

bool recover_line(void)
{
    absolute_time_t timeout = make_timeout_time_ms(RECOVERY_TIMEOUT_MS);
    int found_count = 0;
    bool spin_left = (last_line_error <= 0.0f);

    while (!time_reached(timeout)) {
        uint16_t readings[SENSOR_COUNT];
        read_all_sensors(readings);

        if (center_line_detected(readings)) {
            if (++found_count >= RECOVERY_CONFIRM) {
                stop_motors();
                sleep_ms(18);
                reset_pid();
                line_was_found = true;
                return true;
            }
        } else {
            found_count = 0;
        }

        if (spin_left)
            set_motor(-RECOVERY_SPEED, RECOVERY_SPEED);
        else
            set_motor( RECOVERY_SPEED, -RECOVERY_SPEED);

        sleep_ms(2);
    }

    // Only U-turn if completely lost
    stop_motors();
    sleep_ms(15);
    turn_back();
    reset_pid();
    return false;
}

// =====================================================
// OLED
// =====================================================

static void oled_msg(const char *a, const char *b, const char *c)
{
    if (!g_oled) return;
    oled_clear();
    if (a) oled_text(0,  0, a);
    if (b) oled_text(0, 18, b);
    if (c) oled_text(0, 36, c);
    oled_show();
}

// =====================================================
// AUTO CALIBRATION
// =====================================================

static void cal_spin(bool ccw, int s)
{
    if (ccw) set_motor(-s, s);
    else     set_motor( s, -s);
}

static void cal_update(const uint16_t r[])
{
    for (int i = 0; i < SENSOR_COUNT; i++) {
        if (r[i] < cal_lo[i]) cal_lo[i] = r[i];
        if (r[i] > cal_hi[i]) cal_hi[i] = r[i];
    }
}

static void cal_sweep(bool ccw, int a, int b, uint32_t max_ms)
{
    absolute_time_t t_end = make_timeout_time_ms(max_ms);
    uint32_t t0 = time_us_32();
    int okc = 0;
    uint16_t r[SENSOR_COUNT];

    while (!time_reached(t_end)) {
        uint32_t el = (time_us_32() - t0) / 1000u;
        int s = CAL_SPIN_SPEED + (int)(el / 25u);
        if (s > CAL_SPIN_SPEED + 25) s = CAL_SPIN_SPEED + 25;
        cal_spin(ccw, s);

        read_all_sensors(r);
        cal_update(r);

        bool ok = (el >= CAL_MIN_SWEEP_MS);
        for (int i = a; i <= b && ok; i++)
            if ((int)cal_hi[i] - (int)cal_lo[i] < CAL_MIN_CONTRAST) ok = false;

        if (ok) { if (++okc >= 90) break; }
        else okc = 0;

        sleep_us(300);
    }
    stop_motors();
    sleep_ms(50);
}

static bool acquire_line_after_cal(void)
{
    absolute_time_t timeout = make_timeout_time_ms(2800);
    uint32_t t0 = time_us_32();
    int okc = 0;
    uint16_t r[SENSOR_COUNT];

    while (!time_reached(timeout)) {
        read_all_sensors(r);
        float e = 0.0f;
        bool have = calculate_line_error(r, &e);

        if (have && fabsf(e) < 0.9f && center_line_detected(r)) {
            if (++okc >= 4) {
                stop_motors();
                reset_pid();
                return true;
            }
        } else okc = 0;

        bool ccw = have ? (e < 0.0f) : true;
        int boost = (int)((time_us_32() - t0) / 60000u);
        if (boost > 25) boost = 25;
        cal_spin(ccw, 55 + boost);
        sleep_us(400);
    }
    stop_motors();
    return false;
}

static bool run_calibration(void)
{
    thresholds_default();

#if AUTO_CAL
    for (int i = 0; i < SENSOR_COUNT; i++) {
        cal_lo[i] = 0xFFFF;
        cal_hi[i] = 0;
    }

    {
        uint16_t r[SENSOR_COUNT];
        read_all_sensors(r);
        cal_update(r);
    }

    cal_sweep(true,  8, 13, CAL_SWEEP_MAX_MS);
    cal_sweep(false, 0,  5, CAL_SWEEP_MAX_MS * 2);

    int good = 0;
    for (int i = 0; i < SENSOR_COUNT; i++) {
        int contrast = (int)cal_hi[i] - (int)cal_lo[i];
        if (contrast >= CAL_MIN_CONTRAST) {
            int t = (int)cal_lo[i] + CAL_MARGIN;
            if (t < CAL_THR_MIN) t = CAL_THR_MIN;
            if (t > CAL_THR_MAX) t = CAL_THR_MAX;
            white_thr[i] = (uint16_t)t;
            cal_fallback[i] = false;
            good++;
        }
    }

    if (good < 9) {
        thresholds_default();
        printf("CAL: only %d good → fixed %d\n", good, WHITE_THRESHOLD);
    }

    printf("\n---- CALIBRATION ----\n");
    for (int i = 0; i < SENSOR_COUNT; i++)
        printf("S%-2d  lo=%4u hi=%4u thr=%4u %s\n",
               i, cal_lo[i], cal_hi[i], white_thr[i],
               cal_fallback[i] ? "(fixed)" : "");
    printf("---------------------\n");

    return acquire_line_after_cal();
#else
    return true;
#endif
}

// =====================================================
// MAIN RUN LOOP
// =====================================================

typedef enum { RUN_FINISH = 0, RUN_ABORT } RunResult;

static RunResult run_maze(void)
{
    uint16_t readings[SENSOR_COUNT];
    int lost_counter = 0;

    junction_counter = 0;
    box_counter = 0;
    line_was_found = false;
    reset_pid();

    while (btn_down()) sleep_ms(10);
    leds(false, true);

    junction_lockout_until = make_timeout_time_ms(250);
    int btn_ticks = 0;

    for (;;) {
        if (btn_down()) {
            if (++btn_ticks >= 40) {
                stop_motors();
                return RUN_ABORT;
            }
        } else {
            btn_ticks = 0;
        }

        read_all_sensors(readings);

        // Finish box
        if (detect_white_box(readings)) {
            stop_motors();
            return RUN_FINISH;
        }

        // Junction
        if (time_reached(junction_lockout_until)) {
            if (detect_junction(readings)) {
                junction_counter++;
                if (junction_counter >= JUNCTION_CONFIRM) {
                    if (confirm_junction(readings)) {
                        handle_junction(readings);
                        lost_counter = 0;
                        continue;
                    } else {
                        junction_counter = 0;
                    }
                }
            } else {
                junction_counter = 0;
            }
        }

        // Line following
        float error = 0.0f;

        if (calculate_line_error(readings, &error)) {
            lost_counter = 0;
            line_was_found = true;
            last_line_error = error;

            float correction = calculate_pid(error);
            int base = calculate_base_speed(error);

            set_motor(base + (int)correction, base - (int)correction);
        } else {
            lost_counter++;
            if (lost_counter >= LINE_LOST_CONFIRM) {
                integral = 0.0f;
                filtered_derivative = 0.0f;
                filtered_correction = 0.0f;
                recover_line();
                lost_counter = 0;
            } else {
                set_motor(45, 45);   // slow creep while hoping line returns
            }
        }

        sleep_us(900);
    }
}

// =====================================================
// MAIN
// =====================================================

int main(void)
{
    stdio_init_all();

    led_init();
    motor_init();
    mux_init();
    button_init();
    thresholds_default();

    oled_init();
    {
        uint8_t d[2] = {0x00, 0xAF};
        g_oled = (i2c_write_timeout_us(OLED_I2C, OLED_ADDR, d, 2, false, 10000) == 2);
        printf("OLED: %s\n", g_oled ? "found" : "NOT found");
    }

    oled_msg("LSRB MAZE", "WHITE LINE", "TAP TO START");
    sleep_ms(1000);

    bool calibrated = false;

    for (;;) {
        oled_msg("GET READY", "LSRB MODE", "3 SEC");
        countdown(3);

        if (!calibrated) {
            oled_msg("CALIBRATING", NULL, NULL);
            bool ok = run_calibration();
            calibrated = true;
            if (!ok) {
                oled_msg("CAL FALLBACK", "FIXED THRESH", NULL);
                sleep_ms(1200);
            }
        }

        printf("\n=== Starting LSRB run ===\n");

        RunResult res = run_maze();
        stop_motors();

        if (res == RUN_FINISH)
            oled_msg("GOAL!", "WHITE BOX", "TAP = AGAIN");
        else
            oled_msg("STOPPED", NULL, "TAP = AGAIN");

        leds(true, res == RUN_FINISH);

        while (btn_down()) sleep_ms(10);
        while (!btn_down()) sleep_ms(10);

        // Long hold → recalibrate
        uint32_t hold_t0 = time_us_32();
        while (btn_down()) {
            if ((time_us_32() - hold_t0) > 1500000u) {
                calibrated = false;
                oled_msg("RECALIBRATE", NULL, NULL);
                break;
            }
            sleep_ms(10);
        }
        while (btn_down()) sleep_ms(10);
    }

    return 0;
}