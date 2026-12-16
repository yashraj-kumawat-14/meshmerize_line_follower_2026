#ifndef CONFIG_H
#define CONFIG_H
#include <stdbool.h>
#include <stdint.h>

#define SENSOR_COUNT 14

/* ---- Pins: identical to the original project ---- */
#define MUX_S0 2
#define MUX_S1 3
#define MUX_S2 4
#define MUX_S3 5
#define MUX_SIG 26              /* ADC0 */
#define BATTERY_ADC_GPIO 27     /* ADC1 */
#define BATTERY_ADC_CH 1
#define BATTERY_DIVIDER_RATIO 5.7f
#define LEFT_IN1 6
#define LEFT_IN2 7
#define LEFT_PWM 8
#define RIGHT_PWM 10
#define RIGHT_IN1 11
#define RIGHT_IN2 12
#define MOTOR_STBY 13
#define OLED_I2C i2c0
#define OLED_SDA 16
#define OLED_SCL 17
#define OLED_ADDR 0x3C
#define OLED_I2C_HZ 400000
#define BTN_UP 0
#define BTN_DOWN 19
#define BTN_SELECT 20
#define RED_LED 21
#define GREEN_LED 22

/* ---- Timing / electrical ---- */
#define PWM_WRAP 6249           /* 20 kHz at 125 MHz */
#define PWM_MAX 255
#define MAX_REVERSE_PWM 70      /* inner wheel limit while line following */
#define MUX_SETTLE_US 8
#define CONTROL_PERIOD_US 1000
#define RUN_TIMEOUT_S 420
#define CAL_MIN_SPAN 250        /* minimum black-white ADC difference */
#ifndef SPEED_BOOST_PCT
#define SPEED_BOOST_PCT 12.0f
#endif

/* 3S Li-ion pack */
#define BATTERY_CHECK 1
#define BATTERY_WARN_V 1.2f
#define BATTERY_STOP_V 1.3f
/* 1 only if TB6612 VM is wired to the raw battery (not to a regulator). */
#define MOTOR_VM_FROM_BATTERY 0
#define MOTOR_NOMINAL_V 11.1f

typedef struct {
    float line_width_mm, branch_zone_mm, center_zone_mm, wide_mm;
    int   branch_min_hits;
    float finish_fraction, finish_confirm_mm, deadend_confirm_mm, rearm_mm;
    float node_match_mm, brake_before_node_mm;
} nav_cfg_t;

typedef struct {                /* all floats so the menu can edit them */
    float base_pwm, sprint_pwm, min_pwm, node_pwm;
    float turn_fast_pwm, turn_slow_pwm, turn90_ms;
    float kp, ki, kd;           /* PWM/mm, PWM/(mm*s), PWM/(mm/s) */
    float accel, decel;         /* PWM per second */
} profile_t;

typedef struct {
    float mm_s_per_pwm, deadband_pwm, sensor_to_axle_mm, turn_offset_mm;
    float left_trim, right_trim, grid_mm, full_map;
} robot_params_t;

extern const bool    SENSOR_ENABLED[SENSOR_COUNT];
extern const uint8_t SENSOR_CHANNEL[SENSOR_COUNT];
extern const float   SENSOR_X_MM[SENSOR_COUNT];
extern const float   SENSOR_Y_MM[SENSOR_COUNT];
extern const float   SENSOR_WEIGHT[SENSOR_COUNT];
extern const nav_cfg_t      NAV;
extern const profile_t      DEFAULT_DRY, DEFAULT_ACTUAL;
extern const robot_params_t DEFAULT_ROBOT;
#endif
