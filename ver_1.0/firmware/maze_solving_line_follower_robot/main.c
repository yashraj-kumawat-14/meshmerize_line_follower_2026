
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"

// TB6612FNG pins

#define LEFT_IN1    6
#define LEFT_IN2    7
#define LEFT_PWM    8

#define RIGHT_PWM   10
#define RIGHT_IN1   11
#define RIGHT_IN2   12

#define MOTOR_STBY  13

// Motor direction correction
#define LEFT_REVERSED  false
#define RIGHT_REVERSED false

// PWM configuration
#define PWM_FREQ 20000

uint32_t PWM_TOP;

// =================================================
// INITIALIZE GPIO
// =================================================

void init_gpio(void) {

    gpio_init(LEFT_IN1);
    gpio_init(LEFT_IN2);

    gpio_init(RIGHT_IN1);
    gpio_init(RIGHT_IN2);

    gpio_init(MOTOR_STBY);

    gpio_set_dir(LEFT_IN1, GPIO_OUT);
    gpio_set_dir(LEFT_IN2, GPIO_OUT);

    gpio_set_dir(RIGHT_IN1, GPIO_OUT);
    gpio_set_dir(RIGHT_IN2, GPIO_OUT);

    gpio_set_dir(MOTOR_STBY, GPIO_OUT);

    gpio_put(MOTOR_STBY, 0);
}

// =================================================
// INITIALIZE PWM
// =================================================

void init_pwm(void) {

    gpio_set_function(LEFT_PWM, GPIO_FUNC_PWM);
    gpio_set_function(RIGHT_PWM, GPIO_FUNC_PWM);

    uint32_t clock = clock_get_hz(clk_sys);

    PWM_TOP = (clock / PWM_FREQ) - 1;

    pwm_config config = pwm_get_default_config();

    pwm_config_set_wrap(&config, PWM_TOP);
    pwm_config_set_clkdiv(&config, 1.0f);

    uint leftSlice = pwm_gpio_to_slice_num(LEFT_PWM);
    uint rightSlice = pwm_gpio_to_slice_num(RIGHT_PWM);

    pwm_init(leftSlice, &config, true);
    pwm_init(rightSlice, &config, true);

    pwm_set_gpio_level(LEFT_PWM, 0);
    pwm_set_gpio_level(RIGHT_PWM, 0);
}

// =================================================
// LEFT MOTOR
// =================================================

void left_motor(int speed) {

    if (LEFT_REVERSED)
        speed = -speed;

    if (speed > 0) {

        gpio_put(LEFT_IN1, 1);
        gpio_put(LEFT_IN2, 0);

    } else if (speed < 0) {

        gpio_put(LEFT_IN1, 0);
        gpio_put(LEFT_IN2, 1);

        speed = -speed;

    } else {

        gpio_put(LEFT_IN1, 0);
        gpio_put(LEFT_IN2, 0);
    }

    if (speed > 100)
        speed = 100;

    uint16_t duty = (PWM_TOP * speed) / 100;

    pwm_set_gpio_level(LEFT_PWM, duty);
}

// =================================================
// RIGHT MOTOR
// =================================================

void right_motor(int speed) {

    if (RIGHT_REVERSED)
        speed = -speed;

    if (speed > 0) {

        gpio_put(RIGHT_IN1, 1);
        gpio_put(RIGHT_IN2, 0);

    } else if (speed < 0) {

        gpio_put(RIGHT_IN1, 0);
        gpio_put(RIGHT_IN2, 1);

        speed = -speed;

    } else {

        gpio_put(RIGHT_IN1, 0);
        gpio_put(RIGHT_IN2, 0);
    }

    if (speed > 100)
        speed = 100;

    uint16_t duty = (PWM_TOP * speed) / 100;

    pwm_set_gpio_level(RIGHT_PWM, duty);
}

// =================================================
// CONTROL BOTH MOTORS
// =================================================

void motors(int left, int right) {

    left_motor(left);
    right_motor(right);
}

// =================================================
// STOP
// =================================================

void stop_motors(void) {

    motors(0, 0);

    gpio_put(MOTOR_STBY, 0);
}

// =================================================
// MOTOR TEST
// =================================================

void motor_test(const char *name, int left, int right) {

    printf("%s\n", name);

    gpio_put(MOTOR_STBY, 1);

    motors(left, right);

    sleep_ms(2000);

    stop_motors();

    sleep_ms(1000);
}

// =================================================
// MAIN
// =================================================

int main(void) {

    stdio_init_all();

    sleep_ms(2000);

    printf("\n");
    printf("============================\n");
    printf(" PICO N20 MOTOR TEST\n");
    printf("============================\n");

    init_gpio();
    init_pwm();

    stop_motors();

    sleep_ms(1000);

    while (true) {

        // Both motors forward
        motor_test("Both motors FORWARD", 30, 30);

        // Both motors reverse
        motor_test("Both motors REVERSE", -30, -30);

        // Left motor only
        motor_test("LEFT motor only", 30, 0);

        // Right motor only
        motor_test("RIGHT motor only", 0, 30);

        // Turn left
        motor_test("TURN LEFT", -30, 30);

        // Turn right
        motor_test("TURN RIGHT", 30, -30);

        printf("Test cycle completed\n\n");

        sleep_ms(2000);
    }

    return 0;
}
