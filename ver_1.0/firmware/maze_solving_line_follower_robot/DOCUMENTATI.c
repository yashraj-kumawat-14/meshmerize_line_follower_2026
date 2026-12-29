
// =====================================================
// CONFIGURATION
// =====================================================

#define SENSOR_COUNT 14

// CD74HC4067
#define MUX_S0 2
#define MUX_S1 3
#define MUX_S2 4
#define MUX_S3 5
#define MUX_SIG 26
#define MUX_ADC 0

// Motor pins
#define LEFT_IN1  6
#define LEFT_IN2  7
#define LEFT_PWM  8

#define RIGHT_IN1  11
#define RIGHT_IN2  12
#define RIGHT_PWM 10

#define MOTOR_STBY 13

// LEDs
#define RED_LED 21
#define GREEN_LED 22

// Sensor configuration
#define WHITE_IS_HIGH 0
#define WHITE_THRESHOLD 280

// Motor PWM
#define PWM_WRAP 6249
#define MAX_PWM 255

#define BASE_SPEED 150
#define TURN_SPEED 135

// PID
float Kp = 17.0f;
float Ki = 0.0f;
float Kd = 9.0f;

#define ERROR_DEADBAND 0.15f
#define MAX_CORRECTION 65.0f
#define DERIVATIVE_FILTER 0.25f
#define CORRECTION_FILTER 0.35f

float previous_error = 0.0f;
float integral = 0.0f;

float filtered_derivative = 0.0f;
float filtered_correction = 0.0f;

#define INTEGRAL_LIMIT 100.0f

// Junction
#define JUNCTION_CONFIRM 3
#define JUNCTION_LOCKOUT_MS 350

// White box
#define BOX_SENSOR_COUNT 13
#define BOX_CONFIRM_COUNT 5

// Maze
#define MAX_PATH 256

#define LEFT     'L'
#define STRAIGHT 'S'
#define RIGHT    'R'
#define BACK     'B'

char path[MAX_PATH];
int path_length = 0;

uint left_pwm_slice;
uint right_pwm_slice;

int junction_counter = 0;
int box_counter = 0;

absolute_time_t junction_lockout_until;

// =====================================================
// SENSOR WEIGHTS
// Sensor 0 = leftmost
// Sensor 13 = rightmost
// =====================================================

const float sensor_weights[SENSOR_COUNT] = {
    -6.5f, -5.5f, -4.5f, -3.5f,
    -2.5f, -1.5f, -0.5f,  0.5f,
     1.5f,  2.5f,  3.5f,  4.5f,
     5.5f,  6.5f
};

// =====================================================
// MOTOR INITIALIZATION
// =====================================================

void motor_init(void)
{
    gpio_init(LEFT_IN1);
    gpio_set_dir(LEFT_IN1, GPIO_OUT);

    gpio_init(LEFT_IN2);
    gpio_set_dir(LEFT_IN2, GPIO_OUT);

    gpio_init(RIGHT_IN1);
    gpio_set_dir(RIGHT_IN1, GPIO_OUT);

    gpio_init(RIGHT_IN2);
    gpio_set_dir(RIGHT_IN2, GPIO_OUT);

    gpio_init(MOTOR_STBY);
    gpio_set_dir(MOTOR_STBY, GPIO_OUT);
    gpio_put(MOTOR_STBY, 1);

    gpio_set_function(LEFT_PWM, GPIO_FUNC_PWM);
    gpio_set_function(RIGHT_PWM, GPIO_FUNC_PWM);

    left_pwm_slice = pwm_gpio_to_slice_num(LEFT_PWM);
    right_pwm_slice = pwm_gpio_to_slice_num(RIGHT_PWM);

    pwm_config config = pwm_get_default_config();

    pwm_config_set_wrap(&config, PWM_WRAP);
    pwm_config_set_clkdiv(&config, 1.0f);

    pwm_init(left_pwm_slice, &config, true);
    pwm_init(right_pwm_slice, &config, true);

    pwm_set_gpio_level(LEFT_PWM, 0);
    pwm_set_gpio_level(RIGHT_PWM, 0);
}

// =====================================================
// MOTOR CONTROL
// =====================================================

void set_motor(int left_speed, int right_speed)
{
    if (left_speed > MAX_PWM)
        left_speed = MAX_PWM;

    if (left_speed < -MAX_PWM)
        left_speed = -MAX_PWM;

    if (right_speed > MAX_PWM)
        right_speed = MAX_PWM;

    if (right_speed < -MAX_PWM)
        right_speed = -MAX_PWM;

    if (left_speed >= 0)
    {
        gpio_put(LEFT_IN1, 1);
        gpio_put(LEFT_IN2, 0);
    }
    else
    {
        gpio_put(LEFT_IN1, 0);
        gpio_put(LEFT_IN2, 1);
        left_speed = -left_speed;
    }

    if (right_speed >= 0)
    {
        gpio_put(RIGHT_IN1, 1);
        gpio_put(RIGHT_IN2, 0);
    }
    else
    {
        gpio_put(RIGHT_IN1, 0);
        gpio_put(RIGHT_IN2, 1);
        right_speed = -right_speed;
    }

    pwm_set_gpio_level(
        LEFT_PWM,
        (left_speed * PWM_WRAP) / MAX_PWM
    );

    pwm_set_gpio_level(
        RIGHT_PWM,
        (right_speed * PWM_WRAP) / MAX_PWM
    );
}

void stop_motors(void)
{
    pwm_set_gpio_level(LEFT_PWM, 0);
    pwm_set_gpio_level(RIGHT_PWM, 0);

    gpio_put(LEFT_IN1, 0);
    gpio_put(LEFT_IN2, 0);

    gpio_put(RIGHT_IN1, 0);
    gpio_put(RIGHT_IN2, 0);
}

// =====================================================
// LED
// =====================================================

void led_init(void)
{
    gpio_init(RED_LED);
    gpio_set_dir(RED_LED, GPIO_OUT);
    gpio_put(RED_LED, 0);

    gpio_init(GREEN_LED);
    gpio_set_dir(GREEN_LED, GPIO_OUT);
    gpio_put(GREEN_LED, 1);
}

// =====================================================
// MUX AND ADC
// =====================================================

void mux_init(void)
{
    const uint pins[] = {
        MUX_S0, MUX_S1, MUX_S2, MUX_S3
    };

    for (int i = 0; i < 4; i++)
    {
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

    sleep_us(20);

    adc_read();

    uint32_t sum = 0;

    for (int i = 0; i < 4; i++)
    {
        sum += adc_read();
    }

    return sum / 4;
}

void read_all_sensors(uint16_t readings[])
{
    for (int i = 0; i < SENSOR_COUNT; i++)
    {
        readings[i] = read_sensor(i);
    }
}

bool is_white(uint16_t value)
{
#if WHITE_IS_HIGH
    return value >= WHITE_THRESHOLD;
#else
    return value <= WHITE_THRESHOLD;
#endif
}

// =====================================================
// SENSOR LINE STRENGTH
// =====================================================

float sensor_strength(uint16_t value)
{
#if WHITE_IS_HIGH

    if (value <= WHITE_THRESHOLD)
        return 0.0f;

    return (float)(value - WHITE_THRESHOLD);

#else

    if (value >= WHITE_THRESHOLD)
        return 0.0f;

    return (float)(WHITE_THRESHOLD - value);

#endif
}

// =====================================================
// WHITE BOX DETECTION
// =====================================================

bool detect_white_box(uint16_t readings[])
{
    int white_count = 0;

    for (int i = 0; i < SENSOR_COUNT; i++)
    {
        if (is_white(readings[i]))
            white_count++;
    }

    if (white_count >= BOX_SENSOR_COUNT)
        box_counter++;
    else
        box_counter = 0;

    return box_counter >= BOX_CONFIRM_COUNT;
}

// =====================================================
// LINE POSITION
// =====================================================

bool calculate_line_error(
    uint16_t readings[],
    float *error
)
{
    float weighted_sum = 0.0f;
    float total = 0.0f;

    for (int i = 0; i < SENSOR_COUNT; i++)
    {
        if (is_white(readings[i]))
        {
            float strength = sensor_strength(readings[i]);

            weighted_sum += sensor_weights[i] * strength;
            total += strength;
        }
    }

    if (total < 1.0f)
        return false;

    *error = weighted_sum / total;

    return true;
}

// =====================================================
// IMPROVED PID
// =====================================================

float calculate_pid(float error)
{
    // Ignore tiny sensor fluctuations around the centre.

    if (fabsf(error) < ERROR_DEADBAND)
        error = 0.0f;

    // Integral

    integral += error;

    if (integral > INTEGRAL_LIMIT)
        integral = INTEGRAL_LIMIT;

    if (integral < -INTEGRAL_LIMIT)
        integral = -INTEGRAL_LIMIT;

    // Derivative

    float raw_derivative = error - previous_error;

    // Low-pass filter derivative to reduce vibration.

    filtered_derivative +=
        DERIVATIVE_FILTER *
        (raw_derivative - filtered_derivative);

    // PID correction

    float correction =
        Kp * error +
        Ki * integral +
        Kd * filtered_derivative;

    // Limit correction

    if (correction > MAX_CORRECTION)
        correction = MAX_CORRECTION;

    if (correction < -MAX_CORRECTION)
        correction = -MAX_CORRECTION;

    // Smooth sudden changes in motor correction.

    filtered_correction +=
        CORRECTION_FILTER *
        (correction - filtered_correction);

    previous_error = error;

    return filtered_correction;
}

// =====================================================
// PID RESET
// =====================================================

void reset_pid(void)
{
    previous_error = 0.0f;
    integral = 0.0f;
    filtered_derivative = 0.0f;
    filtered_correction = 0.0f;
}

// =====================================================
// JUNCTION DETECTION
// =====================================================

bool detect_junction(uint16_t readings[])
{
    int left_count = 0;
    int center_count = 0;
    int right_count = 0;

    for (int i = 0; i < 5; i++)
    {
        if (is_white(readings[i]))
            left_count++;
    }

    for (int i = 5; i < 9; i++)
    {
        if (is_white(readings[i]))
            center_count++;
    }

    for (int i = 9; i < 14; i++)
    {
        if (is_white(readings[i]))
            right_count++;
    }

    bool center_present = center_count >= 1;

    bool side_present =
        (left_count >= 2) ||
        (right_count >= 2);

    return center_present && side_present;
}

// =====================================================
// DIRECTION AVAILABILITY
// =====================================================

bool left_available(uint16_t readings[])
{
    int count = 0;

    for (int i = 0; i < 5; i++)
    {
        if (is_white(readings[i]))
            count++;
    }

    return count >= 2;
}

bool straight_available(uint16_t readings[])
{
    int count = 0;

    for (int i = 5; i < 9; i++)
    {
        if (is_white(readings[i]))
            count++;
    }

    return count >= 2;
}

bool right_available(uint16_t readings[])
{
    int count = 0;

    for (int i = 9; i < 14; i++)
    {
        if (is_white(readings[i]))
            count++;
    }

    return count >= 2;
}

// =====================================================
// CENTRE LINE DETECTION
// =====================================================

bool center_line_detected(uint16_t readings[])
{
    int count = 0;

    for (int i = 5; i < 9; i++)
    {
        if (is_white(readings[i]))
            count++;
    }

    return count >= 2;
}

// =====================================================
// WAIT FOR CENTRE LINE TO DISAPPEAR
// =====================================================

bool wait_for_center_lost(uint32_t timeout_ms)
{
    absolute_time_t timeout =
        make_timeout_time_ms(timeout_ms);

    int lost_count = 0;

    while (!time_reached(timeout))
    {
        uint16_t readings[SENSOR_COUNT];

        read_all_sensors(readings);

        if (!center_line_detected(readings))
        {
            lost_count++;

            if (lost_count >= 3)
                return true;
        }
        else
        {
            lost_count = 0;
        }

        sleep_ms(2);
    }

    return false;
}

// =====================================================
// WAIT FOR NEW CENTRE LINE
// =====================================================

bool wait_for_center_reacquire(uint32_t timeout_ms)
{
    absolute_time_t timeout =
        make_timeout_time_ms(timeout_ms);

    int found_count = 0;

    while (!time_reached(timeout))
    {
        uint16_t readings[SENSOR_COUNT];

        read_all_sensors(readings);

        if (center_line_detected(readings))
        {
            found_count++;

            if (found_count >= 3)
                return true;
        }
        else
        {
            found_count = 0;
        }

        sleep_ms(2);
    }

    return false;
}

// =====================================================
// TURN CONTROL
// =====================================================

void finish_turn(void)
{
    stop_motors();

    sleep_ms(30);

    reset_pid();
}

void turn_left(void)
{
    // Rotate left.

    set_motor(-TURN_SPEED, TURN_SPEED);

    // First leave the old line.

    bool lost = wait_for_center_lost(700);

    // If still on old line, rotate a little more.

    if (!lost)
    {
        set_motor(-TURN_SPEED, TURN_SPEED);
        sleep_ms(150);
    }

    // Search for the new line.

    set_motor(-TURN_SPEED, TURN_SPEED);

    wait_for_center_reacquire(1200);

    finish_turn();
}

void turn_right(void)
{
    // Rotate right.

    set_motor(TURN_SPEED, -TURN_SPEED);

    bool lost = wait_for_center_lost(700);

    if (!lost)
    {
        set_motor(TURN_SPEED, -TURN_SPEED);
        sleep_ms(150);
    }

    set_motor(TURN_SPEED, -TURN_SPEED);

    wait_for_center_reacquire(1200);

    finish_turn();
}

void turn_back(void)
{
    // Rotate approximately 180 degrees.

    set_motor(TURN_SPEED, -TURN_SPEED);

    sleep_ms(500);

    wait_for_center_lost(500);

    set_motor(TURN_SPEED, -TURN_SPEED);

    wait_for_center_reacquire(1200);

    finish_turn();
}

// =====================================================
// LSRB DECISION
// =====================================================

char choose_direction(uint16_t readings[])
{
    bool left = left_available(readings);
    bool straight = straight_available(readings);
    bool right = right_available(readings);

    // Left > Straight > Right > Back

    if (left)
        return LEFT;

    if (straight)
        return STRAIGHT;

    if (right)
        return RIGHT;

    return BACK;
}

// =====================================================
// RECORD ROUTE
// =====================================================

void save_direction(char direction)
{
    if (path_length < MAX_PATH)
    {
        path[path_length++] = direction;
    }
}

// =====================================================
// JUNCTION HANDLING
// =====================================================

void handle_junction(uint16_t readings[])
{
    stop_motors();

    sleep_ms(50);

    // Read sensors again.

    read_all_sensors(readings);

    char direction = choose_direction(readings);

    save_direction(direction);

    switch (direction)
    {
        case LEFT:

            turn_left();

            break;

        case STRAIGHT:

            // Move through junction.

            set_motor(BASE_SPEED, BASE_SPEED);

            sleep_ms(130);

            reset_pid();

            break;

        case RIGHT:

            turn_right();

            break;

        case BACK:

            turn_back();

            break;
    }

    junction_counter = 0;

    // Prevent immediate repeated junction detection.

    junction_lockout_until =
        make_timeout_time_ms(JUNCTION_LOCKOUT_MS);
}

// =====================================================
// MAIN
// =====================================================

