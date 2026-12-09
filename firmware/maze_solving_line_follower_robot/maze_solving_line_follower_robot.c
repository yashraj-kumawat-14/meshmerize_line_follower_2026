
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/adc.h"
#include <stdio.h>
#include <string.h>

// ---------------- OLED CONFIGURATION ----------------

#define OLED_I2C i2c0
#define OLED_SDA 16
#define OLED_SCL 17
#define OLED_ADDR 0x3C

#define OLED_WIDTH 128
#define OLED_HEIGHT 64

static uint8_t oled_buffer[OLED_WIDTH * OLED_HEIGHT / 8];

// ---------------- MUX CONFIGURATION ----------------

#define MUX_S0 2
#define MUX_S1 3
#define MUX_S2 4
#define MUX_S3 5

#define MUX_SIG 26
#define MUX_ADC 0

#define SENSOR_COUNT 16

uint16_t sensor_values[SENSOR_COUNT];

// ---------------- FONT ----------------

// 5x7 numeric font
const uint8_t font[10][5] = {
    {0x3E,0x51,0x49,0x45,0x3E}, // 0
    {0x00,0x42,0x7F,0x40,0x00}, // 1
    {0x42,0x61,0x51,0x49,0x46}, // 2
    {0x21,0x41,0x45,0x4B,0x31}, // 3
    {0x18,0x14,0x12,0x7F,0x10}, // 4
    {0x27,0x45,0x45,0x45,0x39}, // 5
    {0x3C,0x4A,0x49,0x49,0x30}, // 6
    {0x01,0x71,0x09,0x05,0x03}, // 7
    {0x36,0x49,0x49,0x49,0x36}, // 8
    {0x06,0x49,0x49,0x29,0x1E}  // 9
};

// ---------------- OLED FUNCTIONS ----------------

void oled_command(uint8_t command) {
    uint8_t data[] = {0x00, command};

    i2c_write_blocking(
        OLED_I2C, OLED_ADDR, data, 2, false
    );
}

void oled_data(uint8_t *data, size_t length) {
    uint8_t packet[129];

    while (length > 0) {
        size_t chunk = length > 128 ? 128 : length;

        packet[0] = 0x40;
        memcpy(&packet[1], data, chunk);

        i2c_write_blocking(
            OLED_I2C, OLED_ADDR, packet, chunk + 1, false
        );

        data += chunk;
        length -= chunk;
    }
}

void oled_init(void) {

    i2c_init(OLED_I2C, 400 * 1000);

    gpio_set_function(OLED_SDA, GPIO_FUNC_I2C);
    gpio_set_function(OLED_SCL, GPIO_FUNC_I2C);

    gpio_pull_up(OLED_SDA);
    gpio_pull_up(OLED_SCL);

    sleep_ms(100);

    oled_command(0xAE);
    oled_command(0x20);
    oled_command(0x00);
    oled_command(0x40);
    oled_command(0xA1);
    oled_command(0xC8);
    oled_command(0x81);
    oled_command(0x7F);
    oled_command(0xA6);
    oled_command(0xA8);
    oled_command(0x3F);
    oled_command(0xD3);
    oled_command(0x00);
    oled_command(0xD5);
    oled_command(0x80);
    oled_command(0xD9);
    oled_command(0xF1);
    oled_command(0xDA);
    oled_command(0x12);
    oled_command(0xDB);
    oled_command(0x40);
    oled_command(0x8D);
    oled_command(0x14);
    oled_command(0xA4);
    oled_command(0xAF);
}

void oled_clear(void) {
    memset(oled_buffer, 0, sizeof(oled_buffer));
}

void oled_pixel(int x, int y, bool color) {

    if (x < 0 || x >= OLED_WIDTH ||
        y < 0 || y >= OLED_HEIGHT)
        return;

    int index = x + (y / 8) * OLED_WIDTH;
    uint8_t mask = 1 << (y % 8);

    if (color)
        oled_buffer[index] |= mask;
    else
        oled_buffer[index] &= ~mask;
}

void oled_char(int x, int y, char c) {

    if (c >= '0' && c <= '9') {

        int index = c - '0';

        for (int col = 0; col < 5; col++) {
            for (int row = 0; row < 7; row++) {

                bool pixel =
                    (font[index][col] >> row) & 1;

                oled_pixel(x + col, y + row, pixel);
            }
        }
    }

    else if (c == ':') {
        oled_pixel(x + 2, y + 2, true);
        oled_pixel(x + 2, y + 5, true);
    }
}

void oled_text(int x, int y, const char *text) {

    while (*text) {
        oled_char(x, y, *text);
        x += 6;
        text++;
    }
}

void oled_update(void) {

    for (int page = 0; page < 8; page++) {

        oled_command(0xB0 + page);
        oled_command(0x00);
        oled_command(0x10);

        oled_data(
            &oled_buffer[page * OLED_WIDTH],
            OLED_WIDTH
        );
    }
}

// ---------------- MUX FUNCTIONS ----------------

void mux_init(void) {

    const uint mux_pins[] = {
        MUX_S0, MUX_S1, MUX_S2, MUX_S3
    };

    for (int i = 0; i < 4; i++) {
        gpio_init(mux_pins[i]);
        gpio_set_dir(mux_pins[i], GPIO_OUT);
        gpio_put(mux_pins[i], 0);
    }

    adc_init();
    adc_gpio_init(MUX_SIG);
    adc_select_input(MUX_ADC);
}

void mux_select_channel(uint8_t channel) {

    gpio_put(MUX_S0, (channel >> 0) & 1);
    gpio_put(MUX_S1, (channel >> 1) & 1);
    gpio_put(MUX_S2, (channel >> 2) & 1);
    gpio_put(MUX_S3, (channel >> 3) & 1);
}

uint16_t read_sensor(uint8_t channel) {

    mux_select_channel(channel);

    // Allow multiplexer output to settle
    sleep_us(10);

    // Discard first conversion after switching channel
    adc_read();

    // Take actual reading
    return adc_read();
}

void read_all_sensors(void) {

    for (int i = 0; i < SENSOR_COUNT; i++) {
        sensor_values[i] = read_sensor(i);
    }
}

// ---------------- DISPLAY SENSOR VALUES ----------------

void display_sensors(void) {

    char text[10];

    oled_clear();

    // Two columns, eight rows each
    for (int i = 0; i < SENSOR_COUNT; i++) {

        int column = i / 8;
        int row = i % 8;

        int x = column * 66;
        int y = row * 8;

        snprintf(
            text,
            sizeof(text),
            "%02d:%04u",
            i,
            sensor_values[i]
        );

        oled_text(x, y, text);
    }

    oled_update();
}

// ---------------- MAIN ----------------

int main(void) {

    stdio_init_all();

    oled_init();
    mux_init();

    while (true) {

        read_all_sensors();

        display_sensors();

        sleep_ms(100);
    }

    return 0;
}
