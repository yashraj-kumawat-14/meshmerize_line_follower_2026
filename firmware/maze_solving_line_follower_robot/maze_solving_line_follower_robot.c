
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/adc.h"
#include <stdio.h>
#include <string.h>

// OLED configuration
#define OLED_I2C i2c0
#define OLED_SDA 16
#define OLED_SCL 17
#define OLED_ADDR 0x3C

#define OLED_WIDTH 128
#define OLED_HEIGHT 64

// TCRT5000 direct ADC connection
#define IR_ADC_PIN 26
#define IR_ADC_INPUT 0

uint8_t oled_buffer[OLED_WIDTH * OLED_HEIGHT / 8];

// 5x7 font: digits and uppercase letters
const uint8_t font[][5] = {
    {0x3E,0x51,0x49,0x45,0x3E},
    {0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46},
    {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},
    {0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30},
    {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},
    {0x06,0x49,0x49,0x29,0x1E},
    {0x7E,0x11,0x11,0x11,0x7E},
    {0x7F,0x49,0x49,0x49,0x36},
    {0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},
    {0x7F,0x49,0x49,0x49,0x41},
    {0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F},
    {0x00,0x41,0x7F,0x41,0x00},
    {0x20,0x40,0x41,0x3F,0x01},
    {0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F},
    {0x7F,0x04,0x08,0x10,0x7F},
    {0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},
    {0x3E,0x41,0x51,0x21,0x5E},
    {0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01},
    {0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F},
    {0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07},
    {0x61,0x51,0x49,0x45,0x43}
};

// OLED low-level functions
void oled_command(uint8_t command) {
    uint8_t data[] = {0x00, command};
    i2c_write_blocking(OLED_I2C, OLED_ADDR, data, 2, false);
}

void oled_data(uint8_t *data, size_t length) {
    uint8_t packet[129];

    while (length > 0) {
        size_t chunk = length > 128 ? 128 : length;

        packet[0] = 0x40;
        memcpy(&packet[1], data, chunk);

        i2c_write_blocking(OLED_I2C, OLED_ADDR,
                           packet, chunk + 1, false);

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
        y < 0 || y >= OLED_HEIGHT) return;

    int index = x + (y / 8) * OLED_WIDTH;
    uint8_t mask = 1 << (y % 8);

    if (color)
        oled_buffer[index] |= mask;
    else
        oled_buffer[index] &= ~mask;
}

void oled_char(int x, int y, char c) {
    int index;

    if (c >= '0' && c <= '9')
        index = c - '0';
    else if (c >= 'A' && c <= 'Z')
        index = c - 'A' + 10;
    else if (c == '.') {
        oled_pixel(x + 2, y + 6, true);
        return;
    }
    else
        return;

    for (int col = 0; col < 5; col++) {
        for (int row = 0; row < 7; row++) {
            bool pixel = (font[index][col] >> row) & 1;
            oled_pixel(x + col, y + row, pixel);
        }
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

        oled_data(&oled_buffer[page * OLED_WIDTH],
                  OLED_WIDTH);
    }
}

// Initialize TCRT5000 ADC
void sensor_init(void) {
    adc_init();
    adc_gpio_init(IR_ADC_PIN);
    adc_select_input(IR_ADC_INPUT);
}

// Read sensor with averaging
uint16_t read_sensor(void) {
    uint32_t sum = 0;

    for (int i = 0; i < 32; i++) {
        sum += adc_read();
        sleep_us(100);
    }

    return sum / 32;
}

int main(void) {
    stdio_init_all();

    oled_init();
    sensor_init();

    char value_text[20];
    char voltage_text[20];

    while (true) {
        uint16_t sensor_value = read_sensor();

        float voltage =
            (sensor_value / 4095.0f) * 3.3f;

        snprintf(value_text, sizeof(value_text),
                 "%u", sensor_value);

        snprintf(voltage_text, sizeof(voltage_text),
                 "%.2f", voltage);

        oled_clear();

        oled_text(10, 5, "TCRT5000 TEST");
        oled_text(10, 22, "ADC VALUE");
        oled_text(10, 34, value_text);

        oled_text(10, 49, "VOLTAGE");
        oled_text(70, 49, voltage_text);

        oled_update();

        sleep_ms(100);
    }

    return 0;
}
