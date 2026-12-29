#ifndef CONFIG_H
#define CONFIG_H

#include "hardware/i2c.h"

/* ---- OLED (SSD1306 128x64, I2C) ----
 * GPIO16 = I2C0 SDA, GPIO17 = I2C0 SCL  (free on your robot: not used by mux/motors/LEDs/button)
 * Wire OLED: VCC->3V3, GND->GND, SDA->GP16, SCL->GP17.
 * If you wired it on other pins, change these 3 lines (SDA/SCL must belong to the same I2C block).
 */
#define OLED_I2C      i2c0
#define OLED_SDA      16
#define OLED_SCL      17
#define OLED_ADDR     0x3C        /* some modules use 0x3D */
#define OLED_I2C_HZ   400000

#endif