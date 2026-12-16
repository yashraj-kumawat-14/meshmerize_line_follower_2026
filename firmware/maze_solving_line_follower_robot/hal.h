#ifndef HAL_H
#define HAL_H
#include "config.h"

typedef enum { KEY_NONE, KEY_UP, KEY_DOWN, KEY_SELECT, KEY_BACK } key_evt_t;

void      hal_init(void);
void      motors_set(float left, float right);   /* -255..255 */
void      motors_brake(void);
void      motors_stop(void);
void      motors_set_supply(float volts);        /* only used if VM = battery */
void      sensors_read(uint16_t raw[SENSOR_COUNT]);
float     battery_volts(void);
key_evt_t keys_poll(void);                       /* non-blocking */
bool      key_select_down(void);                 /* raw level, for e-stop */
void      leds_set(bool red, bool green);
#endif
