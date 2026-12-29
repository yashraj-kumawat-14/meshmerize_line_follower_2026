#ifndef SENSORS_H
#define SENSORS_H
#include "config.h"

typedef struct {
    uint16_t white[SENSOR_COUNT], black[SENSOR_COUNT];
    uint8_t valid;
} cal_t;

typedef struct {
    uint16_t mask;      /* confirmed-white, enabled sensors only */
    int      count;     /* number of bits in mask */
    bool     has_line;  /* tracked line cluster present */
    float    pos;       /* mm, negative = line is to the left */
    float    span;      /* width of tracked cluster, mm */
} frame_t;

typedef struct {
    uint16_t enabled, hyst, prev, suspect;
    uint16_t bad_run[SENSOR_COUNT];
    float    last_pos;
    bool     tracking;
    uint8_t  rejected;
} sensor_state_t;

uint16_t sensors_compiled_mask(void);
void     sensors_init(sensor_state_t *s, uint16_t enabled);
void     sensors_reset_track(sensor_state_t *s);
float    sensors_whiteness(const cal_t *c, int i, uint16_t raw);
void     sensors_process(sensor_state_t *s, const cal_t *c,
                         const uint16_t raw[SENSOR_COUNT], frame_t *f);
uint16_t sensors_cal_bad(const cal_t *c, uint16_t enabled);
uint16_t sensors_zone(float x_lo, float x_hi, uint16_t enabled);
bool     sensors_layout_ok(uint16_t enabled);
int      bits16(uint16_t v);
#endif
