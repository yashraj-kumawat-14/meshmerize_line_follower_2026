#include <math.h>
#include <string.h>
#include "sensors.h"

#define ON_LEVEL      0.55f
#define OFF_LEVEL     0.45f
#define TRACK_JUMP_MM 40.0f
#define SUSPECT_SAMPLES 1000

int bits16(uint16_t v) { int n = 0; while (v) { v &= (uint16_t)(v - 1); n++; } return n; }

uint16_t sensors_compiled_mask(void) {
    uint16_t m = 0;
    for (int i = 0; i < SENSOR_COUNT; i++) if (SENSOR_ENABLED[i]) m |= (uint16_t)(1u << i);
    return m;
}

void sensors_init(sensor_state_t *s, uint16_t enabled) {
    memset(s, 0, sizeof(*s));
    s->enabled = enabled & sensors_compiled_mask();   /* compile-time OFF always wins */
}

void sensors_reset_track(sensor_state_t *s) { s->tracking = false; s->last_pos = 0; }

/* 0 = black, 1 = white. White gives the LOW ADC value on this hardware. */
float sensors_whiteness(const cal_t *c, int i, uint16_t raw) {
    int span = (int)c->black[i] - (int)c->white[i];
    if (span <= 0) return 0.0f;
    float w = (float)((int)c->black[i] - (int)raw) / (float)span;
    return w < 0 ? 0 : (w > 1 ? 1 : w);
}

static void health(sensor_state_t *s, const cal_t *c, int i, uint16_t raw) {
    int w = c->white[i], b = c->black[i], half = (b - w) / 2;
    /* Constant readings are normal on a uniform surface. Only values that
     * calibration says are impossible count against a sensor. */
    bool bad = (raw <= 8 && w > 80) || (raw >= 4087 && b < 4000) ||
               (int)raw < w - half - 100 || (int)raw > b + half + 100;
    if (bad) {
        if (s->bad_run[i] < SUSPECT_SAMPLES) s->bad_run[i]++;
        else s->suspect |= (uint16_t)(1u << i);
    } else if (s->bad_run[i]) s->bad_run[i]--;
}

void sensors_process(sensor_state_t *s, const cal_t *c,
                     const uint16_t raw[SENSOR_COUNT], frame_t *f) {
    float level[SENSOR_COUNT] = {0};
    uint16_t on = 0;
    for (int i = 0; i < SENSOR_COUNT; i++) {
        uint16_t bit = (uint16_t)(1u << i);
        if (!(s->enabled & bit)) continue;
        level[i] = sensors_whiteness(c, i, raw[i]);
        if (level[i] > ((s->hyst & bit) ? OFF_LEVEL : ON_LEVEL)) on |= bit;
        health(s, c, i, raw[i]);
    }
    s->hyst = on;
    f->mask = on & s->prev;            /* two consecutive samples */
    s->prev = on;
    f->count = bits16(f->mask);

    /* Split into blobs (disabled sensors are bridged, not treated as black)
     * and follow the blob nearest the previous line position, so that a side
     * branch cannot yank the steering. */
    float ref = s->tracking ? s->last_pos : 0.0f, best_d = 1e9f;
    float sum = 0, wsum = 0, lo = 0, hi = 0;
    bool open = false;
    f->has_line = false; f->pos = s->last_pos; f->span = 0;
    for (int i = 0; i <= SENSOR_COUNT; i++) {
        if (i < SENSOR_COUNT && !(s->enabled & (1u << i))) continue;
        if (i < SENSOR_COUNT && (f->mask & (1u << i))) {
            float k = level[i] * SENSOR_WEIGHT[i];
            if (!open) { open = true; sum = wsum = 0; lo = SENSOR_X_MM[i]; }
            sum += k * SENSOR_X_MM[i]; wsum += k; hi = SENSOR_X_MM[i];
        } else if (open) {
            open = false;
            if (wsum > 0) {
                float p = sum / wsum, d = fabsf(p - ref);
                if (d < best_d) { best_d = d; f->pos = p; f->span = hi - lo; f->has_line = true; }
            }
        }
    }
    if (f->has_line && s->tracking && best_d > TRACK_JUMP_MM && f->span < NAV.wide_mm) {
        f->has_line = false; f->pos = s->last_pos;
    }
    if (f->has_line) { s->last_pos = f->pos; s->tracking = true; s->rejected = 0; }
    else if (f->count == 0 || ++s->rejected > 6) {  /* stale reference: drop it */
        s->tracking = false; s->rejected = 0;
    }
}

uint16_t sensors_cal_bad(const cal_t *c, uint16_t enabled) {
    uint16_t bad = 0;
    for (int i = 0; i < SENSOR_COUNT; i++)
        if ((enabled & (1u << i)) && (int)c->black[i] - (int)c->white[i] < CAL_MIN_SPAN)
            bad |= (uint16_t)(1u << i);
    return bad;
}

uint16_t sensors_zone(float x_lo, float x_hi, uint16_t enabled) {
    uint16_t m = 0;
    for (int i = 0; i < SENSOR_COUNT; i++)
        if (SENSOR_X_MM[i] >= x_lo && SENSOR_X_MM[i] <= x_hi) m |= (uint16_t)(1u << i);
    return m & enabled;
}

/* Refuse to run when too many sensors are disabled to navigate safely. */
bool sensors_layout_ok(uint16_t e) {
    return bits16(sensors_zone(-1000, -NAV.branch_zone_mm, e)) >= 2 &&
           bits16(sensors_zone(NAV.branch_zone_mm, 1000, e)) >= 2 &&
           bits16(sensors_zone(-NAV.center_zone_mm, NAV.center_zone_mm, e)) >= 2 &&
           bits16(e) >= 9;
}
