#include "control.h"

#define D_TAU_S  0.008f   /* derivative low-pass */
#define I_LIMIT  40.0f    /* max integral contribution, PWM */

void pid_reset(pid_ctl_t *p) { p->integ = p->prev = p->dfilt = 0; p->primed = false; }

float pid_step(pid_ctl_t *p, const profile_t *pr, float err, float dt) {
    if (dt <= 0) dt = 0.001f;
    if (!p->primed) { p->prev = err; p->primed = true; }
    float d = (err - p->prev) / dt;
    p->prev = err;
    p->dfilt += (d - p->dfilt) * (dt / (D_TAU_S + dt));
    p->integ += pr->ki * err * dt;                      /* stored in PWM units */
    if (p->integ >  I_LIMIT) p->integ =  I_LIMIT;       /* anti-windup */
    if (p->integ < -I_LIMIT) p->integ = -I_LIMIT;
    return pr->kp * err + p->integ + pr->kd * p->dfilt;
}

float slew(float cur, float target, float up, float down, float dt) {
    if (target > cur) { cur += up * dt;   if (cur > target) cur = target; }
    else              { cur -= down * dt; if (cur < target) cur = target; }
    return cur;
}
