#ifndef CONTROL_H
#define CONTROL_H
#include "config.h"
typedef struct { float integ, prev, dfilt; bool primed; } pid_ctl_t;
void  pid_reset(pid_ctl_t *p);
float pid_step(pid_ctl_t *p, const profile_t *pr, float err_mm, float dt);
float slew(float cur, float target, float up_per_s, float down_per_s, float dt);
#endif
