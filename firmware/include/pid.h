#ifndef PID_H
#define PID_H

#include <stdbool.h>

typedef struct {
    float kp, ki, kd;
    float integral;
    float prev_error;
    float out_min, out_max;
    float integral_limit;
    bool  first_run;
} pid_t;

void  pid_init(pid_t *pid, float kp, float ki, float kd,
               float out_min, float out_max, float integral_limit);
float pid_update(pid_t *pid, float setpoint, float measurement, float dt);
void  pid_reset(pid_t *pid);

#endif
