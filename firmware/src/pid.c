#include "pid.h"

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void pid_init(pid_t *pid, float kp, float ki, float kd,
              float out_min, float out_max, float integral_limit)
{
    pid->kp = kp; pid->ki = ki; pid->kd = kd;
    pid->out_min = out_min; pid->out_max = out_max;
    pid->integral_limit = integral_limit;
    pid_reset(pid);
}

void pid_reset(pid_t *pid)
{
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->first_run = true;
}

float pid_update(pid_t *pid, float setpoint, float measurement, float dt)
{
    if (dt <= 0.0f) return 0.0f;

    const float error = setpoint - measurement;

    /* Anti-windup: clamp integral term */
    pid->integral = clampf(pid->integral + error * dt,
                           -pid->integral_limit, pid->integral_limit);

    float derivative = 0.0f;
    if (!pid->first_run) {
        derivative = (error - pid->prev_error) / dt;
    }
    pid->first_run = false;
    pid->prev_error = error;

    const float out = pid->kp * error
                    + pid->ki * pid->integral
                    + pid->kd * derivative;

    return clampf(out, pid->out_min, pid->out_max);
}
