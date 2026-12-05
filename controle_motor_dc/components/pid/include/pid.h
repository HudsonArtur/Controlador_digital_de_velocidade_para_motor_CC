#pragma once

#include "control_types.h"

typedef struct {
    float kp;
    float ki;
    float kd;
    float out_min;
    float out_max;
    float ts;
    float integral;
    float prev_meas;
    bool derivative_initialized;
} pid_t;

void pid_init(pid_t *pid, const control_params_t *params);
void pid_reset(pid_t *pid);
float pid_compute(pid_t *pid, float setpoint, float measurement);
