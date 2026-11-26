// components/pid/src/pid.c
#include "pid.h"

void pid_init(pid_t *p, const control_params_t *cp) {
    p->kp = cp->kp;
    p->ki = cp->ki;
    p->kd = cp->kd;
    p->out_min = cp->out_min;
    p->out_max = cp->out_max;
    pid_reset(p);
}

void pid_reset(pid_t *p) {
    p->integral = 0.0f;
    p->prev_meas = 0.0f;
}

float pid_compute(pid_t *p, float sp, float meas) {
    float error = sp - meas;

    // Termo Proporcional
    float P = p->kp * error;

    // Termo Derivativo sobre a medição (-Kd * d(meas)/dt)
    float D = -p->kd * (meas - p->prev_meas) / p->ts;
    p->prev_meas = meas;

    // Integração candidata (Trapezoidal / Euler Forward)
    float new_integral = p->integral + (p->ki * error * p->ts);
    float output = P + new_integral + D;

    // Saturação + Anti-windup (Clamping condicional)
    if (output > p->out_max) {
        output = p->out_max;
        if (error < 0.0f) p->integral = new_integral; // Permite desintegrar
    } else if (output < p->out_min) {
        output = p->out_min;
        if (error > 0.0f) p->integral = new_integral;
    } else {
        p->integral = new_integral;
    }

    return output;
}