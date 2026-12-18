/* Execução de controle PID digital com anti-windup para o ESP32
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-01
 * Versão: 1.0

*/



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
    p->derivative_initialized = false;
}

float pid_compute(pid_t *p, float sp, float meas) {
    float error = sp - meas;
    float proportional = p->kp * error;
    float derivative = 0.0f;

    if (p->derivative_initialized && p->ts > 0.0f) {
        derivative = -p->kd * (meas - p->prev_meas) / p->ts;
    }
    p->prev_meas = meas;
    p->derivative_initialized = true;

    float candidate_integral = p->integral + (p->ki * error * p->ts);
    float candidate_output = proportional + candidate_integral + derivative;

    const bool winds_up_high =
        candidate_output > p->out_max && error > 0.0f;
    const bool winds_up_low =
        candidate_output < p->out_min && error < 0.0f;

    if (!winds_up_high && !winds_up_low) {
        p->integral = candidate_integral;
    }

    const float output = proportional + p->integral + derivative;
    if (output > p->out_max) {
        return p->out_max;
    }
    if (output < p->out_min) {
        return p->out_min;
    }
    return output;
}