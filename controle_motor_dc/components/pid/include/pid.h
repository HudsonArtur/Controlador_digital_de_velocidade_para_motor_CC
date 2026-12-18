/* Biblioteca de controle PID para o ESP32
 *
* Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-01
 * Versão: 1.0
*/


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