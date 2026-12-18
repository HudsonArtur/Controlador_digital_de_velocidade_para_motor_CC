/* Executa a tarefa de controle PID, lê o encoder e aciona o motor via ponte H

 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-02
 * Versão: 1.2


*/



#include "control_loop.h"

#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "board_pins.h"
#include "encoder_pcnt.h"
#include "motor_hbridge.h"
#include "pid.h"
#include "esp_timer.h"

#define TS_SEC                       (CONTROL_PERIOD_MS / 1000.0f)
#define TS_US                        ((int64_t)CONTROL_PERIOD_MS * 1000)
#define RPM_FILTER_ALPHA             0.35f
#define SETPOINT_RAMP_RPM_PER_SEC    500.0f
#define STOP_SPEED_THRESHOLD_RPM     2.0f
#define STOP_CONFIRM_TICKS           10
#define ENC_FAULT_MIN_SP_RPM         10.0f  /* Setpoint minimo para monitorar falha */
#define ENC_FAULT_MIN_DUTY_PCT       15.0f  /* Limiar menor para atuar ja na partida */
#define ENC_FAULT_MIN_RPM            5.0f   /* Abaixo deste valor considera eixo sem leitura */
#define ENC_FAULT_TICKS              25     /* tempo mínimo de falha: 25 x 10 ms = 250 ms */

static float ramp_toward(float current, float target, float max_step)
{
    const float difference = target - current;
    if (difference > max_step) {
        return current + max_step;
    }
    if (difference < -max_step) {
        return current - max_step;
    }
    return target;
}

void task_control(void *pvParameters)
{
    sys_ipc_t *ipc = pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(CONTROL_PERIOD_MS);

    pid_t pid_ctrl = { .ts = TS_SEC };
    control_params_t local_params;
    float rpm_filtered = 0.0f;
    float ramped_setpoint = 0.0f;
    uint32_t stall_ticks = 0;
    uint32_t stopped_ticks = 0;
    bool active_direction = true;
    bool reversal_pending = false;
    int64_t previous_cycle_us = 0;
    bool jitter_initialized = false;

    configASSERT(xFrequency > 0);

    xSemaphoreTake(ipc->m_params, portMAX_DELAY);
    local_params = g_shared_params;
    xSemaphoreGive(ipc->m_params);
    pid_init(&pid_ctrl, &local_params);

    while (1) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
        const int64_t cycle_us = esp_timer_get_time();
        int64_t jitter = 0;
        if (jitter_initialized) {
            jitter = (cycle_us - previous_cycle_us) - TS_US;
        } else {
            jitter_initialized = true;
        }
        previous_cycle_us = cycle_us;

        if (jitter > INT32_MAX) {
            jitter = INT32_MAX;
        } else if (jitter < INT32_MIN) {
            jitter = INT32_MIN;
        }

        /* Leitura do encoder via API validada da Fase 1 */
        float rpm_signed = 0.0f;
        int8_t dir = 0;
        encoder_pcnt_read_rpm(TS_SEC, &rpm_signed, &dir);

        /* Modulo positivo para o PID; dir == 0 indica ausencia de pulsos */
        const float rpm_raw = fabsf(rpm_signed);
        const bool no_pulses = (dir == 0);

        rpm_filtered = (RPM_FILTER_ALPHA * rpm_raw) +
                       ((1.0f - RPM_FILTER_ALPHA) * rpm_filtered);

        sys_state_t current_state;
        xSemaphoreTake(ipc->m_status, portMAX_DELAY);
        current_state = g_shared_status.state;
        xSemaphoreGive(ipc->m_status);

        if (current_state != SYS_RUNNING) {
            motor_hbridge_stop();
            pid_reset(&pid_ctrl);
            rpm_filtered = 0.0f;
            ramped_setpoint = 0.0f;
            stall_ticks = 0;
            stopped_ticks = 0;
            reversal_pending = false;
            continue;
        }

        if (xSemaphoreTake(ipc->m_params, 0) == pdTRUE) {
            local_params = g_shared_params;
            xSemaphoreGive(ipc->m_params);
            pid_ctrl.kp = local_params.kp;
            pid_ctrl.ki = local_params.ki;
            pid_ctrl.kd = local_params.kd;
            pid_ctrl.out_min = local_params.out_min;
            pid_ctrl.out_max = local_params.out_max;
        }

        if (local_params.direction_fwd != active_direction) {
            if (!reversal_pending) {
                pid_reset(&pid_ctrl);
                stopped_ticks = 0;
            }
            reversal_pending = true;
        } else {
            reversal_pending = false;
            stopped_ticks = 0;
        }
        pid_ctrl.out_min = reversal_pending ? 0.0f : local_params.out_min;
        pid_ctrl.out_max = local_params.out_max;

        const float requested_setpoint =
            reversal_pending ? 0.0f : local_params.setpoint_rpm;
        ramped_setpoint = ramp_toward(
            ramped_setpoint, requested_setpoint,
            SETPOINT_RAMP_RPM_PER_SEC * TS_SEC);

        if (reversal_pending && no_pulses &&
            rpm_filtered <= STOP_SPEED_THRESHOLD_RPM &&
            ramped_setpoint <= 0.0f) {
            stopped_ticks++;
        } else {
            stopped_ticks = 0;
        }

        if (reversal_pending && stopped_ticks >= STOP_CONFIRM_TICKS) {
            motor_hbridge_stop();
            active_direction = local_params.direction_fwd;
            reversal_pending = false;
            stopped_ticks = 0;
            pid_reset(&pid_ctrl);
        }

        float duty = pid_compute(&pid_ctrl, ramped_setpoint, rpm_filtered);
        if (ramped_setpoint <= 0.0f) {
            duty = 0.0f;
        }

        const bool motor_commanded = (!reversal_pending &&
                              ramped_setpoint >= ENC_FAULT_MIN_SP_RPM &&
                              duty >= ENC_FAULT_MIN_DUTY_PCT);
        const bool encoder_missing = (rpm_filtered < ENC_FAULT_MIN_RPM);

        if (motor_commanded && encoder_missing) {
            if (++stall_ticks >= ENC_FAULT_TICKS) {
                xEventGroupSetBits(ipc->evt_system, EVT_ENC_FAULT);
                motor_hbridge_stop();
                continue;
            }
        } else if (stall_ticks > 0) {
            stall_ticks--;  /* Decrementa gradualmente para que 1 pulso nao zere a contagem */
        }   

        if (duty <= 0.0f) {
            motor_hbridge_stop();
        } else {
            motor_hbridge_set_output(duty, active_direction ? +1 : -1);
        }

        telemetry_sample_t sample = {
            .rpm_measured = rpm_filtered,
            .rpm_setpoint = ramped_setpoint,
            .pid_output_pct = duty,
            .direction = dir,
            .state = current_state,
            .timestamp_ms = (uint32_t)(cycle_us / 1000),
            .loop_jitter_us = (int32_t)jitter
        };
        xQueueSend(ipc->q_telemetry, &sample, 0);
    }
}