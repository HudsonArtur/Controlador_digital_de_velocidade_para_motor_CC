// components/control_loop/src/control_loop.c
#include "control_loop.h"
#include "encoder_pcnt.h"
#include "motor_hbridge.h"
#include "pid.h"
#include "esp_timer.h"

#define TS_MS               10
#define TS_SEC              (TS_MS / 1000.0f)
#define PULSES_PER_REV      (11.0f * 4.0f * 30.0f) // Ajustar fator de redução do motor
#define LPF_ALPHA           0.35f                  // Coeficiente do filtro digital (RF02)

void task_control(void *pvParameters) {
    sys_ipc_t *ipc = (sys_ipc_t *)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(TS_MS);

    pid_t pid_ctrl = { .ts = TS_SEC };
    control_params_t local_params;
    float rpm_filtered = 0.0f;
    uint32_t stall_ticks = 0;

    // Carrega ganhos iniciais
    xSemaphoreTake(ipc->m_params, portMAX_DELAY);
    local_params = g_shared_params;
    xSemaphoreGive(ipc->m_params);
    pid_init(&pid_ctrl, &local_params);

    while (1) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // 1. Leitura atômica do PCNT (RF01, RNF03)
        uint32_t pulses = encoder_read_and_reset();
        int8_t dir = encoder_get_direction();

        // 2. Conversão para RPM e filtragem digital (RF02)
        float rpm_raw = ((float)pulses / PULSES_PER_REV) * (60.0f / TS_SEC);
        rpm_filtered = (LPF_ALPHA * rpm_raw) + ((1.0f - LPF_ALPHA) * rpm_filtered);

        // 3. Verifica estado da FSM e notificações de emergência (RF12, RF13)
        sys_state_t current_state;
        xSemaphoreTake(ipc->m_status, portMAX_DELAY);
        current_state = g_shared_status.state;
        xSemaphoreGive(ipc->m_status);

        if (current_state != SYS_RUNNING) {
            motor_stop();
            pid_reset(&pid_ctrl);
            rpm_filtered = 0.0f;
            stall_ticks = 0;
            continue;
        }

        // 4. Obtém cópia segura dos parâmetros (Mutex m_params)
        if (xSemaphoreTake(ipc->m_params, 0) == pdTRUE) {
            local_params = g_shared_params;
            xSemaphoreGive(ipc->m_params);
            pid_ctrl.kp = local_params.kp;
            pid_ctrl.ki = local_params.ki;
            pid_ctrl.kd = local_params.kd;
        }

        // 5. Executa PID + Anti-Windup (RF03, RF04)
        float duty = pid_compute(&pid_ctrl, local_params.setpoint_rpm, rpm_filtered);

        // 6. Detecção de falha do encoder sob esforço (RF12)
        if (duty > 25.0f && pulses == 0) {
            if (++stall_ticks >= 25) { // 250 ms sem pulsos com duty > 25%
                xEventGroupSetBits(ipc->evt_system, EVT_ENC_FAULT);
                motor_stop();
                continue;
            }
        } else {
            stall_ticks = 0;
        }

        // 7. Atuação na Ponte H (RF05)
        motor_set_direction(local_params.direction_fwd);
        motor_hb_update_duty((uint32_t)duty);

        // 8. Enfileira telemetria sem bloquear a malha (RNF04)
        telemetry_sample_t sample = {
            .rpm_measured = rpm_filtered,
            .rpm_setpoint = local_params.setpoint_rpm,
            .pid_output_pct = duty,
            .direction = dir,
            .state = current_state,
            .timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000ULL)
        };
        xQueueSend(ipc->q_telemetry, &sample, 0);
    }
}