/* Main Fase 2 (Etapa 3 – Base do Controle)
 *
 * Autores:
 * 
 * João Antônio Pedro Dimitri Farias Martins de Lima
 * 
 * && 
 * 
 * Hudson Artur de Lima Andrade
 * 
 * Data: 2026-12-05
 * Versão: 1.0
 * 
*/

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <inttypes.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board_pins.h"
#include "encoder_pcnt.h"
#include "motor_hbridge.h"

static const char *TAG = "FASE2_CT05";

/* === Configuracao do ensaio CT05 (50% -> 75% -> 50%, nos dois sentidos) === */
#define RPM_NOMINAL             170.0f
#define SETPOINT_LOW_RPM        (0.50f * RPM_NOMINAL) /* 85.0 RPM */
#define SETPOINT_HIGH_RPM       (0.75f * RPM_NOMINAL) /* 127.5 RPM */
#define SETPOINT_STAGE_COUNT    3
#define PRE_STEP_MS             1000    /* 1 s em repouso antes do degrau */
#define STEP_DURATION_MS        8000    /* 8 s em cada nivel de setpoint */
#define REVERSAL_TIMEOUT_MS     5000    /* Tempo maximo para confirmar a parada */
#define STOP_SPEED_THRESHOLD_RPM 5.0f
#define STOP_CONFIRM_MS         200
#define DIRECTION_CHECK_RPM     10.0f
#define DIRECTION_TEST_COUNT    2
#define CSV_DECIMATION          5       /* Imprime CSV a cada 5 ciclos (50 ms = 20 Hz) */

/* === Ganhos iniciais calculados para o motor 6V (K ~ 1.8 RPM/%, tau ~ 0.12 s) === */
#define PID_KP                  1.0f
#define PID_KI                  1.20f
#define PID_KD                  0.00f
#define PID_OUT_MIN             0.0f
#define PID_OUT_MAX             100.0f
#define RPM_FILTER_ALPHA        0.25f   /* Filtro EMA para suavizar quantizacao em 10 ms */

void app_main(void)
{
    ESP_LOGI(TAG, "=== Fase 2 (CT05): %.1f -> %.1f -> %.1f RPM nos dois sentidos ===",
             SETPOINT_LOW_RPM, SETPOINT_HIGH_RPM, SETPOINT_LOW_RPM);

    ESP_ERROR_CHECK(encoder_pcnt_init());
    ESP_ERROR_CHECK(motor_hbridge_init());

    /* Garante motor parado e referencia de delta limpa antes do ensaio */
    ESP_ERROR_CHECK(motor_hbridge_stop());
    vTaskDelay(pdMS_TO_TICKS(500));
    encoder_pcnt_read_rpm(1.0f, NULL, NULL);

    /* Estados internos do PID e do filtro */
    float integral   = 0.0f;
    float prev_err   = 0.0f;
    float rpm_filt   = 0.0f;

    /* Sequencia 50% -> 75% -> 50% repetida em cada sentido */
    const int8_t directions[DIRECTION_TEST_COUNT] = {+1, -1};
    const float setpoints[SETPOINT_STAGE_COUNT] = {
        SETPOINT_LOW_RPM, SETPOINT_HIGH_RPM, SETPOINT_LOW_RPM
    };
    float pv_max[DIRECTION_TEST_COUNT][SETPOINT_STAGE_COUNT] = {{0.0f}};
    float pv_min[DIRECTION_TEST_COUNT][SETPOINT_STAGE_COUNT] = {{0.0f}};
    bool pv_initialized[DIRECTION_TEST_COUNT][SETPOINT_STAGE_COUNT] = {{false}};
    int64_t last_out_band_ms[DIRECTION_TEST_COUNT][SETPOINT_STAGE_COUNT] = {{0}};
    float ss_sum[DIRECTION_TEST_COUNT][SETPOINT_STAGE_COUNT] = {{0.0f}};
    int ss_samples[DIRECTION_TEST_COUNT][SETPOINT_STAGE_COUNT] = {{0}};
    int64_t dt_min_us         = INT64_MAX;
    int64_t dt_max_us         = 0;
    bool fault_aborted        = false;
    bool direction_aborted    = false;
    bool stop_timeout         = false;
    bool reverse_wait_started = false;
    int stopped_samples       = 0;
    int64_t reverse_wait_start_ms = 0;
    int direction_index       = 0;
    int stage_index           = 0;
    int64_t stage_start_ms    = PRE_STEP_MS;
    const int stop_confirm_samples = STOP_CONFIRM_MS / CONTROL_PERIOD_MS;

    /* Cabecalho CSV pronto para copiar/salvar da UART */
    printf("\n=== CSV_START ===\n");
    printf("t_ms,direction,stage,sp_rpm,pv_rpm_signed,pwm_pct,err_mag_rpm,dt_us\n");

    const int total_cycles =
        (PRE_STEP_MS + (STEP_DURATION_MS * SETPOINT_STAGE_COUNT *
                        DIRECTION_TEST_COUNT) +
         REVERSAL_TIMEOUT_MS) / CONTROL_PERIOD_MS;
    TickType_t last_wake   = xTaskGetTickCount();
    int64_t t0_us          = esp_timer_get_time();
    int64_t t_prev_us      = t0_us;

    for (int cycle = 0; cycle <= total_cycles; cycle++) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));

        /* 1. Medicao exata do periodo real (dt) e jitter */
        int64_t t_now_us = esp_timer_get_time();
        int64_t dt_us    = t_now_us - t_prev_us;
        t_prev_us        = t_now_us;

        if (cycle > 0) {
            if (dt_us < dt_min_us) dt_min_us = dt_us;
            if (dt_us > dt_max_us) dt_max_us = dt_us;
        }

        float dt_s = (float)dt_us / 1000000.0f;
        if (dt_s < 0.001f) dt_s = (float)CONTROL_PERIOD_MS / 1000.0f;

        int64_t t_ms = (t_now_us - t0_us) / 1000LL;

        /* 2. Seguranca: checa falha no pino ULT da DRV8833 */
        if (motor_hbridge_is_fault()) {
            motor_hbridge_stop();
            fault_aborted = true;
            break;
        }

        /* 3. Leitura de velocidade (PCNT) + filtro EMA */
        float rpm_raw = 0.0f;
        ESP_ERROR_CHECK(encoder_pcnt_read_rpm(dt_s, &rpm_raw, NULL));
        rpm_filt = (RPM_FILTER_ALPHA * rpm_raw) + ((1.0f - RPM_FILTER_ALPHA) * rpm_filt);

        /* 4. Avanca 50% -> 75% -> 50%; so inverte o motor apos confirmar parada */
        if (t_ms >= PRE_STEP_MS &&
            stage_index < SETPOINT_STAGE_COUNT &&
            (t_ms - stage_start_ms) >= STEP_DURATION_MS) {
            if (stage_index < (SETPOINT_STAGE_COUNT - 1)) {
                stage_index++;
                stage_start_ms = t_ms;
            } else if (direction_index == 0) {
                stage_index = SETPOINT_STAGE_COUNT;
            } else {
                break;
            }
        }

        const bool waiting_to_reverse =
            (direction_index == 0 && stage_index == SETPOINT_STAGE_COUNT);
        if (waiting_to_reverse) {
            ESP_ERROR_CHECK(motor_hbridge_stop());
            if (!reverse_wait_started) {
                reverse_wait_started = true;
                reverse_wait_start_ms = t_ms;
            }
            integral = 0.0f;
            prev_err = 0.0f;

            if (fabsf(rpm_filt) <= STOP_SPEED_THRESHOLD_RPM) {
                stopped_samples++;
            } else {
                stopped_samples = 0;
            }

            if (stopped_samples >= stop_confirm_samples) {
                direction_index = 1;
                stage_index = 0;
                stage_start_ms = t_ms;
                integral = 0.0f;
                prev_err = 0.0f;
            } else if ((t_ms - reverse_wait_start_ms) >= REVERSAL_TIMEOUT_MS) {
                stop_timeout = true;
                break;
            }
        }

        const int test_index =
            (t_ms >= PRE_STEP_MS && !waiting_to_reverse) ? stage_index : -1;
        const int8_t direction =
            (test_index >= 0) ? directions[direction_index] : 0;
        const float sp =
            (test_index >= 0) ? setpoints[test_index] : 0.0f;
        const float rpm_magnitude = fabsf(rpm_filt);
        const float err = sp - rpm_magnitude;
        float pwm_pct = 0.0f;

        /* --- BLOCO PID (substitua por pid_compute() do seu componente, se desejar) --- */
        if (test_index >= 0) {
            if (rpm_magnitude > DIRECTION_CHECK_RPM &&
                (rpm_filt * (float)direction) < 0.0f) {
                ESP_ERROR_CHECK(motor_hbridge_stop());
                direction_aborted = true;
                ESP_LOGE(TAG, "Sentido do encoder diverge do comando (%d); ensaio abortado",
                         direction);
                break;
            }

            float p_term  = PID_KP * err;
            float i_next  = integral + (PID_KI * err * dt_s);
            float d_term  = PID_KD * ((err - prev_err) / dt_s);
            float u_unsat = p_term + i_next + d_term;

            /* Saturacao com anti-windup (clamping condicional) */
            if (u_unsat > PID_OUT_MAX) {
                pwm_pct = PID_OUT_MAX;
                if (err < 0.0f) integral = i_next;
            } else if (u_unsat < PID_OUT_MIN) {
                pwm_pct = PID_OUT_MIN;
                if (err > 0.0f) integral = i_next;
            } else {
                pwm_pct  = u_unsat;
                integral = i_next;
            }
            prev_err = err;
            ESP_ERROR_CHECK(motor_hbridge_set_output(pwm_pct, direction));
        } else {
            integral = 0.0f;
            prev_err = 0.0f;
            ESP_ERROR_CHECK(motor_hbridge_stop());
        }
        /* --- FIM DO BLOCO PID --- */

        /* 5. Coleta metricas da magnitude em cada sentido e etapa */
        if (test_index >= 0) {
            int64_t t_step_ms = t_ms - stage_start_ms;

            if (!pv_initialized[direction_index][test_index]) {
                pv_max[direction_index][test_index] = rpm_magnitude;
                pv_min[direction_index][test_index] = rpm_magnitude;
                pv_initialized[direction_index][test_index] = true;
            } else {
                if (rpm_magnitude > pv_max[direction_index][test_index]) {
                    pv_max[direction_index][test_index] = rpm_magnitude;
                }
                if (rpm_magnitude < pv_min[direction_index][test_index]) {
                    pv_min[direction_index][test_index] = rpm_magnitude;
                }
            }
            /* Faixa de acomodacao de +-2% */
            if (fabsf(rpm_magnitude - sp) > (0.02f * sp)) {
                last_out_band_ms[direction_index][test_index] = t_step_ms;
            }
            /* Media dos ultimos 2 s de cada etapa para erro estacionario */
            if (t_step_ms >= (STEP_DURATION_MS - 2000)) {
                ss_sum[direction_index][test_index] += rpm_magnitude;
                ss_samples[direction_index][test_index]++;
            }
        }

        /* 6. Envia linha CSV pela UART a cada 50 ms */
        if ((cycle % CSV_DECIMATION) == 0) {
            printf("%lld,%d,%d,%.1f,%.2f,%.2f,%.2f,%lld\n",
                   t_ms, direction, (test_index >= 0) ? (test_index + 1) : 0,
                   sp, rpm_filt, pwm_pct, err, dt_us);
        }
    }

    /* Finalizacao segura: para o motor */
    ESP_ERROR_CHECK(motor_hbridge_stop());
    printf("=== CSV_END ===\n\n");

    if (fault_aborted) {
        ESP_LOGE(TAG, "Ensaio abortado: falha detectada no pino ULT (DRV8833)!");
        return;
    }
    if (direction_aborted) {
        return;
    }
    if (stop_timeout) {
        ESP_LOGE(TAG, "Ensaio abortado: motor nao parou dentro de %d ms",
                 REVERSAL_TIMEOUT_MS);
        return;
    }

    /* 7. Relatorio independente para cada degrau e sentido */
    for (int direction = 0; direction < DIRECTION_TEST_COUNT; direction++) {
        const char *direction_name =
            (direction == 0) ? "HORARIO" : "ANTI-HORARIO";

        for (int stage = 0; stage < SETPOINT_STAGE_COUNT; stage++) {
            const float target = setpoints[stage];
            const float initial = (stage == 0) ? 0.0f : setpoints[stage - 1];
            const float pv_ss = (ss_samples[direction][stage] > 0)
                                ? (ss_sum[direction][stage] /
                                   (float)ss_samples[direction][stage])
                                : 0.0f;
            const float overshoot_rpm = (target > initial)
                                        ? (pv_max[direction][stage] - target)
                                        : (target - pv_min[direction][stage]);
            const float po_pct = (overshoot_rpm > 0.0f)
                                 ? (overshoot_rpm / target) * 100.0f
                                 : 0.0f;
            const float ess_pct = fabsf(target - pv_ss) / target * 100.0f;
            const float ts_s =
                (float)last_out_band_ms[direction][stage] / 1000.0f;

            ESP_LOGI(TAG, "=== RESUMO CT05: %s (%+d), etapa %d ===",
                     direction_name, directions[direction], stage + 1);
            ESP_LOGI(TAG, "Degrau: %.1f -> %.1f RPM | Pico: %.2f | Min: %.2f | Regime: %.2f RPM",
                     initial, target, pv_max[direction][stage],
                     pv_min[direction][stage], pv_ss);
            ESP_LOGI(TAG, "Ganhos: Kp=%.2f | Ki=%.2f | Kd=%.3f | Ts=%d ms",
                     PID_KP, PID_KI, PID_KD, CONTROL_PERIOD_MS);
            ESP_LOGI(TAG, "ts (2%%): %.2f s (meta < 6.00 s) -> %s",
                     ts_s, (ts_s < 6.0f) ? "APROVADO" : "AJUSTAR");
            ESP_LOGI(TAG, "PO%%    : %.2f %% (meta < 4.32 %%) -> %s",
                     po_pct, (po_pct < 4.32f) ? "APROVADO" : "AJUSTAR");
            ESP_LOGI(TAG, "e_ss   : %.2f %% (meta < 1.00 %) -> %s",
                     ess_pct, (ess_pct < 1.0f) ? "APROVADO" : "AJUSTAR");
        }
    }
    ESP_LOGI(TAG, "Jitter : dt_min=%lld us | dt_max=%lld us", dt_min_us, dt_max_us);
}