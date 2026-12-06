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

/* === Configuracao do ensaio CT05 (0 -> 60% da RPM nominal) === */
#define RPM_NOMINAL             170.0f
#define STEP_SETPOINT_RPM       (0.60f * RPM_NOMINAL) /* 102.0 RPM */
#define PRE_STEP_MS             1000    /* 1 s em repouso antes do degrau */
#define STEP_DURATION_MS        8000    /* 8 s de captura apos o degrau */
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
    ESP_LOGI(TAG, "=== Fase 2 (CT05): Ensaio ao Degrau PID (0 -> %.1f RPM) ===",
             STEP_SETPOINT_RPM);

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

    /* Acumuladores de metricas do CT05 */
    float pv_max              = 0.0f;
    int64_t last_out_band_ms  = 0;
    float ss_sum              = 0.0f;
    int   ss_samples          = 0;
    int64_t dt_min_us         = INT64_MAX;
    int64_t dt_max_us         = 0;
    bool fault_aborted        = false;

    /* Cabecalho CSV pronto para copiar/salvar da UART */
    printf("\n=== CSV_START ===\n");
    printf("t_ms,sp_rpm,pv_rpm,pwm_pct,err_rpm,dt_us\n");

    const int total_cycles = (PRE_STEP_MS + STEP_DURATION_MS) / CONTROL_PERIOD_MS;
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

        /* 4. Define o degrau de referencia */
        float sp = (t_ms >= PRE_STEP_MS) ? STEP_SETPOINT_RPM : 0.0f;
        float err = sp - rpm_filt;
        float pwm_pct = 0.0f;

        /* --- BLOCO PID (substitua por pid_compute() do seu componente, se desejar) --- */
        if (sp > 0.0f) {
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
            ESP_ERROR_CHECK(motor_hbridge_set_output(pwm_pct, +1));
        } else {
            integral = 0.0f;
            prev_err = 0.0f;
            ESP_ERROR_CHECK(motor_hbridge_stop());
        }
        /* --- FIM DO BLOCO PID --- */

        /* 5. Coleta automatica de metricas durante o degrau */
        if (t_ms >= PRE_STEP_MS) {
            int64_t t_step_ms = t_ms - PRE_STEP_MS;

            if (rpm_filt > pv_max) {
                pv_max = rpm_filt;
            }
            /* Faixa de acomodacao de +-2% */
            if (fabsf(rpm_filt - sp) > (0.02f * sp)) {
                last_out_band_ms = t_step_ms;
            }
            /* Media dos ultimos 2 s (6000 a 8000 ms) para erro estacionario */
            if (t_step_ms >= (STEP_DURATION_MS - 2000)) {
                ss_sum += rpm_filt;
                ss_samples++;
            }
        }

        /* 6. Envia linha CSV pela UART a cada 50 ms */
        if ((cycle % CSV_DECIMATION) == 0) {
            printf("%lld,%.1f,%.2f,%.2f,%.2f,%lld\n",
                   t_ms, sp, rpm_filt, pwm_pct, err, dt_us);
        }
    }

    /* Finalizacao segura: para o motor */
    ESP_ERROR_CHECK(motor_hbridge_stop());
    printf("=== CSV_END ===\n\n");

    if (fault_aborted) {
        ESP_LOGE(TAG, "Ensaio abortado: falha detectada no pino ULT (DRV8833)!");
        return;
    }

    /* 7. Calculo e exibicao do relatorio automatico do CT05 */
    float pv_ss   = (ss_samples > 0) ? (ss_sum / (float)ss_samples) : 0.0f;
    float po_pct  = (pv_max > STEP_SETPOINT_RPM)
                    ? ((pv_max - STEP_SETPOINT_RPM) / STEP_SETPOINT_RPM) * 100.0f
                    : 0.0f;
    float ess_pct = fabsf(STEP_SETPOINT_RPM - pv_ss) / STEP_SETPOINT_RPM * 100.0f;
    float ts_s    = (float)last_out_band_ms / 1000.0f;

    ESP_LOGI(TAG, "=== RESUMO DO ENSAIO CT05 ===");
    ESP_LOGI(TAG, "Ganhos: Kp=%.2f | Ki=%.2f | Kd=%.3f | Ts=%d ms",
             PID_KP, PID_KI, PID_KD, CONTROL_PERIOD_MS);
    ESP_LOGI(TAG, "Setpoint: %.1f RPM | Pico: %.2f RPM | Regime: %.2f RPM",
             STEP_SETPOINT_RPM, pv_max, pv_ss);
    ESP_LOGI(TAG, "ts (2%%): %.2f s (meta < 6.00 s) -> %s",
             ts_s, (ts_s < 6.0f) ? "APROVADO" : "AJUSTAR");
    ESP_LOGI(TAG, "PO%%    : %.2f %% (meta < 4.32 %%) -> %s",
             po_pct, (po_pct < 4.32f) ? "APROVADO" : "AJUSTAR");
    ESP_LOGI(TAG, "e_ss   : %.2f %% (meta < 1.00 %%) -> %s",
             ess_pct, (ess_pct < 1.0f) ? "APROVADO" : "AJUSTAR");
    ESP_LOGI(TAG, "Jitter : dt_min=%lld us | dt_max=%lld us", dt_min_us, dt_max_us);
}