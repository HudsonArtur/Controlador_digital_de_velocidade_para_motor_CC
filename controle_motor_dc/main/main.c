/* Main fase 1: Validacao da ponte H DRV8833 com PWM 8,4V->6,0V
 *
 * Autor: João Antônio Pedro Dimitri Farias Martins de Lima
 * Data: 2026-12-03
 * Versão: 1.0
 *
*/

#include <stdio.h>              /* Biblioteca padrão de entrada e saída */
#include <inttypes.h>          /* Biblioteca de tipos inteiros para imprimir uint32_t */
#include "esp_log.h"            /* Biblioteca de logging */
//#include "esp_partition.h"      /* Biblioteca de gerenciamento de partições */
//#include "esp_system.h"         /* Biblioteca de sistema */
//#include "esp_heap_caps.h"      /* Biblioteca de gerenciamento de memória */
#include "esp_timer.h"          /* Biblioteca de timer */
//#include "esp_littlefs.h"       /* Biblioteca de sistema de arquivos LittleFS */
#include "freertos/FreeRTOS.h"  /* Biblioteca do FreeRTOS */
#include "freertos/task.h"      /* Biblioteca de tarefas */


#include "board_pins.h"         /* Mapeamento de pinos da placa */
#include "encoder_pcnt.h"       /* Biblioteca de leitura do encoder via PCNT */
#include "motor_hbridge.h"      /* Biblioteca de controle do motor via Ponte-H DRV8833 */
//#include "params_manager.h"   /* Biblioteca de gerenciamento de parâmetros */

static const char *TAG = "FASE1_CT02";

static void run_step_test(int8_t dir, const char *label)
{
    const float steps[] = {0.0f, 25.0f, 50.0f, 75.0f, 100.0f}; /* Degraus de velocidade */
    const int num_steps = sizeof(steps) / sizeof(steps[0]);

    ESP_LOGI(TAG, "--- Iniciando rampa de degraus: %s ---", label);

    for (int i = 0; i < num_steps; i++) {
        float cmd = steps[i];
        ESP_ERROR_CHECK(motor_hbridge_set_output(cmd, dir));

        /* Mantem cada degrau por 3 segundos, medindo RPM a cada 500 ms */
        int64_t t_prev = esp_timer_get_time();
        for (int k = 0; k < 6; k++) {
            vTaskDelay(pdMS_TO_TICKS(500));

            int64_t t_now = esp_timer_get_time();
            float dt_s = (float)(t_now - t_prev) / 1000000.0f;
            t_prev = t_now;

            float rpm = 0.0f;
            int8_t enc_dir = 0;
            ESP_ERROR_CHECK(encoder_pcnt_read_rpm(dt_s, &rpm, &enc_dir));
            bool fault = motor_hbridge_is_fault();

            ESP_LOGI(TAG, "[%s] Cmd=%5.1f%% | RPM=%+6.1f | EncDir=%+d | ULT_Fault=%s",
                     label, cmd, rpm, (int)enc_dir, fault ? "FALHA!" : "OK");

            if (fault) {
                ESP_LOGE(TAG, "Falha detectada no pino ULT! Parando motor.");
                motor_hbridge_stop();
                return;
            }
        }
    }

/* Parada obrigatoria antes de inverter o sentido */
    ESP_ERROR_CHECK(motor_hbridge_stop());
    ESP_LOGI(TAG, "Motor parado (pausa de seguranca de 2 s)...");
    vTaskDelay(pdMS_TO_TICKS(2000));

    /* Descarta pulsos acumulados por inercia durante a pausa */
    encoder_pcnt_read_rpm(1.0f, NULL, NULL);
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Fase 1 (CT02): Ponte H DRV8833 + PWM 8,4V->6,0V ===");

    ESP_ERROR_CHECK(encoder_pcnt_init());
    ESP_ERROR_CHECK(motor_hbridge_init());

    while (1) {
        run_step_test(+1, "HORARIO");
        run_step_test(-1, "ANTI-HORARIO");
    }
}