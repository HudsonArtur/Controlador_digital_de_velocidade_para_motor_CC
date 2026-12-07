/* Main fase 1: Validacao da interface local (potenciometro, botoes e LEDs)
 *
 * Autor: João Antônio Pedro Dimitri Farias Martins de Lima
 * Data: 2026-12-03
 * Versão: 1.0
 *
*/

#include <stdio.h>              /* Biblioteca padrão de entrada e saída */
#include <stdint.h>
#include <stdbool.h>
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
#include "local_ui.h"




static const char *TAG = "FASE1_CT03";

#define TEST_MAX_RPM    170.0f

static const char *dir_to_str(int8_t dir)
{
    if (dir > 0) return "HORARIO (SH)";
    if (dir < 0) return "ANTI-HORARIO (SAH)";
    return "PARADO";
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Fase 1 (CT03 - Parte 1): Potenciometro + Botoes + LEDs ===");

    ESP_ERROR_CHECK(local_ui_init());

    int8_t active_dir = 0; /* Inicia parado (LEDs apagados) */
    ESP_ERROR_CHECK(local_ui_set_direction_leds(active_dir));

    while (1) {
        /* 1. Verifica clique nos botoes com debounce de 50 ms */
        local_btn_event_t ev = local_ui_poll_buttons();
        if (ev == LOCAL_BTN_CW_PRESSED) {
            active_dir = (active_dir == +1) ? 0 : +1;
            ESP_ERROR_CHECK(local_ui_set_direction_leds(active_dir));
            ESP_LOGI(TAG, "Botao BRANCO (SH) -> Sentido: %s", dir_to_str(active_dir));
        } else if (ev == LOCAL_BTN_CCW_PRESSED) {
            active_dir = (active_dir == -1) ? 0 : -1;
            ESP_ERROR_CHECK(local_ui_set_direction_leds(active_dir));
            ESP_LOGI(TAG, "Botao VERMELHO (SAH) -> Sentido: %s", dir_to_str(active_dir));
        }

        /* 2. Le o potenciometro e imprime apenas quando variar acima da histerese */
        int   pot_raw = 0;
        float pot_pct = 0.0f;
        float pot_rpm = 0.0f;
        bool  changed = false;

        ESP_ERROR_CHECK(local_ui_read_pot(TEST_MAX_RPM, &pot_raw, &pot_pct, &pot_rpm, &changed));
        if (changed) {
            ESP_LOGI(TAG, "POT -> Raw: %4d | %5.1f%% | Setpoint: %5.1f RPM | Dir: %s",
                     pot_raw, pot_pct, pot_rpm, dir_to_str(active_dir));
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}