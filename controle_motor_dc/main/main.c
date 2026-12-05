/* Main fase 1: Validacao do encoder PCNT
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
#include "params_manager.h"     /* Biblioteca de gerenciamento de parâmetros */

static const char *TAG = "FASE1_CT01";

void app_main(void)
{
    ESP_LOGI(TAG, "=== Fase 1 (CT01): Validacao do Encoder PCNT ===");

    ESP_ERROR_CHECK(encoder_pcnt_init());

    int64_t t_prev = esp_timer_get_time();

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(500));     /* Delay de 500 ms */

        int64_t t_now = esp_timer_get_time();               /* Obtém o tempo atual */
        float dt_s = (float)(t_now - t_prev) / 1000000.0f;  /* Calcula o intervalo de tempo em segundos */
        t_prev = t_now;                                     /* Atualiza o tempo anterior */

        int32_t count = 0;                                  /* Inicializa a contagem */
        float rpm = 0.0f;                                   /* Inicializa a velocidade em RPM */
        int8_t dir = 0;                                     /* Inicializa a direção do movimento*/

        ESP_ERROR_CHECK(encoder_pcnt_get_count(&count));
        ESP_ERROR_CHECK(encoder_pcnt_read_rpm(dt_s, &rpm, &dir));

        ESP_LOGI(TAG, "Contagem: %+" PRId32 " | RPM: %+6.1f | Dir: %+d",
                 count, rpm, (int)dir);
    }
}