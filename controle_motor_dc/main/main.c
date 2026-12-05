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

#include <stdio.h>              /* Biblioteca padrão de entrada e saída */
#include <inttypes.h>          /* Biblioteca de tipos inteiros para imprimir uint32_t */
#include "esp_log.h"            /* Biblioteca de logging */
#include "esp_partition.h"      /* Biblioteca de gerenciamento de partições */
#include "esp_system.h"         /* Biblioteca de sistema */
#include "esp_heap_caps.h"      /* Biblioteca de gerenciamento de memória */
#include "esp_timer.h"          /* Biblioteca de timer */
#include "esp_littlefs.h"       /* Biblioteca de sistema de arquivos LittleFS */
#include "freertos/FreeRTOS.h"  /* Biblioteca do FreeRTOS */
#include "freertos/task.h"      /* Biblioteca de tarefas */


#include "board_pins.h"         /* Mapeamento de pinos da placa */
#include "params_manager.h"     /* Biblioteca de gerenciamento de parâmetros */

static const char *TAG = "FASE0_CHECK";     /* Fase 0: configuração e arquitetura */

void app_main(void)
{
    ESP_LOGI(TAG, "=== Validacao da Fase 0: Configuracao e Arquitetura ===");

    /* 1. Verifica mapeamento de pinos */
    ESP_LOGI(TAG, "Ponte H (DRV8833) -> IN1: GPIO%d | IN2: GPIO%d | FAULT: GPIO%d",
             PIN_MOTOR_IN1, PIN_MOTOR_IN2, PIN_MOTOR_ULT);
    ESP_LOGI(TAG, "Encoder (PCNT)    -> A: GPIO%d | B: GPIO%d | Contagens/rev: %.1f",
             PIN_ENCODER_A, PIN_ENCODER_B, ENCODER_COUNTS_PER_REV);
    ESP_LOGI(TAG, "Local (RF14)      -> POT: GPIO%d | SH: GPIO%d | SAH: GPIO%d",
             PIN_LOCAL_POT, PIN_BTN_CW, PIN_BTN_CCW);
    ESP_LOGI(TAG, "OLED (I2C)        -> SDA: GPIO%d | SCL: GPIO%d | Addr: 0x%02X",
             PIN_OLED_SDA, PIN_OLED_SCL, OLED_I2C_ADDR);

    /* 2. Verifica carga de parametros padrao */
    control_params_t params;
    params_load_defaults(&params);
    params_sanitize(&params);

    ESP_LOGI(TAG, "PID Default -> Kp=%.2f Ki=%.2f Kd=%.2f | Out=[%.0f..%.0f]%%",
             params.kp, params.ki, params.kd, params.out_min, params.out_max);
    ESP_LOGI(TAG, "Estado inicial previsto: %s", sys_state_to_str(SYS_INIT));

    /* 3. Verifica se a tabela de particoes customizada (LittleFS) foi aplicada */
    const esp_partition_t *part = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "littlefs");

    if (part != NULL) {
        ESP_LOGI(TAG, "Particao 'littlefs' encontrada! Offset=0x%06" PRIx32 ", Tamanho=%" PRIu32 " KB",
                 part->address, part->size / 1024);
    } else {
        ESP_LOGE(TAG, "Particao 'littlefs' NAO encontrada! Configure partitions.csv no menuconfig.");
    }

    /* 4. Teste unitario do params_sanitize() com valores invalidos */
    control_params_t dirty = params;
    dirty.setpoint_rpm = 500.0f;
    dirty.kp           = -2.5f;
    dirty.out_min      = 80.0f;
    dirty.out_max      = 40.0f;
    params_sanitize(&dirty);
    ESP_LOGI(TAG, "Sanitize check -> SP=%.1f (esp: %.1f) | Kp=%.2f (esp: 0.00) | Out=[%.0f..%.0f]%%",
             dirty.setpoint_rpm, DEFAULT_MAX_RPM, dirty.kp, dirty.out_min, dirty.out_max);

    /* 5. Diagnostico inicial de memoria (baseline para CT04) */
    ESP_LOGI(TAG, "Heap livre: %" PRIu32 " B | Minimo: %" PRIu32 " B | Maior bloco: %u B",
             esp_get_free_heap_size(),
             esp_get_minimum_free_heap_size(),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    ESP_LOGI(TAG, "Stack livre (main_task): %u bytes | Tick RTOS: %" PRIu32 " ms",
             (unsigned)uxTaskGetStackHighWaterMark(NULL),
             (uint32_t)portTICK_PERIOD_MS);

    /* 6. Teste de determinismo de 10 ciclos de CONTROL_PERIOD_MS (10 ms) */
    TickType_t last_wake = xTaskGetTickCount();
    int64_t t_prev = esp_timer_get_time();
    int64_t dt_min = INT64_MAX, dt_max = 0;

    for (int i = 0; i < 10; i++) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
        int64_t t_now = esp_timer_get_time();
        int64_t dt = t_now - t_prev;
        t_prev = t_now;
        if (i > 0) { /* descarta primeira iteracao de sincronismo */
            if (dt < dt_min) dt_min = dt;
            if (dt > dt_max) dt_max = dt;
        }
    }
    ESP_LOGI(TAG, "Jitter Ts (%d ms) -> dt_min=%lld us | dt_max=%lld us",
             CONTROL_PERIOD_MS, dt_min, dt_max);

/* 7. Teste isolado do LittleFS: montar, gravar e ler arquivo */
    esp_vfs_littlefs_conf_t lfs_conf = {
        .base_path = "/littlefs",
        .partition_label = "littlefs",
        .format_if_mount_failed = true,
        .dont_mount = false,
    };

    esp_err_t ret = esp_vfs_littlefs_register(&lfs_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao montar LittleFS (%s)", esp_err_to_name(ret));
    } else {
        size_t total = 0, used = 0;
        esp_littlefs_info(lfs_conf.partition_label, &total, &used);
        ESP_LOGI(TAG, "LittleFS montado! Total=%u KB | Usado=%u KB",
                 (unsigned)(total / 1024), (unsigned)(used / 1024));

        FILE *f = fopen("/littlefs/teste.txt", "w");
        if (f != NULL) {
            fprintf(f, "Fase 0 LittleFS OK\n");
            fclose(f);
        }

        f = fopen("/littlefs/teste.txt", "r");
        if (f != NULL) {
            char linha[64] = {0};
            fgets(linha, sizeof(linha), f);
            fclose(f);
            ESP_LOGI(TAG, "Leitura do LittleFS: %s", linha);
        }

        esp_vfs_littlefs_unregister(lfs_conf.partition_label);
    }

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}