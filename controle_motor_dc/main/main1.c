#include <stdio.h>
#include "esp_log.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board_pins.h"
#include "params_manager.h"

static const char *TAG = "FASE0_CHECK";

void app_main(void)
{
    ESP_LOGI(TAG, "=== Validacao da Fase 0: Configuracao e Arquitetura ===");

    /* 1. Verifica mapeamento de pinos */
    ESP_LOGI(TAG, "Ponte H (DRV8833) -> IN1: GPIO%d | IN2: GPIO%d | FAULT: GPIO%d",
             PIN_MOTOR_IN1, PIN_MOTOR_IN2, PIN_MOTOR_FAULT);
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

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}