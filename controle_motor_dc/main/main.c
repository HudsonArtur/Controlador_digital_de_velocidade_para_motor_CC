// main/main.c
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "board_pins.h"
#include "control_types.h"
#include "encoder_pcnt.h"
#include "motor_hbridge.h"
#include "storage.h"
#include "wifi_manager.h"
#include "time_sync.h"
#include "control_loop.h"
#include "safety_monitor.h"
#include "display_oled.h"

static sys_ipc_t s_ipc;

void app_main(void) {
    // 1. Montar LittleFS e carregar parâmetros (Kp, Ki, Kd, limites)
    ESP_ERROR_CHECK(storage_init());
    storage_load_params(&g_shared_params);

    // 2. Configurar PCNT, LEDC e GPIOs da Ponte H
    ESP_ERROR_CHECK(encoder_init(PIN_ENC_A, PIN_ENC_B));
    ESP_ERROR_CHECK(motor_hb_init(PIN_HB_IN1, PIN_HB_IN2, PIN_HB_NSLP));
    gpio_set_direction(PIN_HB_ULT, GPIO_MODE_INPUT);

    // 3. Criar Primitivas FreeRTOS (Tabela 3)
    s_ipc.q_telemetry = xQueueCreate(10, sizeof(telemetry_sample_t));
    s_ipc.q_log       = xQueueCreate(32, sizeof(sys_status_t));
    s_ipc.q_cmd       = xQueueCreate(8,  sizeof(control_params_t));
    s_ipc.m_params    = xSemaphoreCreateMutex();
    s_ipc.m_status    = xSemaphoreCreateMutex();
    s_ipc.evt_system  = xEventGroupCreate();

    // 4. Conectar Wi-Fi, sincronizar NTP e iniciar Web/MQTT
    wifi_manager_init(&s_ipc);
    time_sync_init();

    // 5. Disparar Tasks FreeRTOS conforme prioridades da Tabela 2
    xTaskCreatePinnedToCore(task_control,    "task_control",    4096, &s_ipc, 10, &s_ipc.h_task_control, 1);
    xTaskCreatePinnedToCore(task_supervisor, "task_supervisor", 3072, &s_ipc,  8, NULL, 1);
    xTaskCreatePinnedToCore(task_comm,       "task_comm",       8192, &s_ipc,  5, NULL, 0);
    xTaskCreatePinnedToCore(task_storage,    "task_storage",    4096, &s_ipc,  3, &s_ipc.h_task_storage, 0);
    xTaskCreatePinnedToCore(task_display,    "task_display",    2048, &s_ipc,  2, NULL, 0);
}
