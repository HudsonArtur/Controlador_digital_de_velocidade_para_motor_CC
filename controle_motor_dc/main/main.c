/* Main final: Tarefas FreeRTOS, FSM de supervisão, PID, seguranca e interface local (OLED + botoes)
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-17
 * Versão: 1.9
 *
*/

#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board_pins.h"
#include "control_types.h"
#include "params_manager.h"
#include "encoder_pcnt.h"
#include "motor_hbridge.h"
#include "local_ui.h"
#include "display_oled.h"
#include "control_loop.h"
#include "supervisor.h"
#include "nvs_flash.h"
#include "wifi_manager.h"
#include "app_mqtt.h" 
#include "storage.h"

/* Substitua pelos dados da sua rede Wi-Fi 2.4 GHz */
#define WIFI_SSID       "artur" /* Colocar SSID da rede */
#define WIFI_PASS       "H.Artur1234" /* Colocar senha da rede */

static const char *TAG = "MAIN_FASE3";

/* Objeto IPC estatico para permanecer valido durante toda a execucao das tasks */
static sys_ipc_t s_ipc;

/* Tarefa de baixa prioridade (Core 0): atualiza OLED a cada 250 ms */
static void task_display(void *pvParameters)
{
    sys_ipc_t *ipc = (sys_ipc_t *)pvParameters;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(DISPLAY_PERIOD_MS);

    telemetry_sample_t latest = {0};

    while (1) {
        vTaskDelayUntil(&last_wake, period);

        /* Bloco 3.1: drena q_telemetry para manter a amostra mais recente.
         * (No Bloco 3.2, task_comm consumira q_telemetry e atualizara um snapshot.) */
        telemetry_sample_t rx;
        app_mqtt_get_latest_telemetry(&latest);

        sys_status_t status;
        xSemaphoreTake(ipc->m_status, portMAX_DELAY);
        status = g_shared_status;
        xSemaphoreGive(ipc->m_status);

        control_params_t params;
        xSemaphoreTake(ipc->m_params, portMAX_DELAY);
        params = g_shared_params;
        xSemaphoreGive(ipc->m_params);

        uint32_t uptime_s = (uint32_t)(esp_timer_get_time() / 1000000ULL);

        if (status.state == SYS_FAULT) {
            display_oled_clear();
            display_oled_draw_text(0, 0, "!!! FALHA ATIVA !!!");
            display_oled_draw_text(1, 0, "--------------------");
            display_oled_draw_text(3, 0, status.fault_msg);
            display_oled_draw_text(5, 0, "LIGUE 8.4V E CLIQUE");
            display_oled_draw_text(6, 0, "SH OU SAH P/ RESET");
            display_oled_refresh();
        } else {
            float  sp  = params.setpoint_rpm;
            float  pv  = (status.state == SYS_RUNNING) ? latest.rpm_measured : 0.0f;
            int8_t dir = (status.state == SYS_RUNNING)
                         ? (params.direction_fwd ? +1 : -1)
                         : 0;

            display_oled_show_status(sys_state_to_str(status.state), sp, pv, dir, uptime_s);
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Fase 3 (Bloco 3.1): FreeRTOS + FSM + PID + Seguranca ===");
    
    /* 0. NVS obrigatoria para o driver Wi-Fi do ESP32 */
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    ESP_ERROR_CHECK(storage_init());

    /* 1. Inicializa estado e parametros globais protegidos */
    params_load_defaults(&g_shared_params);
    g_shared_params.setpoint_rpm  = 102.0f; /* 60% de 170 RPM para teste inicial */
    g_shared_params.direction_fwd = true;
    g_shared_params.mode          = CTRL_MODE_LOCAL;
    control_params_t saved_params;
    esp_err_t params_err = storage_load_params(&saved_params);
    if (params_err == ESP_OK) {
        saved_params.mode = CTRL_MODE_LOCAL;
        g_shared_params = saved_params;
        ESP_LOGI(TAG, "Saved control parameters restored");
    } else if (params_err != ESP_ERR_NOT_FOUND) {
        ESP_LOGE(TAG, "Saved parameters unavailable; using defaults: %s",
                 esp_err_to_name(params_err));
    }
    params_sanitize(&g_shared_params);

    memset(&g_shared_status, 0, sizeof(g_shared_status));
    g_shared_status.state = SYS_INIT;

    /* 2. Inicializa todos os drivers de hardware da Fase 1 */
    ESP_ERROR_CHECK(encoder_pcnt_init());
    ESP_ERROR_CHECK(motor_hbridge_init());
    ESP_ERROR_CHECK(local_ui_init());
    ESP_ERROR_CHECK(display_oled_init());

    /* 3. Cria primitivas de IPC do FreeRTOS (Tabela 3) */
    s_ipc.m_params    = xSemaphoreCreateMutex();
    s_ipc.m_status    = xSemaphoreCreateMutex();
    s_ipc.evt_system  = xEventGroupCreate();
    s_ipc.q_telemetry = xQueueCreate(QUEUE_TELEMETRY_LEN, sizeof(telemetry_sample_t));
    s_ipc.q_cmd       = xQueueCreate(QUEUE_CMD_LEN, sizeof(control_cmd_t));
    s_ipc.q_log       = xQueueCreate(QUEUE_LOG_LEN, sizeof(system_log_entry_t));

    configASSERT(s_ipc.m_params    != NULL);
    configASSERT(s_ipc.m_status    != NULL);
    configASSERT(s_ipc.evt_system  != NULL);
    configASSERT(s_ipc.q_telemetry != NULL);
    configASSERT(s_ipc.q_cmd       != NULL);
    configASSERT(s_ipc.q_log       != NULL);

    /* 4. Cria as tarefas respeitando prioridades e separacao por nucleo */
    xTaskCreatePinnedToCore(task_control,    "task_control",    TASK_CONTROL_STACK,
                            &s_ipc, TASK_CONTROL_PRIO,    &s_ipc.h_task_control, 1); /* Core 1: tempo real */
    xTaskCreatePinnedToCore(task_supervisor, "task_supervisor", TASK_SUPERVISOR_STACK,
                            &s_ipc, TASK_SUPERVISOR_PRIO, NULL, 0); /* Core 0: supervisao */
    xTaskCreatePinnedToCore(task_display,    "task_display",    TASK_DISPLAY_STACK,
                            &s_ipc, TASK_DISPLAY_PRIO,    NULL, 0); /* Core 0: OLED */
    xTaskCreatePinnedToCore(task_storage, "task_storage", TASK_STORAGE_STACK,
                            &s_ipc, TASK_STORAGE_PRIO, NULL, 0); /* Core 0: LittleFS/CSV */
    ESP_ERROR_CHECK(wifi_manager_init(&s_ipc, WIFI_SSID, WIFI_PASS));
    xTaskCreatePinnedToCore(task_comm, "task_comm", TASK_COMM_STACK,
                            &s_ipc, TASK_COMM_PRIO, NULL, 0); /* Core 0: rede/MQTT */

    ESP_LOGI(TAG, "Tarefas FreeRTOS iniciadas. Aguardando comando SH/SAH.");
}