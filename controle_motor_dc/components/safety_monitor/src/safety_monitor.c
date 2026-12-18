/* Monitor de segurança para o ESP32
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-04
 * Versão: 1.0


*/


#include "safety_monitor.h"

#include <string.h>

#include "board_pins.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "motor_hbridge.h"

static void set_status(sys_ipc_t *ipc, sys_state_t state,
                       uint32_t fault_code, const char *message)
{
    sys_status_t status = {
        .state = state,
        .fault_code = fault_code,
        .timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000ULL),
    };
    strlcpy(status.fault_msg, message, sizeof(status.fault_msg));
    if (xSemaphoreTake(ipc->m_status, portMAX_DELAY) == pdTRUE) {
        g_shared_status = status;
        xSemaphoreGive(ipc->m_status);
    }
    xQueueSend(ipc->q_log, &status, 0);
    ESP_LOGI("safety", "State %d: %s", (int)state, message);
}

void task_supervisor(void *pvParameters)
{
    sys_ipc_t *ipc = pvParameters;
    bool initialized = false;

    while (true) {
        EventBits_t events = xEventGroupWaitBits(
            ipc->evt_system, EVT_ENC_FAULT | EVT_CMD_START | EVT_CMD_STOP,
            pdTRUE, pdFALSE, pdMS_TO_TICKS(100));

        if (!initialized) {
            set_status(ipc, SYS_IDLE, FAULT_NONE, "Ready");
            initialized = true;
        }
        if ((events & EVT_ENC_FAULT) != 0) {
            motor_stop();
            set_status(ipc, SYS_FAULT, FAULT_ENC_TIMEOUT, "Encoder timeout");
            continue;
        }
        if (PIN_HB_ULT != GPIO_NUM_NC && gpio_get_level(PIN_HB_ULT) == 0) {
            motor_stop();
            set_status(ipc, SYS_FAULT, FAULT_DRV_OVERCURR, "Motor driver fault");
            continue;
        }

        if ((events & EVT_CMD_STOP) != 0) {
            motor_stop();
            set_status(ipc, SYS_IDLE, FAULT_NONE, "Stopped");
        } else if ((events & EVT_CMD_START) != 0) {
            set_status(ipc, SYS_RUNNING, FAULT_NONE, "Running");
        }
    }
}
