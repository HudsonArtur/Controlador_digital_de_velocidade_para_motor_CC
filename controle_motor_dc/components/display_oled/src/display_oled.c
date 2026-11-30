#include "display_oled.h"

#include "esp_log.h"
#include "freertos/task.h"

void task_display(void *pvParameters)
{
    sys_ipc_t *ipc = pvParameters;
    sys_status_t status;

    while (true) {
        if (xSemaphoreTake(ipc->m_status, portMAX_DELAY) == pdTRUE) {
            status = g_shared_status;
            xSemaphoreGive(ipc->m_status);
            ESP_LOGI("display", "State %d, fault 0x%lx: %s",
                     (unsigned long)status.state,
                     (unsigned long)status.fault_code,
                     status.fault_msg);
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
