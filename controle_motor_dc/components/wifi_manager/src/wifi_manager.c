#include "wifi_manager.h"

#include "esp_log.h"
#include "freertos/task.h"

static const char *TAG = "comm";

void wifi_manager_init(sys_ipc_t *ipc)
{
    (void)ipc;
    ESP_LOGW(TAG, "Wi-Fi is not configured; communication remains local");
}

void task_comm(void *pvParameters)
{
    sys_ipc_t *ipc = pvParameters;
    telemetry_sample_t sample;

    while (true) {
        if (xQueueReceive(ipc->q_telemetry, &sample, pdMS_TO_TICKS(1000)) == pdTRUE) {
            ESP_LOGI(TAG, "RPM %.1f / %.1f, duty %.1f%%, jitter %ld us",
                     (double)sample.rpm_measured,
                     (double)sample.rpm_setpoint,
                     (double)sample.pid_output_pct,
                     (long)sample.loop_jitter_us);
        }
    }
}
