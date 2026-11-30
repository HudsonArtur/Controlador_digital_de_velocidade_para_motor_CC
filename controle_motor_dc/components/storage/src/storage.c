#include "storage.h"

#include <stdio.h>

#include "esp_littlefs.h"
#include "esp_log.h"
#include "freertos/task.h"

#define STORAGE_PATH "/littlefs"
#define STORAGE_PARTITION "littlefs"
#define PARAMS_PATH STORAGE_PATH "/control_params.bin"
#define PARAMS_VERSION 1U

static const char *TAG = "storage";

typedef struct {
    uint32_t version;
    control_params_t params;
} stored_params_t;

esp_err_t storage_init(void)
{
    const esp_vfs_littlefs_conf_t config = {
        .base_path = STORAGE_PATH,
        .partition_label = STORAGE_PARTITION,
        .format_if_mount_failed = false,
    };
    esp_err_t err = esp_vfs_littlefs_register(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LittleFS mount failed: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t storage_load_params(control_params_t *params)
{
    if (params == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    FILE *file = fopen(PARAMS_PATH, "rb");
    if (file == NULL) {
        ESP_LOGW(TAG, "No saved settings; using defaults");
        return ESP_ERR_NOT_FOUND;
    }

    stored_params_t stored;
    size_t read_count = fread(&stored, sizeof(stored), 1, file);
    int extra = fgetc(file);
    int close_result = fclose(file);
    if (read_count != 1 || extra != EOF || close_result != 0 ||
        stored.version != PARAMS_VERSION ||
        stored.params.out_min > stored.params.out_max) {
        ESP_LOGE(TAG, "Saved settings are invalid or unreadable");
        return ESP_FAIL;
    }

    *params = stored.params;
    return ESP_OK;
}

esp_err_t storage_save_params(const control_params_t *params)
{
    if (params == NULL || params->out_min > params->out_max) {
        return ESP_ERR_INVALID_ARG;
    }

    const stored_params_t stored = {
        .version = PARAMS_VERSION,
        .params = *params,
    };
    FILE *file = fopen(PARAMS_PATH, "wb");
    if (file == NULL) {
        ESP_LOGE(TAG, "Could not open settings file");
        return ESP_FAIL;
    }

    size_t written = fwrite(&stored, sizeof(stored), 1, file);
    int close_result = fclose(file);
    if (written != 1 || close_result != 0) {
        ESP_LOGE(TAG, "Could not write settings file");
        return ESP_FAIL;
    }
    return ESP_OK;
}

void task_storage(void *pvParameters)
{
    sys_ipc_t *ipc = pvParameters;
    control_params_t params;

    while (true) {
        if (xQueueReceive(ipc->q_cmd, &params, portMAX_DELAY) == pdTRUE) {
            if (xSemaphoreTake(ipc->m_params, portMAX_DELAY) != pdTRUE) {
                ESP_LOGE(TAG, "Could not lock parameter mutex");
                continue;
            }
            g_shared_params = params;
            xSemaphoreGive(ipc->m_params);

            esp_err_t err = storage_save_params(&params);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "Saving parameters failed: %s", esp_err_to_name(err));
            }
        }
    }
}
