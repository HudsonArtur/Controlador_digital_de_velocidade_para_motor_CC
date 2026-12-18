/* Execução de armazenamento de parâmetros e logs para o ESP32
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-14
 * Versão: 1.1
 */


#include "storage.h"

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "esp_partition.h"
#include "esp_littlefs.h"
#include "esp_log.h"
#include "board_pins.h"
#include "freertos/task.h"
#include "params_manager.h"
#include "time_sync.h"

#define STORAGE_PATH "/littlefs"
#define STORAGE_PARTITION "littlefs"
#define PARAMS_PATH STORAGE_PATH "/control_params.bin"
#define PARAMS_TEMP_PATH STORAGE_PATH "/control_params.tmp"
#define LOG_PATH STORAGE_PATH "/system_log.csv"
#define PARAMS_VERSION 1U
#define PARAMS_SAVE_DEBOUNCE_MS 3000U  /* Gravação a cada 3s (3000 ms) para evitar jitter e desgaste no armazenamento */

static const char *TAG = "storage";
static SemaphoreHandle_t s_log_mutex;

typedef struct {
    uint32_t version;
    control_params_t params;
} stored_params_t;

static bool params_are_valid(const control_params_t *params)
{
    return params != NULL &&
           isfinite(params->setpoint_rpm) &&
           isfinite(params->kp) && isfinite(params->ki) && isfinite(params->kd) &&
           isfinite(params->out_min) && isfinite(params->out_max) &&
           params->setpoint_rpm >= 0.0f && params->setpoint_rpm <= DEFAULT_MAX_RPM &&
           params->kp >= 0.0f && params->ki >= 0.0f && params->kd >= 0.0f &&
           params->out_min >= 0.0f && params->out_max <= 100.0f &&
           params->out_min <= params->out_max &&
           (params->mode == CTRL_MODE_LOCAL || params->mode == CTRL_MODE_REMOTE);
}

static bool params_equal(const control_params_t *a, const control_params_t *b)
{
    return a->setpoint_rpm == b->setpoint_rpm &&
           a->kp == b->kp && a->ki == b->ki && a->kd == b->kd &&
           a->out_min == b->out_min && a->out_max == b->out_max &&
           a->direction_fwd == b->direction_fwd && a->mode == b->mode;
}

esp_err_t storage_init(void)
{
    if (s_log_mutex == NULL) {
        s_log_mutex = xSemaphoreCreateMutex();
        if (s_log_mutex == NULL) {
            ESP_LOGE(TAG, "Could not create CSV log mutex");
            return ESP_ERR_NO_MEM;
        }
    }

    const esp_vfs_littlefs_conf_t config = {
        .base_path = STORAGE_PATH,
        .partition_label = STORAGE_PARTITION,
        .format_if_mount_failed = false,
    };
    esp_err_t err = esp_vfs_littlefs_register(&config);
    if (err == ESP_OK) {
        return ESP_OK;
    }

    const esp_partition_t *partition =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                 ESP_PARTITION_SUBTYPE_ANY,
                                 STORAGE_PARTITION);
    if (partition == NULL) {
        ESP_LOGE(TAG, "LittleFS partition not found");
        return err;
    }

    uint8_t probe[16];
    esp_err_t read_err = esp_partition_read(partition, 0, probe, sizeof(probe));
    if (read_err != ESP_OK) {
        ESP_LOGE(TAG, "Could not inspect LittleFS partition: %s",
                 esp_err_to_name(read_err));
        return read_err;
    }
    bool is_blank = true;
    for (size_t i = 0; i < sizeof(probe); ++i) {
        if (probe[i] != 0xFF) {
            is_blank = false;
            break;
        }
    }
    if (!is_blank) {
        ESP_LOGE(TAG, "LittleFS mount failed on non-empty partition; refusing to format");
        return err;
    }

    ESP_LOGW(TAG, "Formatting new, blank LittleFS partition");
    err = esp_littlefs_format(STORAGE_PARTITION);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LittleFS format failed: %s", esp_err_to_name(err));
        return err;
    }
    err = esp_vfs_littlefs_register(&config);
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
        stored.version != PARAMS_VERSION || !params_are_valid(&stored.params)) {
        ESP_LOGE(TAG, "Saved settings are invalid or unreadable");
        return ESP_FAIL;
    }

    *params = stored.params;
    return ESP_OK;
}

esp_err_t storage_save_params(const control_params_t *params)
{
    if (!params_are_valid(params)) {
        return ESP_ERR_INVALID_ARG;
    }

    const stored_params_t stored = {
        .version = PARAMS_VERSION,
        .params = *params,
    };
    FILE *file = fopen(PARAMS_TEMP_PATH, "wb");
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
    if (rename(PARAMS_TEMP_PATH, PARAMS_PATH) != 0) {
        ESP_LOGE(TAG, "Could not atomically replace settings file");
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t append_log_locked(const system_log_entry_t *entry)
{
    char timestamp[24];
    esp_err_t err = time_sync_format_utc(timestamp, sizeof(timestamp), NULL);
    if (err != ESP_OK) {
        return err;
    }

    FILE *file = fopen(LOG_PATH, "a+");
    if (file == NULL) {
        ESP_LOGE(TAG, "Could not open CSV log");
        return ESP_FAIL;
    }

    if (fseek(file, 0, SEEK_END) != 0) {
        fclose(file);
        ESP_LOGE(TAG, "Could not seek CSV log");
        return ESP_FAIL;
    }
    long file_size = ftell(file);
    if (file_size < 0) {
        fclose(file);
        ESP_LOGE(TAG, "Could not inspect CSV log");
        return ESP_FAIL;
    }
    bool write_header = (file_size == 0);
    int result = 0;
    if (write_header) {
        result = fprintf(file, "timestamp_utc,uptime_ms,state,fault_code,event\n");
    }
    if (result >= 0) {
        result = fprintf(file, "%s,%lu,%s,%lu,%s\n",
                         timestamp,
                         (unsigned long)entry->timestamp_ms,
                         sys_state_to_str(entry->state),
                         (unsigned long)entry->fault_code,
                         entry->event);
    }

    int flush_result = fflush(file);
    int close_result = fclose(file);
    if (result < 0 || flush_result != 0 || close_result != 0) {
        ESP_LOGE(TAG, "Could not append CSV log entry");
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t storage_append_log(const system_log_entry_t *entry)
{
    if (entry == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_log_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_log_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_FAIL;
    }

    esp_err_t err = append_log_locked(entry);
    xSemaphoreGive(s_log_mutex);
    return err;
}

esp_err_t storage_log_size(size_t *size_out)
{
    if (size_out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_log_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_log_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_FAIL;
    }

    FILE *file = fopen(LOG_PATH, "rb");
    if (file == NULL) {
        int file_errno = errno;
        xSemaphoreGive(s_log_mutex);
        if (file_errno == ENOENT) {
            return ESP_ERR_NOT_FOUND;
        }
        ESP_LOGE(TAG, "Could not open CSV log for reading");
        return ESP_FAIL;
    }

    esp_err_t err = ESP_OK;
    if (fseek(file, 0, SEEK_END) != 0) {
        err = ESP_FAIL;
    } else {
        long file_size = ftell(file);
        if (file_size < 0) {
            err = ESP_FAIL;
        } else {
            *size_out = (size_t)file_size;
        }
    }
    if (fclose(file) != 0) {
        err = ESP_FAIL;
    }
    xSemaphoreGive(s_log_mutex);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not determine CSV log size");
    }
    return err;
}

esp_err_t storage_read_log(size_t offset, void *buffer, size_t capacity,
                           size_t *bytes_read)
{
    if ((buffer == NULL && capacity > 0) || bytes_read == NULL ||
        offset > (size_t)LONG_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_log_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_log_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_FAIL;
    }

    FILE *file = fopen(LOG_PATH, "rb");
    if (file == NULL) {
        int file_errno = errno;
        xSemaphoreGive(s_log_mutex);
        if (file_errno == ENOENT) {
            return ESP_ERR_NOT_FOUND;
        }
        ESP_LOGE(TAG, "Could not open CSV log for reading");
        return ESP_FAIL;
    }

    *bytes_read = 0;
    esp_err_t err = ESP_OK;
    if (fseek(file, (long)offset, SEEK_SET) != 0) {
        err = ESP_FAIL;
    } else if (capacity > 0) {
        *bytes_read = fread(buffer, 1, capacity, file);
        if (ferror(file)) {
            err = ESP_FAIL;
        }
    }
    if (fclose(file) != 0) {
        err = ESP_FAIL;
    }
    xSemaphoreGive(s_log_mutex);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Could not read CSV log");
    }
    return err;
}

void task_storage(void *pvParameters)
{
    sys_ipc_t *ipc = pvParameters;
    control_params_t last_saved = {0};
    control_params_t candidate  = {0};
    bool have_saved_params = false;
    bool dirty             = false;
    bool have_pending_log  = false;
    bool warned_unsynced   = false;
    system_log_entry_t pending_log;
    TickType_t last_change = xTaskGetTickCount();

    /* Captura os parametros ja carregados no boot para evitar gravacao redundante */
    if (xSemaphoreTake(ipc->m_params, pdMS_TO_TICKS(100)) == pdTRUE) {
        last_saved = g_shared_params;
        candidate  = g_shared_params;
        have_saved_params = true;
        xSemaphoreGive(ipc->m_params);
    }

    while (true) {
        if (!have_pending_log && ipc->q_log != NULL) {
            have_pending_log =
                (xQueueReceive(ipc->q_log, &pending_log, pdMS_TO_TICKS(100)) == pdTRUE);
        } else {
            vTaskDelay(pdMS_TO_TICKS(100));
        }

        TickType_t now = xTaskGetTickCount();
        control_params_t params;
        if (xSemaphoreTake(ipc->m_params, pdMS_TO_TICKS(100)) == pdTRUE) {
            params = g_shared_params;
            xSemaphoreGive(ipc->m_params);

            if (!have_saved_params || !params_equal(&params, &candidate)) {
                candidate   = params;
                last_change = now;
                dirty       = !have_saved_params || !params_equal(&candidate, &last_saved);
            }

            if (dirty && (now - last_change) >= pdMS_TO_TICKS(PARAMS_SAVE_DEBOUNCE_MS)) {
                esp_err_t err = storage_save_params(&candidate);
                if (err == ESP_OK) {
                    last_saved        = candidate;
                    have_saved_params = true;
                    dirty             = false;
                    ESP_LOGI(TAG, "Control parameters saved");
                } else {
                    ESP_LOGE(TAG, "Saving parameters failed: %s", esp_err_to_name(err));
                    last_change = now; /* Evita loop imediato de erro a cada 100 ms */
                }
            }
        } else {
            ESP_LOGE(TAG, "Could not lock parameter mutex");
        }

        if (have_pending_log) {
            esp_err_t err = storage_append_log(&pending_log);
            if (err == ESP_OK) {
                have_pending_log = false;
                warned_unsynced = false;
            } else if (err == ESP_ERR_INVALID_STATE) {
                if (!warned_unsynced) {
                    ESP_LOGW(TAG, "CSV entries are queued until NTP time is valid");
                    warned_unsynced = true;
                }
            } else {
                ESP_LOGE(TAG, "CSV log write failed: %s", esp_err_to_name(err));
                have_pending_log = false;
            }
        }
    }
}