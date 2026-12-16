#pragma once

#include "control_types.h"
#include "esp_err.h"

esp_err_t storage_init(void);
esp_err_t storage_load_params(control_params_t *params);
esp_err_t storage_save_params(const control_params_t *params);
esp_err_t storage_append_log(const system_log_entry_t *entry);
void task_storage(void *pvParameters);
