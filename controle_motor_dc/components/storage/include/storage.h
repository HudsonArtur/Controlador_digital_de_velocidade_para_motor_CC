/* Biblioteca de armazenamento de parâmetros e logs para o ESP32
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-14
 * Versão: 1.1

*/


#pragma once

#include <stddef.h>

#include "control_types.h"
#include "esp_err.h"

esp_err_t storage_init(void);
esp_err_t storage_load_params(control_params_t *params);
esp_err_t storage_save_params(const control_params_t *params);
esp_err_t storage_append_log(const system_log_entry_t *entry);
esp_err_t storage_log_size(size_t *size_out);
esp_err_t storage_read_log(size_t offset, void *buffer, size_t capacity,
                           size_t *bytes_read);
void task_storage(void *pvParameters);
