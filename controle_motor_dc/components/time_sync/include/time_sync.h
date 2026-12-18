/* Sincronização de tempo para o ESP32
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-16
 * Versão: 1.1
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <time.h>

#include "esp_err.h"

void time_sync_init(void);
bool time_sync_is_valid(void);
esp_err_t time_sync_format_utc(char *out, size_t out_len, time_t *epoch_out);
