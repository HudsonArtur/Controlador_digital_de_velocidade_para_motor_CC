#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <time.h>

#include "esp_err.h"

void time_sync_init(void);
bool time_sync_is_valid(void);
esp_err_t time_sync_format_utc(char *out, size_t out_len, time_t *epoch_out);
