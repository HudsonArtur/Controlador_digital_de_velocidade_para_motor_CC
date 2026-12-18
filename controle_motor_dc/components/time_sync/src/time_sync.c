/* Execução de sincronização de tempo para o ESP32
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-16
 * Versão: 1.1
 */



#include "time_sync.h"

#include <stdlib.h>

#include "esp_log.h"
#include "esp_netif_sntp.h"

static const char *TAG = "time_sync";
static bool s_initialized;

void time_sync_init(void)
{
    if (s_initialized) {
        return;
    }

    setenv("TZ", "BRT3", 1);
    tzset();

    const esp_sntp_config_t config = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    esp_err_t err = esp_netif_sntp_init(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SNTP init failed: %s", esp_err_to_name(err));
        return;
    }
    s_initialized = true;
    ESP_LOGI(TAG, "SNTP iniciado; o relogio do sistema/RTC interno sera ajustado ao sincronizar");
}

bool time_sync_is_valid(void)
{
    time_t now = time(NULL);
    return now >= (time_t)1735689600; /* 2025-01-01 UTC */
}

esp_err_t time_sync_format_utc(char *out, size_t out_len, time_t *epoch_out)
{
    if (out == NULL || out_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!time_sync_is_valid()) {
        return ESP_ERR_INVALID_STATE;
    }

    time_t now = time(NULL);
    struct tm utc = {0};
    if (gmtime_r(&now, &utc) == NULL ||
        strftime(out, out_len, "%Y-%m-%dT%H:%M:%SZ", &utc) == 0) {
        return ESP_FAIL;
    }
    if (epoch_out != NULL) {
        *epoch_out = now;
    }
    return ESP_OK;
}
