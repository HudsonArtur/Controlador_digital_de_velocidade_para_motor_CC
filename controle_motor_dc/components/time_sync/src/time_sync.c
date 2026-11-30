#include "time_sync.h"

#include "esp_log.h"
#include "esp_netif_sntp.h"

void time_sync_init(void)
{
    const esp_sntp_config_t config = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    esp_err_t err = esp_netif_sntp_init(&config);
    if (err != ESP_OK) {
        ESP_LOGE("time_sync", "SNTP init failed: %s", esp_err_to_name(err));
    }
}
