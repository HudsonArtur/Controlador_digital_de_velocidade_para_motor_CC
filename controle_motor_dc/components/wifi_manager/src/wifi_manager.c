/* A REVISAR */

#include "wifi_manager.h"

#include <string.h>
#include <stdlib.h>
#include <time.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_sntp.h"
#include "esp_wifi.h"

static const char *TAG = "WIFI_MANAGER";
static sys_ipc_t  *s_ipc = NULL;
static bool        s_sntp_started = false;

static void start_sntp_once(void)
{
    if (s_sntp_started) {
        return;
    }
    setenv("TZ", "BRT3", 1);
    tzset();

    esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "pool.ntp.org");
    esp_sntp_init();
    s_sntp_started = true;
    ESP_LOGI(TAG, "SNTP iniciado (pool.ntp.org, TZ=BRT3)");
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    (void)arg;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_ipc && s_ipc->evt_system) {
            xEventGroupClearBits(s_ipc->evt_system, EVT_WIFI_OK);
        }
        ESP_LOGW(TAG, "Wi-Fi desconectado. Tentando reconectar...");
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Wi-Fi conectado! IP: " IPSTR, IP2STR(&event->ip_info.ip));
        if (s_ipc && s_ipc->evt_system) {
            xEventGroupSetBits(s_ipc->evt_system, EVT_WIFI_OK);
        }
        start_sntp_once();
    }
}

esp_err_t wifi_manager_init(sys_ipc_t *ipc, const char *ssid, const char *password)
{
    if (!ipc || !ssid) {
        return ESP_ERR_INVALID_ARG;
    }
    s_ipc = ipc;

    esp_err_t err = esp_netif_init();
    if (err != ESP_OK) return err;

    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;

    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&cfg);
    if (err != ESP_OK) return err;

    err = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL);
    if (err != ESP_OK) return err;

    err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL);
    if (err != ESP_OK) return err;

    wifi_config_t wifi_cfg = {0};
    strncpy((char *)wifi_cfg.sta.ssid, ssid, sizeof(wifi_cfg.sta.ssid) - 1);
    if (password) {
        strncpy((char *)wifi_cfg.sta.password, password, sizeof(wifi_cfg.sta.password) - 1);
    }

    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK) return err;

    err = esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg);
    if (err != ESP_OK) return err;

    return esp_wifi_start();

    err = esp_wifi_start();
    if (err != ESP_OK) return err;

    return esp_wifi_set_ps(WIFI_PS_NONE);
}


