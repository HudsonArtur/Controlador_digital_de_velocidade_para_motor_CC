/* A REVISAR */

#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include "esp_err.h"
#include "control_types.h"

/* Inicializa Wi-Fi em modo STA (com reconexao automatica) e SNTP. Sinaliza EVT_WIFI_OK em ipc->evt_system ao obter IP. */
esp_err_t wifi_manager_init(sys_ipc_t *ipc, const char *ssid, const char *password);

#endif /* WIFI_MANAGER_H */
