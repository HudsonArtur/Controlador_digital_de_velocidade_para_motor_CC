idf_component_register(SRCS "src/wifi_manager.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_event esp_netif esp_wifi freertos params_manager)
