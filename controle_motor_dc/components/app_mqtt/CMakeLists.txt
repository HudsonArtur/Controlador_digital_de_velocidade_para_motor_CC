idf_component_register(
    SRCS "src/app_mqtt.c"
    INCLUDE_DIRS "include"
    REQUIRES freertos esp_event esp_wifi board_pins params_manager motor_hbridge storage
)