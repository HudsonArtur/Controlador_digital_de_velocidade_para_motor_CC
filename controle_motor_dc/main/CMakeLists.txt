idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES board_pins params_manager esp_partition esp_timer nvs_flash encoder_pcnt motor_hbridge local_ui display_oled 
    pid control_loop supervisor wifi_manager app_mqtt storage
)
