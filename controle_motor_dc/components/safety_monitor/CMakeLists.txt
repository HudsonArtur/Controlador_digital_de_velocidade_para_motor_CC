idf_component_register(SRCS "src/safety_monitor.c"
                       INCLUDE_DIRS "include"
                       REQUIRES board_pins esp_driver_gpio esp_timer freertos motor_hbridge params_manager)
