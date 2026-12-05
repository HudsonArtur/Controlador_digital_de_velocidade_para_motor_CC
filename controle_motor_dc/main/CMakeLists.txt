idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES board_pins control_loop params_manager esp_partition esp_timer
)