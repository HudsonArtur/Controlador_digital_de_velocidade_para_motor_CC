idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES board_pins pid params_manager esp_timer encoder_pcnt motor_hbridge
)
