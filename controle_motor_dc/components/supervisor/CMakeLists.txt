idf_component_register(
    SRCS "src/supervisor.c"
    INCLUDE_DIRS "include"
    REQUIRES freertos esp_timer board_pins params_manager local_ui motor_hbridge
)