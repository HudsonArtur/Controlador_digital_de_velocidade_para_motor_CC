idf_component_register(
    SRCS "src/local_ui.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_adc esp_driver_gpio esp_timer board_pins
)