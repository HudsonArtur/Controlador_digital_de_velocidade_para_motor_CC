idf_component_register(
    SRCS "src/encoder_pcnt.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_pcnt esp_driver_gpio board_pins
)
