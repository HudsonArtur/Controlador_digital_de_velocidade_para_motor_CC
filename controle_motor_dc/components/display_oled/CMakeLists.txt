idf_component_register(
    SRCS "src/display_oled.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_i2c board_pins
)