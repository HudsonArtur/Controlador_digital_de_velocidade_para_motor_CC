idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES board_pins params_manager encoder_pcnt motor_hbridge
                             control_loop pid storage wifi_manager time_sync
                             safety_monitor display_oled)
