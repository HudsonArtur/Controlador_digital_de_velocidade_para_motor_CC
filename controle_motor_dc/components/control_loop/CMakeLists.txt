idf_component_register(SRCS "src/control_loop.c"
                       INCLUDE_DIRS "include"
                       REQUIRES board_pins encoder_pcnt motor_hbridge params_manager pid esp_timer freertos)

                     
