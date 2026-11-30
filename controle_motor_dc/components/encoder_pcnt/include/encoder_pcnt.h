#pragma once

#include <stdint.h>
#include "driver/gpio.h"
#include "esp_err.h"

esp_err_t encoder_init(gpio_num_t pin_a, gpio_num_t pin_b);
uint32_t encoder_read_and_reset(void);
int8_t encoder_get_direction(void);
