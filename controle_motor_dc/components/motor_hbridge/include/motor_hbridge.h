#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_err.h"

esp_err_t motor_hb_init(gpio_num_t in1, gpio_num_t in2, gpio_num_t nslp);
void motor_set_direction(bool forward);
void motor_hb_update_duty(uint32_t duty_pct);
void motor_stop(void);
