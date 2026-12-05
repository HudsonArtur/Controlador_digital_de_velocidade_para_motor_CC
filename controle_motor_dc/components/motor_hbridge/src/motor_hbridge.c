// components/motor_hbridge/src/motor_hbridge.c
#include "motor_hbridge.h"
#include "driver/ledc.h"

static gpio_num_t s_in1, s_in2, s_nslp;
static bool s_forward = true;
static uint32_t s_current_duty = 0;
static bool s_driver_sleeping = false;

static void apply_outputs(void) {
    // Resolução 10-bit (0..1023)
    uint32_t raw_duty = (s_current_duty * 1023) / 100;
    uint32_t d1 = s_forward ? raw_duty : 0;
    uint32_t d2 = s_forward ? 0 : raw_duty;

    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, d1);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, d2);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

esp_err_t motor_hb_init(gpio_num_t in1, gpio_num_t in2, gpio_num_t nslp) {
    s_in1 = in1; s_in2 = in2; s_nslp = nslp;

    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 20000, // 20 kHz (acima da faixa audível)
        .clk_cfg = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    ledc_channel_config_t ch0 = {
        .gpio_num = s_in1, .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0, .duty = 0
    };
    ledc_channel_config_t ch1 = {
        .gpio_num = s_in2, .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_1, .timer_sel = LEDC_TIMER_0, .duty = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch0));
    ESP_ERROR_CHECK(ledc_channel_config(&ch1));

    if (s_nslp != GPIO_NUM_NC) {
        gpio_set_direction(s_nslp, GPIO_MODE_OUTPUT);
        gpio_set_level(s_nslp, 1);
        s_driver_sleeping = false;
    }
    return ESP_OK;
}

void motor_set_direction(bool forward) {
    if (s_forward != forward) {
        s_current_duty = 0;
        apply_outputs();
        s_forward = forward;
        apply_outputs();
    }
}

void motor_hb_update_duty(uint32_t duty_pct) {
    duty_pct = (duty_pct > 100) ? 100 : duty_pct;
    if (duty_pct > 0 && s_nslp != GPIO_NUM_NC && s_driver_sleeping) {
        gpio_set_level(s_nslp, 1);
        s_driver_sleeping = false;
        s_current_duty = 0;
        apply_outputs();
        return;
    }

    s_current_duty = duty_pct;
    apply_outputs();
}

void motor_stop(void) {
    s_current_duty = 0;
    apply_outputs();
    if (s_nslp != GPIO_NUM_NC) {
        gpio_set_level(s_nslp, 0);
        s_driver_sleeping = true;
    }
}