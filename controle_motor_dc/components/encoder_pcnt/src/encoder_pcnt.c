// components/encoder_pcnt/src/encoder_pcnt.c
#include "encoder_pcnt.h"
#include "driver/pulse_cnt.h"
#include <stdlib.h>

static pcnt_unit_handle_t s_pcnt_unit = NULL;
static volatile int8_t s_last_dir = 1;

esp_err_t encoder_init(gpio_num_t pin_a, gpio_num_t pin_b) {
    pcnt_unit_config_t unit_cfg = {
        .high_limit = 30000,
        .low_limit = -30000,
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &s_pcnt_unit));

    // Filtro de glitch por hardware (rejeita ruído < 1 us)
    pcnt_glitch_filter_config_t filter_cfg = { .max_glitch_ns = 1000 };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(s_pcnt_unit, &filter_cfg));

    pcnt_chan_config_t chan_a_cfg = { .edge_gpio_num = pin_a, .level_gpio_num = pin_b };
    pcnt_channel_handle_t chan_a = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(s_pcnt_unit, &chan_a_cfg, &chan_a));

    pcnt_chan_config_t chan_b_cfg = { .edge_gpio_num = pin_b, .level_gpio_num = pin_a };
    pcnt_channel_handle_t chan_b = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(s_pcnt_unit, &chan_b_cfg, &chan_b));

    // Quadratura 4x
    pcnt_channel_set_edge_action(chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_channel_set_edge_action(chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    ESP_ERROR_CHECK(pcnt_unit_enable(s_pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(s_pcnt_unit));
    return pcnt_unit_start(s_pcnt_unit);
}

uint32_t encoder_read_and_reset(void) {
    int count = 0;
    pcnt_unit_get_count(s_pcnt_unit, &count);
    pcnt_unit_clear_count(s_pcnt_unit);

    if (count > 0) s_last_dir = 1;
    else if (count < 0) s_last_dir = -1;

    return (uint32_t)abs(count);
}

int8_t encoder_get_direction(void) {
    return s_last_dir;
}