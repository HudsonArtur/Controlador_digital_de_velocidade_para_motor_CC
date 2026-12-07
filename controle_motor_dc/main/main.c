/* Main fase 1: Validacao do display oled
 * Autor: João Antônio Pedro Dimitri Farias Martins de Lima
 * Data: 2026-12-07
 * Versão: 1.0
 *
*/

#include <stdio.h>
#include <stdint.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board_pins.h"
#include "local_ui.h"
#include "display_oled.h"

static const char *TAG = "FASE1_CT03_OLED";

void app_main(void)
{
    ESP_LOGI(TAG, "=== Fase 1 (CT03 - Parte 2): Validacao do Display OLED ===");

    ESP_ERROR_CHECK(local_ui_init());
    ESP_ERROR_CHECK(display_oled_init());

    int8_t active_dir = 0;
    ESP_ERROR_CHECK(local_ui_set_direction_leds(active_dir));

    int64_t last_refresh_us = 0;

    while (1) {
        /* 1. Polling dos botoes a cada 20 ms */
        local_btn_event_t ev = local_ui_poll_buttons();
        bool force_redraw = false;

        if (ev == LOCAL_BTN_CW_PRESSED) {
            active_dir = (active_dir == +1) ? 0 : +1;
            ESP_ERROR_CHECK(local_ui_set_direction_leds(active_dir));
            ESP_LOGI(TAG, "SH pressionado -> dir=%d", (int)active_dir);
            force_redraw = true;
        } else if (ev == LOCAL_BTN_CCW_PRESSED) {
            active_dir = (active_dir == -1) ? 0 : -1;
            ESP_ERROR_CHECK(local_ui_set_direction_leds(active_dir));
            ESP_LOGI(TAG, "SAH pressionado -> dir=%d", (int)active_dir);
            force_redraw = true;
        }

        /* 2. Atualiza o OLED a cada 250 ms (DISPLAY_PERIOD_MS) ou no clique */
        int64_t now_us = esp_timer_get_time();
        if (force_redraw || (now_us - last_refresh_us) >= (DISPLAY_PERIOD_MS * 1000LL)) {
            last_refresh_us = now_us;
            uint32_t uptime_s = (uint32_t)(now_us / 1000000LL);
            const char *state_str = (active_dir == 0) ? "IDLE" : "RUN";
            float sp_sim = (active_dir == 0) ? 0.0f : 102.0f;

            ESP_ERROR_CHECK(display_oled_show_status(state_str, sp_sim, 0.0f, active_dir, uptime_s));
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}