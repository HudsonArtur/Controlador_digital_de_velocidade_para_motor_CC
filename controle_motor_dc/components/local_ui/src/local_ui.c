#include "local_ui.h"
#include "board_pins.h"

#include <stdlib.h>
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "LOCAL_UI";

/* Parametros de filtragem do ADC e debounce dos botoes (CT03) */
#define POT_OVERSAMPLING        16      /* Media de 16 leituras por ciclo */
#define POT_HYSTERESIS_RAW      25      /* Banda morta (~0,6% da escala) contra jitter */
#define POT_SNAP_LOW_RAW        30      /* Abaixo disso fixa em 0 */
#define POT_SNAP_HIGH_RAW       4065    /* Acima disso fixa em 4095 */
#define BTN_DEBOUNCE_US         50000LL /* 50 ms de tempo minimo estavel */

typedef struct {
    gpio_num_t pin;
    int        last_raw;
    int        stable_level;
    int64_t    last_change_us;
} btn_debounce_t;

static bool                      s_initialized    = false;
static adc_oneshot_unit_handle_t s_adc1_handle    = NULL;
static int                       s_pot_stable_raw = -1;
static btn_debounce_t            s_btn_cw;
static btn_debounce_t            s_btn_ccw;

static bool update_button_debounce(btn_debounce_t *btn, int64_t now_us)
{
    int raw = gpio_get_level(btn->pin);

    if (raw != btn->last_raw) {
        btn->last_raw       = raw;
        btn->last_change_us = now_us;
    }

    if ((now_us - btn->last_change_us) >= BTN_DEBOUNCE_US) {
        if (raw != btn->stable_level) {
            btn->stable_level = raw;
            /* Ativo em LOW: dispara evento apenas na transicao solto (1) -> pressionado (0) */
            if (btn->stable_level == 0) {
                return true;
            }
        }
    }
    return false;
}

esp_err_t local_ui_init(void)
{
    if (s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err;

    /* 1. Configura ADC1 Oneshot para o potenciometro (GPIO 34 = ADC1_CH6) */
    adc_oneshot_unit_init_cfg_t adc_unit_cfg = {
        .unit_id = ADC_LOCAL_POT_UNIT,
    };
    err = adc_oneshot_new_unit(&adc_unit_cfg, &s_adc1_handle);
    if (err != ESP_OK) return err;

    adc_oneshot_chan_cfg_t adc_chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT, /* 12 bits (0..4095) */
        .atten    = ADC_ATTEN_DB_12,      /* Faixa completa ate ~3,3 V */
    };
    err = adc_oneshot_config_channel(s_adc1_handle, ADC_LOCAL_POT_CHANNEL, &adc_chan_cfg);
    if (err != ESP_OK) return err;

    /* 2. Configura botoes SH (GPIO 32) e SAH (GPIO 33) com pull-up interno */
    gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << PIN_BTN_CW) | (1ULL << PIN_BTN_CCW),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    err = gpio_config(&btn_cfg);
    if (err != ESP_OK) return err;

    /* 3. Configura LEDs SH (GPIO 25) e SAH (GPIO 13) como saida, iniciando apagados */
    gpio_config_t led_cfg = {
        .pin_bit_mask = (1ULL << PIN_LED_CW) | (1ULL << PIN_LED_CCW),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    err = gpio_config(&led_cfg);
    if (err != ESP_OK) return err;

    gpio_set_level(PIN_LED_CW, 0);
    gpio_set_level(PIN_LED_CCW, 0);

    /* 4. Inicializa estados do debounce */
    int64_t now_us = esp_timer_get_time();
    s_btn_cw = (btn_debounce_t){
        .pin            = PIN_BTN_CW,
        .last_raw       = gpio_get_level(PIN_BTN_CW),
        .stable_level   = gpio_get_level(PIN_BTN_CW),
        .last_change_us = now_us,
    };
    s_btn_ccw = (btn_debounce_t){
        .pin            = PIN_BTN_CCW,
        .last_raw       = gpio_get_level(PIN_BTN_CCW),
        .stable_level   = gpio_get_level(PIN_BTN_CCW),
        .last_change_us = now_us,
    };

    s_pot_stable_raw = -1;
    s_initialized    = true;

    ESP_LOGI(TAG, "Interface local iniciada (POT=GPIO%d, SH=GPIO%d, SAH=GPIO%d, LEDs=GPIO%d/%d)",
             PIN_LOCAL_POT, PIN_BTN_CW, PIN_BTN_CCW, PIN_LED_CW, PIN_LED_CCW);
    return ESP_OK;
}

esp_err_t local_ui_read_pot(float max_rpm, int *out_raw, float *out_pct, float *out_rpm, bool *changed)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    int32_t sum = 0;
    for (int i = 0; i < POT_OVERSAMPLING; i++) {
        int sample = 0;
        esp_err_t err = adc_oneshot_read(s_adc1_handle, ADC_LOCAL_POT_CHANNEL, &sample);
        if (err != ESP_OK) return err;
        sum += sample;
    }

    int avg_raw = (int)(sum / POT_OVERSAMPLING);

    /* Ajuste fino nas extremidades para garantir 0% e 100% exatos */
    if (avg_raw <= POT_SNAP_LOW_RAW) {
        avg_raw = 0;
    } else if (avg_raw >= POT_SNAP_HIGH_RAW) {
        avg_raw = 4095;
    }

    bool has_changed = false;
    if (s_pot_stable_raw < 0) {
        s_pot_stable_raw = avg_raw;
        has_changed = true;
    } else if (abs(avg_raw - s_pot_stable_raw) >= POT_HYSTERESIS_RAW ||
               ((avg_raw == 0 || avg_raw == 4095) && avg_raw != s_pot_stable_raw)) {
        s_pot_stable_raw = avg_raw;
        has_changed = true;
    }

    float pct = ((float)s_pot_stable_raw / 4095.0f) * 100.0f;
    float rpm = (pct / 100.0f) * max_rpm;

    if (out_raw) *out_raw = s_pot_stable_raw;
    if (out_pct) *out_pct = pct;
    if (out_rpm) *out_rpm = rpm;
    if (changed) *changed = has_changed;

    return ESP_OK;
}

local_btn_event_t local_ui_poll_buttons(void)
{
    if (!s_initialized) {
        return LOCAL_BTN_NONE;
    }

    int64_t now_us = esp_timer_get_time();

    if (update_button_debounce(&s_btn_cw, now_us)) {
        return LOCAL_BTN_CW_PRESSED;
    }
    if (update_button_debounce(&s_btn_ccw, now_us)) {
        return LOCAL_BTN_CCW_PRESSED;
    }

    return LOCAL_BTN_NONE;
}

esp_err_t local_ui_set_direction_leds(int8_t dir)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (dir > 0) {
        gpio_set_level(PIN_LED_CW, 1);
        gpio_set_level(PIN_LED_CCW, 0);
    } else if (dir < 0) {
        gpio_set_level(PIN_LED_CW, 0);
        gpio_set_level(PIN_LED_CCW, 1);
    } else {
        gpio_set_level(PIN_LED_CW, 0);
        gpio_set_level(PIN_LED_CCW, 0);
    }
    return ESP_OK;
}