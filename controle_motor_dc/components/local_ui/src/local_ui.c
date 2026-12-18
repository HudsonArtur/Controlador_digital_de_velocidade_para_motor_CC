/* Execução de interface local (potenciômetro, botões e LEDs) para o controle de velocidade do motor CC
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-06
 * Versão: 1.0
*/

#include "local_ui.h"       /* Biblioteca de interface local */
#include "board_pins.h"     /* Definições de pinos da placa */

#include <stdlib.h>                 /* Biblioteca padrão de funções */
#include "driver/gpio.h"            /* Driver GPIO */
#include "esp_adc/adc_oneshot.h"    /* Driver ADC Oneshot */
#include "esp_log.h"                /* Biblioteca de log */
#include "esp_timer.h"              /* Biblioteca de timer */

static const char *TAG = "LOCAL_UI";

/* Filtragem do ADC e debounce dos botoes */
#define POT_OVERSAMPLING        64      /* 64 leituras por ciclo, media, evitar ruído */
#define POT_HYSTERESIS_RAW      45      /* Uma nova leitura precisa mudar 45 unidades para ser considerada válida */
#define POT_SNAP_LOW_RAW        30      /* Abaixo do valor fixa em 0 */
#define POT_SNAP_HIGH_RAW       4065    /* Acima do valor fixa em 4095 */
#define BTN_DEBOUNCE_US         50000LL /* 50 ms de debounce, LL = long long */

/* Estrutura do debounce dos botoes */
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

/* Atualiza o debounce para um botao */
static bool update_button_debounce(btn_debounce_t *btn, int64_t now_us)
{
    int raw = gpio_get_level(btn->pin);     /* Leitura elétrica do pino atual */

    if (raw != btn->last_raw) {             /* Leitura atual -> Leitura anterior */
        btn->last_raw       = raw;
        btn->last_change_us = now_us;       /* Marca o instante de tempo */
    }

    if ((now_us - btn->last_change_us) >= BTN_DEBOUNCE_US) {
        if (raw != btn->stable_level) {             /* Estado estável do botão*/
            btn->stable_level = raw;                /* Atribui o novo nível estável */
            
            if (btn->stable_level == 0) {           /* Ativo na borda de descida */
                return true;
            }
        }
    }
    return false;
}

esp_err_t local_ui_init(void)
{   /* Inicializa a interface local */
    if (s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err;

    /* 1. ADC1 para o potenciometro (GPIO 34 = ADC1_CH6) */
    adc_oneshot_unit_init_cfg_t adc_unit_cfg = {
        .unit_id = ADC_LOCAL_POT_UNIT,
    };
    err = adc_oneshot_new_unit(&adc_unit_cfg, &s_adc1_handle);
    if (err != ESP_OK) return err;

    adc_oneshot_chan_cfg_t adc_chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,   /* 12 bits (0..4095) */
        .atten    = ADC_ATTEN_DB_12,        /* 0 a 3,3 V */
    };
    err = adc_oneshot_config_channel(s_adc1_handle, ADC_LOCAL_POT_CHANNEL, &adc_chan_cfg);
    if (err != ESP_OK) return err;

    /* 2. Botoes SH (GPIO 32) e SAH (GPIO 33) com pull-up  */
    gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << PIN_BTN_CW) | (1ULL << PIN_BTN_CCW),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    err = gpio_config(&btn_cfg);
    if (err != ESP_OK) return err;

    /* 3. LEDs associados aos botões, LED SH (GPIO 25) e SAH (GPIO 13) como saida, iniciando apagados */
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

    /* 4. Estados do debounce */
    int64_t now_us = esp_timer_get_time();
    s_btn_cw = (btn_debounce_t){            /* Sentido Horário (SH)*/
        .pin            = PIN_BTN_CW,
        .last_raw       = gpio_get_level(PIN_BTN_CW),
        .stable_level   = gpio_get_level(PIN_BTN_CW),
        .last_change_us = now_us,
    };
    s_btn_ccw = (btn_debounce_t){           /* Sentido Anti-Horário (SAH)*/
        .pin            = PIN_BTN_CCW,
        .last_raw       = gpio_get_level(PIN_BTN_CCW),
        .stable_level   = gpio_get_level(PIN_BTN_CCW),
        .last_change_us = now_us,
    };

    s_pot_stable_raw = -1;
    s_initialized    = true;
    /* Log para confirmação */
    ESP_LOGI(TAG, "Interface local iniciada (POT=GPIO%d, SH=GPIO%d, SAH=GPIO%d, LEDs=GPIO%d/%d)",
             PIN_LOCAL_POT, PIN_BTN_CW, PIN_BTN_CCW, PIN_LED_CW, PIN_LED_CCW);
    return ESP_OK;
}
/* Leitura do potenciômetro */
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
    /* Média */
    int avg_raw = (int)(sum / POT_OVERSAMPLING);

    /* Ajuste nos fundos de escala */
    if (avg_raw <= POT_SNAP_LOW_RAW) {
        avg_raw = 0;
    } else if (avg_raw >= POT_SNAP_HIGH_RAW) {
        avg_raw = 4095;
    }

    /* Lógica de histerese */
    bool has_changed = false;
    if (s_pot_stable_raw < 0) {
        s_pot_stable_raw = avg_raw;
        has_changed = true;
    } else if (abs(avg_raw - s_pot_stable_raw) >= POT_HYSTERESIS_RAW ||
               ((avg_raw == 0 || avg_raw == 4095) && avg_raw != s_pot_stable_raw)) {
        s_pot_stable_raw = avg_raw;
        has_changed = true;
    }

    /* Conversão para porcentagem e rpm */
    float pct = ((float)s_pot_stable_raw / 4095.0f) * 100.0f;
    float rpm = (pct / 100.0f) * max_rpm;

    if (out_raw) *out_raw = s_pot_stable_raw;
    if (out_pct) *out_pct = pct;
    if (out_rpm) *out_rpm = rpm;
    if (changed) *changed = has_changed;

    return ESP_OK;
}
/* Polling dos botões */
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
/* Direção dos LEDs */
esp_err_t local_ui_set_direction_leds(int8_t dir)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    /* Garante que os dois LEDs não estejam ativados simultaneamente */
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