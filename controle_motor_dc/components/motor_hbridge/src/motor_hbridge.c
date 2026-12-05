/* A REVISAR*/

#include "motor_hbridge.h"
#include "board_pins.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "MOTOR_HBRIDGE";

static bool  s_initialized = false;
static float s_volt_scale  = 1.0f; /* Fator V_nominal / V_fonte (6.0 / 8.4 = 0.714) */

static esp_err_t apply_raw_duty(uint32_t duty_in1, uint32_t duty_in2)
{
    esp_err_t err;

    /* Aplica ambos os canais garantindo que nunca fiquem os dois ativos juntos */
    err = ledc_set_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CH_IN1, duty_in1);
    if (err != ESP_OK) return err;
    err = ledc_update_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CH_IN1);
    if (err != ESP_OK) return err;

    err = ledc_set_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CH_IN2, duty_in2);
    if (err != ESP_OK) return err;
    return ledc_update_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CH_IN2);
}

esp_err_t motor_hbridge_init(void)
{
    if (s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    /* 1. Calcula o fator de protecao de tensao (trava no maximo em 1.0) */
    if (MOTOR_SUPPLY_VOLT > MOTOR_NOMINAL_VOLT) {
        s_volt_scale = MOTOR_NOMINAL_VOLT / MOTOR_SUPPLY_VOLT;
    } else {
        s_volt_scale = 1.0f;
    }

    /* 2. Configura o timer LEDC compartilhado por IN1 e IN2 (20 kHz, 10 bits) */
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = MOTOR_LEDC_MODE,
        .timer_num       = MOTOR_LEDC_TIMER,
        .duty_resolution = MOTOR_LEDC_RES_BITS,
        .freq_hz         = MOTOR_LEDC_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer_cfg);
    if (err != ESP_OK) return err;

    /* 3. Configura canal IN1 (GPIO 26) iniciando em 0% */
    ledc_channel_config_t ch_in1 = {
        .speed_mode = MOTOR_LEDC_MODE,
        .channel    = MOTOR_LEDC_CH_IN1,
        .timer_sel  = MOTOR_LEDC_TIMER,
        .intr_type  = LEDC_INTR_DISABLE,
        .gpio_num   = PIN_MOTOR_IN1,
        .duty       = 0,
        .hpoint     = 0,
    };
    err = ledc_channel_config(&ch_in1);
    if (err != ESP_OK) return err;

    /* 4. Configura canal IN2 (GPIO 27) iniciando em 0% */
    ledc_channel_config_t ch_in2 = {
        .speed_mode = MOTOR_LEDC_MODE,
        .channel    = MOTOR_LEDC_CH_IN2,
        .timer_sel  = MOTOR_LEDC_TIMER,
        .intr_type  = LEDC_INTR_DISABLE,
        .gpio_num   = PIN_MOTOR_IN2,
        .duty       = 0,
        .hpoint     = 0,
    };
    err = ledc_channel_config(&ch_in2);
    if (err != ESP_OK) return err;

    /* 5. Configura pino ULT (nFAULT - GPIO 23) como entrada com pull-up interno */
    gpio_config_t fault_cfg = {
        .pin_bit_mask = (1ULL << PIN_MOTOR_FAULT),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    err = gpio_config(&fault_cfg);
    if (err != ESP_OK) return err;

    s_initialized = true;
    ESP_LOGI(TAG, "DRV8833 iniciado (IN1=GPIO%d, IN2=GPIO%d, ULT=GPIO%d) | Escala %.1fV->%.1fV (Duty max=%.1f%%)",
             PIN_MOTOR_IN1, PIN_MOTOR_IN2, PIN_MOTOR_FAULT,
             MOTOR_SUPPLY_VOLT, MOTOR_NOMINAL_VOLT, s_volt_scale * 100.0f);
    return ESP_OK;
}

esp_err_t motor_hbridge_set_output(float power_pct, int8_t dir)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Satura entrada logica entre 0% e 100% */
    if (power_pct <= 0.0f || dir == 0) {
        return motor_hbridge_stop();
    }
    if (power_pct > 100.0f) {
        power_pct = 100.0f;
    }

    /* Converte % nominal para duty fisico (0..731 em 8,4 V) */
    float physical_frac = (power_pct / 100.0f) * s_volt_scale;
    uint32_t duty_raw = (uint32_t)(physical_frac * (float)MOTOR_LEDC_MAX_DUTY + 0.5f);
    if (duty_raw > MOTOR_LEDC_MAX_DUTY) {
        duty_raw = MOTOR_LEDC_MAX_DUTY;
    }

    if (dir > 0) {
        /* Sentido horario: PWM em IN1, zero em IN2 */
        return apply_raw_duty(duty_raw, 0);
    } else {
        /* Sentido anti-horario: zero em IN1, PWM em IN2 */
        return apply_raw_duty(0, duty_raw);
    }
}

esp_err_t motor_hbridge_stop(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    return apply_raw_duty(0, 0);
}

bool motor_hbridge_is_fault(void)
{
    if (!s_initialized) {
        return false;
    }
    /* Pino ULT (nFAULT) e open-drain ativo em nivel LOW (0) */
    return (gpio_get_level(PIN_MOTOR_FAULT) == 0);
}