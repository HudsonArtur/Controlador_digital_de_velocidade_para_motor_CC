/* Execução do driver da Ponte-H DRV8833 para controle de motor CC
 * 
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-13
 * Versão: 1.1
*/

#include "motor_hbridge.h"      /* Declaração das funções do driver */
#include "board_pins.h"         /* Definições de pinos da placa */

#include "driver/gpio.h"        /* Funções de controle do GPIO */
#include "driver/ledc.h"        /* Funções de controle do LEDC */
#include "esp_log.h"            /* Funções de logging */
#include "esp_attr.h"           /* Funções de atributos de função */

static const char *TAG = "MOTOR_HBRIDGE";

/* Variáveis privadas do driver */
static bool  s_initialized = false;
static float s_volt_scale  = 1.0f; /* Fator V_nominal / V_fonte (6.0 / 8.4 = 0.714) */
static volatile bool s_ult_latched = false;

/* Handler da interrupção do pino ULT */
static void IRAM_ATTR ult_fault_isr(void *arg)      
{
    (void)arg;
    if (gpio_get_level(PIN_MOTOR_ULT) == 0) {
        s_ult_latched = true;
    }
}

/* Aplica ambos os canais garantindo que nunca fiquem os dois ativos juntos */
static esp_err_t apply_raw_duty(uint32_t duty_in1, uint32_t duty_in2)
{
    esp_err_t err;

    /* Canal 1*/
    err = ledc_set_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CH_IN1, duty_in1);
    if (err != ESP_OK) return err;
    err = ledc_update_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CH_IN1);
    if (err != ESP_OK) return err;

    /* Canal 2 */
    err = ledc_set_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CH_IN2, duty_in2);
    if (err != ESP_OK) return err;
    return ledc_update_duty(MOTOR_LEDC_MODE, MOTOR_LEDC_CH_IN2);
}

esp_err_t motor_hbridge_init(void)
{
    if (s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    /* 1. Calcula o fator de protecao de tensao (maximo em 1.0) */
    if (MOTOR_SUPPLY_VOLT > MOTOR_NOMINAL_VOLT) {
        s_volt_scale = MOTOR_NOMINAL_VOLT / MOTOR_SUPPLY_VOLT;
    } else {
        s_volt_scale = 1.0f;
    }

    /* 2. Timer LEDC compartilhado por IN1 e IN2 (20 kHz, 10 bits) */
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = MOTOR_LEDC_MODE,
        .timer_num       = MOTOR_LEDC_TIMER,
        .duty_resolution = MOTOR_LEDC_RES_BITS,
        .freq_hz         = MOTOR_LEDC_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,       /* clk min = 20000 * 1024 = 20,48 MHz*/
    };
    esp_err_t err = ledc_timer_config(&timer_cfg);
    if (err != ESP_OK) return err;

    /* 3. Canal IN1 (GPIO 26) iniciando em 0% */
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

    /* 4. Canal IN2 (GPIO 27) iniciando em 0% */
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

    /* 5. Configura pino ULT (GPIO 23) com pull-up e interrupcao na borda de descida */
    gpio_config_t fault_cfg = {
        .pin_bit_mask = (1ULL << PIN_MOTOR_ULT),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_NEGEDGE,
    };
    err = gpio_config(&fault_cfg);
    if (err != ESP_OK) return err;

    err = gpio_install_isr_service(0);          
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;

    err = gpio_isr_handler_add(PIN_MOTOR_ULT, ult_fault_isr, NULL);     
    if (err != ESP_OK) return err;

    s_ult_latched = (gpio_get_level(PIN_MOTOR_ULT) == 0);       /* Inicializa o latch de falha */

    s_initialized = true;
    ESP_LOGI(TAG, "DRV8833 iniciado (IN1=GPIO%d, IN2=GPIO%d, ULT=GPIO%d) | Escala %.1fV->%.1fV (Duty max=%.1f%%)",
             PIN_MOTOR_IN1, PIN_MOTOR_IN2, PIN_MOTOR_ULT,
             MOTOR_SUPPLY_VOLT, MOTOR_NOMINAL_VOLT, s_volt_scale * 100.0f);
    return ESP_OK;
}

esp_err_t motor_hbridge_set_output(float power_pct, int8_t dir)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Entrada logica entre 0% e 100% */
    if (power_pct <= 0.0f || dir == 0) {
        return motor_hbridge_stop();
    }
    if (power_pct > 100.0f) {
        power_pct = 100.0f;
    }

    /* Converte % nominal para duty fisico (0..731 em 8,4 V) */
    float physical_frac = (power_pct / 100.0f) * s_volt_scale;      /* Converte % para fração física */
    uint32_t duty_raw = (uint32_t)(physical_frac * (float)MOTOR_LEDC_MAX_DUTY + 0.5f);  /* Converte para 10 bits com arredondamento
    , 0.5f é para arredondamento para cima ou para baixo a depender do valor */
    if (duty_raw > MOTOR_LEDC_MAX_DUTY) {       /* Trava de limite superior */
        duty_raw = MOTOR_LEDC_MAX_DUTY;
    }

    /* Slow Decay, pino ativo em HIGH e oposto com PWM invertido */
    uint32_t inv_duty = MOTOR_LEDC_MAX_DUTY - duty_raw;

    if (dir > 0) {
        /* Horario: alterna entre (1,0) Drive e (1,1) Slow Decay , tabela verdade */
        return apply_raw_duty(MOTOR_LEDC_MAX_DUTY, inv_duty);
    } else {
        /* Anti-horario: alterna entre (0,1) Drive e (1,1) Slow Decay, tabela verdade */
        return apply_raw_duty(inv_duty, MOTOR_LEDC_MAX_DUTY);
    }
}

esp_err_t motor_hbridge_stop(void)     
{
    if (!s_initialized) {               
        return ESP_ERR_INVALID_STATE;
    }
    return apply_raw_duty(0, 0);
}

bool motor_hbridge_is_fault_pin_low(void)       /* Verifica se o pino ULT está em nível baixo */
{
    if (!s_initialized) {
        return false;
    }
    return (gpio_get_level(PIN_MOTOR_ULT) == 0);
}

bool motor_hbridge_is_fault(void)       /* Verifica se há falha no motor */
{
    if (!s_initialized) {
        return false;
    }
    return s_ult_latched || (gpio_get_level(PIN_MOTOR_ULT) == 0);
}

void motor_hbridge_clear_fault_latch(void)      /* Limpa o latch de falha */
{
    s_ult_latched = false;
}