/* Execução do driver de leitura do encoder em quadratura via PCNT do ESP32
 * 
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-05
 * Versão: 1.0
*/

#include "encoder_pcnt.h"       /* Biblioteca de interface */
#include "board_pins.h"         /* Definições de pinos */
#include "driver/gpio.h"        /* Configuração de GPIO */

#include <stddef.h>             /* Uso da função NULL */
#include "driver/pulse_cnt.h"   /* Driver do PCNT */
#include "esp_log.h"            /* Logging */

static const char *TAG = "ENCODER_PCNT";

/* Limites do contador ,int16_t: -32768 a +32767) */
#define ENCODER_PCNT_LOW_LIMIT    (-30000)      /* Deixada uma margem segura */
#define ENCODER_PCNT_HIGH_LIMIT   ( 30000)

/* Filtro de glitch em hardware */
#define ENCODER_GLITCH_NS         (1000)        /* Ignora ruidos menores que 1 us (1000 ns) */

/* Variaveis privadas do driver  */
static pcnt_unit_handle_t s_pcnt_unit = NULL;   /* Handle da unidade PCNT */
static int32_t s_last_count = 0;                /* Referência interna de tempo */

esp_err_t encoder_pcnt_init(void)
{
    if (s_pcnt_unit != NULL) {
        return ESP_ERR_INVALID_STATE;   /* Evita inicializar duas vezes */
    }

    esp_err_t err;

    /* 1. Cria a unidade PCNT com limites estabelecidos */
    pcnt_unit_config_t unit_cfg = {
        .low_limit  = ENCODER_PCNT_LOW_LIMIT,
        .high_limit = ENCODER_PCNT_HIGH_LIMIT,
        .flags = {
            .accum_count = true,
        },
    };
    err = pcnt_new_unit(&unit_cfg, &s_pcnt_unit);
    if (err != ESP_OK) {
        return err;
    }

    /* 2. Ativa filtro de glitch  */
    pcnt_glitch_filter_config_t filter_cfg = {
        .max_glitch_ns = ENCODER_GLITCH_NS,
    };
    err = pcnt_unit_set_glitch_filter(s_pcnt_unit, &filter_cfg);
    if (err != ESP_OK) {
        return err;
    }

    /* 3. Cria os dois canais do encoder C1 (A) e C2 (B) */
    pcnt_chan_config_t chan_a_cfg = {
        .edge_gpio_num  = PIN_ENCODER_A,    /* Conta bordas no Canal A (GPIO 18) */
        .level_gpio_num = PIN_ENCODER_B,    /* Canal B (GPIO 19) como referencia de sentido */
    };
    pcnt_channel_handle_t chan_a = NULL;
    err = pcnt_new_channel(s_pcnt_unit, &chan_a_cfg, &chan_a);
    if (err != ESP_OK) {
        return err;
    }

    pcnt_chan_config_t chan_b_cfg = {
        .edge_gpio_num  = PIN_ENCODER_B, /* Conta bordas no Canal B (GPIO 19) */
        .level_gpio_num = PIN_ENCODER_A, /* Canal A (GPIO 18) como referencia de sentido */
    };
    pcnt_channel_handle_t chan_b = NULL;
    err = pcnt_new_channel(s_pcnt_unit, &chan_b_cfg, &chan_b);
    if (err != ESP_OK) {
        return err;
    }
    
    /* Evita pinos flutuando e captando ruido PWM quando o cabo e desconectado */
    err = gpio_set_pull_mode(PIN_ENCODER_A, GPIO_PULLUP_ONLY);
    if (err != ESP_OK) return err;

    err = gpio_set_pull_mode(PIN_ENCODER_B, GPIO_PULLUP_ONLY);
    if (err != ESP_OK) return err;


    /* 4. Regras de borda e nivel para encoder */
    err = pcnt_channel_set_edge_action(chan_a,
                                       PCNT_CHANNEL_EDGE_ACTION_DECREASE,   /* Conta bordas decresentes no Canal A */
                                       PCNT_CHANNEL_EDGE_ACTION_INCREASE);  /* Conta bordas crescentes no Canal A */
    if (err != ESP_OK) return err;

    err = pcnt_channel_set_level_action(chan_a,
                                        PCNT_CHANNEL_LEVEL_ACTION_KEEP,     /* Mantém o valor atual do nível */
                                        PCNT_CHANNEL_LEVEL_ACTION_INVERSE); /* Inverte o nível */
    if (err != ESP_OK) return err;

    err = pcnt_channel_set_edge_action(chan_b,
                                       PCNT_CHANNEL_EDGE_ACTION_INCREASE,   /* Conta bordas crescentes no Canal B */
                                       PCNT_CHANNEL_EDGE_ACTION_DECREASE);  /* Conta bordas decresentes no Canal B */
    if (err != ESP_OK) return err;

    err = pcnt_channel_set_level_action(chan_b,
                                        PCNT_CHANNEL_LEVEL_ACTION_KEEP,     /* Mantém o valor atual do nível */
                                        PCNT_CHANNEL_LEVEL_ACTION_INVERSE); /* Inverte o nível */
    if (err != ESP_OK) return err;
 
    /* 5. Watchpoints nos limites para o 'accum_count' compensar overflow */
    err = pcnt_unit_add_watch_point(s_pcnt_unit, ENCODER_PCNT_HIGH_LIMIT);
    if (err != ESP_OK) return err;

    err = pcnt_unit_add_watch_point(s_pcnt_unit, ENCODER_PCNT_LOW_LIMIT);
    if (err != ESP_OK) return err;

    /* 6. Habilita, zera e inicia a contagem  */
    err = pcnt_unit_enable(s_pcnt_unit);        
    if (err != ESP_OK) return err;

    err = pcnt_unit_clear_count(s_pcnt_unit);
    if (err != ESP_OK) return err;

    err = pcnt_unit_start(s_pcnt_unit);
    if (err != ESP_OK) return err;

    s_last_count = 0;   /* Inicializa o valor da última contagem */
    ESP_LOGI(TAG, "PCNT iniciado (A=GPIO%d, B=GPIO%d, %.1f contagens/rev)", 
             PIN_ENCODER_A, PIN_ENCODER_B, ENCODER_COUNTS_PER_REV);
    return ESP_OK;
}
/* Função para obter a contagem atual do encoder */
esp_err_t encoder_pcnt_get_count(int32_t *out_count)
{
    if (s_pcnt_unit == NULL) {          /* Verifica se a unidade PCNT está inicializada */
        return ESP_ERR_INVALID_STATE;   
    }
    if (out_count == NULL) {            /* Verifica se o ponteiro para a contagem está válido */
        return ESP_ERR_INVALID_ARG;
    }

    int raw = 0;                        
    esp_err_t err = pcnt_unit_get_count(s_pcnt_unit, &raw); /* Obtém a contagem do PCNT */
    if (err != ESP_OK) {
        return err;
    }

    *out_count = (int32_t)raw;      /* Converte e retorna a contagem */
    return ESP_OK;
}
/* Função para reiniciar a contagem do encoder */
esp_err_t encoder_pcnt_reset(void)
{
    if (s_pcnt_unit == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = pcnt_unit_clear_count(s_pcnt_unit); /* Limpa a contagem do PCNT */
    if (err == ESP_OK) {
        s_last_count = 0;
    }
    return err;
}
/* Função para ler a velocidade do encoder em RPM */
esp_err_t encoder_pcnt_read_rpm(float dt_s, float *out_rpm, int8_t *out_dir)
{
    if (dt_s <= 0.0f) {     /* Verifica se o intervalo de tempo é válido */
        return ESP_ERR_INVALID_ARG;
    }

    int32_t current = 0;        
    esp_err_t err = encoder_pcnt_get_count(&current);  /* Contagem atual do encoder */
    if (err != ESP_OK) {
        return err;
    }

    int32_t delta = current - s_last_count; /* Calcula a diferença na contagem */
    s_last_count = current;                 /* Atualiza o valor da última contagem */

    if (out_dir != NULL) {                  
        if (delta > 0) {                    /* Verifica se a diferença é positiva */
            *out_dir = -1;
        } else if (delta < 0) {             /* Verifica se a diferença é negativa */
            *out_dir = 1;
        } else {
            *out_dir = 0;                   /* Define a direção como parada */
        }
    }

    if (out_rpm != NULL) {
        /* Inverte o sinal do encoder para alinhar RPM positivo ao sentido comandado. */
        *out_rpm = -((float)delta / ENCODER_COUNTS_PER_REV) * (60.0f / dt_s);
    }

    return ESP_OK;
}