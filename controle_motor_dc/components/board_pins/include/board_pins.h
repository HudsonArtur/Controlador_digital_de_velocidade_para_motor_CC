/* Mapeamento de pinos da placa, parâmetros do FreeRTOS e parâmetros do sistema
 * 
 * Autor: João Antônio Pedro Dimitri Farias Martins de Lima
 * Data: 2026-12-05
 * Versão: 1.1

*/

/*A alteração de qualquer parâmetro é realizada neste arquivo*/

#ifndef BOARD_PINS_H                /* Guarda de cabecalho */
#define BOARD_PINS_H                /* Definicao do cabecalho */

#include "driver/gpio.h"            /*GPIO biblioteca*/
#include "driver/ledc.h"            /*LEDC biblioteca*/
#include "esp_adc/adc_oneshot.h"    /*ADC biblioteca*/

/* ==========================================================================
 * 1. BLOCO DE ATUACAO: Ponte H DRV8833 + Motor CC 6V
 * ========================================================================== */
#define PIN_MOTOR_IN1           GPIO_NUM_26
#define PIN_MOTOR_IN2           GPIO_NUM_27
#define PIN_MOTOR_ULT           GPIO_NUM_23             /* Sinal ULT, ativo em baixo */

#define MOTOR_LEDC_TIMER        LEDC_TIMER_0            /*Escolhido o timer 0, demais 1-3 livres*/
#define MOTOR_LEDC_MODE         LEDC_LOW_SPEED_MODE     /*Atualizado pela função ledc_update_duty, config .clk_cfg = LEDC_AUTO_CLK */
#define MOTOR_LEDC_CH_IN1       LEDC_CHANNEL_0          /*Escolhido o canal 0, demais 2-7 livres*/
#define MOTOR_LEDC_CH_IN2       LEDC_CHANNEL_1          /*Escolhido o canal 1, demais 2-7 livres*/
#define MOTOR_LEDC_FREQ_HZ      20000                   /* 20 kHz (operação silenciosa) */
#define MOTOR_LEDC_RES_BITS     LEDC_TIMER_10_BIT       /* 0..1023 */
#define MOTOR_LEDC_MAX_DUTY     ((1U << MOTOR_LEDC_RES_BITS) - 1U)  /* DUTY CYCLE MAXIMO */

#define MOTOR_NOMINAL_VOLT      6.0f         /* Tensao nominal do motor CC */
#define MOTOR_SUPPLY_VOLT       8.4f         /* Tensao nominal da fonte usada na DRV8833 */


/* ==========================================================================
 * 2. BLOCO DE SENSORIAMENTO: Encoder em Quadratura 
 * ========================================================================== */
#define PIN_ENCODER_A           GPIO_NUM_18  /* Canal C1 */
#define PIN_ENCODER_B           GPIO_NUM_19  /* Canal C2*/

#define ENCODER_PPR_MOTOR       11           /* Pulsos por revolução */
#define MOTOR_GEAR_RATIO        34.0f        /* Razão de revolução, f = float */
#define ENCODER_QUAD_FACTOR     4            /* Contagem em quadratura 4x (bordas A e B) */
#define ENCODER_COUNTS_PER_REV  (ENCODER_PPR_MOTOR * MOTOR_GEAR_RATIO * ENCODER_QUAD_FACTOR)

/* ==========================================================================
 * 3. BLOCO DE CONTROLE LOCAL: Potenciometro e Botoes SH/SAH 
 * ========================================================================== */
#define PIN_LOCAL_POT           GPIO_NUM_34  
#define ADC_LOCAL_POT_UNIT      ADC_UNIT_1      /*ADC1 */
#define ADC_LOCAL_POT_CHANNEL   ADC_CHANNEL_6   /* GPIO 34 = ADC1_CH6 */

#define PIN_BTN_CW              GPIO_NUM_32     /* SH  - Sentido Horario, pull-up */
#define PIN_BTN_CCW             GPIO_NUM_33     /* SAH - Sentido Anti-horario, pull-up */
#define PIN_LED_CW              GPIO_NUM_25  /* LED indicador de Sentido Horario */
#define PIN_LED_CCW             GPIO_NUM_13  /* LED indicador de Sentido Anti-horario */

/* ==========================================================================
 * 4. BLOCO DE VISUALIZACAO LOCAL: Display OLED (I2C)
 * ========================================================================== */
#define PIN_OLED_SDA            GPIO_NUM_21
#define PIN_OLED_SCL            GPIO_NUM_22
#define OLED_I2C_PORT           0               /*Controlador I2C 0 */
#define OLED_I2C_ADDR           0x3C            /* Endereço I2C do OLED (TESTAR) */
#define OLED_I2C_FREQ_HZ        370000          /* 370 kHz, valor padrão datasheet */

/* ==========================================================================
 * 5. PARAMETROS DO FREERTOS (Tabela 2 e Tabela 3 da Especificacao)
 * ========================================================================== */
#define CONTROL_PERIOD_MS       10          /* Ts = 10 ms (100 Hz), maior reduz erro de quantização. Ajustar configTICK_RATE_HZ para 1000 Hz */
#define SUPERVISOR_PERIOD_MS    50          /* Verifica falhas no sistema */
#define DISPLAY_PERIOD_MS       250         /* Atualiza display OLED */

/* Prioridades */
#define TASK_CONTROL_PRIO       10          /*Dica: fixar no core 1, xTaskCreatePinnedToCore()*/    
#define TASK_SUPERVISOR_PRIO    8
#define TASK_COMM_PRIO          5
#define TASK_STORAGE_PRIO       3
#define TASK_DISPLAY_PRIO       2

/* Tamanho das pilhas */
#define TASK_CONTROL_STACK      4096
#define TASK_SUPERVISOR_STACK   3072
#define TASK_COMM_STACK         8192
#define TASK_STORAGE_STACK      4096
#define TASK_DISPLAY_STACK      2048

/* Tamanho das filas */
#define QUEUE_TELEMETRY_LEN     10      /* Dados de telemetria */
#define QUEUE_LOG_LEN           32      /* Logs do sistema */
#define QUEUE_CMD_LEN           8       /* Comandos humanos*/

#endif /* BOARD_PINS_H */