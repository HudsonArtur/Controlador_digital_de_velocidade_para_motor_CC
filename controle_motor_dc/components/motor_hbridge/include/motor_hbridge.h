/* Biblioteca para controle de motor CC via ponte H DRV8833 (IN1, IN2, ULT)
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-13
 * Versão: 1.3
*/

#ifndef MOTOR_HBRIDGE_H     /* Guarda de cabecalho */
#define MOTOR_HBRIDGE_H     /* Definicao do cabecalho */

#include <stdbool.h>        /* Uso do tipo bool */
#include <stdint.h>         /* Uso do tipo inteiro de tamanho fixo */
#include "esp_err.h"        /* Biblioteca de tratamento de erros */

/* Configura o timer LEDC (20 kHz, 10 bits), canais IN1/IN2 em 0% e o pino ULT como entrada com pull-up interno */
esp_err_t motor_hbridge_init(void);

/* Aplica potencia nominal (0 a 100%) e sentido (+1 SH, -1 SAH, 0 parado). 
   Escala automaticamente o PWM para limitar 8,4 V da fonte a 6,0 V.
 */
esp_err_t motor_hbridge_set_output(float power_pct, int8_t dir);

/* Coloca IN1 e IN2 em 0% imediatamente (parada livre / segurança) */
esp_err_t motor_hbridge_stop(void);

/* Le o pino ULT  da DRV8833 (ativo em LOW).
 * true se houver falha de sobrecorrente, temperatura ou subtensao.
 */
bool motor_hbridge_is_fault(void);

bool motor_hbridge_is_fault_pin_low(void);  /* Verifica se o pino ULT está em nível baixo */
void motor_hbridge_clear_fault_latch(void); /* Limpa o latch de falha */

#endif /* MOTOR_HBRIDGE_H */
