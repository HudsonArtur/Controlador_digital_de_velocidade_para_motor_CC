/* A REVISAR */

#ifndef MOTOR_HBRIDGE_H
#define MOTOR_HBRIDGE_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/**
 * @brief Configura o timer LEDC (20 kHz, 10 bits), canais IN1/IN2 em 0%
 *        e o pino ULT (nFAULT) como entrada com pull-up interno.
 */
esp_err_t motor_hbridge_init(void);

/**
 * @brief Aplica potencia nominal (0.0 a 100.0%) e sentido (+1 SH, -1 SAH, 0 parado).
 *        Escala automaticamente o PWM para limitar 8,4 V da fonte a 6,0 V medios.
 */
esp_err_t motor_hbridge_set_output(float power_pct, int8_t dir);

/**
 * @brief Coloca IN1 e IN2 em 0% imediatamente (parada livre / coast).
 */
esp_err_t motor_hbridge_stop(void);

/**
 * @brief Le o pino ULT (nFAULT) da DRV8833 (ativo em LOW).
 * @return true se houver falha de sobrecorrente, temperatura ou subtensao.
 */
bool motor_hbridge_is_fault(void);

#endif /* MOTOR_HBRIDGE_H */
