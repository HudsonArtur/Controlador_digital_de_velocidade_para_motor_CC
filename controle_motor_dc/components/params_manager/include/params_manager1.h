#ifndef PARAMS_MANAGER_H
#define PARAMS_MANAGER_H

#include "control_types.h"

/* Limites operacionais de fabrica */
#define DEFAULT_MAX_RPM         300.0f  /* TODO: Ajustar para a RPM nominal do motor 6V */
#define DEFAULT_SETPOINT_RPM    0.0f
#define DEFAULT_PID_KP          0.50f
#define DEFAULT_PID_KI          0.10f
#define DEFAULT_PID_KD          0.01f
#define DEFAULT_OUT_MIN_PCT     0.0f
#define DEFAULT_OUT_MAX_PCT     100.0f

/**
 * @brief Carrega os valores padrao de fabrica em control_params_t.
 */
void params_load_defaults(control_params_t *params);

/**
 * @brief Valida e aplica saturacao de seguranca nos parametros recebidos.
 */
void params_sanitize(control_params_t *params);

/**
 * @brief Converte sys_state_t em string legivel para logs e OLED.
 */
const char *sys_state_to_str(sys_state_t state);

#endif /* PARAMS_MANAGER_H */