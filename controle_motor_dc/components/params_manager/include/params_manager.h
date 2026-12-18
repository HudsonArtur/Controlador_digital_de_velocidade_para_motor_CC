/* Gerenciamento de parâmetros do sistema, limites operacionais e funções auxiliares
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-02
 * Versão: 1.0
 *
*/

#ifndef PARAMS_MANAGER_H    /* Guarda de cabecalho */
#define PARAMS_MANAGER_H    /* Definição de cabecalho */

#include "control_types.h"  /* Biblioteca de tipos de controle */

/* Limites operacionais, padrão de fabrica */
#define DEFAULT_MAX_RPM         170.0f  /* RPM nominal */
#define DEFAULT_SETPOINT_RPM    0.0f
#define DEFAULT_PID_KP          0.2f
#define DEFAULT_PID_KI          1.20f
#define DEFAULT_PID_KD          0.00f
#define DEFAULT_OUT_MIN_PCT     0.0f
#define DEFAULT_OUT_MAX_PCT     100.0f

 /*  Carrega os valores padrao de fabrica em control_params_t. */
void params_load_defaults(control_params_t *params);

/* Filtro de segurança para os parâmetros de controle, com base em limites operacionais. */
void params_sanitize(control_params_t *params);

/* Converte sys_state_t em string  para logs e OLED. */
const char *sys_state_to_str(sys_state_t state);

#endif /* PARAMS_MANAGER_H */