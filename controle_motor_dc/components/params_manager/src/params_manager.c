/* Execução dos parâmetros de controle, limites operacionais e funções auxiliares 
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-02
 * Versão: 1.0
 *
 */

#include "params_manager.h"     /* Bibloteca padrão de parâmetros */
#include <stddef.h>             /* Uso da função NULL */

control_params_t g_shared_params = {
    .setpoint_rpm = DEFAULT_SETPOINT_RPM,
    .kp = DEFAULT_PID_KP,
    .ki = DEFAULT_PID_KI,
    .kd = DEFAULT_PID_KD,
    .out_min = DEFAULT_OUT_MIN_PCT,
    .out_max = DEFAULT_OUT_MAX_PCT,
    .direction_fwd = true,
    .mode = CTRL_MODE_LOCAL,
};

sys_status_t g_shared_status = {
    .state = SYS_INIT,
    .fault_code = FAULT_NONE,
};


/* Carrega os valores padrão, recebendo o endereço de memória do struct */
/* Essa funçao prepara os dados no modo local, porem não liga o motor e nem inicia o controle */
void params_load_defaults(control_params_t *params)
{
    if (params == NULL) {           /* Check de segurança */
        return;
    }

    params->setpoint_rpm  = DEFAULT_SETPOINT_RPM;
    params->kp            = DEFAULT_PID_KP;
    params->ki            = DEFAULT_PID_KI;
    params->kd            = DEFAULT_PID_KD;
    params->out_min       = DEFAULT_OUT_MIN_PCT;
    params->out_max       = DEFAULT_OUT_MAX_PCT;
    params->direction_fwd = true;
    params->mode          = CTRL_MODE_LOCAL;
}

/* Impede que valores inválidos sejam utilizados */
void params_sanitize(control_params_t *params)
{
    if (params == NULL) {
        return;
    }

    if (params->setpoint_rpm < 0.0f) {                      /* Impede valores negativos */
        params->setpoint_rpm = 0.0f;        
    } else if (params->setpoint_rpm > DEFAULT_MAX_RPM) {    /* Impede valores acima do limite máximo */
        params->setpoint_rpm = DEFAULT_MAX_RPM;
    }

    if (params->kp < 0.0f) params->kp = 0.0f;               /* Impede valores negativos */
    if (params->ki < 0.0f) params->ki = 0.0f;               /* Impede valores negativos */
    if (params->kd < 0.0f) params->kd = 0.0f;               /* Impede valores negativos */

    if (params->out_min < 0.0f)   params->out_min = 0.0f;    /* Impede valores abaixo do limite mínimo */
    if (params->out_max > 100.0f) params->out_max = 100.0f;  /* Impede valores acima do limite máximo */
    if (params->out_min > params->out_max) {
        params->out_min = DEFAULT_OUT_MIN_PCT;
        params->out_max = DEFAULT_OUT_MAX_PCT;
    }
}

/* Função auxiliar de tradução de string para logs e OLED */
const char *sys_state_to_str(sys_state_t state)
{
    switch (state) {
        case SYS_INIT:    return "INIT";
        case SYS_IDLE:    return "IDLE";
        case SYS_RUNNING: return "RUNNING";
        case SYS_FAULT:   return "FAULT";
        default:          return "UNKNOWN";     /* Tratamento para estados não reconhecidos no fsm_manager */
    }
}

