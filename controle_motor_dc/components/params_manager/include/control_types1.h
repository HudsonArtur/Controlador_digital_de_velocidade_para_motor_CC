/* A REVISAR*/

#ifndef CONTROL_TYPES_H
#define CONTROL_TYPES_H

#include <stdbool.h>
#include <stdint.h>

/* Estados da Maquina de Estados Finitos (FSM) */
typedef enum {
    SYS_INIT = 0,
    SYS_IDLE,
    SYS_RUNNING,
    SYS_FAULT
} sys_state_t;

/* Origem ativa de comando (RF14 vs RF09) */
typedef enum {
    CTRL_MODE_LOCAL = 0,
    CTRL_MODE_REMOTE
} ctrl_mode_t;

/* Codigos de falha (bitmask ou codigo unico) */
typedef enum {
    FAULT_NONE            = 0,
    FAULT_ENC_TIMEOUT     = 1,
    FAULT_WEB_TIMEOUT     = 2,
    FAULT_DRV_OVERCURRENT = 3
} fault_code_t;

/* Bits do EventGroup evt_system (Tabela 3) */
#define EVT_WIFI_OK     (1U << 0)
#define EVT_MQTT_OK     (1U << 1)
#define EVT_WEB_ALIVE   (1U << 2)
#define EVT_ENC_FAULT   (1U << 3)
#define EVT_START       (1U << 4)
#define EVT_STOP        (1U << 5)

/* Parametros de controle (protegida por m_params) */
typedef struct {
    float setpoint_rpm;
    float kp;
    float ki;
    float kd;
    float out_min;          /* Limite inferior de saturacao (0%) */
    float out_max;          /* Limite superior de saturacao (100%) */
    bool  direction_fwd;    /* true = Horario (SH), false = Anti-horario (SAH) */
    ctrl_mode_t mode;
} control_params_t;

/* Amostra enviada pela q_telemetry */
typedef struct {
    float       rpm_measured;
    float       rpm_setpoint;
    float       pid_output_pct;
    int8_t      direction;  /* +1 horario, -1 anti-horario, 0 parado */
    sys_state_t state;
    uint32_t    timestamp_ms;
} telemetry_sample_t;

/* Estado global do sistema (protegida por m_status) */
typedef struct {
    sys_state_t state;
    uint32_t    fault_code;
    char        fault_msg[64];
    uint32_t    timestamp_ms;
} sys_status_t;

/* Tipos de comando enviados via q_cmd */
typedef enum {
    CMD_START = 0,
    CMD_STOP,
    CMD_RESET_FAULT,
    CMD_SET_SETPOINT,
    CMD_SET_GAINS,
    CMD_SET_DIRECTION,
    CMD_SET_MODE
} cmd_type_t;

typedef struct {
    cmd_type_t type;
    float      setpoint_rpm;
    float      kp;
    float      ki;
    float      kd;
    bool       direction_fwd;
    ctrl_mode_t mode;
} control_cmd_t;

#endif /* CONTROL_TYPES_H */