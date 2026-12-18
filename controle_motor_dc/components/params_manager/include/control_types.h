/* Gerenciamento de tipos de dados e estruturas do sistema
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-13
 * Versão: 1.1
 *
*/


#ifndef CONTROL_TYPES_H     /* Guarda de cabecalho */
#define CONTROL_TYPES_H     /* Definição de cabecalho */

#include <stdbool.h>                /* Uso de variaveis booleanas */
#include <stdint.h>                 /* Uso de tipos de dados de tamanho fixo */
#include "freertos/FreeRTOS.h"      /* Biblioteca do FreeRTOS */
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

/*  Maquina de Estados (FSM) */
typedef enum {
    SYS_INIT = 0,
    SYS_IDLE,
    SYS_RUNNING,
    SYS_FAULT
} sys_state_t;

/* Comando Local/Remoto */
typedef enum {
    CTRL_MODE_LOCAL = 0,
    CTRL_MODE_REMOTE
} ctrl_mode_t;

/* Codigos de falha  */
typedef enum {
    FAULT_NONE            = 0,
    FAULT_ENC_TIMEOUT     = 1,
    FAULT_WEB_TIMEOUT     = 2,
    FAULT_DRV_OVERCURRENT = 3
} fault_code_t;

/* Bits do EventGroup evt_system  */

#define EVT_WIFI_OK     (1U << 0)       /* wifi_manager */
#define EVT_MQTT_OK     (1U << 1)       /* mqtt_client */
#define EVT_WEB_ALIVE   (1U << 2)       /* web_server */
#define EVT_ENC_FAULT   (1U << 3)       /* Ausência/ inconsistência no encoder */
#define EVT_START       (1U << 4)       /* IDLE -> RUNNING */
#define EVT_STOP        (1U << 5)       /* RUNNING -> IDLE */

/* Ex: 1U << 0 , << deslocamento p/esquerda ; U = unsigned int ; 0 = bit 0
o funcionamento é em hexadecimais. Ex 1U << 0 = 0x01, 1U << 1 = 0x02 ... */

/* Parametros de controle (protegida por m_params) */
typedef struct {
    float setpoint_rpm;
    float kp;
    float ki;
    float kd;
    float out_min;          /* Lim inf de saturacao (0%) */
    float out_max;          /* Lim sup de saturacao (100%) */
    bool  direction_fwd;    /* true = Horario (SH), false = Anti-horario (SAH) */
    ctrl_mode_t mode;
} control_params_t;

/* Amostra enviada pela q_telemetry para publicar no tópico MQTT */
typedef struct {
    float       rpm_measured;
    float       rpm_setpoint;
    float       pid_output_pct;
    int32_t     loop_jitter_us;
    int8_t      direction;      /* +1 horario, -1 anti-horario, 0 parado */
    sys_state_t state;          /* Estado da FSM */
    uint32_t    timestamp_ms;
} telemetry_sample_t;

/* Estado global do sistema (protegida por m_status) */
typedef struct {
    sys_state_t state;
    uint32_t    fault_code;
    char        fault_msg[64];
    uint32_t    timestamp_ms;
    bool        comm_warn;         /* true = perda de enlace durante a operacao */
    bool        comm_fault_enable; /* false = so sinaliza; true = para o motor */
    uint32_t    mqtt_drop_count;   /* Total de desconexoes do broker desde o boot */
} sys_status_t;

typedef struct {
    uint32_t timestamp_ms;
    sys_state_t state;
    uint32_t fault_code;
    char event[64];
} system_log_entry_t;

/* Tipos de comando enviados via q_cmd */
typedef enum {
    CMD_START = 0,
    CMD_STOP,
    CMD_RESET_FAULT,
    CMD_SET_SETPOINT,
    CMD_SET_GAINS,
    CMD_SET_DIRECTION,
    CMD_SET_MODE,
    CMD_SET_COMM_TRIP,
    CMD_ACK_COMM_WARN
} cmd_type_t;

typedef struct {
    cmd_type_t type;
    float      setpoint_rpm;
    float      kp;
    float      ki;
    float      kd;
    bool       direction_fwd;
    ctrl_mode_t mode;
    bool       comm_fault_enable;
} control_cmd_t;

typedef struct {
    SemaphoreHandle_t m_params;
    SemaphoreHandle_t m_status;
    EventGroupHandle_t evt_system;
    QueueHandle_t q_telemetry;
    QueueHandle_t q_cmd;
    QueueHandle_t q_log;
    TaskHandle_t h_task_control;        /* Handle para leitura da tarefa de controle */
} sys_ipc_t;

extern control_params_t g_shared_params;
extern sys_status_t g_shared_status;

#endif /* CONTROL_TYPES_H */