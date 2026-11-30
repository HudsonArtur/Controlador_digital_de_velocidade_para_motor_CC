#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"

// Bits do EventGroup evt_system
#define EVT_WIFI_OK         (1 << 0)
#define EVT_MQTT_OK         (1 << 1)
#define EVT_WEB_ALIVE       (1 << 2)
#define EVT_ENC_FAULT       (1 << 3)
#define EVT_CMD_START       (1 << 4)
#define EVT_CMD_STOP        (1 << 5)

// Códigos de falha
#define FAULT_NONE          0x00
#define FAULT_ENC_TIMEOUT   0x01
#define FAULT_WEB_TIMEOUT   0x02
#define FAULT_DRV_OVERCURR  0x04

typedef enum {
    SYS_INIT = 0,
    SYS_IDLE,
    SYS_RUNNING,
    SYS_FAULT
} sys_state_t;

typedef struct {
    float setpoint_rpm;
    float kp, ki, kd;
    float out_min, out_max;   // Limites de saturação (0.0 .. 100.0 %)
    bool direction_fwd;
} control_params_t;

typedef struct {
    float rpm_measured;
    float rpm_setpoint;
    float pid_output_pct;
    int8_t direction;
    sys_state_t state;
    uint32_t timestamp_ms;
} telemetry_sample_t;

typedef struct {
    sys_state_t state;
    uint32_t fault_code;
    char fault_msg[64];
    uint32_t timestamp_ms;
} sys_status_t;

typedef struct {
    QueueHandle_t q_telemetry;      // Profundidade 10
    QueueHandle_t q_log;            // Profundidade 32
    QueueHandle_t q_cmd;            // Profundidade 8
    SemaphoreHandle_t m_params;     // Protege control_params_t
    SemaphoreHandle_t m_status;     // Protege sys_status_t
    EventGroupHandle_t evt_system;
    TaskHandle_t h_task_control;
    TaskHandle_t h_task_storage;
} sys_ipc_t;

extern control_params_t g_shared_params;
extern sys_status_t g_shared_status;