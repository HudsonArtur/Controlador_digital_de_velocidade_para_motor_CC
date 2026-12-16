/* Executa a FSM de supervisão do sistema, incluindo monitoramento de falhas,
 * leitura de botoes e potenciometro, e envio de comandos para a FSM de controle
 *
 * Autor: João Antônio Pedro Dimitri Farias Martins de Lima
 * Data: 2026-12-13
 * Versão: 1.1

*/

#include "supervisor.h"     /* Biblioteca de supervisão do sistema */

#include <stdio.h>
#include <string.h>         /* Funções de manipulação de strings */
#include "esp_log.h"        /* Funções de logging */
#include "esp_timer.h"      /* Funções de timer */
#include "driver/gpio.h"    /* Funções de GPIO */

#include "board_pins.h"     /* Definições de pinos da placa */
#include "control_types.h"  /* Tipos de controle */
#include "params_manager.h" /* Gerenciador de parâmetros */
#include "local_ui.h"       /* Interface local */
#include "motor_hbridge.h"  /* Driver da ponte H */

static const char *TAG = "SUPERVISOR";

#define SUPERVISOR_USE_POT          1       /* Colocar 0 em caso de falha no potenciometro */
#define SUPERVISOR_FALLBACK_RPM     102.0f  /* 60% de max_rpm */
#define SUPERVISOR_MAX_RPM          170.0f  /* Teto real medido no CT02 */

/* Timeout de seguranca por perda de comunicacao remota  */
#define COMM_LINK_TIMEOUT_MS        5000U   /* 5 s sem Wi-Fi ou MQTT em modo remoto */
#define COMM_HB_TIMEOUT_MS          10000U  /* 10 s sem comando ou {"hb":1} do Scada */
#define SUPERVISOR_DEFAULT_COMM_TRIP  1     /* Perda de enlace/heartbeat em modo remoto para o motor */

/* Retorna o tempo atual em ms */
static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static void log_event(sys_ipc_t *ipc, sys_state_t state, uint32_t fault_code,
                      const char *event)
{
    if (ipc->q_log == NULL) {
        ESP_LOGE(TAG, "Log queue is not initialized");
        return;
    }

    system_log_entry_t entry = {
        .timestamp_ms = now_ms(),
        .state = state,
        .fault_code = fault_code,
    };
    snprintf(entry.event, sizeof(entry.event), "%s", event);
    if (xQueueSend(ipc->q_log, &entry, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Log queue full; event dropped: %s", event);
    }
}

/* Leitura do pino ULT (ativo em LOW)  */
static bool is_drv_fault_active(void)
{
    return motor_hbridge_is_fault();
}

/* Função para caso de falha */
static void enter_fault(sys_ipc_t *ipc, fault_code_t code, const char *msg)
{
    esp_err_t stop_err = motor_hbridge_stop();
    if (stop_err != ESP_OK) {
        ESP_LOGE(TAG, "Emergency motor stop failed: %s", esp_err_to_name(stop_err));
    }

    bool changed = false;
    xSemaphoreTake(ipc->m_status, portMAX_DELAY);
    if (g_shared_status.state != SYS_FAULT || g_shared_status.fault_code != (uint32_t)code) { /* Evita log repetido se a falha ja estiver ativa */
        changed = true;
        g_shared_status.state        = SYS_FAULT;       /* Dados da falha */
        g_shared_status.fault_code   = (uint32_t)code;
        g_shared_status.timestamp_ms = now_ms();
        strncpy(g_shared_status.fault_msg, msg, sizeof(g_shared_status.fault_msg) - 1);
        g_shared_status.fault_msg[sizeof(g_shared_status.fault_msg) - 1] = '\0';
        ESP_LOGE(TAG, "FSM -> SYS_FAULT (code=%u): %s", (unsigned)code, g_shared_status.fault_msg);
    }
    xSemaphoreGive(ipc->m_status);

    xEventGroupClearBits(ipc->evt_system, EVT_START | EVT_ENC_FAULT);       /* Limpa bit  */
    xEventGroupSetBits(ipc->evt_system, EVT_STOP);                          /* Define bit */
    if (changed) {
        log_event(ipc, SYS_FAULT, (uint32_t)code, msg);
    }
}


/* Função para definir o estado do sistema */
static void set_state(sys_ipc_t *ipc, sys_state_t next_state)
{
    bool changed = false;
    xSemaphoreTake(ipc->m_status, portMAX_DELAY);
    if (g_shared_status.state != next_state) {
        changed = true;
        ESP_LOGI(TAG, "FSM: %s -> %s",
                 sys_state_to_str(g_shared_status.state),
                 sys_state_to_str(next_state));
        g_shared_status.state        = next_state;
        g_shared_status.timestamp_ms = now_ms();
        if (next_state != SYS_FAULT) {
            g_shared_status.fault_code   = FAULT_NONE;
            g_shared_status.fault_msg[0] = '\0';
        }
    }
    xSemaphoreGive(ipc->m_status);

    if (next_state == SYS_RUNNING) {
        xEventGroupClearBits(ipc->evt_system, EVT_STOP);        /* Limpa bit  */
        xEventGroupSetBits(ipc->evt_system, EVT_START);         /* Define bit */
    } else {
        xEventGroupClearBits(ipc->evt_system, EVT_START);
        xEventGroupSetBits(ipc->evt_system, EVT_STOP);
    }
    if (changed) {
        log_event(ipc, next_state, FAULT_NONE, "STATE_CHANGE");
    }
}

/* Função para obter o estado atual */
static sys_state_t get_state(sys_ipc_t *ipc)
{
    sys_state_t st;
    xSemaphoreTake(ipc->m_status, portMAX_DELAY);
    st = g_shared_status.state;
    xSemaphoreGive(ipc->m_status);
    return st;
}

/* Função para processar comandos */
static void process_cmd(sys_ipc_t *ipc, const control_cmd_t *cmd)
{
    sys_state_t state = get_state(ipc);
    
    switch (cmd->type) {                    
        case CMD_START:                     /* Comando para iniciar o sistema */
            if (state == SYS_IDLE) {
                set_state(ipc, SYS_RUNNING);/* Rodando */
            }
            break;

        case CMD_STOP:                      /* Comando para parar o sistema */
            if (state == SYS_RUNNING) {
                set_state(ipc, SYS_IDLE);   /* Parado */
            }
            break;

        case CMD_RESET_FAULT:
            if (state == SYS_FAULT) {       /* Comando para resetar falha */
                if (motor_hbridge_is_fault_pin_low()) {
                    ESP_LOGW(TAG, "Reset negado: pino ULT (DRV8833) ainda em falha!");
                } else {
                    motor_hbridge_clear_fault_latch();      /* Limpa o latch de falha */
                    xEventGroupClearBits(ipc->evt_system, EVT_ENC_FAULT);
                    set_state(ipc, SYS_IDLE);
                }
            }
            break;

        case CMD_SET_SETPOINT:          /* Comando para definir o setpoint */
            xSemaphoreTake(ipc->m_params, portMAX_DELAY);
            g_shared_params.setpoint_rpm = cmd->setpoint_rpm;
            params_sanitize(&g_shared_params);
            xSemaphoreGive(ipc->m_params);
            break;

        case CMD_SET_GAINS:             /* Comando para definir os ganhos */
            xSemaphoreTake(ipc->m_params, portMAX_DELAY);
            g_shared_params.kp = cmd->kp;
            g_shared_params.ki = cmd->ki;
            g_shared_params.kd = cmd->kd;
            params_sanitize(&g_shared_params);
            xSemaphoreGive(ipc->m_params);
            ESP_LOGI(TAG, "Ganhos atualizados: Kp=%.2f Ki=%.2f Kd=%.3f",
                     cmd->kp, cmd->ki, cmd->kd);
            log_event(ipc, get_state(ipc), FAULT_NONE, "GAINS_UPDATED");
            break;

        case CMD_SET_DIRECTION:         /* Comando para definir a direção */
            xSemaphoreTake(ipc->m_params, portMAX_DELAY);
            g_shared_params.direction_fwd = cmd->direction_fwd;
            xSemaphoreGive(ipc->m_params);
            break;

        case CMD_SET_MODE:              /* Comando para definir o modo */
            xSemaphoreTake(ipc->m_params, portMAX_DELAY);
            g_shared_params.mode = cmd->mode;
            xSemaphoreGive(ipc->m_params);
            break;

        case CMD_SET_COMM_TRIP:
            xSemaphoreTake(ipc->m_status, portMAX_DELAY);
            g_shared_status.comm_fault_enable = cmd->comm_fault_enable;
            xSemaphoreGive(ipc->m_status);
            ESP_LOGI(TAG, "Parada por perda de rede (comm_trip): %s",
                     cmd->comm_fault_enable ? "ATIVADA" : "DESATIVADA (apenas aviso)");
            break;

        case CMD_ACK_COMM_WARN:
            xSemaphoreTake(ipc->m_status, portMAX_DELAY);
            g_shared_status.comm_warn = false;
            xSemaphoreGive(ipc->m_status);
            ESP_LOGI(TAG, "Aviso de comunicacao (comm_warn) reconhecido e limpo");
            break;

        default:
            break;
    }
}

/* Tarefa principal do supervisor */
void task_supervisor(void *pvParameters)
{
    sys_ipc_t *ipc = (sys_ipc_t *)pvParameters;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(SUPERVISOR_PERIOD_MS);

    uint8_t pot_div    = 0;
    uint8_t fault_div  = 0;
    bool    fault_led  = false;
    uint32_t link_lost_ms  = 0;     /* Para perda de link */
    bool link_ever_ok = false;      /* Para detectar primeira perda de link */
    uint32_t hb_silence_ms = 0;     /* Para verificação de heartbeat */


    /* Transicao inicial: INIT -> IDLE ou FAULT se fonte do motor estiver desligada */
    local_ui_set_direction_leds(0);
    if (is_drv_fault_active()) {
        enter_fault(ipc, FAULT_DRV_OVERCURRENT, "DRV8833 ULT/UVLO");
    } else {
        set_state(ipc, SYS_IDLE);   /* Parado */
    }

    xSemaphoreTake(ipc->m_status, portMAX_DELAY);
    g_shared_status.comm_fault_enable = (SUPERVISOR_DEFAULT_COMM_TRIP != 0);
    xSemaphoreGive(ipc->m_status);

    while (1) {
        vTaskDelayUntil(&last_wake, period);

        /* 1. Monitor de Seguranca - maxima prioridade dentro do supervisor */
        if (is_drv_fault_active()) {
            enter_fault(ipc, FAULT_DRV_OVERCURRENT, "DRV8833 ULT/UVLO");        /* Falha de tensão */
        } else if ((xEventGroupGetBits(ipc->evt_system) & EVT_ENC_FAULT) != 0) {
            enter_fault(ipc, FAULT_ENC_TIMEOUT, "ENCODER/STALL");               /* Falha no encoder/ stall */
        }
        /* 1.1. Monitor de perda de comunicacao remota */
        sys_state_t cur_state = get_state(ipc);
        xSemaphoreTake(ipc->m_params, portMAX_DELAY);
        ctrl_mode_t cur_mode = g_shared_params.mode;
        xSemaphoreGive(ipc->m_params);

        xSemaphoreTake(ipc->m_status, portMAX_DELAY);
        bool comm_trip = g_shared_status.comm_fault_enable;
        xSemaphoreGive(ipc->m_status);

        EventBits_t net_bits = xEventGroupGetBits(ipc->evt_system);
        if ((net_bits & EVT_WEB_ALIVE) != 0) {
            xEventGroupClearBits(ipc->evt_system, EVT_WEB_ALIVE);
            hb_silence_ms = 0;
        }

        bool link_ok = ((net_bits & (EVT_WIFI_OK | EVT_MQTT_OK)) ==
                        (EVT_WIFI_OK | EVT_MQTT_OK));
        if (link_ok) {
            link_ever_ok = true;
            link_lost_ms = 0;
        } else if (link_ever_ok) {
            if (link_lost_ms < COMM_LINK_TIMEOUT_MS) {
                link_lost_ms += SUPERVISOR_PERIOD_MS;
            }
            if (link_lost_ms >= COMM_LINK_TIMEOUT_MS) {
                xSemaphoreTake(ipc->m_status, portMAX_DELAY);
                if (!g_shared_status.comm_warn) {
                    g_shared_status.comm_warn = true;
                    ESP_LOGW(TAG, "Perda de Wi-Fi/MQTT detectada (comm_trip=%d)",
                             (int)comm_trip);
                }
                xSemaphoreGive(ipc->m_status);
            }
            if (comm_trip && cur_state == SYS_RUNNING &&
                cur_mode == CTRL_MODE_REMOTE) {
                xSemaphoreTake(ipc->m_status, portMAX_DELAY);
                g_shared_status.comm_warn = true;
                xSemaphoreGive(ipc->m_status);
                enter_fault(ipc, FAULT_WEB_TIMEOUT, "PERDA WIFI/MQTT");
                hb_silence_ms = 0;
            }
        }

        /* Em modo remoto, a falta de heartbeat tambem e uma falha de comunicacao. */
        if (comm_trip && cur_state == SYS_RUNNING && cur_mode == CTRL_MODE_REMOTE) {
            if (hb_silence_ms < COMM_HB_TIMEOUT_MS) {
                hb_silence_ms += SUPERVISOR_PERIOD_MS;
            }
            if (hb_silence_ms >= COMM_HB_TIMEOUT_MS) {
                enter_fault(ipc, FAULT_WEB_TIMEOUT, "TIMEOUT SCADA");
                hb_silence_ms = 0;
            }
        } else {
            hb_silence_ms = 0;
        }

        /* 2. Leitura dos botoes locais (SH e SAH ) */
        local_btn_event_t btn = local_ui_poll_buttons();
        if (btn != LOCAL_BTN_NONE) {
            sys_state_t state = get_state(ipc);

            if (state == SYS_FAULT) {
                /* Qualquer clique nos botoes reseta a falha, so libera se ULT estiver OK */
                control_cmd_t rst = { .type = CMD_RESET_FAULT };
                xQueueSend(ipc->q_cmd, &rst, 0);
            } else {
                bool req_fwd = (btn == LOCAL_BTN_CW_PRESSED);

                xSemaphoreTake(ipc->m_params, portMAX_DELAY);
                bool cur_fwd = g_shared_params.direction_fwd;
                g_shared_params.mode = CTRL_MODE_LOCAL;
                if (!SUPERVISOR_USE_POT && g_shared_params.setpoint_rpm < 1.0f) {
                    g_shared_params.setpoint_rpm = SUPERVISOR_FALLBACK_RPM;
                }
                xSemaphoreGive(ipc->m_params);

                if (state == SYS_RUNNING && cur_fwd == req_fwd) {
                    /* Clique no mesmo sentido -> para o motor */
                    control_cmd_t stop_cmd = { .type = CMD_STOP };
                    xQueueSend(ipc->q_cmd, &stop_cmd, 0);
                } else {
                    /* Define sentido e liga */
                    control_cmd_t dir_cmd = {
                        .type          = CMD_SET_DIRECTION,
                        .direction_fwd = req_fwd,
                    };
                    xQueueSend(ipc->q_cmd, &dir_cmd, 0);

                    if (state == SYS_IDLE) {
                        control_cmd_t start_cmd = { .type = CMD_START };
                        xQueueSend(ipc->q_cmd, &start_cmd, 0);
                    }
                }
            }
        }

        /* 3. Leitura do potenciometro a cada 100 ms com arbitragem */
/* Está definido com #, caso a variavel seja 0 esse trecho não será compilado */
#if SUPERVISOR_USE_POT
        if (++pot_div >= 2) {
            pot_div = 0;
            float pot_rpm = 0.0f;
            bool  changed = false;
            if (local_ui_read_pot(SUPERVISOR_MAX_RPM, NULL, NULL, &pot_rpm, &changed) == ESP_OK && changed) {

                /* O semáforo só entra se o operador realmente girou o potenciometro */
                xSemaphoreTake(ipc->m_params, portMAX_DELAY);
                g_shared_params.mode         = CTRL_MODE_LOCAL;
                g_shared_params.setpoint_rpm = pot_rpm;
                params_sanitize(&g_shared_params);
                xSemaphoreGive(ipc->m_params);
            }
        }
#else
        (void)pot_div;
#endif

        /* 4. Drena e executa todos os comandos pendentes na fila q_cmd */
        control_cmd_t rx_cmd;
        while (xQueueReceive(ipc->q_cmd, &rx_cmd, 0) == pdTRUE) {
            process_cmd(ipc, &rx_cmd);
        }

        /* 5. Atualiza LEDs indicadores conforme o estado real da FSM */
        sys_state_t state = get_state(ipc);
        if (state == SYS_RUNNING) {
            xSemaphoreTake(ipc->m_params, portMAX_DELAY);
            bool fwd = g_shared_params.direction_fwd;
            xSemaphoreGive(ipc->m_params);
            local_ui_set_direction_leds(fwd ? +1 : -1);
        } else if (state == SYS_FAULT) {
            /* Em falha: alterna os dois LEDs a cada 250 ms */
            if (++fault_div >= 5) {
                fault_div = 0;
                fault_led = !fault_led;
                local_ui_set_direction_leds(fault_led ? +1 : -1);
            }
        } else {
            local_ui_set_direction_leds(0);
        }
    }
}