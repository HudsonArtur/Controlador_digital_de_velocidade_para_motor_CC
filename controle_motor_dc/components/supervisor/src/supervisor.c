/* Executa a FSM de supervisão do sistema, incluindo monitoramento de falhas,
 * leitura de botoes e potenciometro, e envio de comandos para a FSM de controle
 *
 * Autor: João Antônio Pedro Dimitri Farias Martins de Lima
 * Data: 2026-12-08
 * Versão: 1.0

*/

#include "supervisor.h"     /* Biblioteca de supervisão do sistema */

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

/* Retorna o tempo atual em ms */
static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

/* Leitura do pino ULT (ativo em LOW)  */
static bool is_drv_fault_active(void)
{
    return (gpio_get_level(PIN_MOTOR_ULT) == 0);
}

/* Função para caso de falha */
static void enter_fault(sys_ipc_t *ipc, fault_code_t code, const char *msg)
{
    xSemaphoreTake(ipc->m_status, portMAX_DELAY);
    if (g_shared_status.state != SYS_FAULT) {               /* Evita log repetido se a falha ja estiver ativa */
        g_shared_status.state        = SYS_FAULT;           /* Dados da falha */
        g_shared_status.fault_code   = (uint32_t)code;
        g_shared_status.timestamp_ms = now_ms();
        strncpy(g_shared_status.fault_msg, msg, sizeof(g_shared_status.fault_msg) - 1);
        g_shared_status.fault_msg[sizeof(g_shared_status.fault_msg) - 1] = '\0';
        ESP_LOGE(TAG, "FSM -> SYS_FAULT (code=%u): %s", (unsigned)code, g_shared_status.fault_msg);
    }
    xSemaphoreGive(ipc->m_status);

    xEventGroupClearBits(ipc->evt_system, EVT_START | EVT_ENC_FAULT);       /* Limpa bit  */
    xEventGroupSetBits(ipc->evt_system, EVT_STOP);                          /* Define bit */
}

/* Função para definir o estado do sistema */
static void set_state(sys_ipc_t *ipc, sys_state_t next_state)
{
    xSemaphoreTake(ipc->m_status, portMAX_DELAY);
    if (g_shared_status.state != next_state) {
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
                if (is_drv_fault_active()) {
                    ESP_LOGW(TAG, "Reset negado: pino ULT (DRV8833) ainda em falha!");
                } else {
                    xEventGroupClearBits(ipc->evt_system, EVT_ENC_FAULT);
                    set_state(ipc, SYS_IDLE);   /* Parado */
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

    /* Transicao inicial: INIT -> IDLE ou FAULT se fonte do motor estiver desligada) */
    local_ui_set_direction_leds(0);
    if (is_drv_fault_active()) {
        enter_fault(ipc, FAULT_DRV_OVERCURRENT, "DRV8833 ULT/UVLO");
    } else {
        set_state(ipc, SYS_IDLE);   /* Parado */
    }

    while (1) {
        vTaskDelayUntil(&last_wake, period);

        /* 1. Monitor de Seguranca - maxima prioridade dentro do supervisor */
        if (is_drv_fault_active()) {
            enter_fault(ipc, FAULT_DRV_OVERCURRENT, "DRV8833 ULT/UVLO");        /* Falha de sobrecorrente*/
        } else if ((xEventGroupGetBits(ipc->evt_system) & EVT_ENC_FAULT) != 0) {
            enter_fault(ipc, FAULT_ENC_TIMEOUT, "ENCODER/STALL");               /* Falha no encoder/ stall */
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