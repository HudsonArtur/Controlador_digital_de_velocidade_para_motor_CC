/* Executa a tarefa de comunicacao MQTT, publica telemetria e recebe comandos remotos
   via JSON. Tambem implementa exportacao de log CSV via MQTT (com confirmacao QoS 1)

 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-15
 * Versão: 1.1

*/

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "cJSON.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "mqtt_client.h"

#include "app_mqtt.h"
#include "board_pins.h"
#include "motor_hbridge.h"
#include "params_manager.h"
#include "storage.h"

static const char *TAG = "APP_MQTT";

/* Publica 1 a cada 10 ciclos de 10 ms -> 10 Hz (evita saturar broker/rede) */
#define MQTT_TELEMETRY_DECIMATION   50      /* 50 x 10 ms = 500 ms (2 Hz) */
#define MQTT_MAX_OUTBOX_BYTES       1024    /* Evita acumulo de fila se a rede atrasar */
#define MQTT_LOG_CHUNK_SIZE         512U
#define MQTT_LOG_ACK_TIMEOUT_MS     5000U
#define TASK_CSV_STACK              4096U

static sys_ipc_t              *s_ipc            = NULL;
static esp_mqtt_client_handle_t s_client        = NULL;
static QueueHandle_t            s_puback_queue  = NULL;
static QueueHandle_t            s_log_request_queue = NULL;
static SemaphoreHandle_t       s_m_latest       = NULL;
static portMUX_TYPE             s_log_transfer_mux = portMUX_INITIALIZER_UNLOCKED;
static bool                     s_log_transfer_active;
static telemetry_sample_t      s_latest_sample  = {0};
static bool                    s_has_sample     = false;
static bool s_mqtt_ever_connected = false;

static void push_remote_cmd(const control_cmd_t *cmd)
{
    if (s_ipc && s_ipc->q_cmd) {
        xQueueSend(s_ipc->q_cmd, cmd, 0);
    }
}

/* Interpreta comandos JSON recebidos em lab/motor06/cmd */
static void handle_cmd_json(const char *data, int len)
{
    if (len <= 0 || len >= 256) {
        return;
    }

    char buf[256];
    memcpy(buf, data, (size_t)len);
    buf[len] = '\0';

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        ESP_LOGW(TAG, "JSON invalido recebido: %s", buf);
        return;
    }

    /* Qualquer JSON valido (ex.: {"hb":1} do Scada-LTS) renova o watchdog remoto */
    if (s_ipc && s_ipc->evt_system) {
        xEventGroupSetBits(s_ipc->evt_system, EVT_WEB_ALIVE);
    }

    /* 1. Comandos de estado: {"cmd":"start" | "stop" | "reset"} */
    cJSON *j_cmd = cJSON_GetObjectItem(root, "cmd");
    if (cJSON_IsString(j_cmd) && j_cmd->valuestring != NULL) {
        if (strcmp(j_cmd->valuestring, "start") == 0) {
            control_cmd_t m = { .type = CMD_SET_MODE, .mode = CTRL_MODE_REMOTE };
            control_cmd_t c = { .type = CMD_START };
            push_remote_cmd(&m);
            push_remote_cmd(&c);
        } else if (strcmp(j_cmd->valuestring, "stop") == 0) {
            control_cmd_t c = { .type = CMD_STOP };
            push_remote_cmd(&c);
        } else if (strcmp(j_cmd->valuestring, "reset") == 0) {
            control_cmd_t c = { .type = CMD_RESET_FAULT };
            push_remote_cmd(&c);
        } else if (strcmp(j_cmd->valuestring, "ack_comm") == 0) {
            control_cmd_t c = { .type = CMD_ACK_COMM_WARN };
            push_remote_cmd(&c);
        } else if (strcmp(j_cmd->valuestring, "get_log") == 0) {
            uint8_t request = 1;
            if (s_log_request_queue == NULL ||
                xQueueSend(s_log_request_queue, &request, 0) != pdTRUE) {
                ESP_LOGW(TAG, "CSV export request queue full");
            }
        }
    }

    /* 2. Setpoint remoto: {"sp":110.0} */
    cJSON *j_sp = cJSON_GetObjectItem(root, "sp");
    if (cJSON_IsNumber(j_sp)) {
        control_cmd_t m = { .type = CMD_SET_MODE, .mode = CTRL_MODE_REMOTE };
        control_cmd_t c = { .type = CMD_SET_SETPOINT, .setpoint_rpm = (float)j_sp->valuedouble };
        push_remote_cmd(&m);
        push_remote_cmd(&c);
    }

    /* 3. Sentido remoto: {"dir":1} (SH) ou {"dir":-1} (SAH) */
    cJSON *j_dir = cJSON_GetObjectItem(root, "dir");
    if (cJSON_IsNumber(j_dir)) {
        control_cmd_t c = {
            .type          = CMD_SET_DIRECTION,
            .direction_fwd = (j_dir->valueint >= 0),
        };
        push_remote_cmd(&c);
    }

    /* 4. Ganhos PID em tempo real (CT07): {"kp":0.25,"ki":1.20,"kd":0.0} */
    cJSON *j_kp = cJSON_GetObjectItem(root, "kp");
    cJSON *j_ki = cJSON_GetObjectItem(root, "ki");
    cJSON *j_kd = cJSON_GetObjectItem(root, "kd");
    if (cJSON_IsNumber(j_kp) || cJSON_IsNumber(j_ki) || cJSON_IsNumber(j_kd)) {
        control_params_t cur;
        xSemaphoreTake(s_ipc->m_params, portMAX_DELAY);
        cur = g_shared_params;
        xSemaphoreGive(s_ipc->m_params);

        control_cmd_t c = {
            .type = CMD_SET_GAINS,
            .kp   = cJSON_IsNumber(j_kp) ? (float)j_kp->valuedouble : cur.kp,
            .ki   = cJSON_IsNumber(j_ki) ? (float)j_ki->valuedouble : cur.ki,
            .kd   = cJSON_IsNumber(j_kd) ? (float)j_kd->valuedouble : cur.kd,
        };
        push_remote_cmd(&c);
    }
    cJSON *j_trip = cJSON_GetObjectItem(root, "comm_trip");
    if (cJSON_IsBool(j_trip) || cJSON_IsNumber(j_trip)) {
        control_cmd_t c = {
            .type              = CMD_SET_COMM_TRIP,
            .comm_fault_enable = cJSON_IsBool(j_trip)
                                ? cJSON_IsTrue(j_trip)
                                : (j_trip->valueint != 0),
        };
        push_remote_cmd(&c);
    }

    cJSON_Delete(root);
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base,
                               int32_t event_id, void *event_data)
{
    (void)handler_args;
    (void)base;
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;

    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            s_mqtt_ever_connected = true;
            xEventGroupSetBits(s_ipc->evt_system, EVT_MQTT_OK);
            esp_mqtt_client_subscribe(event->client, APP_MQTT_TOPIC_CMD, 1);
            esp_mqtt_client_publish(event->client, APP_MQTT_TOPIC_STATUS, "ONLINE", 0, 1, 1);
            ESP_LOGI(TAG, "Conectado ao broker MQTT (%s)", APP_MQTT_BROKER_URI);
            break;

        case MQTT_EVENT_DISCONNECTED:
            xEventGroupClearBits(s_ipc->evt_system, EVT_MQTT_OK);
            if (s_mqtt_ever_connected && s_ipc && s_ipc->m_status) {
                if (xSemaphoreTake(s_ipc->m_status, pdMS_TO_TICKS(50)) == pdTRUE) {
                    g_shared_status.mqtt_drop_count++;
                    xSemaphoreGive(s_ipc->m_status);
                }
            }
            ESP_LOGW(TAG, "Desconectado do broker MQTT");
            break;

        case MQTT_EVENT_PUBLISHED: {
            portENTER_CRITICAL(&s_log_transfer_mux);
            bool log_transfer_active = s_log_transfer_active;
            portEXIT_CRITICAL(&s_log_transfer_mux);
            if (log_transfer_active && s_puback_queue != NULL) {
                int msg_id = event->msg_id;
                if (xQueueSend(s_puback_queue, &msg_id, 0) != pdTRUE) {
                    ESP_LOGW(TAG, "Fila de PUBACK cheia; confirmacao descartada");
                }
            }
            break;
        }

        case MQTT_EVENT_DATA:
        if (event->retain) {
            ESP_LOGW(TAG, "Comando retido ignorado por seguranca");
            break;
        }
        if (event->topic_len == (int)strlen(APP_MQTT_TOPIC_CMD) &&
            strncmp(event->topic, APP_MQTT_TOPIC_CMD, (size_t)event->topic_len) == 0) {
            ESP_LOGI(TAG, "CMD MQTT recebido: %.*s", event->data_len, event->data);
            handle_cmd_json(event->data, event->data_len);
        }
        break;

        default:
            break;
    }
}

static void clear_publish_acks(void)
{
    int msg_id;
    while (xQueueReceive(s_puback_queue, &msg_id, 0) == pdTRUE) {
    }
}

static void set_log_transfer_active(bool active)
{
    portENTER_CRITICAL(&s_log_transfer_mux);
    s_log_transfer_active = active;
    portEXIT_CRITICAL(&s_log_transfer_mux);
}

static bool wait_for_publish_ack(int expected_msg_id)
{
    const TickType_t timeout = pdMS_TO_TICKS(MQTT_LOG_ACK_TIMEOUT_MS);
    const TickType_t started = xTaskGetTickCount();

    while ((xTaskGetTickCount() - started) < timeout) {
        if ((xEventGroupGetBits(s_ipc->evt_system) & EVT_MQTT_OK) == 0) {
            return false;
        }

        TickType_t elapsed = xTaskGetTickCount() - started;
        TickType_t remaining = timeout - elapsed;
        int acked_msg_id;
        if (xQueueReceive(s_puback_queue, &acked_msg_id, remaining) != pdTRUE) {
            return false;
        }
        if (acked_msg_id == expected_msg_id) {
            return true;
        }
    }
    return false;
}

static bool publish_log_frame(cJSON *frame)
{
    if (frame == NULL) {
        ESP_LOGE(TAG, "Could not allocate CSV transfer frame");
        return false;
    }
    if (s_client == NULL ||
        (xEventGroupGetBits(s_ipc->evt_system) & EVT_MQTT_OK) == 0) {
        cJSON_Delete(frame);
        return false;
    }

    char *payload = cJSON_PrintUnformatted(frame);
    cJSON_Delete(frame);
    if (payload == NULL) {
        ESP_LOGE(TAG, "Could not serialize CSV transfer frame");
        return false;
    }

    int msg_id = esp_mqtt_client_publish(s_client, APP_MQTT_TOPIC_LOG,
                                         payload, 0, 1, 0);
    cJSON_free(payload);
    if (msg_id < 0) {
        ESP_LOGE(TAG, "Could not queue CSV transfer frame");
        return false;
    }
    if (!wait_for_publish_ack(msg_id)) {
        ESP_LOGE(TAG, "Timed out waiting for CSV frame PUBACK (id=%d)", msg_id);
        return false;
    }
    return true;
}

static cJSON *new_log_frame(const char *type, uint32_t transfer_id)
{
    cJSON *frame = cJSON_CreateObject();
    if (frame == NULL ||
        cJSON_AddStringToObject(frame, "type", type) == NULL ||
        cJSON_AddNumberToObject(frame, "transfer_id", transfer_id) == NULL) {
        cJSON_Delete(frame);
        return NULL;
    }
    return frame;
}

static bool publish_log_error(uint32_t transfer_id, const char *reason)
{
    cJSON *frame = new_log_frame("error", transfer_id);
    if (frame == NULL ||
        cJSON_AddStringToObject(frame, "reason", reason) == NULL) {
        cJSON_Delete(frame);
        ESP_LOGE(TAG, "Could not create CSV export error frame");
        return false;
    }
    return publish_log_frame(frame);
}

static bool publish_csv_log_frames(uint32_t transfer_id)
{
    size_t file_size = 0;
    esp_err_t err = storage_log_size(&file_size);
    if (err != ESP_OK) {
        const char *reason = (err == ESP_ERR_NOT_FOUND) ? "log_not_found" : "read_error";
        ESP_LOGW(TAG, "CSV export cannot start: %s", reason);
        publish_log_error(transfer_id, reason);
        return false;
    }

    cJSON *start = new_log_frame("start", transfer_id);
    if (start == NULL ||
        cJSON_AddNumberToObject(start, "size", (double)file_size) == NULL ||
        cJSON_AddNumberToObject(start, "chunk_size", MQTT_LOG_CHUNK_SIZE) == NULL) {
        cJSON_Delete(start);
        ESP_LOGE(TAG, "Could not create CSV export start frame");
        return false;
    }
    if (!publish_log_frame(start)) {
        return false;
    }

    size_t offset = 0;
    uint32_t sequence = 0;
    char chunk[MQTT_LOG_CHUNK_SIZE + 1U];
    while (offset < file_size) {
        size_t requested = file_size - offset;
        if (requested > MQTT_LOG_CHUNK_SIZE) {
            requested = MQTT_LOG_CHUNK_SIZE;
        }

        size_t bytes_read = 0;
        err = storage_read_log(offset, chunk, requested, &bytes_read);
        if (err != ESP_OK || bytes_read != requested) {
            ESP_LOGE(TAG, "CSV read failed at offset %u",
                     (unsigned)offset);
            publish_log_error(transfer_id, "read_error");
            return false;
        }
        chunk[bytes_read] = '\0';

        cJSON *frame = new_log_frame("chunk", transfer_id);
        if (frame == NULL ||
            cJSON_AddNumberToObject(frame, "seq", sequence) == NULL ||
            cJSON_AddStringToObject(frame, "data", chunk) == NULL) {
            cJSON_Delete(frame);
            ESP_LOGE(TAG, "Could not create CSV chunk frame");
            return false;
        }
        if (!publish_log_frame(frame)) {
            return false;
        }

        offset += bytes_read;
        sequence++;
    }

    cJSON *end = new_log_frame("end", transfer_id);
    if (end == NULL ||
        cJSON_AddNumberToObject(end, "chunks", sequence) == NULL) {
        cJSON_Delete(end);
        ESP_LOGE(TAG, "Could not create CSV export end frame");
        return false;
    }
    if (!publish_log_frame(end)) {
        return false;
    }

    ESP_LOGI(TAG, "CSV export complete (id=%lu, bytes=%u, chunks=%lu)",
             (unsigned long)transfer_id, (unsigned)file_size,
             (unsigned long)sequence);
    return true;
}

static bool publish_csv_log(void)
{
    set_log_transfer_active(true);
    clear_publish_acks();
    uint32_t transfer_id = (uint32_t)xTaskGetTickCount();
    bool result = publish_csv_log_frames(transfer_id);
    set_log_transfer_active(false);
    return result;
}

static void task_csv_transfer(void *pvParameters)
{
    (void)pvParameters;
    uint8_t request;

    while (true) {
        if (xQueueReceive(s_log_request_queue, &request, portMAX_DELAY) == pdTRUE) {
            if ((xEventGroupGetBits(s_ipc->evt_system) & EVT_MQTT_OK) != 0) {
                publish_csv_log();
            } else {
                ESP_LOGW(TAG, "CSV export unavailable: MQTT disconnected");
            }
        }
    }
}

bool app_mqtt_get_latest_telemetry(telemetry_sample_t *out_sample)
{
    if (!out_sample || !s_m_latest) {
        return false;
    }
    bool ok = false;
    if (xSemaphoreTake(s_m_latest, pdMS_TO_TICKS(10)) == pdTRUE) {
        if (s_has_sample) {
            *out_sample = s_latest_sample;
            ok = true;
        }
        xSemaphoreGive(s_m_latest);
    }
    return ok;
}

typedef struct {
    int         state;
    ctrl_mode_t mode;
    float       sp;
    float       kp;
    float       ki;
    float       kd;
    int         ult;
    uint32_t    fault_code;
    int         ntp_ok;     /* Sincronização de data e hora */
    bool        comm_warn;
    bool        comm_trip;
    uint32_t    mqtt_drops;
} idle_pub_cache_t;

static int get_wifi_rssi(void)
{
    wifi_ap_record_t ap_info;
    if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
        return (int)ap_info.rssi;
    }
    return 0;
}

static const char *reset_reason_to_str(esp_reset_reason_t reason)
{
    switch (reason) {
        case ESP_RST_POWERON:   return "POWERON";
        case ESP_RST_EXT:       return "EXT_PIN";
        case ESP_RST_SW:        return "SW_RESET";
        case ESP_RST_PANIC:     return "PANIC";
        case ESP_RST_INT_WDT:   return "INT_WDT";
        case ESP_RST_TASK_WDT:  return "TASK_WDT";
        case ESP_RST_WDT:       return "OTHER_WDT";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        case ESP_RST_BROWNOUT:  return "BROWNOUT";
        default:                return "UNKNOWN";
    }
}

static int get_sntp_datetime(char *out_buf, size_t out_len)
{
    time_t now = 0;
    struct tm tm_info = {0};
    time(&now);
    localtime_r(&now, &tm_info);

    if ((tm_info.tm_year + 1900) >= 2025) {
        strftime(out_buf, out_len, "%Y-%m-%d %H:%M:%S", &tm_info);
        return 1;
    }
    snprintf(out_buf, out_len, "SYNCING");
    return 0;
}

static bool publish_telemetry_json(const telemetry_sample_t *sample, int qos)
{
    if (!sample || s_client == NULL) {
        return false;
    }
    if ((xEventGroupGetBits(s_ipc->evt_system) & EVT_MQTT_OK) == 0) {
        return false;
    }

    control_params_t params;
    xSemaphoreTake(s_ipc->m_params, portMAX_DELAY);
    params = g_shared_params;
    xSemaphoreGive(s_ipc->m_params);

    sys_status_t status;
    xSemaphoreTake(s_ipc->m_status, portMAX_DELAY);
    status = g_shared_status;
    xSemaphoreGive(s_ipc->m_status);

    const char *mode_str  = (params.mode == CTRL_MODE_REMOTE) ? "REMOTE" : "LOCAL";
    const char *fault_str = (status.fault_msg[0] != '\0') ? status.fault_msg : "OK";
    const int   ult_fault = motor_hbridge_is_fault() ? 1 : 0;
    const float rpm_err   = sample->rpm_setpoint - sample->rpm_measured;

    /* Diagnostico de recursos (RNF07) e sincronismo temporal (RNF09) */
    const unsigned long heap_free  = (unsigned long)esp_get_free_heap_size();
    const unsigned long heap_min   = (unsigned long)esp_get_minimum_free_heap_size();
    const unsigned long stack_comm = (unsigned long)uxTaskGetStackHighWaterMark(NULL);
    const unsigned long stack_ctrl = (s_ipc->h_task_control != NULL)
                                     ? (unsigned long)uxTaskGetStackHighWaterMark(s_ipc->h_task_control)
                                     : 0UL;
    const char *rst_str = reset_reason_to_str(esp_reset_reason());

    char dt_str[24];
    const int ntp_ok = get_sntp_datetime(dt_str, sizeof(dt_str));

    char payload[512];
    int n = snprintf(payload, sizeof(payload),
                     "{\"rpm\":%.2f,\"sp\":%.1f,\"err\":%.2f,\"pwm\":%.1f,\"dir\":%d,"
                     "\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.3f,"
                     "\"state\":\"%s\",\"mode\":\"%s\",\"ult\":%d,"
                     "\"fault_code\":%lu,\"fault_msg\":\"%s\","
                     "\"jitter_us\":%ld,\"heap\":%lu,\"heap_min\":%lu,"
                     "\"stack_ctrl\":%lu,\"stack_comm\":%lu,"
                     "\"rst\":\"%s\",\"ntp_ok\":%d,\"dt\":\"%s\","
                     "\"rssi\":%d,\"ts_ms\":%lu,\"comm_warn\":%d,"
                     "\"mqtt_drops\":%lu,\"comm_trip\":%d}",
                     sample->rpm_measured, sample->rpm_setpoint, rpm_err,
                     sample->pid_output_pct, (int)sample->direction,
                     params.kp, params.ki, params.kd,
                     sys_state_to_str(sample->state), mode_str, ult_fault,
                     (unsigned long)status.fault_code, fault_str,
                     (long)sample->loop_jitter_us, heap_free, heap_min,
                     stack_ctrl, stack_comm,
                     rst_str, ntp_ok, dt_str, get_wifi_rssi(),
                     (unsigned long)sample->timestamp_ms,
                     status.comm_warn ? 1 : 0,
                     (unsigned long)status.mqtt_drop_count,
                     status.comm_fault_enable ? 1 : 0);
                     /* Colocar esp_littlefs_info("littlefs", &total, &used) na fase 4, ao montar o littlefs */

    if (n <= 0 || n >= (int)sizeof(payload)) {
        return false;
    }

    int msg_id = esp_mqtt_client_publish(s_client, APP_MQTT_TOPIC_TEL, payload, n, qos, 0);
    return (msg_id >= 0);
}

void task_comm(void *pvParameters)
{
    s_ipc = (sys_ipc_t *)pvParameters;
    s_puback_queue = xQueueCreate(QUEUE_LOG_LEN, sizeof(int));
    s_log_request_queue = xQueueCreate(2, sizeof(uint8_t));
    s_m_latest = xSemaphoreCreateMutex();
    configASSERT(s_puback_queue != NULL);
    configASSERT(s_log_request_queue != NULL);
    configASSERT(s_m_latest != NULL);
    if (xTaskCreatePinnedToCore(task_csv_transfer, "task_csv", TASK_CSV_STACK,
                                NULL, TASK_COMM_PRIO - 1, NULL, 0) != pdPASS) {
        ESP_LOGE(TAG, "Could not create CSV transfer task");
        vTaskDelete(NULL);
    }
    uint8_t decimation = 0;
    idle_pub_cache_t cache = { .state = -1 }; /* -1 garante publicacao inicial */

    bool mqtt_started = false;
    while (1) {
    /* 1. Inicia/pausa o cliente MQTT conforme a disponibilidade real do Wi-Fi */
        EventBits_t bits = xEventGroupGetBits(s_ipc->evt_system);
        if ((bits & EVT_WIFI_OK) != 0) {
            if (s_client == NULL) {
                const esp_mqtt_client_config_t mqtt_cfg = {
                    .broker.address.uri           = APP_MQTT_BROKER_URI,
                    .network.timeout_ms           = 15000,
                    .network.reconnect_timeout_ms = 5000,
                    .session.keepalive            = 60,
                    .session.last_will.topic      = APP_MQTT_TOPIC_STATUS,
                    .session.last_will.msg        = "OFFLINE",
                    .session.last_will.qos        = 1,
                    .session.last_will.retain     = 1,
                };
                s_client = esp_mqtt_client_init(&mqtt_cfg);
                if (s_client != NULL) {
                    esp_mqtt_client_register_event(s_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
                }
            }
            if (s_client != NULL && !mqtt_started) {
                if (esp_mqtt_client_start(s_client) == ESP_OK) {
                 mqtt_started = true;
                }
            }
        } else if (s_client != NULL && mqtt_started) {
            esp_mqtt_client_stop(s_client);
            mqtt_started = false;
            xEventGroupClearBits(s_ipc->evt_system, EVT_MQTT_OK);
        }

        /* 2. Consome q_telemetry (ativa apenas em SYS_RUNNING) */
        telemetry_sample_t rx;
        if (xQueueReceive(s_ipc->q_telemetry, &rx, pdMS_TO_TICKS(100)) == pdTRUE) {
            if (xSemaphoreTake(s_m_latest, pdMS_TO_TICKS(10)) == pdTRUE) {
                s_latest_sample = rx;
                s_has_sample    = true;
                xSemaphoreGive(s_m_latest);
            }

            cache.state = (int)rx.state;

            if (++decimation >= MQTT_TELEMETRY_DECIMATION) {
                decimation = 0;
                publish_telemetry_json(&rx, 0); /* QoS 0 para fluxo continuo em RUNNING */
            }
        } else {
            /* 3. Fora de RUNNING: publica UMA vez na transicao (QoS 1) ou se parametro mudar */
            sys_status_t status;
            xSemaphoreTake(s_ipc->m_status, portMAX_DELAY);
            status = g_shared_status;
            xSemaphoreGive(s_ipc->m_status);

            if (status.state != SYS_RUNNING &&
                (xEventGroupGetBits(s_ipc->evt_system) & EVT_MQTT_OK) &&
                s_client != NULL) {

                control_params_t params;
                xSemaphoreTake(s_ipc->m_params, portMAX_DELAY);
                params = g_shared_params;
                xSemaphoreGive(s_ipc->m_params);

                int ult_now = motor_hbridge_is_fault() ? 1 : 0;

                char dt_tmp[24];
                int ntp_now = get_sntp_datetime(dt_tmp, sizeof(dt_tmp));

                bool changed = (cache.state != (int)status.state) ||
                               (cache.mode != params.mode) ||
                               (cache.ult != ult_now) ||
                               (cache.fault_code != status.fault_code) ||
                               (cache.ntp_ok != ntp_now) ||
                               (cache.comm_warn != status.comm_warn) ||
                               (cache.comm_trip != status.comm_fault_enable) ||
                               (cache.mqtt_drops != status.mqtt_drop_count) ||
                               (fabsf(cache.sp - params.setpoint_rpm) > 0.2f) ||
                               (fabsf(cache.kp - params.kp) > 0.001f) ||
                               (fabsf(cache.ki - params.ki) > 0.001f) ||
                               (fabsf(cache.kd - params.kd) > 0.0005f);

                if (changed) {
                    telemetry_sample_t idle_sample = {
                        .rpm_measured   = 0.0f,
                        .rpm_setpoint   = params.setpoint_rpm,
                        .pid_output_pct = 0.0f,
                        .loop_jitter_us = 0,
                        .direction      = 0,
                        .state          = status.state,
                        .timestamp_ms   = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS),
                    };

                    if (xSemaphoreTake(s_m_latest, pdMS_TO_TICKS(10)) == pdTRUE) {
                        s_latest_sample = idle_sample;
                        s_has_sample    = true;
                        xSemaphoreGive(s_m_latest);
                    }

                    /* So atualiza o cache se o broker aceitar; caso contrario tenta de novo */
                    if (publish_telemetry_json(&idle_sample, 1)) {
                        ESP_LOGI(TAG, "Estado publicado: %s (code=%lu, ult=%d)",
                                 sys_state_to_str(status.state),
                                 (unsigned long)status.fault_code, ult_now);
                        cache.state      = (int)status.state;
                        cache.mode       = params.mode;
                        cache.sp         = params.setpoint_rpm;
                        cache.kp         = params.kp;
                        cache.ki         = params.ki;
                        cache.kd         = params.kd;
                        cache.ult        = ult_now;
                        cache.fault_code = status.fault_code;
                        cache.ntp_ok     = ntp_now;
                        cache.comm_warn  = status.comm_warn;
                        cache.comm_trip  = status.comm_fault_enable;
                        cache.mqtt_drops = status.mqtt_drop_count;
                        decimation       = 0;
                    } else {
                        ESP_LOGW(TAG, "Falha ao publicar %s; nova tentativa em 100 ms",
                                 sys_state_to_str(status.state));
                    }
                }
            }
        }
    }
}