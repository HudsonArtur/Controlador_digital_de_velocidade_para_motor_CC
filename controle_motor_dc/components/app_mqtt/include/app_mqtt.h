/* Bibloteca de comunicação MQTT

 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-15
 * Versão: 1.1 


*/

#ifndef APP_MQTT_H
#define APP_MQTT_H

#include <stdbool.h>
#include "control_types.h"

/* Broker e topicos padrao (troque pelo IP do seu broker local/SCADA se desejar) */
#define APP_MQTT_BROKER_URI     "mqtt://test.mosquitto.org:1883"
#define APP_MQTT_TOPIC_TEL      "ele0629_m06_9470b4/telemetry"
#define APP_MQTT_TOPIC_CMD      "ele0629_m06_9470b4/cmd"
#define APP_MQTT_TOPIC_STATUS   "ele0629_m06_9470b4/status"
/* Send {"cmd":"get_log"} to CMD and reassemble start/chunk/end frames from this topic. */
#define APP_MQTT_TOPIC_LOG      "ele0629_m06_9470b4/log/csv"

/**
 * @brief Tarefa FreeRTOS de comunicacao (Core 0): consome q_telemetry,
 *        atualiza o snapshot local e publica JSON no broker MQTT a 10 Hz.
 */
void task_comm(void *pvParameters);

/**
 * @brief Copia de forma segura a amostra de telemetria mais recente
 *        para uso da task_display e do futuro web_server.
 */
bool app_mqtt_get_latest_telemetry(telemetry_sample_t *out_sample);

#endif /* APP_MQTT_H */