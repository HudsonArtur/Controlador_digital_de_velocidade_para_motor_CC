/* Biblioteca de interface com o periferico PCNT do ESP32 para decodificacao de encoder em quadratura 
 * 
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-05
 * Versão: 1.0
*/

#ifndef ENCODER_PCNT_H      /* Guarda de cabecalho */
#define ENCODER_PCNT_H      /* Definição do cabecalho */

#include <stdint.h>         /* Uso de tipos de dados de tamanho fixo */
#include "esp_err.h"        /* Biblioteca de tratamento de erros */

/* Inicializa o periferico PCNT em modo quadratura 4x (C1 e C2) */
esp_err_t encoder_pcnt_init(void);

/* Le a contagem assinada bruta do PCNT */
esp_err_t encoder_pcnt_get_count(int32_t *out_count);

/* Zera o contador e a referencia interna de tempo */
esp_err_t encoder_pcnt_reset(void);

/* Calcula a velocidade em RPM e o sentido desde a ultima chamada.
 *
 *  dt_s    -> Intervalo de tempo em segundos ( > 0).
 *  out_rpm -> Velocidade calculada em RPM (com sinal). Pode ser NULL.
 *  out_dir -> Sentido após inversão por software: +1 positivo, -1 oposto, 0 parado.
 *             Pode ser NULL.
 */
esp_err_t encoder_pcnt_read_rpm(float dt_s, float *out_rpm, int8_t *out_dir);

#endif /* ENCODER_PCNT_H */