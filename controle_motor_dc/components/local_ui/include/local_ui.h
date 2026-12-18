/* Bibilioteca de interface local (potenciometro, botoes e LEDs) para o ESP32.
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-07
 * Versão: 1.0
*/

#ifndef LOCAL_UI_H      /* Guarda de cabecalho */
#define LOCAL_UI_H      /* Definicao do cabecalho */

#include <stdbool.h>    /* Uso de variaveis booleanas */
#include <stdint.h>     /* Uso de tipos de dados inteiros com tamanho fixo */
#include "esp_err.h"    /* Biblioteca de tratamento de erros */

/* Eventos de clique dos botoes */
typedef enum {
    LOCAL_BTN_NONE = 0,     /* Nenhum botao pressionado */
    LOCAL_BTN_CW_PRESSED,   /* Botao SH pressionado */
    LOCAL_BTN_CCW_PRESSED   /* Botao SAH pressionado */
} local_btn_event_t;

/* Inicializa ADC1 (potenciometro), GPIOs dos botoes (pull-up) e LEDs (apagados) */
esp_err_t local_ui_init(void);

/* Leitura do potenciometro e histerese */
 
 /* max_rpm: Maxima velocidade para conversao */
 /* out_raw:  Valor de 12 bits (0..4095). Pode ser NULL */
 /* out_pct:  Percentual (0.0..100.0%). Pode ser NULL */
 /* out_rpm:  Setpoint RPM (0.0..max_rpm). Pode ser NULL */
 /* changed:  true se acima da histerese desde a ultima leitura. Pode ser NULL */
esp_err_t local_ui_read_pot(float max_rpm, int *out_raw, float *out_pct, float *out_rpm, bool *changed);

/* Debounce dos botoes, retorna se houve um novo clique */
local_btn_event_t local_ui_poll_buttons(void);      /* Deve ser chamada periodicamente (ex.: a cada 10 a 20 ms) */

/* Atualiza os LEDs indicadores conforme o sentido ativo */
esp_err_t local_ui_set_direction_leds(int8_t dir); /* dir +1 (LED SH aceso), -1 (LED SAH aceso), 0 (ambos apagados) */

#endif /* LOCAL_UI_H */