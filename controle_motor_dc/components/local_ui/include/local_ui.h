#ifndef LOCAL_UI_H
#define LOCAL_UI_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* Eventos de clique gerados pelos botoes apos debounce */
typedef enum {
    LOCAL_BTN_NONE = 0,
    LOCAL_BTN_CW_PRESSED,   /* Botao branco (SH) pressionado */
    LOCAL_BTN_CCW_PRESSED   /* Botao vermelho (SAH) pressionado */
} local_btn_event_t;

/**
 * @brief Inicializa ADC1 (potenciometro), GPIOs dos botoes (pull-up) e LEDs (apagados).
 */
esp_err_t local_ui_init(void);

/**
 * @brief Le o potenciometro com media de 16 amostras e histerese contra ruido.
 *
 * @param max_rpm  Teto de velocidade para conversao (ex.: 170.0f RPM).
 * @param out_raw  Valor estavel de 12 bits (0..4095). Pode ser NULL.
 * @param out_pct  Percentual correspondente (0.0..100.0%). Pode ser NULL.
 * @param out_rpm  Setpoint em RPM (0.0..max_rpm). Pode ser NULL.
 * @param changed  true se houve variacao acima da histerese desde a ultima leitura. Pode ser NULL.
 */
esp_err_t local_ui_read_pot(float max_rpm, int *out_raw, float *out_pct, float *out_rpm, bool *changed);

/**
 * @brief Atualiza o debounce dos botoes e retorna se houve um novo clique.
 *        Deve ser chamada periodicamente (ex.: a cada 10 a 20 ms).
 */
local_btn_event_t local_ui_poll_buttons(void);

/**
 * @brief Atualiza os LEDs indicadores conforme o sentido ativo.
 * @param dir +1 (LED SH aceso), -1 (LED SAH aceso), 0 (ambos apagados).
 */
esp_err_t local_ui_set_direction_leds(int8_t dir);

#endif /* LOCAL_UI_H */