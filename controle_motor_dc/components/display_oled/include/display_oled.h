#ifndef DISPLAY_OLED_H
#define DISPLAY_OLED_H

#include <stdint.h>
#include "esp_err.h"

/**
 * @brief Inicializa o barramento I2C master, testa presenca do OLED (0x3C)
 *        e configura o controlador SSD1306 (128x64).
 */
esp_err_t display_oled_init(void);

/**
 * @brief Limpa o framebuffer interno (nao envia ao display ate chamar refresh).
 */
void display_oled_clear(void);

/**
 * @brief Desenha uma string ASCII na pagina (0..7) e coluna (0..127).
 *        Cada pagina tem 8 pixels de altura; cada caractere ocupa 6 colunas.
 */
void display_oled_draw_text(uint8_t page, uint8_t col, const char *text);

/**
 * @brief Envia todo o framebuffer (128x64) ao display via I2C.
 */
esp_err_t display_oled_refresh(void);

/**
 * @brief Monta e atualiza a tela padrao de status do controlador.
 */
esp_err_t display_oled_show_status(const char *state_str, float sp_rpm,
                                   float pv_rpm, int8_t dir, uint32_t uptime_s);

#endif /* DISPLAY_OLED_H */