/* Biblioteca do Display OLED SSD1306
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-06
 * Versão: 1.0
 */


#ifndef DISPLAY_OLED_H      /* Guarda de cabecalho */
#define DISPLAY_OLED_H      /* Definição de cabecalho */

#include <stdint.h>         /* Tipos de dados de tamanho fixo */
#include "esp_err.h"        /* Biblioteca de tratamento de erros */

/* Inicializa o I2C master, testa presenca do OLED (0x3C) e configura o controlador SSD1306 */
esp_err_t display_oled_init(void);

/* Limpa o framebuffer interno */
void display_oled_clear(void);

/* Desenha as informações no display OLED  
 * Cada pagina tem 8 pixels de altura; cada caractere ocupa 6 colunas */
void display_oled_draw_text(uint8_t page, uint8_t col, const char *text);

/* Envia o framebuffer via I2C */
esp_err_t display_oled_refresh(void);

/* Monta e atualiza a tela de status do controlador */
esp_err_t display_oled_show_status(const char *state_str, float sp_rpm,
                                   float pv_rpm, int8_t dir, uint32_t uptime_s);

#endif /* DISPLAY_OLED_H */