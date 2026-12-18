/* Execução do driver do display OLED SSD1306 via I2C
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2024-06-05
 * Versão: 1.0

*/

#include "display_oled.h"       /* Biblioteca do Display OLED SSD1306 */
#include "board_pins.h"         /* Definições de pinos do placa */

#include <ctype.h>              /* Funções de manipulação de caracteres */
#include <stdio.h>              /* Funções de entradas e saídas */
#include <string.h>             /* Funções de manipulação de strings */
#include "driver/i2c_master.h"  /* Driver do I2C master */
#include "esp_log.h"            /* Funções de logging */

static const char *TAG = "DISPLAY_OLED";

#define OLED_WIDTH          128 /* Largura do display em pixels */
#define OLED_PAGES          8   /* Número de páginas */
#define OLED_I2C_TIMEOUT_MS 100 /* Tempo limite para operações em milissegundos */

static i2c_master_bus_handle_t s_i2c_bus  = NULL;
static i2c_master_dev_handle_t s_oled_dev = NULL;
static uint8_t s_fb[OLED_PAGES][OLED_WIDTH];
static uint8_t s_tx_page[1 + OLED_WIDTH];   /* 1 byte controle (0x40) + 128 bytes da pagina */

/* Retorna 7 linhas de 5 bits para o caractere */
static void get_glyph_rows(char ch, uint8_t rows[7])
{
    static const uint8_t blank[7] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    const uint8_t *src = blank;
    char c = (char)toupper((unsigned char)ch);

    switch (c) {
        case '0': { static const uint8_t g[7] = {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}; src = g; break; }
        case '1': { static const uint8_t g[7] = {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}; src = g; break; }
        case '2': { static const uint8_t g[7] = {0x0E,0x11,0x01,0x06,0x08,0x10,0x1F}; src = g; break; }
        case '3': { static const uint8_t g[7] = {0x0E,0x11,0x01,0x06,0x01,0x11,0x0E}; src = g; break; }
        case '4': { static const uint8_t g[7] = {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}; src = g; break; }
        case '5': { static const uint8_t g[7] = {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E}; src = g; break; }
        case '6': { static const uint8_t g[7] = {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E}; src = g; break; }
        case '7': { static const uint8_t g[7] = {0x1F,0x01,0x02,0x04,0x08,0x08,0x08}; src = g; break; }
        case '8': { static const uint8_t g[7] = {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}; src = g; break; }
        case '9': { static const uint8_t g[7] = {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C}; src = g; break; }
        case 'A': { static const uint8_t g[7] = {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11}; src = g; break; }
        case 'B': { static const uint8_t g[7] = {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}; src = g; break; }
        case 'C': { static const uint8_t g[7] = {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E}; src = g; break; }
        case 'D': { static const uint8_t g[7] = {0x1C,0x12,0x11,0x11,0x11,0x12,0x1C}; src = g; break; }
        case 'E': { static const uint8_t g[7] = {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}; src = g; break; }
        case 'F': { static const uint8_t g[7] = {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10}; src = g; break; }
        case 'G': { static const uint8_t g[7] = {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F}; src = g; break; }
        case 'H': { static const uint8_t g[7] = {0x11,0x11,0x11,0x1F,0x11,0x11,0x11}; src = g; break; }
        case 'I': { static const uint8_t g[7] = {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E}; src = g; break; }
        case 'J': { static const uint8_t g[7] = {0x07,0x02,0x02,0x02,0x12,0x12,0x0C}; src = g; break; }
        case 'K': { static const uint8_t g[7] = {0x11,0x12,0x14,0x18,0x14,0x12,0x11}; src = g; break; }
        case 'L': { static const uint8_t g[7] = {0x10,0x10,0x10,0x10,0x10,0x10,0x1F}; src = g; break; }
        case 'M': { static const uint8_t g[7] = {0x11,0x1B,0x15,0x15,0x11,0x11,0x11}; src = g; break; }
        case 'N': { static const uint8_t g[7] = {0x11,0x19,0x15,0x13,0x11,0x11,0x11}; src = g; break; }
        case 'O': { static const uint8_t g[7] = {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}; src = g; break; }
        case 'P': { static const uint8_t g[7] = {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}; src = g; break; }
        case 'Q': { static const uint8_t g[7] = {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D}; src = g; break; }
        case 'R': { static const uint8_t g[7] = {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11}; src = g; break; }
        case 'S': { static const uint8_t g[7] = {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}; src = g; break; }
        case 'T': { static const uint8_t g[7] = {0x1F,0x04,0x04,0x04,0x04,0x04,0x04}; src = g; break; }
        case 'U': { static const uint8_t g[7] = {0x11,0x11,0x11,0x11,0x11,0x11,0x0E}; src = g; break; }
        case 'V': { static const uint8_t g[7] = {0x11,0x11,0x11,0x11,0x11,0x0A,0x04}; src = g; break; }
        case 'W': { static const uint8_t g[7] = {0x11,0x11,0x11,0x15,0x15,0x1B,0x11}; src = g; break; }
        case 'X': { static const uint8_t g[7] = {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11}; src = g; break; }
        case 'Y': { static const uint8_t g[7] = {0x11,0x11,0x0A,0x04,0x04,0x04,0x04}; src = g; break; }
        case 'Z': { static const uint8_t g[7] = {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F}; src = g; break; }
        case ':': { static const uint8_t g[7] = {0x00,0x04,0x04,0x00,0x04,0x04,0x00}; src = g; break; }
        case '.': { static const uint8_t g[7] = {0x00,0x00,0x00,0x00,0x00,0x0C,0x0C}; src = g; break; }
        case '-': { static const uint8_t g[7] = {0x00,0x00,0x00,0x1F,0x00,0x00,0x00}; src = g; break; }
        case '+': { static const uint8_t g[7] = {0x00,0x04,0x04,0x1F,0x04,0x04,0x00}; src = g; break; }
        case '%': { static const uint8_t g[7] = {0x18,0x19,0x02,0x04,0x08,0x13,0x03}; src = g; break; }
        case '/': { static const uint8_t g[7] = {0x01,0x02,0x02,0x04,0x08,0x08,0x10}; src = g; break; }
        case '!': { static const uint8_t g[7] = {0x04,0x04,0x04,0x04,0x04,0x00,0x04}; src = g; break; }
        case '=': { static const uint8_t g[7] = {0x00,0x00,0x1F,0x00,0x1F,0x00,0x00}; src = g; break; }
        default:  src = blank; break;
    }
    memcpy(rows, src, 7);
}

static esp_err_t oled_send_cmd_list(const uint8_t *cmds, size_t len)
{
    uint8_t buf[32];
    if (len + 1 > sizeof(buf)) {
        return ESP_ERR_INVALID_SIZE;
    }
    buf[0] = 0x00;  /* Control byte */
    memcpy(&buf[1], cmds, len);
    return i2c_master_transmit(s_oled_dev, buf, len + 1, OLED_I2C_TIMEOUT_MS);  /* Transmite os comandos via I2C */
}
/* Inicializa o display */
esp_err_t display_oled_init(void)
{
    if (s_oled_dev != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    /* 1. Inicializa o barramento I2C Master */
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = OLED_I2C_PORT,
        .sda_io_num = PIN_OLED_SDA,
        .scl_io_num = PIN_OLED_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags = {
            .enable_internal_pullup = true,
        },
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_i2c_bus);
    if (err != ESP_OK) return err;

    /* 2. Verifica resposta no barramento antes de configurar */
    err = i2c_master_probe(s_i2c_bus, OLED_I2C_ADDR, OLED_I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "OLED nao respondeu em 0x%02X (SDA=GPIO%d, SCL=GPIO%d)!",
                 OLED_I2C_ADDR, PIN_OLED_SDA, PIN_OLED_SCL);
        if (i2c_master_probe(s_i2c_bus, 0x3D, OLED_I2C_TIMEOUT_MS) == ESP_OK) {
            ESP_LOGW(TAG, "Dispositivo encontrado em 0x3D! Ajuste OLED_I2C_ADDR no board_pins.h."); /* Caso o endereço esteja errado no barramento */
        }
        return err;
    }

    /* 3. Cadastra o dispositivo no barramento I2C */
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = OLED_I2C_ADDR,
        .scl_speed_hz    = OLED_I2C_FREQ_HZ,
    };
    err = i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_oled_dev);
    if (err != ESP_OK) return err;

    /* 4. Sequencia de inicializacao do controlador SSD1306 (128x64) */
    static const uint8_t init_cmds[] = {
        0xAE,       /* Display OFF */
        0xD5, 0x80, /* Clock divide ratio */
        0xA8, 0x3F, /* Multiplex 1/64 (64 linhas) */
        0xD3, 0x00, /* Display offset = 0 */
        0x40,       /* Start line = 0 */
        0x8D, 0x14, /* Habilita Charge Pump interno */
        0x20, 0x02, /* Page Addressing Mode */
        0xA1,       /* Segment remap (espelhamento horizontal padrao) */
        0xC8,       /* COM scan direction (topo -> base) */
        0xDA, 0x12, /* COM pins (128x64 alternativo) */
        0x81, 0xCF, /* Contraste */
        0xD9, 0xF1, /* Pre-charge period */
        0xDB, 0x40, /* VCOMH deselect level */
        0xA4,       /* Exibir conteudo da RAM */
        0xA6,       /* Display normal (nao invertido) */
        0xAF        /* Display ON */
    };
    err = oled_send_cmd_list(init_cmds, sizeof(init_cmds));
    if (err != ESP_OK) return err;

    display_oled_clear();
    err = display_oled_refresh();
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "OLED SSD1306 iniciado (SDA=GPIO%d, SCL=GPIO%d, Addr=0x%02X, %d Hz)",
             PIN_OLED_SDA, PIN_OLED_SCL, OLED_I2C_ADDR, OLED_I2C_FREQ_HZ);
    return ESP_OK;
}
/* Limpa o framebuffer interno */
void display_oled_clear(void)
{
    memset(s_fb, 0x00, sizeof(s_fb));
}
/* Desenha texto no display  */
void display_oled_draw_text(uint8_t page, uint8_t col, const char *text)
{
    if (page >= OLED_PAGES || text == NULL) {
        return;
    }

    uint8_t x = col;
    while (*text != '\0' && (x + 6) <= OLED_WIDTH) {
        uint8_t rows[7];
        get_glyph_rows(*text, rows);

        /* Transpoe 7 linhas horizontais em 5 colunas verticais  */
        for (int cx = 0; cx < 5; cx++) {
            uint8_t col_byte = 0;
            for (int r = 0; r < 7; r++) {
                if ((rows[r] >> (4 - cx)) & 0x01) {
                    col_byte |= (uint8_t)(1U << r);
                }
            }
            s_fb[page][x + cx] = col_byte;
        }
        s_fb[page][x + 5] = 0x00; /* 1 coluna de espaco entre caracteres */
        x += 6;
        text++;
    }
}
/* Envia o framebuffer via I2C */
esp_err_t display_oled_refresh(void)
{
    if (s_oled_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    s_tx_page[0] = 0x40; /* Control byte: GDDRAM */

    for (uint8_t page = 0; page < OLED_PAGES; page++) {
        uint8_t pos_cmds[3] = {
            (uint8_t)(0xB0 | page), /* Seleciona pagina 0..7 */
            0x00,                   /* Coluna inferior = 0 */
            0x10                    /* Coluna superior = 0 */
        };
        esp_err_t err = oled_send_cmd_list(pos_cmds, sizeof(pos_cmds));
        if (err != ESP_OK) return err;

        memcpy(&s_tx_page[1], s_fb[page], OLED_WIDTH);
        err = i2c_master_transmit(s_oled_dev, s_tx_page, sizeof(s_tx_page), OLED_I2C_TIMEOUT_MS);
        if (err != ESP_OK) return err;
    }

    return ESP_OK;
}
/* Status do controlador */
esp_err_t display_oled_show_status(const char *state_str, float sp_rpm,
                                   float pv_rpm, int8_t dir, uint32_t uptime_s)
{   
    char line[24];
    const char *dir_str = (dir > 0) ? "SH (+)" : (dir < 0) ? "SAH (-)" : "PARADO";
    /* Texto apresentado na tela */
    display_oled_clear();
    display_oled_draw_text(0, 0, "MOTOR CC 6V - CT03");
    display_oled_draw_text(1, 0, "--------------------");

    snprintf(line, sizeof(line), "EST: %s", state_str ? state_str : "INIT");
    display_oled_draw_text(2, 0, line);

    snprintf(line, sizeof(line), "DIR: %s", dir_str);
    display_oled_draw_text(3, 0, line);

    snprintf(line, sizeof(line), "SP : %5.1f RPM", sp_rpm);
    display_oled_draw_text(5, 0, line);

    snprintf(line, sizeof(line), "PV : %5.1f RPM", pv_rpm);
    display_oled_draw_text(6, 0, line);

    snprintf(line, sizeof(line), "UP : %lus", (unsigned long)uptime_s);
    display_oled_draw_text(7, 0, line);

    return display_oled_refresh();
}