/* ILI9341 / RP2350B, 320x240, RGB565, Pico SDK.
 * Draw into RAM; send changed 16x16 tiles on lcd_update().
 * All LCD calls must run on the same core, outside interrupt handlers.
 */
#include "console_spi.h"
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#define LCD_SPI spi0
#define LCD_RST 32u
#define LCD_DC  33u
#define LCD_SCK 34u
#define LCD_TX  35u
#define LCD_RX  36u
#define LCD_CS  37u
#ifndef LCD_SPI_HZ
#define LCD_SPI_HZ 10000000u /* conservative datasheet timing */
#endif
#ifndef LCD_MADCTL
#define LCD_MADCTL 0xE8u /* landscape, BGR; try 0xE8 for opposite rotation */
#endif
#define TILE 16
#define TX (LCD_WIDTH / TILE)
#define TY (LCD_HEIGHT / TILE)
_Static_assert(LCD_WIDTH == 320 && LCD_HEIGHT == 240, "Expected 320x240");

/* Pixels are stored in wire byte order: RGB565 MSB first on little-endian RP2350. */
static uint16_t frame[LCD_HEIGHT][LCD_WIDTH];
static uint16_t shown[LCD_HEIGHT][LCD_WIDTH];
static bool initialized;
static bool shown_valid;

static inline uint16_t wire_color(uint16_t c)
{
    return (uint16_t)((c << 8) | (c >> 8));
}

static void output_pin(uint pin, bool level)
{
    gpio_init(pin);
    gpio_put(pin, level);
    gpio_set_dir(pin, GPIO_OUT);
}

/* CS must already be low. spi_write_blocking waits for the transfer to finish. */
static void command_selected(uint8_t cmd, const uint8_t *data, size_t n)
{
    gpio_put(LCD_DC, 0);
    spi_write_blocking(LCD_SPI, &cmd, 1);
    if (n) {
        gpio_put(LCD_DC, 1);
        spi_write_blocking(LCD_SPI, data, n);
    }
}

static void command(uint8_t cmd, const uint8_t *data, size_t n)
{
    gpio_put(LCD_CS, 0);
    command_selected(cmd, data, n);
    gpio_put(LCD_CS, 1);
}

/* Program inclusive address bounds; leave CS low for pixel stream. */
static void window_begin(int x, int y, int w, int h)
{
    int x1 = x + w - 1, y1 = y + h - 1;
    uint8_t col[] = {x >> 8, x & 255, x1 >> 8, x1 & 255};
    uint8_t row[] = {y >> 8, y & 255, y1 >> 8, y1 & 255};
    gpio_put(LCD_CS, 0);
    command_selected(0x2A, col, sizeof col);
    command_selected(0x2B, row, sizeof row);
    command_selected(0x2C, NULL, 0);
    gpio_put(LCD_DC, 1);
}

static void send_rect(int x, int y, int w, int h)
{
    window_begin(x, y, w, h);
    if (x == 0 && w == LCD_WIDTH) {
        spi_write_blocking(LCD_SPI, (const uint8_t *)&frame[y],
                           (size_t)w * h * 2u);
        memcpy(&shown[y], &frame[y], (size_t)w * h * 2u);
    } else {
        for (int j = y; j < y + h; ++j) {
            spi_write_blocking(LCD_SPI, (const uint8_t *)&frame[j][x],
                               (size_t)w * 2u);
            memcpy(&shown[j][x], &frame[j][x], (size_t)w * 2u);
        }
    }
    gpio_put(LCD_CS, 1);
}

void lcd_init(void)
{
    if (initialized) return;
    output_pin(LCD_CS, 1);
    output_pin(LCD_DC, 1);
    output_pin(LCD_RST, 1);
    spi_init(LCD_SPI, LCD_SPI_HZ);
    spi_set_format(LCD_SPI, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(LCD_SCK, GPIO_FUNC_SPI);
    gpio_set_function(LCD_TX, GPIO_FUNC_SPI);
    gpio_set_function(LCD_RX, GPIO_FUNC_SPI);

    sleep_ms(10);
    gpio_put(LCD_RST, 0);
    sleep_ms(20);
    gpio_put(LCD_RST, 1);
    sleep_ms(120);
    command(0x01, NULL, 0); /* software reset */
    sleep_ms(150);
    command(0x28, NULL, 0); /* display off */

    /* Common ILI9341 panel power, VCOM, and frame-rate settings. */
    command(0xC0, (uint8_t[]){0x23}, 1);
    command(0xC1, (uint8_t[]){0x10}, 1);
    command(0xC5, (uint8_t[]){0x3E,0x28}, 2);
    command(0xC7, (uint8_t[]){0x86}, 1);
    command(0x36, (uint8_t[]){LCD_MADCTL}, 1);
    command(0x3A, (uint8_t[]){0x55}, 1); /* RGB565 */
    command(0xB1, (uint8_t[]){0x00,0x18}, 2);
    command(0x13, NULL, 0); /* normal display mode */
    command(0x11, NULL, 0); /* sleep out */
    sleep_ms(120);
    initialized = true;
    shown_valid = false;
    lcd_clear(0x0000);
    lcd_update();
    command(0x29, NULL, 0); /* display on */
    sleep_ms(20);
}

void lcd_clear(uint16_t color)
{
    uint16_t c = wire_color(color);
    if ((uint8_t)c == (uint8_t)(c >> 8)) {
        memset(frame, (uint8_t)c, sizeof frame);
    } else {
        for (int y = 0; y < LCD_HEIGHT; ++y)
            for (int x = 0; x < LCD_WIDTH; ++x) frame[y][x] = c;
    }
}

void lcd_pixel(int x, int y, uint16_t color)
{
    if ((unsigned)x < LCD_WIDTH && (unsigned)y < LCD_HEIGHT)
        frame[y][x] = wire_color(color);
}

void lcd_fill_rect(int x, int y, int w, int h, uint16_t color)
{
    if (w <= 0 || h <= 0) return;
    int x1 = x + w, y1 = y + h;
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x1 > LCD_WIDTH) x1 = LCD_WIDTH;
    if (y1 > LCD_HEIGHT) y1 = LCD_HEIGHT;
    if (x >= x1 || y >= y1) return;
    uint16_t c = wire_color(color);
    for (int j = y; j < y1; ++j)
        for (int i = x; i < x1; ++i) frame[j][i] = c;
}

void lcd_line(int x0, int y0, int x1, int y1, uint16_t color)
{
    /* Bresenham, with per-pixel clipping for game objects near screen edges. */
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        lcd_pixel(x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

/* Compact 5x7 font, row masks, MSB on the left. */
static const uint8_t font[95][7] = {
    [1] = {4,4,4,4,4,0,4},
    [2] = {10,10,0,0,0,0,0},
    [3] = {10,10,31,10,31,10,10},
    [4] = {4,15,20,14,5,30,4},
    [5] = {25,25,2,4,8,19,19},
    [6] = {12,18,20,8,21,18,13},
    [7] = {4,4,8,0,0,0,0},
    [8] = {2,4,8,8,8,4,2},
    [9] = {8,4,2,2,2,4,8},
    [10] = {0,21,14,31,14,21,0},
    [11] = {0,4,4,31,4,4,0},
    [12] = {0,0,0,0,0,4,8},
    [13] = {0,0,0,31,0,0,0},
    [14] = {0,0,0,0,0,0,4},
    [15] = {1,2,2,4,8,8,16},
    [16] = {14,17,19,21,25,17,14},
    [17] = {4,12,4,4,4,4,14},
    [18] = {14,17,1,2,4,8,31},
    [19] = {30,1,1,14,1,1,30},
    [20] = {2,6,10,18,31,2,2},
    [21] = {31,16,16,30,1,1,30},
    [22] = {14,16,16,30,17,17,14},
    [23] = {31,1,2,4,8,8,8},
    [24] = {14,17,17,14,17,17,14},
    [25] = {14,17,17,15,1,1,14},
    [26] = {0,4,4,0,4,4,0},
    [27] = {0,4,4,0,4,4,8},
    [28] = {1,2,4,8,4,2,1},
    [29] = {0,0,31,0,31,0,0},
    [30] = {16,8,4,2,4,8,16},
    [31] = {14,17,1,2,4,0,4},
    [32] = {14,17,23,21,23,16,14},
    [33] = {14,17,17,31,17,17,17},
    [34] = {30,17,17,30,17,17,30},
    [35] = {14,17,16,16,16,17,14},
    [36] = {30,17,17,17,17,17,30},
    [37] = {31,16,16,30,16,16,31},
    [38] = {31,16,16,30,16,16,16},
    [39] = {14,17,16,23,17,17,14},
    [40] = {17,17,17,31,17,17,17},
    [41] = {14,4,4,4,4,4,14},
    [42] = {7,2,2,2,18,18,12},
    [43] = {17,18,20,24,20,18,17},
    [44] = {16,16,16,16,16,16,31},
    [45] = {17,27,21,21,17,17,17},
    [46] = {17,25,21,19,17,17,17},
    [47] = {14,17,17,17,17,17,14},
    [48] = {30,17,17,30,16,16,16},
    [49] = {14,17,17,17,21,18,13},
    [50] = {30,17,17,30,20,18,17},
    [51] = {15,16,16,14,1,1,30},
    [52] = {31,4,4,4,4,4,4},
    [53] = {17,17,17,17,17,17,14},
    [54] = {17,17,17,17,17,10,4},
    [55] = {17,17,17,21,21,27,17},
    [56] = {17,17,10,4,10,17,17},
    [57] = {17,17,10,4,4,4,4},
    [58] = {31,1,2,4,8,16,31},
    [59] = {14,8,8,8,8,8,14},
    [60] = {16,8,8,4,2,2,1},
    [61] = {14,2,2,2,2,2,14},
    [62] = {4,10,17,0,0,0,0},
    [63] = {0,0,0,0,0,0,31},
    [64] = {8,4,0,0,0,0,0},
    [65] = {0,0,14,1,15,17,15},
    [66] = {16,16,22,25,17,17,30},
    [67] = {0,0,14,16,16,17,14},
    [68] = {1,1,13,19,17,17,15},
    [69] = {0,0,14,17,31,16,14},
    [70] = {6,9,8,28,8,8,8},
    [71] = {0,0,15,17,15,1,14},
    [72] = {16,16,22,25,17,17,17},
    [73] = {4,0,12,4,4,4,14},
    [74] = {2,0,6,2,2,18,12},
    [75] = {16,16,18,20,24,20,18},
    [76] = {12,4,4,4,4,4,14},
    [77] = {0,0,26,21,21,17,17},
    [78] = {0,0,22,25,17,17,17},
    [79] = {0,0,14,17,17,17,14},
    [80] = {0,0,30,17,30,16,16},
    [81] = {0,0,15,17,15,1,1},
    [82] = {0,0,22,25,16,16,16},
    [83] = {0,0,15,16,14,1,30},
    [84] = {8,8,28,8,8,9,6},
    [85] = {0,0,17,17,17,19,13},
    [86] = {0,0,17,17,17,10,4},
    [87] = {0,0,17,17,21,21,10},
    [88] = {0,0,17,10,4,10,17},
    [89] = {0,0,17,17,15,1,14},
    [90] = {0,0,31,2,4,8,31},
    [91] = {2,4,4,8,4,4,2},
    [92] = {4,4,4,4,4,4,4},
    [93] = {8,4,4,2,4,4,8},
    [94] = {0,0,9,22,0,0,0},
};

void lcd_draw_text(int x, int y, const char *text, uint16_t color, int scale)
{
    if (!text || scale <= 0) return;
    int start_x = x;
    for (; *text; ++text) {
        unsigned char ch = (unsigned char)*text;
        if (ch == '\n') { x = start_x; y += 8 * scale; continue; }
        if (ch < 32 || ch > 126) ch = '?';
        const uint8_t *g = font[ch - 32];
        for (int j = 0; j < 7; ++j)
            for (int i = 0; i < 5; ++i)
                if (g[j] & (1u << (4-i)))
                    lcd_fill_rect(x+i*scale, y+j*scale, scale, scale, color);
        x += 6 * scale;
    }
}

static bool tile_changed(int tx, int ty)
{
    int x = tx*TILE, y = ty*TILE;
    for (int j = y; j < y+TILE; ++j)
        if (memcmp(&frame[j][x], &shown[j][x], TILE*2u) != 0) return true;
    return false;
}

void lcd_update(void)
{
    if (!initialized) return;
    if (!shown_valid) {
        send_rect(0, 0, LCD_WIDTH, LCD_HEIGHT);
        shown_valid = true;
        return;
    }
    /* Compare final images, not individual drawing operations. Clearing and
       redrawing each game frame therefore does not dirty the entire display. */
    for (int ty = 0; ty < TY; ++ty) {
        int tx = 0;
        while (tx < TX) {
            if (!tile_changed(tx, ty)) { ++tx; continue; }
            int start = tx++;
            while (tx < TX && tile_changed(tx, ty)) ++tx;
            send_rect(start*TILE, ty*TILE, (tx-start)*TILE, TILE);
        }
    }
}

void lcd_pc_service(void) { /* No PC display on physical hardware. */ }
