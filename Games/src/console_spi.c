/* ILI9341 / RP2350B, 320x240, RGB565, Pico SDK.
 * Draw into RAM; merge changed 16x16 tiles and send using TX-only SPI DMA.
 * Permanent CS, bounded transfer waits, automatic DMA fallback.
 * lcd_update() remains synchronous: no framebuffer races or new core tasks.
 * All LCD calls must run on the same core, outside interrupt handlers.
 */
#include "console_spi.h"
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

/* Enable O2 only for this display-driver translation unit. */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize ("O2")
#endif

#ifndef LCD_USE_DMA
#define LCD_USE_DMA 1
#endif
#ifndef LCD_KEEP_SELECTED
#define LCD_KEEP_SELECTED 1
#endif

#define LCD_SPI spi0
#define LCD_RST 32u
#define LCD_DC  33u
#define LCD_SCK 34u
#define LCD_TX  35u
#define LCD_RX  36u
#define LCD_CS  37u
#ifndef LCD_SPI_HZ
#define LCD_SPI_HZ (clock_get_hz(clk_peri) / 2u) /* fastest hardware SPI clock */
#endif
#ifndef LCD_MADCTL
#define LCD_MADCTL 0xE8u /* landscape, BGR; try 0xE8 for opposite rotation */
#endif
#ifndef LCD_FULL_REFRESH_FRAMES
#define LCD_FULL_REFRESH_FRAMES 12u
#endif
#ifndef LCD_IDLE_REFRESH_US
#define LCD_IDLE_REFRESH_US 500000u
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
static bool recovery_needed;
static unsigned updates_since_full;
static uint64_t last_update_us;
static uint lcd_baud;
/* Inspect these symbols with the debugger; no potentially blocking printf. */
volatile uint32_t lcd_dma_timeout_count;
volatile uint32_t lcd_spi_timeout_count;

static uint64_t transfer_deadline(size_t n)
{
    /* 50 ms slack plus 4x wire time, including full-frame transfers. */
    uint64_t wire_us = (uint64_t)n * 8000000u / (lcd_baud ? lcd_baud : 10000000u);
    return time_us_64() + 50000u + 4u * wire_us;
}

static bool spi_finish(uint64_t deadline)
{
    while (spi_is_busy(LCD_SPI)) {
        if (time_us_64() >= deadline) return false;
        tight_loop_contents();
    }
    /* As in Pico SDK spi_write_blocking: RX is irrelevant for this LCD.
     * FIFO overflow does not stop shifting. Drain after TX, clear overrun. */
    while (spi_is_readable(LCD_SPI)) {
        (void)spi_get_hw(LCD_SPI)->dr;
        if (time_us_64() >= deadline) return false;
    }
    spi_get_hw(LCD_SPI)->icr = SPI_SSPICR_RORIC_BITS;
    return true;
}

static bool write_poll(const uint8_t *src, size_t n)
{
    uint64_t deadline = transfer_deadline(n);
    for (size_t i = 0; i < n; ++i) {
        while (!spi_is_writable(LCD_SPI)) {
            if (time_us_64() >= deadline) return false;
            tight_loop_contents();
        }
        spi_get_hw(LCD_SPI)->dr = src[i];
    }
    return spi_finish(deadline);
}

#if LCD_USE_DMA
#define LCD_DMA_CHUNK_BYTES 2048u
static uint8_t dma_strip[LCD_DMA_CHUNK_BYTES] __attribute__((aligned(4)));
static int lcd_dma_tx = -1;
static bool lcd_dma_enabled;
static bool abort_pending;
static dma_channel_config lcd_tx_config;

static void lcd_dma_init(void)
{
    /* Claim exactly one free channel; leave the ADC's DMA alone. */
    lcd_dma_tx = dma_claim_unused_channel(false);
    if (lcd_dma_tx < 0) return;
    lcd_tx_config = dma_channel_get_default_config((uint)lcd_dma_tx);
    channel_config_set_transfer_data_size(&lcd_tx_config, DMA_SIZE_8);
    channel_config_set_read_increment(&lcd_tx_config, true);
    channel_config_set_write_increment(&lcd_tx_config, false);
    channel_config_set_dreq(&lcd_tx_config, spi_get_dreq(LCD_SPI, true));
    channel_config_set_chain_to(&lcd_tx_config, (uint)lcd_dma_tx);
    lcd_dma_enabled = true;
}

static void lcd_dma_stop(void)
{
    uint ch = (uint)lcd_dma_tx;
    lcd_dma_enabled = false; /* stay in polling mode until reboot */
    /* Stop SPI DMA requests, then disable the channel before aborting.
     * RP2350-E5: clear EN before ABORT; no other channel is chained. */
    spi_get_hw(LCD_SPI)->dmacr = 0;
    hw_clear_bits(&dma_hw->ch[ch].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
    dma_hw->abort = 1u << ch;
    uint64_t deadline = time_us_64() + 5000u;
    while (dma_channel_is_busy(ch) && time_us_64() < deadline)
        tight_loop_contents();
    abort_pending = dma_channel_is_busy(ch);
    /* Retain the channel claim, even after abort, for the rest of this boot. */
}

static bool lcd_dma_write(const void *src, size_t n)
{
    uint64_t deadline = transfer_deadline(n);
    uint ch = (uint)lcd_dma_tx;
    dma_channel_configure(ch, &lcd_tx_config, &spi_get_hw(LCD_SPI)->dr,
                          src, (uint32_t)n, true);
    while (dma_channel_is_busy(ch)) {
        if (time_us_64() >= deadline) goto timeout;
        tight_loop_contents();
    }
    if (dma_hw->ch[ch].ctrl_trig & DMA_CH0_CTRL_TRIG_AHB_ERROR_BITS)
        goto timeout;
    if (!spi_finish(deadline)) goto timeout;
    return true;
timeout:
    ++lcd_dma_timeout_count;
    lcd_dma_stop();
    return false;
}
#endif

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

static inline void lcd_select(void)
{
#if !LCD_KEEP_SELECTED
    gpio_put(LCD_CS, 0);
#endif
}

static inline void lcd_deselect(void)
{
#if !LCD_KEEP_SELECTED
    gpio_put(LCD_CS, 1);
#endif
}

/* Every command/data boundary waits until the last clock edge. */
static bool command_selected(uint8_t cmd, const uint8_t *data, size_t n)
{
    gpio_put(LCD_DC, 0);
    if (!write_poll(&cmd, 1)) return false;
    if (n) {
        gpio_put(LCD_DC, 1);
        if (!write_poll(data, n)) return false;
    }
    return true;
}

static bool command(uint8_t cmd, const uint8_t *data, size_t n)
{
    lcd_select();
    bool ok = command_selected(cmd, data, n);
    lcd_deselect();
    return ok;
}

static bool window_begin(int x, int y, int w, int h)
{
    int x1 = x + w - 1, y1 = y + h - 1;
    uint8_t col[] = {x >> 8, x & 255, x1 >> 8, x1 & 255};
    uint8_t row[] = {y >> 8, y & 255, y1 >> 8, y1 & 255};
    lcd_select();
    if (!command_selected(0x2A, col, sizeof col) ||
        !command_selected(0x2B, row, sizeof row) ||
        !command_selected(0x2C, NULL, 0)) return false;
    gpio_put(LCD_DC, 1);
    return true;
}

static bool send_rect(int x, int y, int w, int h)
{
    if (!window_begin(x, y, w, h)) goto spi_failure;
    const size_t row_bytes = (size_t)w * 2u;
#if LCD_USE_DMA
    if (lcd_dma_enabled) {
        if (x == 0 && w == LCD_WIDTH) {
            size_t n = row_bytes * (size_t)h;
            if (!lcd_dma_write(&frame[y], n)) goto failure;
            memcpy(&shown[y], &frame[y], n);
        } else {
            const int rows_per_chunk = (int)(sizeof dma_strip / row_bytes);
            for (int j = y; j < y + h;) {
                int rows = y + h - j;
                if (rows > rows_per_chunk) rows = rows_per_chunk;
                for (int k = 0; k < rows; ++k)
                    memcpy(dma_strip + (size_t)k * row_bytes,
                           &frame[j+k][x], row_bytes);
                if (!lcd_dma_write(dma_strip, row_bytes * (size_t)rows))
                    goto failure;
                for (int k = 0; k < rows; ++k)
                    memcpy(&shown[j+k][x], &frame[j+k][x], row_bytes);
                j += rows;
            }
        }
        lcd_deselect();
        return true;
    }
#endif
    if (x == 0 && w == LCD_WIDTH) {
        size_t n = row_bytes * (size_t)h;
        if (!write_poll((const uint8_t *)&frame[y], n)) goto spi_failure;
        memcpy(&shown[y], &frame[y], n);
    } else {
        for (int j = y; j < y + h; ++j) {
            if (!write_poll((const uint8_t *)&frame[j][x], row_bytes))
                goto spi_failure;
            memcpy(&shown[j][x], &frame[j][x], row_bytes);
        }
    }
    lcd_deselect();
    return true;
spi_failure:
    ++lcd_spi_timeout_count;
#if LCD_USE_DMA
    if (lcd_dma_enabled) lcd_dma_stop();
failure:
#endif
    /* Never trust the LCD cache after a partial/failed transaction. */
    lcd_deselect();
    shown_valid = false;
    recovery_needed = true;
    return false;
}

static bool panel_configure(void)
{
    /* Recovery resets the LCD serial parser, not game state or other DMA. */
    gpio_put(LCD_CS, 1);
    lcd_baud = spi_init(LCD_SPI, LCD_SPI_HZ);
    spi_set_format(LCD_SPI, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    /* No RX DMA or receive-overrun IRQ is needed for write-only SPI. */
    spi_get_hw(LCD_SPI)->imsc = 0;
    gpio_set_function(LCD_SCK, GPIO_FUNC_SPI);
    gpio_set_function(LCD_TX, GPIO_FUNC_SPI);
    gpio_set_function(LCD_RX, GPIO_FUNC_SPI);
    sleep_ms(10);
    gpio_put(LCD_RST, 0);
    sleep_ms(20);
    gpio_put(LCD_RST, 1);
    sleep_ms(120);
#if LCD_KEEP_SELECTED
    gpio_put(LCD_CS, 0);
    sleep_ms(10);
#endif
    if (!command(0x01, NULL, 0)) return false;
    sleep_ms(150);
    if (!command(0x28, NULL, 0) ||
        !command(0xC0, (uint8_t[]){0x23}, 1) ||
        !command(0xC1, (uint8_t[]){0x10}, 1) ||
        !command(0xC5, (uint8_t[]){0x3E,0x28}, 2) ||
        !command(0xC7, (uint8_t[]){0x86}, 1) ||
        !command(0x36, (uint8_t[]){LCD_MADCTL}, 1) ||
        !command(0x3A, (uint8_t[]){0x55}, 1) ||
        !command(0xB1, (uint8_t[]){0x00,0x18}, 2) ||
        !command(0x13, NULL, 0) || !command(0x11, NULL, 0)) return false;
    sleep_ms(120);
    return true;
}

void lcd_init(void)
{
    if (initialized) return;
    output_pin(LCD_CS, 1);
    output_pin(LCD_DC, 1);
    output_pin(LCD_RST, 1);
#if LCD_USE_DMA
    lcd_dma_init();
#endif
    initialized = true;
    shown_valid = false;
    recovery_needed = true;
    lcd_clear(0x0000);
    lcd_update();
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

/* Invalidate the LCD cache without transferring the current frame.
 * The next lcd_update() sends the complete newly rendered framebuffer.
 * Call from the same core as all other LCD functions. */
void lcd_force_full_refresh(void)
{
    shown_valid = false;
}

void lcd_update(void)
{
    if (!initialized) return;
    last_update_us=time_us_64();
#if LCD_USE_DMA
    if (abort_pending) {
        /* A pathological abort must not turn into another infinite wait. */
        if (dma_channel_is_busy((uint)lcd_dma_tx)) return;
        abort_pending = false;
    }
#endif
    if (recovery_needed) {
        if (!panel_configure()) { ++lcd_spi_timeout_count; return; }
        if (!send_rect(0, 0, LCD_WIDTH, LCD_HEIGHT)) return;
        if (!command(0x29, NULL, 0)) {
            ++lcd_spi_timeout_count;
            shown_valid = false;
            return;
        }
        recovery_needed = false;
        shown_valid = true;
        updates_since_full=0;
        sleep_ms(20);
        return;
    }
    if (!shown_valid || ++updates_since_full >= LCD_FULL_REFRESH_FRAMES) {
        shown_valid = send_rect(0, 0, LCD_WIDTH, LCD_HEIGHT);
        if(shown_valid)updates_since_full=0;
        return;
    }
    /* Exact comparison (no checksum collision risk). One 20-bit mask per
     * tile row, 60 bytes total. Merge horizontal runs and extend down through
     * rows where every tile of that run is dirty. No clean tiles are sent. */
    _Static_assert(TX < 32, "Tile mask width must fit uint32_t");
    uint32_t dirty[TY] = {0};
    for (int ty = 0; ty < TY; ++ty)
        for (int tx = 0; tx < TX; ++tx)
            if (tile_changed(tx, ty)) dirty[ty] |= 1u << tx;

    for (int ty = 0; ty < TY; ++ty) {
        int tx = 0;
        while (tx < TX) {
            if (!(dirty[ty] & (1u << tx))) { ++tx; continue; }
            int start = tx++;
            while (tx < TX && (dirty[ty] & (1u << tx))) ++tx;
            uint32_t mask = ((1u << (tx-start)) - 1u) << start;
            int end = ty + 1;
            while (end < TY && (dirty[end] & mask) == mask) ++end;
            for (int row = ty; row < end; ++row) dirty[row] &= ~mask;
            if (!send_rect(start*TILE, ty*TILE, (tx-start)*TILE, (end-ty)*TILE)) return;
        }
    }
}

void lcd_pc_service(void) {
    /* Core 0 calls this at the top of its main loop. Refresh static screens
     * too, but avoid redundant full transfers while rendering actively. */
    if(initialized&&time_us_64()-last_update_us>=LCD_IDLE_REFRESH_US) {
        shown_valid=false;
        lcd_update();
    }
}

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif