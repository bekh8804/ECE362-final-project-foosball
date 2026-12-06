/* RP2350 LCD-over-serial driver. Replace console_terminal*.c with this file.
 * All drawing and service calls must be made from the main context, not IRQs.
 * Configure stdio for USB CDC; keep the gameplay UART separate. */
#include "console.h"
#include "pico/stdlib.h"
#include "pico/stdio.h"
#include "hardware/uart.h"
#include <stdio.h>
#include <string.h>

#define HISTORY_CAP 32768u
#ifndef LCD_PC_FPS
#define LCD_PC_FPS 30u
#endif
#define LCD_PC_FRAME_US (1000000u / LCD_PC_FPS)
#define FRAME_MARK "@LCD F\n"
#ifndef CONSOLE_JOY_SW_PIN
#define CONSOLE_JOY_SW_PIN 39u
#endif
#ifndef CONSOLE_JOY_ACTIVE_HIGH
#define CONSOLE_JOY_ACTIVE_HIGH 1
#endif

static char history[HISTORY_CAP + sizeof(FRAME_MARK)];
static size_t used, sent;
static bool replayable, committed, pending, refresh_requested;
static uint64_t last_send_us, last_poll_us;

static void transmit(const char *data, size_t size)
{
    if (!size) return;
    // Raw LF: prevents Pico stdio CRLF conversion from splitting each line.
    // One SDK bulk write rather than printf/fwrite for each line.
    stdio_put_string(data, (int)size, false, false);
}

static void flush_pending(void)
{
    if (used > sent) {
        transmit("\n", 1);
        transmit(history + sent, used - sent);
    }
    sent = used;
}

static void append(const char *line)
{
    size_t n = strlen(line);
    if (n > HISTORY_CAP) return;
    if (n > HISTORY_CAP - used) {
        flush_pending();
        used = sent = 0;
        replayable = false;
    }
    memcpy(history + used, line, n);
    used += n;
    committed = false;
}

void lcd_clear(uint16_t color)
{
    char line[32];
    /* A clear supersedes any older draw operations, even unsent ones. */
    used = sent = 0;
    replayable = true;
    committed = false;
    pending = false;
    snprintf(line, sizeof line, "@LCD C %04X\n", (unsigned)color);
    append(line);
}

void lcd_pixel(int x, int y, uint16_t color)
{
    if (x < 0 || y < 0 || x >= LCD_WIDTH || y >= LCD_HEIGHT) return;
    static const char hex[] = "0123456789ABCDEF";
    char line[32];
    char *p = line;
    memcpy(p, "@LCD P ", 7); p += 7;
    unsigned coords[2] = {(unsigned)x, (unsigned)y};
    for (unsigned i = 0; i < 2; ++i) {
        unsigned v = coords[i];
        if (v >= 100) *p++ = '0' + v / 100;
        if (v >= 10) *p++ = '0' + (v / 10) % 10;
        *p++ = '0' + v % 10;
        *p++ = ' ';
    }
    for (int shift = 12; shift >= 0; shift -= 4)
        *p++ = hex[(color >> shift) & 15];
    *p++ = '\n'; *p = '\0';
    append(line);
}

void lcd_fill_rect(int x, int y, int w, int h, uint16_t color)
{
    if (w <= 0 || h <= 0) return;
    char line[96];
    snprintf(line, sizeof line, "@LCD R %d %d %d %d %04X\n", x, y, w, h, (unsigned)color);
    append(line);
}

void lcd_line(int x0, int y0, int x1, int y1, uint16_t color)
{
    char line[96];
    snprintf(line, sizeof line, "@LCD L %d %d %d %d %04X\n", x0, y0, x1, y1, (unsigned)color);
    append(line);
}

void lcd_draw_text(int x, int y, const char *text, uint16_t color, int scale)
{
    /* Hex encodes arbitrary text without conflicts with the line protocol. */
    static const char hex[] = "0123456789ABCDEF";
    if (!text || scale <= 0 || scale > 32) return;
    while (*text) {
        char line[208];
        int n = snprintf(line, sizeof line, "@LCD T %d %d %04X %d ", x, y, (unsigned)color, scale);
        if (n < 0 || (size_t)n >= sizeof line - 130) return;
        unsigned count = 0;
        while (*text && count < 64) {
            unsigned c = (unsigned char)*text++;
            line[n++] = hex[c >> 4];
            line[n++] = hex[c & 15];
            ++count;
        }
        line[n++] = '\n';
        line[n] = '\0';
        append(line);
        x += (int)count * 6 * scale;
    }
}

void lcd_draw_char(int x, int y, char c, uint16_t color, int scale)
{
    const char text[2] = {c, '\0'};
    lcd_draw_text(x, y, text, color, scale);
}

/* Commit without waiting for USB. If a new lcd_clear() arrives before
 * service sends the committed frame, the newer full redraw supersedes it.
 * Incremental draws are retained until they are sent. */
void lcd_update(void)
{
    committed = true;
    pending = true;
}

/* Call regularly from the main loop, including idle menus. */
void lcd_pc_service(void)
{
    uint64_t now = time_us_64();
    // Avoid polling stdin on every iteration of a fast main loop.
    if (now - last_poll_us >= 5000u) {
        last_poll_us = now;
        for (unsigned i = 0; i < 16; ++i) {
            int c = getchar_timeout_us(0);
            if (c < 0) break;
            if (c == 'R') refresh_requested = true;
        }
    }
    if (!committed || (!pending && !refresh_requested)) return;
    if (now - last_send_us < LCD_PC_FRAME_US) return;

    size_t start = sent;
    if (refresh_requested && replayable) start = 0;
    if (refresh_requested && !replayable && !pending) {
        // Cannot reconstruct a screen whose command history overflowed.
        refresh_requested = false;
        return;
    }
    // The marker is temporary, outside used, and sent in the same write.
    memcpy(history + used, FRAME_MARK, sizeof(FRAME_MARK) - 1);
    transmit("\n", 1); // separate from possible debug output
    transmit(history + start, used - start + sizeof(FRAME_MARK) - 1);
    sent = used;
    pending = false;
    refresh_requested = false;
    last_send_us = time_us_64();
}

/* Existing firmware initializes GPIOs, ADC and UART. */
bool button_pressed(int button)
{
    if (button >= 1 && button <= 4) return gpio_get(15u + (unsigned)button);
    if (button == 5) return gpio_get(CONSOLE_JOY_SW_PIN) == (CONSOLE_JOY_ACTIVE_HIGH != 0);
    return false;
}

/* Do not touch the ADC from here: main.c owns it and samples in an IRQ.
 * Kept as compatibility stubs; use main.c's AnalogInput for real values. */
uint16_t pot_read(int pot)
{
    switch (pot) {
        case 1: return 10000;
        case 3: case 4: return 5000;
        default: return 0;
    }
}
void speaker_play(int frequency, int duration_ms) { (void)frequency; (void)duration_ms; }
void speaker_stop(void) {}

/* Real UART1, already initialized by game_uart_init(). Do not have two
 * independent consumers reading the same UART FIFO. */
bool uart_send(uint8_t byte)
{
    if (!uart_is_writable(uart1)) return false;
    uart_putc_raw(uart1, byte);
    return true;
}
bool uart_available(void) { return uart_is_readable(uart1); }
int uart_receive(void) { return uart_available() ? (int)(uint8_t)uart_getc(uart1) : -1; }
