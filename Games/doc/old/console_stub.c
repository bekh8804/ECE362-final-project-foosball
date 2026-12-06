#include "console.h"
#include "pico/stdlib.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define TERM_W 80
#define TERM_H 30
#define FRAME_MS 100u  // 10 terminal frames per second

static char frame[TERM_H][TERM_W];
static uint16_t background;
static bool started;
static uint32_t last_frame;

static void put_cell(int x, int y, char c, uint16_t color)
{
    if (x < 0 || x >= TERM_W || y < 0 || y >= TERM_H) return;
    frame[y][x] = c;
    (void)color;
}

void lcd_clear(uint16_t color)
{
    background = color;
    memset(frame, ' ', sizeof(frame));
}

void lcd_pixel(int x, int y, uint16_t color)
{
    if (x < 0 || x >= LCD_WIDTH || y < 0 || y >= LCD_HEIGHT) return;
    put_cell(x * TERM_W / LCD_WIDTH, y * TERM_H / LCD_HEIGHT,
             color == background ? ' ' : '#', color);
}

void lcd_fill_rect(int x, int y, int w, int h, uint16_t color)
{
    if (w <= 0 || h <= 0) return;
    int x1 = x + w - 1, y1 = y + h - 1;
    if (x1 < 0 || y1 < 0 || x >= LCD_WIDTH || y >= LCD_HEIGHT) return;
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x1 >= LCD_WIDTH) x1 = LCD_WIDTH - 1;
    if (y1 >= LCD_HEIGHT) y1 = LCD_HEIGHT - 1;
    for (int cy = y * TERM_H / LCD_HEIGHT; cy <= y1 * TERM_H / LCD_HEIGHT; ++cy)
        for (int cx = x * TERM_W / LCD_WIDTH; cx <= x1 * TERM_W / LCD_WIDTH; ++cx)
            put_cell(cx, cy, color == background ? ' ' : '#', color);
}

void lcd_line(int x0, int y0, int x1, int y1, uint16_t color)
{
    int dx = abs(x1-x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1-y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        lcd_pixel(x0,y0,color);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2*err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void lcd_draw_char(int x, int y, char c, uint16_t color, int scale)
{
    (void)scale;
    if (x < 0 || x >= LCD_WIDTH || y < 0 || y >= LCD_HEIGHT) return;
    put_cell(x * TERM_W / LCD_WIDTH, y * TERM_H / LCD_HEIGHT, c, color);
}

void lcd_draw_text(int x, int y, const char *text, uint16_t color, int scale)
{
    (void)scale;
    if (!text || y < 0 || y >= LCD_HEIGHT || x >= LCD_WIDTH) return;
    int cx = x < 0 ? 0 : x * TERM_W / LCD_WIDTH;
    int cy = y * TERM_H / LCD_HEIGHT;
    while (*text && cx < TERM_W) put_cell(cx++, cy, *text++, color);
}

void lcd_update(void)
{
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (started && now - last_frame < FRAME_MS) return;
    if (!started) printf("\033[2J");
    started = true;
    last_frame = now;
    printf("\033[H");
    for (int y = 0; y < TERM_H; ++y) {
        for (int x = 0; x < TERM_W; ++x) {
            char c = frame[y][x];
            if (c == '\0') c = ' ';
            putchar(c);
        }
        if (y != TERM_H-1) printf("\r\n");
    }
    fflush(stdout);
}

// Unimplemented hardware interfaces (main.c uses Pico SDK directly).
void speaker_play(int frequency, int duration_ms) { (void)frequency; (void)duration_ms; }
void speaker_stop(void) {}
bool button_pressed(int button)
{
    if (button < 1 || button > 5)
        return false;

    return gpio_get(15 + button);
}

uint16_t pot_read(int pot)
{
    switch (pot) { case 1: return 10000; case 3: case 4: return 5000; default: return 0; }
}
bool uart_send(uint8_t byte) { (void)byte; return false; }
bool uart_available(void) { return false; }
int uart_receive(void) { return -1; }
