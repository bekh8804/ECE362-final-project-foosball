#ifndef CONSOLE_H
#define CONSOLE_H
#include <stdint.h>
#include <stdbool.h>
#define LCD_WIDTH 320
#define LCD_HEIGHT 240
#define RGB565(r,g,b) ((uint16_t)((((r)&248)<<8)|(((g)&252)<<3)|((b)>>3)))
#define BLACK 0x0000
#define WHITE 0xffff
#define RED 0xf800
#define GREEN 0x07e0
#define BLUE 0x001f
// Buttons numbered 1 through 5 (5 = joystick push); true when held.
bool button_pressed(int button);
// Pot 1 rests at 10000; pot 2 at 0; joystick X/Y (3/4) at 5000.
uint16_t pot_read(int pot);
void lcd_clear(uint16_t color);
void lcd_pixel(int x,int y,uint16_t color);
void lcd_fill_rect(int x,int y,int w,int h,uint16_t color);
void lcd_line(int x0,int y0,int x1,int y1,uint16_t color);
void lcd_draw_char(
    int x, int y,
    char c,
    uint16_t color,
    int scale
);

void lcd_draw_text(
    int x,
    int y,
    const char *text,
    uint16_t color,
    int scale
);
void lcd_update(void);
void speaker_play(int frequency,int duration_ms);
void speaker_stop(void);
bool uart_send(uint8_t byte);
bool uart_available(void);
int uart_receive(void); // -1 when empty
#endif
