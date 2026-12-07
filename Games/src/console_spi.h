#ifndef CONSOLE_SPI_H
#define CONSOLE_SPI_H
#include <stdint.h>
#ifndef LCD_WIDTH
#define LCD_WIDTH 320
#endif
#ifndef LCD_HEIGHT
#define LCD_HEIGHT 240
#endif
void lcd_init(void);
void lcd_clear(uint16_t color);
void lcd_pixel(int x, int y, uint16_t color);
void lcd_line(int x0, int y0, int x1, int y1, uint16_t color);
void lcd_fill_rect(int x, int y, int w, int h, uint16_t color);
void lcd_draw_text(int x, int y, const char *text, uint16_t color, int scale);
void lcd_update(void);
/* Force the next lcd_update() to transmit every pixel. */
void lcd_force_full_refresh(void);
void lcd_pc_service(void); /* compatibility: no-op on hardware */
#endif
