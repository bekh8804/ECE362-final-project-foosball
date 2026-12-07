#ifndef ASTEROID_H
#define ASTEROID_H

#include "input.h"

void asteroid_init(void);

void asteroid_menu_update(int button);
void asteroid_controls_update(int button);

void asteroid_game_init(void);
void asteroid_game_over_update(int button);
void asteroid_game_update(int button, AnalogInput analog, float dt);

#include <stdint.h>
/* Draw the existing ship icon without changing game state. */
void draw_ship_icon(int cx, int cy, int s, uint16_t color);
#endif