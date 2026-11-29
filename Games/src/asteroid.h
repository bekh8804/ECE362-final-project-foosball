#ifndef ASTEROID_H
#define ASTEROID_H

#include "input.h"

void asteroid_init(void);

void asteroid_menu_update(int button);
void asteroid_controls_update(int button);

void asteroid_game_init(void);
void asteroid_game_over_update(int button);
void asteroid_game_update(int button, AnalogInput analog, float dt);

#endif