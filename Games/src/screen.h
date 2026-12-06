#ifndef SCREEN_H
#define SCREEN_H

enum Screen {
    SELECTOR,

    ASTEROID_MENU,
    ASTEROID_CONTROLS,
    ASTEROID_GAME,
    ASTEROID_GAME_OVER,

    FOOSBALL_MENU,

    DELIVERY_MENU,
};

extern enum Screen screen;

#endif