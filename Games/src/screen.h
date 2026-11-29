#ifndef SCREEN_H
#define SCREEN_H

enum Screen {
    MAIN_MENU,
    SELECTOR,

    ASTEROID_MENU,
    ASTEROID_CONTROLS,
    ASTEROID_GAME,
    ASTEROID_GAME_OVER,

    TETRIS_MENU,
    TETRIS_GAME,

    FOOSBALL_LOBBY,
    FOOSBALL_MENU,
    FOOSBALL_GAME
};

extern enum Screen screen;

#endif