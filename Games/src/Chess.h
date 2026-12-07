#ifndef CHESS_H
#define CHESS_H
#include <stdbool.h>
#include <stdint.h>

/* Call init once on entry; call update frequently with monotonic ms.
 * update returns true only when leaving for the game selector.
 * This module must be the only active UART consumer. */
typedef enum {
    CHESS_MENU, CHESS_HOST, CHESS_JOIN, CHESS_LOBBY, CHESS_GAME,
    CHESS_GAMEOVER, CHESS_CONTROLS, CHESS_MULTIPLAYER_MENU, CHESS_BOT_MENU, CHESS_SETUP
} ChessScreen;
void chess_init(uint32_t now_ms);
bool chess_update(uint32_t now_ms);
ChessScreen chess_screen(void);
/* Draw the checkerboard and king menu icon. */
void chess_draw_icon(int cx, int cy);
/* Local rendering preference, retained across matches until reset. */
bool chess_get_3d_enabled(void);
void chess_set_3d_enabled(bool enabled);
/* Core 1 foreground only; never call from audio IRQ. */
bool chess_ai_core1_work(void);
#endif