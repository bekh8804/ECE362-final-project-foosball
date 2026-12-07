#ifndef FOOSBALL_H
#define FOOSBALL_H
#include <stdbool.h>
#include <stdint.h>

/* Enter once from the game selector. Call update frequently from main.
 * now_ms is a monotonic millisecond clock (wraparound is supported).
 * update returns true ONLY when the player exits to the game selector.
 * Do not call another UART consumer while this module is active.
 */
typedef enum {
    FB_MENU, FB_HOST, FB_JOIN, FB_LOBBY, FB_GAME, FB_GAMEOVER, FB_CONTROLS,
    FB_MULTIPLAYER_MENU, FB_BOT_MENU
} FoosballScreen;
void foosball_init(uint32_t now_ms);
bool foosball_update(uint32_t now_ms);
FoosballScreen foosball_screen(void);
/* Draw the existing soccer ball at a requested radius. */
void foosball_draw_icon(int cx, int cy, int radius);
#endif
