#ifndef DELIVERY_H
#define DELIVERY_H
#include <stdint.h>
#include <stdbool.h>

/* Call once when entering Delivery Dash from the selector. */
void delivery_init(uint32_t now_ms);
/* Call each main-loop pass. Returns true when returning to selector. */
bool delivery_update(uint32_t now_ms);
/* Draw the existing car in LCD coordinates (no camera transform). */
void delivery_draw_icon(int cx, int cy);
#endif
