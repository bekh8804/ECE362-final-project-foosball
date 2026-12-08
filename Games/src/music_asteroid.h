/* Original track by the user: High and Long Story Building.
 * Hyperdrive: original two-voice arrangement, then a brass-led variation.
 * 0 = rest, 255 = sustain previous note. MIDI pitches, 16 steps per bar.
 * Solo: approximate note transcription of the 0:44.31–0:51.69 break,
 * including its four-bar turnaround, over the existing Hyperdrive bass. */
#ifndef MUSIC_ASTEROID_H
#define MUSIC_ASTEROID_H
#include <stdint.h>
#define ASTEROID_REMIX_BPM 150u
#define ASTEROID_REMIX_STEP_MS 100u
#define ASTEROID_MAIN_BARS 4u
#define ASTEROID_DRUM_START_BAR (2u * ASTEROID_MAIN_BARS)
#define ASTEROID_SOLO_START_BAR (4u * ASTEROID_MAIN_BARS)

static const uint8_t asteroid_patterns_rom[][16][2] = {
    { /* 0: Hyperdrive */
        {58,46}, {255,0}, {255,46}, {255,58},
        {255,46}, {255,0}, {60,48}, {255,60},
        {61,49}, {255,0}, {255,49}, {255,61},
        {255,49}, {255,0}, {63,51}, {255,63},
    },
    { /* 1: Hyperdrive */
        {65,41}, {255,0}, {255,41}, {255,53},
        {255,41}, {255,0}, {66,42}, {255,54},
        {65,41}, {255,0}, {61,49}, {255,61},
        {69,45}, {255,0}, {255,45}, {255,57},
    },
    { /* 2: Hyperdrive */
        {70,46}, {255,0}, {255,46}, {255,58},
        {255,46}, {255,0}, {72,48}, {255,60},
        {69,45}, {255,0}, {255,45}, {255,57},
        {255,45}, {255,0}, {71,47}, {255,59},
    },
    { /* 3: Hyperdrive */
        {68,44}, {255,0}, {255,44}, {255,56},
        {255,44}, {255,0}, {70,46}, {255,58},
        {69,45}, {255,0}, {66,42}, {255,54},
        {63,51}, {255,0}, {255,51}, {255,63},
    },
    { /* 4: Hyperdrive */
        {68,44}, {255,0}, {255,44}, {255,56},
        {255,44}, {255,0}, {72,48}, {255,60},
        {71,47}, {255,0}, {67,43}, {255,55},
        {63,51}, {255,0}, {255,51}, {255,63},
    },
    { /* 5: Trumpet, source break bar 1 */
        {62,46}, {255,0}, {255,46}, {255,58},
        {255,46}, {255,0}, {255,48}, {255,60},
        {66,49}, {255,0}, {255,49}, {255,61},
        {255,49}, {255,0}, {255,51}, {255,63},
    },
    { /* 6: Trumpet, source break bar 2 */
        {62,41}, {255,0}, {255,41}, {255,53},
        {255,41}, {255,0}, {255,42}, {255,54},
        {64,41}, {255,0}, {255,49}, {255,61},
        {69,45}, {255,0}, {67,45}, {255,57},
    },
    { /* 7: Trumpet, source break bar 3 */
        {66,46}, {255,0}, {255,46}, {255,58},
        {255,46}, {255,0}, {255,48}, {255,60},
        {69,45}, {255,0}, {64,45}, {255,57},
        {69,45}, {255,0}, {71,47}, {255,59},
    },
    { /* 8: Trumpet, source break bar 4 */
        {67,44}, {255,0}, {255,44}, {255,56},
        {255,44}, {255,0}, {72,46}, {255,58},
        {71,45}, {255,0}, {67,42}, {255,54},
        {63,51}, {255,0}, {255,51}, {255,63},
    },
    { /* 9: Trumpet, source break bar 4 */
        {67,44}, {255,0}, {255,44}, {255,56},
        {255,44}, {255,0}, {72,48}, {255,60},
        {71,47}, {255,0}, {67,43}, {255,55},
        {63,51}, {255,0}, {255,51}, {255,63},
    },
};

static const uint8_t asteroid_order_rom[] = {
    0, 1, 2, 3, /* Lead only, first pass */
    0, 1, 2, 4, /* Lead only, second pass */
    0, 1, 2, 3, /* Full bass and percussion, first pass */
    0, 1, 2, 4, /* Full bass and percussion, second pass */
    5, 6, 7, 8, /* Trumpet over bass and percussion, first pass */
    5, 6, 7, 9, /* Trumpet over bass and percussion, second pass */
};

/* The menu repeats the same trumpet and bass phrase, without percussion. */
static const uint8_t asteroid_menu_order_rom[] = {
    5, 6, 7, 8
};

#endif
