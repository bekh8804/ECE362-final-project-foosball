/*
 * Foosball.c - UART multiplayer and local bot foosball for the RP2350 console.
 *
 * Both consoles run this file. The host owns the game simulation (ball,
 * collisions and scoring). The client sends its controls and displays the
 * world state received from the host. Both consoles play sound and haptics locally.
 *
 * Entry points: foosball_init(), foosball_update(), foosball_screen().
 * The main loop calls foosball_update() repeatedly with a millisecond clock.
 * It returns true when the user wants to return to the game selector.
 */

#include "Foosball.h"
#include "console.h"
#include "pwm.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

// ==================== 1. Configuration ====================

// Analog input channels and joystick direction
#define POT_KICK       1 /* 10000 at rest, pull toward 0 to charge */
#define POT_SPEED      2 /* 0 at rest, push toward 10000 to boost */
#define POT_JOY_VERTICAL   4 /* existing up/down channel, 5000 at center */
#define POT_JOY_HORIZONTAL 3 /* new left/right channel, 5000 at center */
#define JOY_INVERT_VERTICAL   0 /* set to 1 if up/down is reversed */
#define JOY_INVERT_HORIZONTAL 0 /* set to 1 if left/right is reversed */
#define JOY_DEADZONE       0.13f
#define JOY_SELECT_ZONE    0.60f /* wider center column moves both rows */

// Match rules and update intervals (milliseconds, except STEP in seconds)
#define WIN_SCORE      5
#define FRAME_MS       33u
#define NET_MS         25u
#define HELLO_MS       150u
#define TIMEOUT_MS     1800u
#define STEP           (1.0f / 120.0f)

// Display dimensions, field boundaries and center coordinates (pixels)
#define W              320
#define H              240
#define X0             12.0f
#define X1             307.0f
#define Y0             32.0f
#define Y1             229.0f
#define CY             130.5f
#define CX             159.5f

// Ball movement, collision radii and kick behavior
#define BALL_FRICTION  0.05f
#define GOAL_HALF      40.0f
#define BALL_R         5.0f
#define MAN_R          8.0f
#define BACK_ROW       0
#define FRONT_ROW      1
#define ROW_COUNT      2
#define BACK_SPACING   35.0f
#define FRONT_SPACING  57.0f
// Maximum travel before the outermost player touches a field wall.
#define BACK_MAX_SHIFT  ((Y1 - Y0) * 0.5f - MAN_R - BACK_SPACING)
#define FRONT_MAX_SHIFT ((Y1 - Y0) * 0.5f - MAN_R - FRONT_SPACING)
#define MAX_SHIFT      BACK_MAX_SHIFT /* shared fixed-point wire range */
#define MAX_BALL_SPEED 350.0f
#define CHARGE_MIN     0.16f
#define RELEASE_DROP   0.10f
#define SWING_TIME     0.14f

// RGB565 colors used by the LCD
#define C_BLACK        0x0000
#define C_WHITE        0xffff
#define C_BLUE         0x34ff
#define C_RED          0xf986
#define C_YELLOW       0xff40
#define C_GREEN        0x85CC
#define C_GRASS        0x756B
#define C_LINE         0xE799
#define C_DARK         0x3BA9
#define C_GRAY         0xD718
#define C_HEADER       0x3388

// Bot tuning: reaction seconds, prediction horizon, aim error in pixels,
// maximum joystick magnitude, speed boost, kick charge fraction.
typedef enum { BOT_NONE, BOT_EASY, BOT_NORMAL, BOT_HARD } BotDifficulty;
typedef struct { float reaction, lookahead, error, movement, boost, charge; } BotConfig;
static const BotConfig bot_config[] = {
    // Reaction, Prediction, Error, Movement, Boost, Charge

    {0,     0,     0,     0,     0,     0},

    // Easy (unchanged)
    {0.32f, 0.08f, 22.0f, 0.60f, 0.00f, 0.40f},

    // Normal (new)
    {0.24f, 0.18f, 16.0f, 0.72f, 0.15f, 0.55f},

    // Hard (previous Normal)
    {0.15f, 0.30f, 10.0f, 0.85f, 0.30f, 0.70f}
};

// ==================== 2. UART protocol and game state ====================

/* ---------- Wire protocol: fixed payload, SLIP-style framing, CRC-8 ----------
 * No C structs on the wire. All multi-byte values are little-endian.
 * Every packet carries role, peer nonce, state, ready/rematch and round.
 * The client sends raw controls; only the host sends authoritative world state.
 */
enum
{
    ROLE_NONE,
    ROLE_HOST,
    ROLE_JOIN
};

enum
{
    PHASE_COUNTDOWN,
    PHASE_PLAY
};

enum
{
    F_READY = 1,
    F_RETRY = 2,
    F_BYE = 4,
    F_PLAYER_BOUNCE = 8 /* Last bounce came from a player, not a wall. */
};

// Byte offsets in the 46-byte payload (before escaping).
enum
{
    P_VER = 0,
    P_ROLE = 1,
    P_STATE = 2,
    P_FLAGS = 3,
    P_ID = 4,
    P_PEER = 8,
    P_ROUND = 12,
    P_JOY_VERTICAL = 14,
    P_JOY_HORIZONTAL = 16,
    P_KICK = 18,
    P_BOOST = 20,
    P_S0 = 22,
    P_S1 = 23,
    P_PHASE = 24,
    P_TIME = 25,
    P_BX = 27,
    P_BY = 29,
    P_SHIFTS = 31, /* host back/front, client back/front; uint16_t each */
    P_TILT0 = 39,
    P_TILT1 = 40,
    P_KICK_SEQ = 41,
    P_KICK_POWER = 42,
    P_BOUNCE_SEQ = 43,
    P_BOUNCE_POWER = 44,
    P_CRC = 45,
    PACKET_LEN = 46
};

#define FLAG    0x7e
#define ESC     0x7d
#define VERSION 3 /* Both consoles need this firmware (independent rows). */

// Raw analog readings from one console (0 to 10000).
typedef struct
{
    uint16_t joy_vertical, joy_horizontal, kick, boost;
} Input;

// Each player has two independent row positions but a shared kick state.
// shift[row]: vertical displacement; charge/peak: current and maximum pull.
// swing: remaining kick time; power: stored strength for the next hit.
// armed: the potentiometer has been pulled far enough to trigger a kick.
typedef struct
{
    float shift[ROW_COUNT];
    float charge, peak, swing, power;
    bool armed;
} Rod;

// Authoritative match state. Side 0 is the host; side 1 is the client.
// Ball position is in pixels and velocity is in pixels per second.
// The client receives selected fields from this structure via UART.
typedef struct
{
    float x, y, vx, vy, countdown, still;
    Rod rod[2];
    uint8_t score[2], phase;
    uint16_t serve;
    uint8_t kick_seq, kick_power, bounce_seq, bounce_power;
    float bounce_cooldown;
    bool bounce_is_player;
} World;

// Private game context: screen, network session, inputs and world state.
static struct
{
    FoosballScreen screen;
    uint8_t role;
    BotDifficulty bot; /* Local player is side 0, CPU is side 1. */
    struct {
        float decision, target, aim_error, error_timer;
        int row;
        uint16_t kick;
        uint32_t rng;
    } ai;
    // Session IDs and timestamps for communication/rendering.
    uint32_t id, peer, last_rx, last_tx, last_frame, last_tick;
    // Keep the old session IDs briefly so BYE packets can still be sent.
    uint32_t closing_id, closing_peer, closing_until;
    uint8_t closing_role;
    // Round number rejects snapshots from a previous match.
    uint16_t round;
    bool ready, other_ready, retry, other_retry, dirty;
    unsigned buttons;
    // Time waiting to be simulated in fixed physics steps.
    float accumulator;
    Input local, remote;
    World w;
    // TX has room for every byte to be escaped, plus two frame flags.
    uint8_t rx[PACKET_LEN], tx[PACKET_LEN * 2 + 2];
    unsigned rx_n, tx_n, tx_pos;
    bool rx_escape, rx_bad, rx_started;
    const char *notice;
} g;

static uint32_t serial_nonce;

// ==================== 3. Sound, music and vibration ====================

/* Local sound and vibration cursors. On the client, authoritative snapshot counters
 * allow repeated packets to be ignored, including after a dropped frame. */
static struct
{
    uint8_t kick, bounce, score[2];
    int countdown; /* -1 = first countdown, 0 = playing */
} sound;

// Menu screens still use navigation sound effects, but no background music.
static bool is_menu_screen(FoosballScreen s)
{
    return s == FB_MENU || s == FB_CONTROLS || s == FB_HOST || s == FB_JOIN || s == FB_LOBBY || s == FB_MULTIPLAYER_MENU || s == FB_BOT_MENU;
}

static void sound_reset(void)
{
    memset(&sound, 0, sizeof sound);
    sound.countdown = -1;
}

// Reuse the shared vibration driver's independent event slots.
// Keep goal, player contact and wall bounce separate so the strongest wins.
/* Enable minimum motor rotation only during an active match. */
#ifndef FB_VIB_IDLE_DUTY
#define FB_VIB_IDLE_DUTY 30u
#endif
#define FB_VIB_DUTY 100u
// Keep full-duty pulses for quick motor response; scale their duration.
// Bounce power encodes the incoming normal velocity (0..MAX_BALL_SPEED).
// A quadratic curve makes slow and glancing contacts much gentler.
#define FB_VIB_BOUNCE_DEAD_POWER 26u /* about 36 pixels/sec */
#define FB_VIB_BOUNCE_MIN_PULSE_MS 5u /* skip sub-timer-tick pulses */
#define FB_VIB_WALL_MAX_MS 40u
#define FB_VIB_HIT_MAX_MS 100u
#define FB_VIB_KICK_MIN_MS 80u
#define FB_VIB_KICK_MAX_MS 180u
#define FB_VIB_HARD_MS 270u
#define FB_VIB_END_MS 700u
#define FB_VIB_GOAL VIB_DAMAGE
#define FB_VIB_KICK VIB_EXPLOSION
#define FB_VIB_HIT  VIB_LAUNCH
#define FB_VIB_WALL VIB_ASTEROID
#define FB_VIB_COUNTDOWN_MS 75u
#define FB_VIB_START_MS 500u

// Map the existing 8-bit impact or charge strength onto a pulse duration.
static uint32_t impact_duration(uint8_t power, uint32_t low, uint32_t high)
{
    return low + ((high - low) * (uint32_t)power + 127u) / 255u;
}

// Squared normal impact speed, above a small dead zone. No fixed minimum
// pulse: weak contacts can be completely silent in the motor, but not audio.
static uint32_t bounce_duration(uint8_t power, uint32_t max_ms)
{
    if (power <= FB_VIB_BOUNCE_DEAD_POWER)
        return 0u;
    const uint32_t span = 255u - FB_VIB_BOUNCE_DEAD_POWER;
    const uint32_t excess = (uint32_t)power - FB_VIB_BOUNCE_DEAD_POWER;
    const uint32_t denom = span * span;
    uint32_t ms = (max_ms * excess * excess + denom / 2u) / denom;
    return ms >= FB_VIB_BOUNCE_MIN_PULSE_MS ? ms : 0u;
}

// Called on both consoles after updating the world.
// Compare the current counters and scores with the last played values.
static void sound_world(void)
{
    if (g.screen != FB_GAME && g.screen != FB_GAMEOVER)
    {
        return;
    }
    int me = g.role == ROLE_HOST ? 0 : 1;
    bool scored = g.w.score[0] != sound.score[0] || g.w.score[1] != sound.score[1];

    // A changed counter means a new physical impact, not a repeated packet.
    if (g.w.kick_seq != sound.kick)
    {
        audio_foosball_kick(g.w.kick_power);
        // Full-duty pulses: distinguish impact strength by duration.
        vibration_play(FB_VIB_KICK, FB_VIB_DUTY,
                       impact_duration(g.w.kick_power, FB_VIB_KICK_MIN_MS, FB_VIB_KICK_MAX_MS));
    }
    if (g.w.bounce_seq != sound.bounce)
    {
        audio_foosball_bounce(g.w.bounce_power);
        // Both peers use the same incoming normal impact speed from the host.
        uint32_t ms = bounce_duration(g.w.bounce_power,
                       g.w.bounce_is_player ? FB_VIB_HIT_MAX_MS : FB_VIB_WALL_MAX_MS);
        if (ms != 0u)
            vibration_play(g.w.bounce_is_player ? FB_VIB_HIT : FB_VIB_WALL,
                           FB_VIB_DUTY, ms);
    }
    sound.kick = g.w.kick_seq;
    sound.bounce = g.w.bounce_seq;

    // The same goal sounds different to the scorer and the opponent.
    if (scored)
    {
        bool mine = g.w.score[me] > sound.score[me];
        AudioFoosballCue cue = g.screen == FB_GAMEOVER
                                   ? (g.w.score[me] >= WIN_SCORE ? AUDIO_FB_WIN : AUDIO_FB_LOSE)
                                   : (mine ? AUDIO_FB_GOAL : AUDIO_FB_CONCEDE);
        audio_foosball_cue(cue);
        vibration_play(FB_VIB_GOAL, FB_VIB_DUTY,
                       g.screen == FB_GAMEOVER ? FB_VIB_END_MS : FB_VIB_HARD_MS);
    }
    sound.score[0] = g.w.score[0];
    sound.score[1] = g.w.score[1];
    if (g.screen != FB_GAME)
    {
        return;
    }

    // Play a beep only when the displayed countdown number changes.
    int n = g.w.phase == PHASE_COUNTDOWN ? (int)ceilf(g.w.countdown) : 0;
    if (g.w.phase == PHASE_COUNTDOWN && n < 1)
    {
        n = 1;
    }
    if (n != sound.countdown)
    {
        if (n > 0)
        {
            audio_countdown_beep(false);
            vibration_play(FB_VIB_WALL, FB_VIB_DUTY, FB_VIB_COUNTDOWN_MS);
        }
        else if (sound.countdown > 0)
        {
            audio_countdown_beep(true);
            vibration_play(FB_VIB_WALL, FB_VIB_DUTY, FB_VIB_START_MS);
        }
        sound.countdown = n;
    }
}

// ==================== 4. Input and screen helpers ====================

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}

static float absf(float x)
{
    return x < 0 ? -x : x;
}

static uint16_t read_pot(int p)
{
    unsigned v = pot_read(p);
    return v > 10000 ? 10000 : (uint16_t)v;
}

static Input controls(void)
{
    Input in = {read_pot(POT_JOY_VERTICAL), read_pot(POT_JOY_HORIZONTAL),
                read_pot(POT_KICK), read_pot(POT_SPEED)};
    return in;
}

#define BT1 1u
#define BT2 2u
#define BT3 4u
#define BT4 8u
static unsigned buttons(void)
{
    unsigned b = 0;

    if (button_pressed(1))
    {
        b |= BT1; // GPIO 19
    }
    if (button_pressed(2))
    {
        b |= BT2; // GPIO 18
    }
    if (button_pressed(3))
    {
        b |= BT3; // GPIO 16
    }
    if (button_pressed(4))
    {
        b |= BT4; // GPIO 17
    }

    return b;
}

// Centralize screen changes so music is started/stopped only on transitions.
// dirty requests a redraw even for normally static menu screens.
static void screen_set(FoosballScreen s)
{
    FoosballScreen old = g.screen;
    if (old != s)
    {
        // Start once per match (including the opening countdown).
        // Subsequent goals do not change screens, so music keeps playing.
        if (s == FB_GAME)
        {
            vibration_stop();
            vibration_set_idle(FB_VIB_IDLE_DUTY);
            sound_reset();
            audio_music_start_foosball();
        }
        else if (old == FB_GAME)
        {
            // Disable idle without cancelling the final score pulse.
            vibration_set_idle(0);
            audio_countdown_stop();
            // Stop before the win/lose cue or return to the menu.
            audio_music_stop();
        }
        // Keep a final goal pulse on GAMEOVER, but stop on a menu exit.
        if (is_menu_screen(s))
            vibration_stop();

        if (s == FB_LOBBY)
        {
            audio_foosball_cue(AUDIO_FB_CONNECTED);
        }
        else if (is_menu_screen(s))
        {
            audio_foosball_cue(AUDIO_FB_CLICK);
        }
    }
    g.screen = s;
    g.dirty = true;
}

// ==================== 5. UART serialization and transmission ====================

// Generate a nonzero session ID to distinguish new connections from old ones.
static uint32_t make_id(uint32_t now)
{
    uint32_t x = now ^ (++serial_nonce * 0x9e3779b9u) ^ ((uint32_t)read_pot(POT_JOY_VERTICAL) << 16);
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return x ? x : 1;
}

// Encode/decode little-endian integers explicitly, independent of struct padding.
static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static void put32(uint8_t *p, uint32_t v)
{
    put16(p, (uint16_t)v);
    put16(p + 2, (uint16_t)(v >> 16));
}

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)get16(p) | ((uint32_t)get16(p + 2) << 16);
}

// CRC-8 with polynomial 0x07 detects corrupted packet payloads.
static uint8_t crc8(const uint8_t *p, unsigned n)
{
    uint8_t c = 0;
    while (n--)
    {
        c ^= *p++;
        for (int i = 0; i < 8; i++)
        {
            c = (uint8_t)((c << 1) ^ ((c & 0x80) ? 0x07 : 0));
        }
    }
    return c;
}

// Fixed-point encoding: ball coordinates use 1/16 pixel resolution;
// rod offsets use 1/256 pixel resolution after shifting the range positive.
static uint16_t coord(float x)
{
    return (uint16_t)(clampf(x, 0, 4095) * 16.0f + 0.5f);
}

static float row_max_shift(int row)
{
    return row == BACK_ROW ? BACK_MAX_SHIFT : FRONT_MAX_SHIFT;
}

static uint16_t shift_wire(float x)
{
    return (uint16_t)((clampf(x, -MAX_SHIFT, MAX_SHIFT) + MAX_SHIFT) * 256.0f + 0.5f);
}

static float shift_read(uint16_t v)
{
    return clampf(v / 256.0f - MAX_SHIFT, -MAX_SHIFT, MAX_SHIFT);
}

static float tilt(const Rod *r)
{
    return r->swing > 0 ? -0.75f : r->charge;
}

static uint8_t tilt_wire(float v)
{
    return (uint8_t)((clampf(v, -1, 1) + 1) * 100 + 0.5f);
}

// Continue sending an unfinished frame without waiting for UART space.
static void tx_pump(void)
{
    while (g.tx_pos < g.tx_n)
    {
        if (!uart_send(g.tx[g.tx_pos]))
        {
            return;
        }
        ++g.tx_pos;
    }
    g.tx_pos = g.tx_n = 0;
}

// Delimit the payload with FLAG bytes and escape reserved byte values.
static void tx_frame(uint8_t *p)
{
    if (g.tx_n)
    {
        return; /* never splice a partially sent packet */
    }
    p[P_CRC] = crc8(p, P_CRC);
    unsigned n = 0;
    g.tx[n++] = FLAG;
    for (unsigned i = 0; i < PACKET_LEN; i++)
    {
        if (p[i] == FLAG || p[i] == ESC)
        {
            g.tx[n++] = ESC;
            g.tx[n++] = p[i] ^ 0x20;
        }
        else
        {
            g.tx[n++] = p[i];
        }
    }
    g.tx[n++] = FLAG;
    g.tx_n = n;
    g.tx_pos = 0;
    tx_pump();
}

// Both roles send session information and controls. Only the host
// includes the authoritative ball, score, rod and audio event state.
static void send_packet(uint32_t now, bool bye)
{
    if (g.tx_n)
    {
        return;
    }
    uint8_t p[PACKET_LEN] = {0};
    p[P_VER] = VERSION;
    p[P_ROLE] = bye ? g.closing_role : g.role;
    p[P_STATE] = (uint8_t)g.screen;
    p[P_FLAGS] = bye ? F_BYE : (uint8_t)((g.ready ? F_READY : 0) | (g.retry ? F_RETRY : 0));
    put32(p + P_ID, bye ? g.closing_id : g.id);
    put32(p + P_PEER, bye ? g.closing_peer : g.peer);
    put16(p + P_ROUND, g.round);
    put16(p + P_JOY_VERTICAL, g.local.joy_vertical);
    put16(p + P_JOY_HORIZONTAL, g.local.joy_horizontal);
    put16(p + P_KICK, g.local.kick);
    put16(p + P_BOOST, g.local.boost);

    // Append the world snapshot when sending from the host.
    if (g.role == ROLE_HOST && !bye)
    {
        p[P_S0] = g.w.score[0];
        p[P_S1] = g.w.score[1];
        p[P_PHASE] = g.w.phase;
        put16(p + P_TIME, (uint16_t)(clampf(g.w.countdown, 0, 10) * 1000));
        put16(p + P_BX, coord(g.w.x));
        put16(p + P_BY, coord(g.w.y));
        for (int side = 0; side < 2; side++)
        {
            for (int row = 0; row < ROW_COUNT; row++)
            {
                put16(p + P_SHIFTS + 2 * (side * ROW_COUNT + row),
                      shift_wire(g.w.rod[side].shift[row]));
            }
        }
        p[P_TILT0] = tilt_wire(tilt(&g.w.rod[0]));
        p[P_TILT1] = tilt_wire(tilt(&g.w.rod[1]));
        p[P_KICK_SEQ] = g.w.kick_seq;
        p[P_KICK_POWER] = g.w.kick_power;
        p[P_BOUNCE_SEQ] = g.w.bounce_seq;
        p[P_BOUNCE_POWER] = g.w.bounce_power;
        // Use an unused flag bit; packet size/version and event power stay intact.
        if (g.w.bounce_is_player)
            p[P_FLAGS] |= F_PLAYER_BOUNCE;
    }
    g.last_tx = now;
    tx_frame(p);
}

// ==================== 6. Match lifecycle ====================

// Reset the ball to center and hold it still until the countdown finishes.
static void kickoff(float seconds)
{
    g.w.x = CX;
    g.w.y = CY;
    g.w.vx = g.w.vy = 0;
    g.w.still = 0;
    g.w.countdown = seconds;
    g.w.phase = PHASE_COUNTDOWN;
    ++g.w.serve;
}

// Called only by the host once both players agree to start or retry.
static void start_match(void)
{
    memset(&g.w, 0, sizeof(g.w));
    ++g.round;
    if (g.bot != BOT_NONE)
    {
        memset(&g.ai, 0, sizeof g.ai);
        g.ai.rng = g.id ^ ((uint32_t)g.round * 0x9e3779b9u);
        if (!g.ai.rng) g.ai.rng = 1;
        g.ai.kick = 10000;
        g.remote = (Input){5000, 5000, 10000, 0};
    }
    g.ready = g.other_ready = g.retry = g.other_retry = false;
    g.accumulator = 0;
    kickoff(3.0f);
    screen_set(FB_GAME);
}

// Begin a fresh handshake with neutral opponent controls.
static void search_start(uint8_t role, uint32_t now)
{
    g.bot = BOT_NONE;
    g.role = role;
    g.id = make_id(now);
    g.peer = 0;
    g.round = 0;
    g.ready = g.other_ready = g.retry = g.other_retry = false;
    g.remote = (Input){5000, 5000, 10000, 0};
    memset(&g.w, 0, sizeof(g.w));
    g.last_rx = now;
    g.last_tx = now - HELLO_MS;
    g.notice = NULL;
    screen_set(role == ROLE_HOST ? FB_HOST : FB_JOIN);
}

// Local game uses the host physics, but has no UART session or peer.
static void bot_start(BotDifficulty difficulty, uint32_t now)
{
    g.bot = difficulty;
    g.role = ROLE_HOST;
    g.id = make_id(now);
    g.peer = 0;
    g.round = 0;
    g.notice = NULL;
    g.last_rx = now;
    start_match();
}

// End the local session, optionally sending BYE for a short grace period.
static void return_menu(uint32_t now, const char *why, bool notify)
{
    if (notify && g.bot == BOT_NONE && g.role != ROLE_NONE && g.peer)
    {
        g.closing_id = g.id;
        g.closing_peer = g.peer;
        g.closing_role = g.role;
        g.closing_until = now + 650u;
        g.last_tx = now - NET_MS;
    }
    g.bot = BOT_NONE;
    g.role = ROLE_NONE;
    g.id = g.peer = 0;
    g.ready = g.other_ready = g.retry = g.other_retry = false;
    g.notice = why;
    screen_set(FB_MENU);
}

// ==================== 7. UART reception and handshake ====================

// Validate one complete packet, then update either remote inputs (host)
// or the local copy of the authoritative world (client).
static void receive_packet(const uint8_t *p, uint32_t now)
{
    if (g.bot != BOT_NONE || p[P_VER] != VERSION || crc8(p, P_CRC) != p[P_CRC] || g.role == ROLE_NONE)
    {
        return;
    }

    // Reject messages from the wrong role, session or peer.
    uint8_t role = p[P_ROLE], state = p[P_STATE], flags = p[P_FLAGS];
    uint32_t id = get32(p + P_ID), peer = get32(p + P_PEER);
    if (!id || role != (g.role == ROLE_HOST ? ROLE_JOIN : ROLE_HOST))
    {
        return;
    }
    if (g.peer && g.peer != id)
    {
        return;
    }
    if (flags & F_BYE)
    {
        if (g.peer == id && peer == g.id)
        {
            return_menu(now, "Opponent left", false);
        }
        return;
    }
    if (state != FB_HOST && state != FB_JOIN && state != FB_LOBBY && state != FB_GAME &&
        state != FB_GAMEOVER)
    {
        return;
    }
    if (peer && peer != g.id)
    {
        return;
    }

    // The lobby is entered only after the other console acknowledges our ID.
    bool searching = g.screen == FB_HOST || g.screen == FB_JOIN;
    if (searching)
    {
        /* Only a complementary search, or its acknowledged lobby, qualifies. */
        if (state != (g.role == ROLE_HOST ? FB_JOIN : FB_HOST) &&
            !(state == FB_LOBBY && peer == g.id))
        {
            return;
        }
        if (!g.peer)
        {
            g.peer = id;
            g.last_tx = now - HELLO_MS;
        }
        if (peer == g.id)
        {
            screen_set(FB_LOBBY);
            g.last_tx = now - NET_MS;
        }
    }
    else if (peer != g.id)
    {
        return;
    }

    // An accepted peer packet refreshes the connection timeout.
    g.last_rx = now;
    uint16_t round = get16(p + P_ROUND);
    if (g.role == ROLE_HOST)
    {
        if (round != g.round)
        {
            return;
        }

        // The host accepts controls; it never accepts the client's ball position.
        g.remote.joy_vertical = (uint16_t)clampf(get16(p + P_JOY_VERTICAL), 0, 10000);
        g.remote.joy_horizontal = (uint16_t)clampf(get16(p + P_JOY_HORIZONTAL), 0, 10000);
        g.remote.kick = (uint16_t)clampf(get16(p + P_KICK), 0, 10000);
        g.remote.boost = (uint16_t)clampf(get16(p + P_BOOST), 0, 10000);
        if (g.screen == FB_LOBBY && state == FB_LOBBY)
        {
            bool v = (flags & F_READY) != 0;
            if (v != g.other_ready)
            {
                g.dirty = true;
            }
            g.other_ready = v;
        }
        if (g.screen == FB_GAMEOVER && state == FB_GAMEOVER)
        {
            bool v = (flags & F_RETRY) != 0;
            if (v != g.other_retry)
            {
                g.dirty = true;
            }
            g.other_retry = v;
        }
    }
    else
    {
        if (g.screen == FB_LOBBY && state == FB_LOBBY && round == g.round)
        {
            bool v = (flags & F_READY) != 0;
            if (v != g.other_ready)
            {
                g.dirty = true;
            }
            g.other_ready = v;
        }
        if (state != FB_GAME && state != FB_GAMEOVER)
        {
            return;
        }
        /* Host alone transitions rounds; reject unrelated/stale snapshots. */
        bool next = (uint16_t)(g.round + 1) == round;
        if (next && (g.screen == FB_LOBBY || g.screen == FB_GAMEOVER) && state == FB_GAME)
        {
            g.round = round;
            g.ready = g.other_ready = g.retry = g.other_retry = false;
            screen_set(FB_GAME);
        }
        else if (round != g.round || (g.screen != FB_GAME && g.screen != FB_GAMEOVER))
        {
            return;
        }
        if (g.screen == FB_GAMEOVER && state == FB_GAME)
        {
            return;
        }

        // Apply the host snapshot, including impact counters for local sound.
        g.w.score[0] = p[P_S0];
        g.w.score[1] = p[P_S1];
        g.w.phase = p[P_PHASE];
        g.w.kick_seq = p[P_KICK_SEQ];
        g.w.kick_power = p[P_KICK_POWER];
        g.w.bounce_seq = p[P_BOUNCE_SEQ];
        g.w.bounce_power = p[P_BOUNCE_POWER];
        g.w.bounce_is_player = (flags & F_PLAYER_BOUNCE) != 0;
        g.w.countdown = get16(p + P_TIME) / 1000.0f;
        g.w.x = clampf(get16(p + P_BX) / 16.0f, 0, W - 1);
        g.w.y = clampf(get16(p + P_BY) / 16.0f, 0, H - 1);
        for (int i = 0; i < 2; i++)
        {
            Rod *r = &g.w.rod[i];
            for (int row = 0; row < ROW_COUNT; row++)
            {
                float limit = row_max_shift(row);
                r->shift[row] = clampf(shift_read(get16(p + P_SHIFTS +
                                                     2 * (i * ROW_COUNT + row))),
                                       -limit, limit);
            }
            float t = clampf(p[P_TILT0 + i] / 100.0f - 1, -1, 1);
            r->charge = t > 0 ? t : 0;
            r->swing = t < 0 ? SWING_TIME : 0;
        }
        if (state == FB_GAMEOVER)
        {
            bool v = (flags & F_RETRY) != 0;
            if (v != g.other_retry)
            {
                g.dirty = true;
            }
            g.other_retry = v;
            if (g.screen != FB_GAMEOVER)
            {
                screen_set(FB_GAMEOVER);
            }
        }
    }
}

// Byte-by-byte frame parser. FLAG ends one frame and starts the next.
// Incomplete, oversized or malformed frames are discarded.
static void rx_pump(uint32_t now)
{
    /* Bounded service prevents a saturated link monopolizing main. */
    for (unsigned budget = 0; budget < 512 && uart_available(); budget++)
    {
        int v = uart_receive();
        if (v < 0)
        {
            break;
        }
        uint8_t b = (uint8_t)v;
        if (b == FLAG)
        {
            if (g.rx_started && !g.rx_bad && !g.rx_escape && g.rx_n == PACKET_LEN)
            {
                receive_packet(g.rx, now);
            }
            g.rx_started = true;
            g.rx_n = 0;
            g.rx_escape = g.rx_bad = false;
            continue;
        }
        if (!g.rx_started || g.rx_bad)
        {
            continue;
        }
        if (g.rx_escape)
        {
            b ^= 0x20;
            g.rx_escape = false;
        }
        else if (b == ESC)
        {
            g.rx_escape = true;
            continue;
        }
        if (g.rx_n < PACKET_LEN)
        {
            g.rx[g.rx_n++] = b;
        }
        else
        {
            g.rx_bad = true;
        }
    }
}

// ==================== 8. Host-only physics ====================

// The right-side rods are mirrored copies of the left-side rods.
static float rod_x(int side, int row)
{
    float x = row ? 105.0f : 44.0f;
    return side ? W - 1 - x : x;
}

static int men_count(int row)
{
    return row ? 3 : 2;
}

static float man_y(int side, int row, int man)
{
    float y = row == FRONT_ROW ? CY + (man - 1) * FRONT_SPACING
                              : CY + (man ? BACK_SPACING : -BACK_SPACING);
    y += g.w.rod[side].shift[row];
    return side ? Y0 + Y1 - y : y;
}

static float forward(int side)
{
    return side ? -1.0f : 1.0f;
}

// Joystick vertical axis determines movement direction and speed.
// Horizontal axis selects the back row (left), front row (right), or both.
// Each row clamps independently. Kick and boost still apply to both rows.
static void update_rod(int side, Input in, float dt)
{
    Rod *r = &g.w.rod[side];
    float vertical = ((float)in.joy_vertical - 5000.0f) / 5000.0f;
    float horizontal = ((float)in.joy_horizontal - 5000.0f) / 5000.0f;
    if (JOY_INVERT_VERTICAL)
    {
        vertical = -vertical;
    }
    if (JOY_INVERT_HORIZONTAL)
    {
        horizontal = -horizontal;
    }
    if (absf(vertical) <= JOY_DEADZONE)
    {
        vertical = 0;
    }
    else
    {
        vertical = (vertical > 0 ? 1.0f : -1.0f) *
                   (absf(vertical) - JOY_DEADZONE) / (1.0f - JOY_DEADZONE);
    }

    // Both players use local coordinates: negative shift moves up on their
    // own display, including the client whose world view is rotated 180 deg.
    bool move_back = horizontal <= JOY_SELECT_ZONE;
    bool move_front = horizontal >= -JOY_SELECT_ZONE;
    float speed = 95.0f + 155.0f * (in.boost / 10000.0f);
    float delta = vertical * speed * dt;
    if (move_back)
    {
        r->shift[BACK_ROW] = clampf(r->shift[BACK_ROW] + delta,
                                    -BACK_MAX_SHIFT, BACK_MAX_SHIFT);
    }
    if (move_front)
    {
        r->shift[FRONT_ROW] = clampf(r->shift[FRONT_ROW] + delta,
                                     -FRONT_MAX_SHIFT, FRONT_MAX_SHIFT);
    }

    // Pulling POT_KICK toward zero increases charge toward one.
    float c = clampf(1 - in.kick / 10000.0f, 0, 1);
    if (r->swing > 0)
    {
        r->swing = clampf(r->swing - dt, 0, SWING_TIME);
    }
    if (c < 0.06f)
    {
        if (!r->armed)
        {
            r->peak = 0;
        }
    }
    if (c >= CHARGE_MIN && r->swing <= 0 && !r->armed && c > r->charge + 0.001f)
    {
        r->armed = true;
        r->peak = c;
    }

    // Remember the peak so a partial release can still trigger a full kick.
    if (r->armed)
    {
        if (c > r->peak)
        {
            r->peak = c;
        }
        if (r->peak - c >= RELEASE_DROP)
        {
            r->power = r->peak;
            r->swing = SWING_TIME;
            r->armed = false;
        }
    }
    r->charge = c;
}

// ==================== Local CPU opponent ====================
// Predict a ball Y coordinate with reflecting side walls. Prediction is
// deliberately limited and ignores player collisions (no perfect knowledge).
static float bot_predict_y(float t)
{
    float y = g.w.y + g.w.vy * t;
    const float lo = Y0 + BALL_R, hi = Y1 - BALL_R;
    while (y < lo || y > hi)
    {
        if (y < lo) y = 2 * lo - y;
        if (y > hi) y = 2 * hi - y;
    }
    return y;
}

static float bot_random(void)
{
    uint32_t x = g.ai.rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    g.ai.rng = x;
    return (float)(x & 0xffffu) / 32767.5f - 1.0f;
}

// CPU chooses the nearest reachable player on its selected rod. Rod shifts
// are stored in local coordinates, so side 1's Y axis is reversed in world.
static float bot_target(int row, float world_y)
{
    float local_y = Y0 + Y1 - world_y;
    float limit = row_max_shift(row);
    float best_cost = 1.0e9f, best_shift = 0;
    for (int m = 0; m < men_count(row); ++m)
    {
        float base = row == FRONT_ROW ? CY + (m - 1) * FRONT_SPACING
                                      : CY + (m ? BACK_SPACING : -BACK_SPACING);
        float desired = local_y - base;
        float shift = clampf(desired, -limit, limit);
        float cost = 3.0f * absf(desired - shift) +
                     absf(shift - g.w.rod[1].shift[row]);
        if (cost < best_cost) { best_cost = cost; best_shift = shift; }
    }
    return best_shift;
}

// Update only synthetic analog controls. The same update_rod() and collision
// rules used by humans determine CPU movement, charging, and kicks.
static void bot_update(float dt)
{
    const BotConfig *cfg = &bot_config[g.bot];
    Rod *r = &g.w.rod[1];
    g.ai.decision -= dt;
    g.ai.error_timer -= dt;
    if (g.ai.error_timer <= 0)
    {
        g.ai.aim_error = bot_random() * cfg->error;
        g.ai.error_timer = 0.50f;
    }
    if (g.ai.decision <= 0)
    {
        g.ai.decision = cfg->reaction;
        float front = rod_x(1, FRONT_ROW), back = rod_x(1, BACK_ROW);
        // Attack with the front row until the ball passes it; defend with
        // the back row if the ball is headed toward our goal or behind front.
        int row = g.w.x > front + 8.0f ? BACK_ROW : FRONT_ROW;
        if (g.w.vx < -10.0f && g.w.x > front + 8.0f &&
            absf(g.w.x - front) < absf(g.w.x - back)) row = FRONT_ROW;
        g.ai.row = row;
        float rx = rod_x(1, row);
        float t = 0;
        if (absf(g.w.vx) > 10.0f)
            t = clampf((rx - 12.0f - g.w.x) / g.w.vx, 0, cfg->lookahead);
        float aim = bot_predict_y(t) + g.ai.aim_error;
        if (g.w.phase == PHASE_COUNTDOWN) aim = CY + g.ai.aim_error;
        g.ai.target = bot_target(row, aim);

        // Charge when play approaches our rods. Release when the ball is
        // within reach now, or expected to enter the swing's reach shortly.
        // Evaluate both rods because the kick potentiometer is shared.
        bool near = false, can_kick = false;
        if (g.w.phase == PHASE_PLAY)
        {
            for (int k = 0; k < ROW_COUNT; ++k)
            {
                float distance = rod_x(1, k) - g.w.x;
                if (distance >= -10 && distance <= 105) near = true;
                for (int m = 0; m < men_count(k); ++m)
                {
                    float y = man_y(1, k, m);
                    // Charged players are shifted back by up to five pixels.
                    float dx = distance + 5.0f * r->charge;
                    if (dx >= -5 && dx <= 23 && absf(g.w.y - y) <= 11)
                        can_kick = true;
                    if (g.w.vx > 10 && dx > 23)
                    {
                        float arrival = (dx - 20) / g.w.vx;
                        if (arrival <= SWING_TIME * 0.75f &&
                            absf(bot_predict_y(arrival) - y) <= 11)
                            can_kick = true;
                    }
                }
            }
        }
        if (g.w.phase != PHASE_PLAY || r->swing > 0)
            g.ai.kick = 10000;
        else if (r->armed && (can_kick || !near))
            g.ai.kick = 10000;
        else if (near && !r->armed)
            g.ai.kick = (uint16_t)(10000.0f * (1.0f - cfg->charge));
        else if (!near)
            g.ai.kick = 10000;
    }

    // Stop precisely at the chosen shift without overshooting. Compensate
    // for the human joystick deadzone and inversion configuration.
    float speed = 95.0f + 155.0f * cfg->boost;
    float error = g.ai.target - r->shift[g.ai.row];
    float v = clampf(error / (speed * dt), -cfg->movement, cfg->movement);
    if (absf(error) < 0.20f) v = 0;
    else v = (v > 0 ? 1.0f : -1.0f) *
             (JOY_DEADZONE + absf(v) * (1.0f - JOY_DEADZONE));
    float h = g.ai.row == BACK_ROW ? -1.0f : 1.0f;
    if (JOY_INVERT_VERTICAL) v = -v;
    if (JOY_INVERT_HORIZONTAL) h = -h;
    g.remote = (Input){(uint16_t)(5000 + 5000 * v),
                       (uint16_t)(5000 + 5000 * h),
                       g.ai.kick, (uint16_t)(10000 * cfg->boost)};
}

// Scale both velocity components together to preserve the direction.
static void cap_velocity(void)
{
    float speed2 = g.w.vx * g.w.vx + g.w.vy * g.w.vy;
    if (speed2 > MAX_BALL_SPEED * MAX_BALL_SPEED)
    {
        float f = MAX_BALL_SPEED / sqrtf(speed2);
        g.w.vx *= f;
        g.w.vy *= f;
    }
}
/* Called only by authoritative physics. A short cooldown prevents a
 * sliding rod or repeated contact from turning the bounce into a buzz. */
static void ball_bounce(float speed, bool is_player)
{
    if (g.w.bounce_cooldown > 0 || speed < 20.0f)
    {
        return;
    }
    g.w.bounce_cooldown = 0.035f;
    ++g.w.bounce_seq;
    g.w.bounce_is_player = is_player;
    g.w.bounce_power = (uint8_t)(255.0f * clampf(speed / MAX_BALL_SPEED, 0, 1));
}

// Resolve a charged kick first, otherwise resolve ordinary circle contact.
static void collide_man(int side, int row, int man)
{
    Rod *r = &g.w.rod[side];
    float f = forward(side);
    float x = rod_x(side, row) - f * r->charge * 5.0f, y = man_y(side, row, man);
    float dx = g.w.x - x, dy = g.w.y - y;
    /* A charged release can reach ahead of the player's normal body. */
    if (r->swing > 0 && r->power > 0 && f * dx >= -7 && f * dx <= 24 && absf(dy) <= 13)
    {
        g.w.x = rod_x(side, row) + f * 25;
        g.w.vx = f * (155 + 290 * r->power);
        g.w.vy = clampf(dy * 13, -150, 150);
        ++g.w.kick_seq;
        g.w.kick_power = (uint8_t)(255.0f * clampf(r->power, 0, 1));
        r->power = 0;
        return;
    }

    // Ordinary contact: test distance between the two circles.
    float d2 = dx * dx + dy * dy, min_d = BALL_R + MAN_R;
    if (d2 >= min_d * min_d)
    {
        return;
    }
    float d = sqrtf(d2);
    float nx = d > 0.001f ? dx / d : f, ny = d > 0.001f ? dy / d : 0;
    g.w.x = x + nx * (min_d + 0.25f);
    g.w.y = y + ny * (min_d + 0.25f);

    // Reflect only the velocity component directed into the player.
    float dot = g.w.vx * nx + g.w.vy * ny;
    if (dot < 0)
    {
        ball_bounce(-dot, true);
        g.w.vx -= 1.83f * dot * nx;
        g.w.vy -= 1.83f * dot * ny;
    }
    /* A sliding rod can also move a stationary ball. */
    if (g.w.vx * g.w.vx + g.w.vy * g.w.vy < 35 * 35)
    {
        ball_bounce(52, true);
        g.w.vx = nx * 52;
        g.w.vy = ny * 52;
    }
}

// Update the score, then either end the match or prepare the next serve.
static void goal(int side)
{
    if (++g.w.score[side] >= WIN_SCORE)
    {
        g.w.vx = g.w.vy = 0;
        g.retry = g.other_retry = false;
        screen_set(FB_GAMEOVER);
    }
    else
    {
        kickoff(2.0f);
    }
}

// One fixed 1/120-second simulation step, executed by the host only.
static void physics(float dt)
{
    g.w.bounce_cooldown = clampf(g.w.bounce_cooldown - dt, 0, 1);
    update_rod(0, g.local, dt);
    if (g.bot != BOT_NONE) bot_update(dt);
    update_rod(1, g.remote, dt);
    if (g.w.phase == PHASE_COUNTDOWN)
    {
        g.w.countdown -= dt;
        if (g.w.countdown <= 0)
        {
            g.w.countdown = 0;
            g.w.phase = PHASE_PLAY;
            g.w.vx = (g.w.serve & 1) ? 115 : -115;
            g.w.vy = (g.w.serve & 2) ? 46 : -46;
            for (int i = 0; i < 2; i++)
            {
                g.w.rod[i].swing = 0;
                g.w.rod[i].power = 0;
            }
        }
        return;
    }

    // Integrate position, then resolve collisions with all ten players.
    g.w.x += g.w.vx * dt;
    g.w.y += g.w.vy * dt;
    for (int s = 0; s < 2; s++)
    {
        for (int r = 0; r < 2; r++)
        {
            for (int m = 0; m < men_count(r); m++)
            {
                collide_man(s, r, m);
            }
        }
    }
    if (g.w.y < Y0 + BALL_R)
    {
        ball_bounce(absf(g.w.vy), false);
        g.w.y = Y0 + BALL_R;
        g.w.vy = absf(g.w.vy) * 0.90f;
    }
    if (g.w.y > Y1 - BALL_R)
    {
        ball_bounce(absf(g.w.vy), false);
        g.w.y = Y1 - BALL_R;
        g.w.vy = -absf(g.w.vy) * 0.90f;
    }

    // A ball inside the goal opening can cross the end of the field.
    bool mouth = absf(g.w.y - CY) < GOAL_HALF - BALL_R;
    if (mouth && g.w.x <= X0)
    {
        goal(1);
        return;
    }
    if (mouth && g.w.x >= X1)
    {
        goal(0);
        return;
    }
    if (!mouth && g.w.x < X0 + BALL_R)
    {
        ball_bounce(absf(g.w.vx), false);
        g.w.x = X0 + BALL_R;
        g.w.vx = absf(g.w.vx) * 0.90f;
    }
    if (!mouth && g.w.x > X1 - BALL_R)
    {
        ball_bounce(absf(g.w.vx), false);
        g.w.x = X1 - BALL_R;
        g.w.vx = -absf(g.w.vx) * 0.90f;
    }

    // Apply drag and enforce the maximum ball speed.
    g.w.vx *= 1.0f - BALL_FRICTION * dt;
    g.w.vy *= 1.0f - BALL_FRICTION * dt;

    cap_velocity();

    // Re-serve if the ball stays slow for more than two seconds.
    if (g.w.vx * g.w.vx + g.w.vy * g.w.vy < 24 * 24)
    {
        g.w.still += dt;
        if (g.w.still > 2.0f)
        {
            kickoff(1.0f);
        }
    }
    else
    {
        g.w.still = 0;
    }
}

// ==================== 9. Rendering ====================

// Convert world coordinates to the local view. The client rotates the
// field 180 degrees so its own team also appears on the left.
static int px(float x)
{
    return (int)(g.role == ROLE_JOIN ? W - 1 - x + 0.5f : x + 0.5f);
}

static int py(float y)
{
    return (int)(g.role == ROLE_JOIN ? Y0 + Y1 - y + 0.5f : y + 0.5f);
}

// Simulator font advances 10 px; compact 5x7 hardware font advances 6.
// Set FOOSBALL_TEXT_ADVANCE=6 if your hardware uses the compact font.
#ifndef FOOSBALL_TEXT_ADVANCE
#define FOOSBALL_TEXT_ADVANCE 10
#endif
static int text_width(const char *s, int scale)
{
    return (int)strlen(s) * FOOSBALL_TEXT_ADVANCE * scale;
}

static void text_center(int y, const char *s, uint16_t c, int scale)
{
    int x = (W - text_width(s, scale)) / 2;
    lcd_draw_text(x < 0 ? 0 : x, y, s, c, scale);
}

static void text_box_center(int x, int y, int w, const char *s, uint16_t c, int scale)
{
    int tx = x + (w - text_width(s, scale)) / 2;
    lcd_draw_text(tx < x ? x : tx, y, s, c, scale);
}

static void outline(int x, int y, int w, int h, uint16_t c)
{
    lcd_line(x, y, x + w - 1, y, c);
    lcd_line(x, y + h - 1, x + w - 1, y + h - 1, c);
    lcd_line(x, y, x, y + h - 1, c);
    lcd_line(x + w - 1, y, x + w - 1, y + h - 1, c);
}

static void panel(int x, int y, int w, int h, uint16_t fill, uint16_t border)
{
    lcd_fill_rect(x, y, w, h, fill);
    outline(x, y, w, h, border);
    if (w > 4 && h > 4)
    {
        outline(x + 2, y + 2, w - 4, h - 4, border);
    }
}

static void disk(int x, int y, int r, uint16_t c)
{
    for (int i = -r; i <= r; i++)
    {
        int n = 0;
        while ((n + 1) * (n + 1) + i * i <= r * r)
        {
            ++n;
        }
        lcd_fill_rect(x - n, y + i, 2 * n + 1, 1, c);
    }
}

static void ring(int x, int y, int r, uint16_t c)
{
    int a = r, b = 0, e = 1 - r;
    while (a >= b)
    {
        lcd_pixel(x + a, y + b, c);
        lcd_pixel(x + b, y + a, c);
        lcd_pixel(x - b, y + a, c);
        lcd_pixel(x - a, y + b, c);
        lcd_pixel(x - a, y - b, c);
        lcd_pixel(x - b, y - a, c);
        lcd_pixel(x + b, y - a, c);
        lcd_pixel(x + a, y - b, c);
        ++b;
        if (e < 0)
        {
            e += 2 * b + 1;
        }
        else
        {
            --a;
            e += 2 * (b - a) + 1;
        }
    }
}

static void title(const char *s)
{
    lcd_clear(C_DARK);
    lcd_fill_rect(0, 0, W, 42, C_HEADER);
    text_center(12, s, C_WHITE, 2);
}

void foosball_draw_icon(int cx, int cy, int r)
{
    if (r <= 0 || r > 36) return;

    const int patches[5][3] = {
        {-15, -28, 9}, {15, -28, 9}, {32, 13, 10}, {-4, 32, 10}, {-32, 2, 9}};

    disk(cx, cy, r, C_WHITE);

    for (int y = -r; y <= r; y++)
    {
        for (int x = -r; x <= r; x++)
        {
            if (x * x + y * y > r * r)
            {
                continue;
            }

            for (int i = 0; i < 5; i++)
            {
                int dx = x - patches[i][0] * r / 36;
                int dy = y - patches[i][1] * r / 36;
                int pr = patches[i][2] * r / 36;

                if (dx * dx + dy * dy <= pr * pr)
                {
                    lcd_pixel(cx + x, cy + y, C_BLACK);
                    break;
                }
            }
        }
    }

    disk(cx, cy, 13 * r / 36, C_BLACK);
}

static void draw_ball_icon(int cx, int cy)
{
    foosball_draw_icon(cx, cy, 36);
}

static void draw_trophy(int x, int y)
{
    lcd_fill_rect(x + 8, y + 6, 16, 10, C_YELLOW);
    lcd_fill_rect(x + 11, y + 16, 10, 5, C_YELLOW);
    lcd_fill_rect(x + 7, y + 21, 18, 4, C_YELLOW);
    lcd_fill_rect(x + 12, y + 25, 8, 6, C_YELLOW);
    lcd_fill_rect(x + 6, y + 31, 20, 4, C_YELLOW);

    lcd_line(x + 8, y + 8, x + 3, y + 12, C_YELLOW);
    lcd_line(x + 24, y + 8, x + 29, y + 12, C_YELLOW);
    lcd_line(x + 3, y + 12, x + 7, y + 16, C_YELLOW);
    lcd_line(x + 29, y + 12, x + 25, y + 16, C_YELLOW);
}

static void draw_flag(int x, int y)
{
    // Flagpole
    lcd_fill_rect(x, y, 4, 38, C_WHITE);

    // Flag fabric
    for (int i = 0; i < 26; i++)
    {
        int top = y + i / 3;
        int bottom = y + 20 - i / 3;

        lcd_line(x + 4 + i, top, x + 4 + i, bottom, C_WHITE);
    }
}

// Individual screen drawing functions.
static void menu_draw(void)
{
    title("FOOSBALL");

    panel(18, 52, 176, 104, C_DARK, C_WHITE);
    panel(18, 172, 176, 34, C_DARK, C_WHITE);

    lcd_draw_text(34, 66, "BT1  Play 1v1", C_WHITE, 1);
    lcd_draw_text(34, 94, "BT2  Play Bot", C_WHITE, 1);
    lcd_draw_text(34, 122, "BT4  Controls", C_WHITE, 1);

    lcd_draw_text(34, 182, "BT3  Back", C_WHITE, 1);

    draw_ball_icon(257, 130);

    if (g.notice)
    {
        text_center(214, g.notice, C_YELLOW, 1);
    }
}

static void multiplayer_menu_draw(void)
{
    title("PLAY 1V1");
    panel(18, 52, 176, 80, C_DARK, C_WHITE);
    panel(18, 172, 176, 34, C_DARK, C_WHITE);
    lcd_draw_text(34, 66, "BT1  Host", C_WHITE, 1);
    lcd_draw_text(34, 96, "BT2  Join", C_WHITE, 1);
    lcd_draw_text(34, 182, "BT3  Back", C_WHITE, 1);
    draw_ball_icon(257, 130);
}

static void bot_menu_draw(void)
{
    title("PLAY WITH BOT");
    panel(18, 52, 176, 104, C_DARK, C_WHITE);
    panel(18, 172, 176, 34, C_DARK, C_WHITE);
    lcd_draw_text(34, 66, "BT1  Easy", C_WHITE, 1);
    lcd_draw_text(34, 94, "BT2  Normal", C_WHITE, 1);
    lcd_draw_text(34, 122, "BT4  Hard", C_WHITE, 1);
    lcd_draw_text(34, 182, "BT3  Back", C_WHITE, 1);
    draw_ball_icon(257, 130);
}

static void search_draw(uint32_t now)
{
    title(g.role == ROLE_HOST ? "HOST GAME" : "JOIN GAME");

    panel(34, 62, 252, 108, C_DARK, C_WHITE);

    text_center(
        78, g.role == ROLE_HOST ? "Waiting for a client" : "Searching for a host", C_WHITE, 1);

    const char *dots[] = {".", ". .", ". . ."};
    text_center(106, dots[(now / 350) % 3], C_YELLOW, 2);

    text_center(144, "Connect the UART link", C_GRAY, 1);
    text_center(198, "BT3  Cancel", C_WHITE, 1);
}

static void lobby_draw(void)
{
    title("LOBBY");

    text_center(54, g.role == ROLE_HOST ? "Connected as HOST" : "Connected as CLIENT", C_GRAY, 1);

    panel(20, 86, 134, 72, C_BLACK, C_WHITE);
    panel(166, 86, 134, 72, C_BLACK, C_WHITE);

    text_box_center(20, 96, 134, "YOU", C_BLUE, 1);
    text_box_center(166, 96, 134, "OPPONENT", C_RED, 1);

    text_box_center(20, 125, 134, g.ready ? "READY" : "NOT READY", g.ready ? C_YELLOW : C_GRAY, 1);

    text_box_center(
        166, 125, 134, g.other_ready ? "READY" : "NOT READY", g.other_ready ? C_YELLOW : C_GRAY, 1);

    text_center(178, g.ready ? "Waiting for opponent" : "BT4  Ready up", C_WHITE, 1);
    text_center(208, "BT3  Leave room", C_GRAY, 1);
}

static void controls_draw(void)
{
    title("CONTROLS");
    text_center(48, "Joy UL/DL: back row", C_WHITE, 1);
    text_center(68, "Joy UR/DR: front row", C_WHITE, 1);
    text_center(88, "Joy Up/Down: both rows", C_WHITE, 1);
    text_center(110, "Pot 1: pull to charge", C_WHITE, 1);
    text_center(130, "Release Pot 1 to kick", C_YELLOW, 1);
    text_center(151, "Pot 2: push for speed", C_WHITE, 1);
    text_center(177, "First to 5 goals wins", C_WHITE, 1);
    text_center(211, "BT3  Back", C_GRAY, 1);
}

static void draw_man(int side, int row, int m, uint16_t color)
{
    Rod *r = &g.w.rod[side];
    float f = forward(side), t = tilt(r);
    float x = rod_x(side, row), y = man_y(side, row, m);
    int a = px(x - f * t * 7), b = px(x + f * (8 - t * 4)), yy = py(y);
    int lo = a < b ? a : b, hi = a > b ? a : b;
    /* Backward/forward pitch is visible as a changing silhouette along X. */
    lcd_fill_rect(lo, yy - 4, hi - lo + 1, 9, C_DARK);
    lcd_fill_rect(lo, yy - 3, hi - lo + 1, 7, color);
    disk(a, yy, 5, color);
    disk(a, yy, 2, C_WHITE);
    lcd_line(b, yy - 4, b, yy + 4, C_WHITE);
}

static void game_draw(void)
{
    lcd_clear(C_DARK);
    int me = g.role == ROLE_HOST ? 0 : 1, other = 1 - me;
    char buf[40];
    snprintf(
        buf, sizeof(buf), "YOU %u  -  %u %s", (unsigned)g.w.score[me], (unsigned)g.w.score[other],
         g.bot == BOT_NONE ? "OPP" : "BOT");
    text_center(4, buf, C_WHITE, 1);
    /* Charge and speed meters, in the local player's orientation. */
    lcd_draw_text(7, 17, "K", C_YELLOW, 1);
    outline(18, 20, 60, 7, C_GRAY);
    int charge_w = (int)(58 * clampf(g.w.rod[me].charge, 0, 1));
    if (charge_w > 0)
    {
        lcd_fill_rect(19, 21, charge_w, 5, C_YELLOW);
    }
    lcd_draw_text(242, 17, "S", C_BLUE, 1);
    outline(253, 20, 60, 7, C_GRAY);
    int boost_w = (int)(58 * (g.local.boost / 10000.0f));
    if (boost_w > 0)
    {
        lcd_fill_rect(254, 21, boost_w, 5, C_BLUE);
    }
    lcd_fill_rect((int)X0, (int)Y0, (int)(X1 - X0 + 1), (int)(Y1 - Y0 + 1), C_GREEN);
    for (int x = (int)X0 + 1; x < (int)X1; x += 48)
    {
        lcd_fill_rect(
            x, (int)Y0 + 1, (x + 23 < (int)X1 ? 23 : (int)X1 - x), (int)(Y1 - Y0 - 1), C_GRASS);
    }
    outline((int)X0, (int)Y0, (int)(X1 - X0 + 1), (int)(Y1 - Y0 + 1), C_LINE);
    lcd_line(160, (int)Y0, 160, (int)Y1, C_LINE);
    ring(160, 131, 28, C_LINE);
    disk(160, 131, 2, C_LINE);
    outline((int)X0, 81, 39, 100, C_LINE);
    outline((int)X1 - 38, 81, 39, 100, C_LINE);
    lcd_fill_rect(4, (int)(CY - GOAL_HALF), 9, (int)(2 * GOAL_HALF), C_BLACK);
    lcd_fill_rect((int)X1, (int)(CY - GOAL_HALF), 9, (int)(2 * GOAL_HALF), C_BLACK);
    outline(4, (int)(CY - GOAL_HALF), 9, (int)(2 * GOAL_HALF), C_BLUE);
    outline((int)X1, (int)(CY - GOAL_HALF), 9, (int)(2 * GOAL_HALF), C_RED);
    for (int s = 0; s < 2; s++)
    {
        for (int r = 0; r < 2; r++)
        {
            int x = px(rod_x(s, r));
            lcd_line(x, (int)Y0 + 1, x, (int)Y1 - 1, C_GRAY);
            for (int m = 0; m < men_count(r); m++)
            {
                draw_man(s, r, m, s == me ? C_BLUE : C_RED);
            }
        }
    }
    disk(px(g.w.x), py(g.w.y), 5, C_WHITE);
    disk(px(g.w.x), py(g.w.y), 2, C_BLACK);
    if (g.w.phase == PHASE_COUNTDOWN)
    {
        int n = (int)ceilf(g.w.countdown);
        if (n < 1)
        {
            n = 1;
        }
        snprintf(buf, sizeof(buf), "%d", n);
        lcd_fill_rect(140, 111, 40, 38, C_DARK);
        text_center(114, buf, C_YELLOW, 2);
    }
}

static void gameover_draw(void)
{
    int me = g.role == ROLE_HOST ? 0 : 1;
    bool win = g.w.score[me] >= WIN_SCORE;

    char buf[32];

    title(win ? "YOU WIN!" : "YOU LOSE");

    // Final score
    panel(78, 58, 164, 54, C_BLACK, C_WHITE);

    snprintf(buf, sizeof(buf), "%u - %u", (unsigned)g.w.score[me], (unsigned)g.w.score[1 - me]);

    text_center(61, buf, C_WHITE, 3);

    // Local player's result icon
    if (win)
    {
        draw_trophy(144, 120);
    }
    else
    {
        draw_flag(145, 123);
    }

    // Rematch status: offline games can restart immediately.
    if (g.bot != BOT_NONE)
    {
        const char *level = g.bot == BOT_EASY ? "Easy" :
                            g.bot == BOT_NORMAL ? "Normal" : "Hard";
        snprintf(buf, sizeof(buf), "Bot: %s", level);
        text_center(164, buf, C_YELLOW, 1);
        text_center(183, "BT1  Retry", C_WHITE, 1);
    }
    else if (g.other_retry && !g.retry)
    {
        text_center(165, "Opponent: Rematch?", C_YELLOW, 1);
        text_center(184, "BT1  Accept rematch", C_WHITE, 1);
    }
    else if (g.retry)
    {
        text_center(180, "Waiting for opponent", C_YELLOW, 1);
    }
    else
    {
        text_center(180, "BT1  Retry", C_WHITE, 1);
    }

    text_center(207, "BT3  Back to menu", C_WHITE, 1);
}

// Choose the current screen and transfer the finished frame to the LCD.
static void render(uint32_t now)
{
    switch (g.screen)
    {
        case FB_MENU:
            menu_draw();
            break;
        case FB_MULTIPLAYER_MENU:
            multiplayer_menu_draw();
            break;
        case FB_BOT_MENU:
            bot_menu_draw();
            break;
        case FB_HOST:
        case FB_JOIN:
            search_draw(now);
            break;
        case FB_LOBBY:
            lobby_draw();
            break;
        case FB_GAME:
            game_draw();
            break;
        case FB_GAMEOVER:
            gameover_draw();
            break;
        case FB_CONTROLS:
            controls_draw();
            break;
    }
    lcd_update();
    g.last_frame = now;
    g.dirty = false;
}

// ==================== 10. Public game interface ====================

// Called when entering Foosball from the game selector.
void foosball_init(uint32_t now_ms)
{
    memset(&g, 0, sizeof(g));
    g.screen = FB_MENU;
    g.buttons = buttons();
    g.local = g.remote = (Input){5000, 5000, 10000, 0};
    g.last_tick = now_ms;
    g.last_frame = now_ms - FRAME_MS;
    g.dirty = true;
    /* Old game bytes cannot create a room: role and reciprocal nonce must match. */
    vibration_init();
    vibration_stop();
    sound_reset();
    audio_set_charge(false, 0);
    audio_music_stop(); // Enter the Foosball menu without background music.
    render(now_ms);
}

FoosballScreen foosball_screen(void)
{
    return g.screen;
}

// Main non-blocking update. Return true to leave Foosball.
bool foosball_update(uint32_t now_ms)
{
    // 1. Sample inputs and service the serial connection.
    uint32_t elapsed = now_ms - g.last_tick;
    g.last_tick = now_ms;
    unsigned b = buttons(), pressed = b & ~g.buttons;
    g.buttons = b;
    g.local = controls();
    tx_pump();
    rx_pump(now_ms);

    // 2. Handle the current screen and newly pressed buttons.
    /* Prioritize disconnect over retry/start if two buttons are pressed. */
    switch (g.screen)
    {
        case FB_MENU:
            if (pressed & BT3)
            {
                /* Finish the short BYE burst before allowing the selector to take over. */
                if (!g.closing_role)
                {
                    audio_music_stop();
                    vibration_stop();
                    return true;
                }
                g.notice = "Closing room...";
                g.dirty = true;
            }
            else if (!g.closing_role)
            {
                if (pressed & BT1)
                {
                    g.notice = NULL;
                    screen_set(FB_MULTIPLAYER_MENU);
                }
                else if (pressed & BT2)
                {
                    g.notice = NULL;
                    screen_set(FB_BOT_MENU);
                }
                else if (pressed & BT4)
                {
                    screen_set(FB_CONTROLS);
                }
            }
            break;
        case FB_MULTIPLAYER_MENU:
            if (pressed & BT3) screen_set(FB_MENU);
            else if (pressed & BT1) search_start(ROLE_HOST, now_ms);
            else if (pressed & BT2) search_start(ROLE_JOIN, now_ms);
            break;
        case FB_BOT_MENU:
            if (pressed & BT3) screen_set(FB_MENU);
            else if (pressed & (BT1 | BT2 | BT4))
            {
                BotDifficulty level = (pressed & BT1) ? BOT_EASY :
                                      (pressed & BT2) ? BOT_NORMAL : BOT_HARD;
                bot_start(level, now_ms);
                elapsed = 0;
            }
            break;
        case FB_HOST:
        case FB_JOIN:
            if (pressed & BT3)
            {
                return_menu(now_ms, NULL, true);
            }
            else if (g.peer && now_ms - g.last_rx > TIMEOUT_MS)
            {
                g.peer = 0;
                g.id = make_id(now_ms);
            }
            break;
        case FB_LOBBY:
            if (pressed & BT3)
            {
                return_menu(now_ms, NULL, true);
            }
            else if ((pressed & BT4) && !g.ready)
            {
                g.ready = true;
                g.dirty = true;
                g.last_tx = now_ms - NET_MS;
                audio_foosball_cue(AUDIO_FB_READY);
            }
            break;
        case FB_GAME:
            if (pressed & BT3)
            {
                return_menu(now_ms, NULL, true);
            }
            break;
        case FB_GAMEOVER:
            if (pressed & BT3)
            {
                return_menu(now_ms, NULL, true);
            }
            else if ((pressed & BT1) && !g.retry)
            {
                if (g.bot != BOT_NONE)
                {
                    start_match();
                    elapsed = 0;
                }
                else
                {
                    g.retry = true;
                    g.dirty = true;
                    g.last_tx = now_ms - NET_MS;
                    audio_foosball_cue(AUDIO_FB_READY);
                }
            }
            break;
        case FB_CONTROLS:
            if (pressed & BT3)
            {
                screen_set(FB_MENU);
            }
            break;
    }

    // 3. Detect lost connections.
    if (g.bot == BOT_NONE && g.role != ROLE_NONE && g.screen != FB_HOST && g.screen != FB_JOIN &&
        now_ms - g.last_rx > TIMEOUT_MS)
    {
        return_menu(now_ms, "Connection lost", false);
    }

    // 4. Start matches and advance fixed-step physics on the host.
    if (g.role == ROLE_HOST)
    {
        if ((g.screen == FB_LOBBY && g.ready && g.other_ready) ||
            (g.screen == FB_GAMEOVER && g.retry && g.other_retry))
        {
            start_match();
            g.last_tx = now_ms - NET_MS;
            elapsed = 0;
        }
        if (g.screen == FB_GAME)
        {
            /* Limit catch-up after a long LCD stall. Fixed step prevents tunnelling. */
            g.accumulator += clampf(elapsed / 1000.0f, 0, 0.15f);
            for (int i = 0; i < 18 && g.accumulator >= STEP && g.screen == FB_GAME; i++)
            {
                physics(STEP);
                g.accumulator -= STEP;
            }
        }
    }

    // 5. Send periodic snapshots or finish notifying a departing peer.
    if (g.closing_role)
    {
        if ((int32_t)(now_ms - g.closing_until) >= 0)
        {
            g.closing_role = ROLE_NONE;
            if (g.notice && strcmp(g.notice, "Closing room...") == 0)
            {
                g.notice = NULL;
                audio_music_stop();
                vibration_stop();
                return true;
            }
        }
        else if (now_ms - g.last_tx >= NET_MS)
        {
            send_packet(now_ms, true);
        }
    }
    else if (g.bot == BOT_NONE && g.role != ROLE_NONE)
    {
        uint32_t interval = (g.screen == FB_HOST || g.screen == FB_JOIN) ? HELLO_MS : NET_MS;
        if (now_ms - g.last_tx >= interval)
        {
            send_packet(now_ms, false);
        }
    }

    // 6. Play new sound and vibration events, then redraw only when necessary.
    sound_world();
    /* Static menus need no redraw unless changed. Dynamic screens update at 30 FPS. */
    bool dynamic = g.screen == FB_GAME || g.screen == FB_HOST || g.screen == FB_JOIN;
    uint32_t frame_interval = g.screen == FB_GAME ? FRAME_MS : 250u;
    if (g.dirty || (dynamic && now_ms - g.last_frame >= frame_interval))
    {
        render(now_ms);
    }
    return false;
}