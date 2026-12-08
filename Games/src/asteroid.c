#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h> 
#include <string.h> 

#include "asteroid.h"
#include "console.h"
#include "screen.h"
#include "input.h"
#include "pwm.h"
#include "pico/time.h"




#ifndef SCREEN_H
#define SCREEN_H

enum Screen {
    MAIN_MENU,
    SELECTOR,

    ASTEROID_MENU,
    ASTEROID_CONTROLS,
    ASTEROID_GAME,

    TETRIS_MENU,
    TETRIS_GAME,

    FOOSBALL_LOBBY,
    FOOSBALL_MENU,
    FOOSBALL_GAME
};

extern enum Screen screen;
#endif

#define PI 3.14159265358979323846f

// BLACK & WHITE THEME
#define MENU_BG              0x0000
#define MENU_PANEL           0x1082
#define MENU_SELECTED        0x2124
#define MENU_BORDER          0xFFFF
#define MENU_INACTIVE        0x9CF3
#define MENU_TEXT            0xFFFF
#define MENU_SELECTED_TEXT   0xFFFF
#define MENU_HEADER_TEXT     0xFFFF

// CONTROL PARAMS
#define THRUST_ACCEL 150.0
#define DRAG_COEFF 1.2f
#define JOY_THRUST 75.0
#define BULLET_RECOIL 30.0f

#define WRAPPING_PADDING 10

#define MAX_CHARGE_TIME 2.0f
#define POT1_CHANNEL 0
#define JOY_DIR_TH 150

// GAMEPLAY PARAM
#define MAX_BULLETS 64
#define MAX_ASTEROIDS 32
#define ASTEROID_VERTICES 8

#define ASTEROID_LARGE_RADIUS  24.0f
#define ASTEROID_MEDIUM_RADIUS 14.0f
#define ASTEROID_SMALL_RADIUS   7.0f

#define PLAYER_MAX_HP       3
#define PLAYER_RADIUS       9.0f
#define PLAYER_INVULN_TIME  2.0f
#define PLAYER_KNOCKBACK    150.0f

#define WAVE_DELAY          2.0f
#define WAVE_START_COUNT    3
#define WAVE_MAX_COUNT      8
#define WAVE_SPEED_GROWTH   0.1f
#define ASTEROID_SPEED_SCALE 0.75f

// Charged shot fragmentation
#define MIN_BURST_BULLETS 3
#define MAX_BURST_BULLETS 12
#define NORMAL_BULLET_SPEED 250.0f
#define NORMAL_BULLET_RADIUS 2.0f
#define NORMAL_BULLET_LIFETIME 1.2f

// GRAPHICS
#define SHIP_COLOR  0xFFFF
#define FLAME_COLOR 0xFD20
#define GAME_BG 0x0000
#define ASTEROID_COLOR 0xFFFF

// GLOBAL VAR
typedef struct {
    float x, y;
    float vx, vy;

    float theta;
    float omega;

    float radius;
    float vertices[ASTEROID_VERTICES];

    int health;
    bool active;

} Asteroid;

typedef struct {
    float x, y;          // Position
    float vx, vy;        // Velocity

    float radius;        // Collision and rendering radius
    float lifetime;      // Remaining lifetime in seconds
    int damage;
    int burst_count;    // Zero for normal bullets

    bool active;
} Bullet;

typedef struct {
    float x;
    float y;
} Point;

typedef struct {
    // Position (pixels)
    float x;
    float y;

    // Velocity (pixels/sec)
    float vx;
    float vy;

    // Orientation (radians)
    float theta;

    // Weapon state
    float chargeTime;
    float fireCooldown;
    bool charging;

    // Player status
    int health;
    int score;

    float invulnTime;

} Player;

static Asteroid asteroids[MAX_ASTEROIDS];
static Bullet bullets[MAX_BULLETS];
static Player player;

static float chargeTime = 0.0f;
static bool charging = false;

static int wave = 1;
static float waveTimer = 0.0f;
static bool waveComplete = false;

// First gameplay frame must not integrate elapsed time from the menu.
static bool firstGameFrame = true;

// Asteroid owns its simulation clock; main.c's dt is intentionally ignored.
// 30 Hz for this diagnostic build; 60 Hz is also supported.
#ifndef ASTEROID_TICK_HZ
#define ASTEROID_TICK_HZ 30u
#endif
#define ASTEROID_TICK_US (1000000u / ASTEROID_TICK_HZ)
#define ASTEROID_FIXED_DT (1.0f / (float)ASTEROID_TICK_HZ)
_Static_assert(ASTEROID_TICK_HZ > 0 && ASTEROID_TICK_HZ <= 1000,
               "Invalid Asteroid tick rate");

// Set to 1 to freeze the initial scene; BT2 advances exactly one update.
// BT3 still exits. No overlay, and no timer-driven physics in this mode.
#ifndef ASTEROID_SINGLE_STEP
#define ASTEROID_SINGLE_STEP 0
#endif
static uint64_t lastAsteroidTickUs;

#ifndef ASTEROID_DEBUG
#define ASTEROID_DEBUG 0
#endif

// Check the IEEE-754 binary32 exponent explicitly; works even if the build
// enables fast-math (which can optimize away isfinite()).
#if ASTEROID_DEBUG
static bool asteroid_finite(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    return (bits & 0x7f800000u) != 0x7f800000u;
}

static float debugRawDt, debugUsedDt, debugStartX, debugStartY;
static float debugRockX, debugRockY;
static unsigned debugBadDt;
static unsigned debugFrames;
#endif

// Asteroid-specific haptic intensity and duration. PWM driver lives in pwm.c.
static void vibration_charged_shot(VibrationEvent event, float charge)
{
    charge = fmaxf(0.0f, fminf(1.0f, charge));

    if (event == VIB_LAUNCH)
        vibration_play(event, (uint8_t)roundf(40.0f + 35.0f * charge),
                       (uint32_t)roundf(90.0f + 100.0f * charge));
    else
        vibration_play(event, (uint8_t)roundf(55.0f + 45.0f * charge),
                       (uint32_t)roundf(120.0f + 130.0f * charge));
}

// UTILITIES
static Point transform_point(
    float x, float y,
    float cx, float cy,
    float c, float s)
{
    return (Point) {
        .x = cx + x*c - y*s,
        .y = cy + x*s + y*c
    };
}

static void fill_triangle(
    Point a, Point b, Point c,
    uint16_t color)
{
    // Sort vertices by Y coordinate
    Point temp;

    if (a.y > b.y) {
        temp = a; a = b; b = temp;
    }

    if (a.y > c.y) {
        temp = a; a = c; c = temp;
    }

    if (b.y > c.y) {
        temp = b; b = c; c = temp;
    }

    if (c.y == a.y)
        return;

    for (int y = (int)ceilf(a.y);
         y <= (int)floorf(c.y); y++)
    {
        float x1 = a.x + (c.x - a.x)
                 * (y - a.y) / (c.y - a.y);

        float x2;

        if (y < b.y)
        {
            x2 = a.x + (b.x - a.x)
               * (y - a.y) / (b.y - a.y);
        }
        else if (c.y != b.y)
        {
            x2 = b.x + (c.x - b.x)
               * (y - b.y) / (c.y - b.y);
        }
        else
        {
            x2 = b.x;
        }

        lcd_line(
            (int)roundf(x1), y,
            (int)roundf(x2), y,
            color
        );
    }
}

static void fill_circle(int x, int y, int radius, uint16_t color)
{
    int r2 = radius * radius;

    for (int dy = -radius; dy <= radius; dy++)
    {
        int dx = (int)sqrtf((float)(r2 - dy * dy));

        lcd_line(
            x - dx, y + dy,
            x + dx, y + dy,
            color
        );
    }
}

static float rand_float(float min, float max)
{
    return min + (max - min)
         * ((float)rand() / (float)RAND_MAX);
}

static int rand_int(int min, int max)
{
    return min + rand() % (max - min + 1);
}

static bool check_collision(float x1, float y1, float r1, float x2, float y2, float r2)
{
    float dx = fabsf(x1 - x2);
    float dy = fabsf(y1 - y2);

    // Account for screen wrapping
    /*
    dx = fminf(dx, SCREEN_WIDTH - dx);
    dy = fminf(dy, SCREEN_HEIGHT - dy);
    */

    float r = r1 + r2;

    return dx*dx + dy*dy <= r*r;
}

// ASTEROID
void draw_ship_icon(int cx, int cy, int s, uint16_t color)
{
    // Simple triangular ship
    lcd_line(cx,         cy - 10*s, cx - 8*s, cy + 8*s,  color);
    lcd_line(cx,         cy - 10*s, cx + 8*s, cy + 8*s,  color);
    lcd_line(cx - 8*s,   cy + 8*s,  cx + 8*s, cy + 8*s,  color);

    // Center cockpit / body
    lcd_line(cx,         cy - 1*s, cx - 4*s, cy + 8*s,  color);
    lcd_line(cx,         cy - 1*s, cx + 4*s, cy + 8*s,  color);

    // Side fin
    /*
    lcd_line(cx - 8*s,   cy + 8*s,  cx - 12*s, cy + 12*s, color);
    lcd_line(cx + 8*s,   cy + 8*s,  cx + 12*s, cy + 12*s, color);
    */

    // Thruster flames
    /*
    lcd_line(cx - 3*s,   cy + 8*s,  cx - 5*s,  cy + 14*s, color);
    lcd_line(cx,         cy + 8*s,  cx,        cy + 15*s, color);
    lcd_line(cx + 3*s,   cy + 8*s,  cx + 5*s,  cy + 14*s, color);
    */
}

void asteroid_controls_draw(void)
{
    lcd_clear(MENU_BG);

    lcd_fill_rect(0, 0, 320, 46, MENU_PANEL);
    lcd_draw_text(104, 14, "CONTROLS", MENU_HEADER_TEXT, 2);

    lcd_fill_rect(16, 56, 288, 144, MENU_SELECTED);

    lcd_draw_text(28, 72,  "Joy   : Move/Turn", MENU_TEXT, 1);
    lcd_draw_text(28, 94, "Pot 1 : Alt Fire", MENU_TEXT, 1);
    lcd_draw_text(28, 116, "Pot 2 : Thrust", MENU_TEXT, 1);
    lcd_draw_text(28, 138, "BT4   : Fire", MENU_TEXT, 1);

    lcd_draw_text(28, 172, "BT3   : Back", MENU_TEXT, 1);

    draw_ship_icon(250, 110, 3, MENU_TEXT);

    lcd_fill_rect(0, 216, 320, 24, MENU_PANEL);
    lcd_draw_text(90, 224, "PRESS BT3 TO GO BACK", MENU_TEXT, 1);

    lcd_update();
}

void asteroid_menu_draw(){
    // Draw Menu Screen
    lcd_clear(MENU_BG);

    // Header
    lcd_fill_rect(0, 0, 320, 46, MENU_PANEL);
    lcd_draw_text(104, 14, "ASTEROID", MENU_HEADER_TEXT, 2);

    // Main panel
    lcd_fill_rect(16, 56, 288, 144, MENU_PANEL);

    // Buttons / actions
    lcd_fill_rect(28, 78, 150, 34, MENU_SELECTED);
    lcd_draw_text(38, 88, "[BT1] Play", MENU_SELECTED_TEXT, 1);
    lcd_fill_rect(28, 128, 150, 34, MENU_SELECTED);
    lcd_draw_text(38, 138, "[BT2] Control", MENU_SELECTED_TEXT, 1);

    // Subtitle
    lcd_draw_text(28, 178, "Drift. Dodge. Decimate.", MENU_INACTIVE, 1);

    // Ship icon on the right
    draw_ship_icon(235, 122, 3, MENU_TEXT);

    // Footer
    lcd_fill_rect(0, 216, 320, 24, MENU_PANEL);
    lcd_draw_text(52, 224, "BT3: QUIT", MENU_TEXT, 1);

    lcd_update();
}

void asteroid_menu_update(int button)
{
    if(button == 1) 
    {
        screen = ASTEROID_GAME;
        asteroid_game_init();
    }
    else if (button == 2)
    {
        asteroid_controls_draw();
        screen = ASTEROID_CONTROLS;
    }
    else if (button == 3)
    {
        audio_set_charge(false, 0);
        audio_music_stop();
        vibration_stop();
        screen = SELECTOR;
    }
}

void asteroid_controls_update(int button)
{
    if (screen != ASTEROID_CONTROLS)
        return;

    if (button == 3)
    {
        screen = ASTEROID_MENU;
        asteroid_menu_draw();
    }
}

void asteroid_init()
{
    vibration_init();
    vibration_stop();
    audio_set_charge(false, 0);
    audio_music_start_asteroid_menu();
    screen = ASTEROID_MENU;
    //printf("You are playing Asteroid\n");

    asteroid_menu_draw();
    
}

static void draw_ship(float cx, float cy,float theta, float thrust,uint16_t color)
{
    // Calculate rotation once
    float c = cosf(theta);
    float s = sinf(theta);

    // Ship vertices
    Point nose = transform_point(
         0, -10, cx, cy, c, s);

    Point left = transform_point(
        -8, 8, cx, cy, c, s);

    Point right = transform_point(
         8, 8, cx, cy, c, s);

    // Cockpit vertices
    Point cockpit = transform_point(
         0, -1, cx, cy, c, s);

    Point cockpitL = transform_point(
        -4, 8, cx, cy, c, s);

    Point cockpitR = transform_point(
         4, 8, cx, cy, c, s);

    // Clamp thrust to 0.0 - 1.0
    thrust = fmaxf(0.0f, fminf(1.0f, thrust));

    // Draw thruster flame first
    if (thrust > 0.0f)
    {
        float flameLength = 22.0f * thrust;
        float flameWidth = 2.0f + 2.5f * thrust;

        Point flameL = transform_point(
            -flameWidth, 8, cx, cy, c, s);

        Point flameR = transform_point(
             flameWidth, 8, cx, cy, c, s);

        Point flameTip = transform_point(
             0, 8 + flameLength, cx, cy, c, s);

        fill_triangle(
            flameL, flameR, flameTip,
            FLAME_COLOR
        );
    }

    // Ship outline
    lcd_line(nose.x, nose.y, left.x, left.y, color);
    lcd_line(nose.x, nose.y, right.x, right.y, color);
    lcd_line(left.x, left.y, right.x, right.y, color);

    // Cockpit
    lcd_line(cockpit.x, cockpit.y,
             cockpitL.x, cockpitL.y, color);

    lcd_line(cockpit.x, cockpit.y,
             cockpitR.x, cockpitR.y, color);
}

static void draw_asteroid(const Asteroid *a)
{
    Point points[ASTEROID_VERTICES];

    float c = cosf(a->theta);
    float s = sinf(a->theta);

    for (int i = 0; i < ASTEROID_VERTICES; i++)
    {
        float angle =
            2.0f * PI * i / ASTEROID_VERTICES;

        float x = a->vertices[i] * cosf(angle);
        float y = a->vertices[i] * sinf(angle);

        points[i] = transform_point(
            x, y,
            a->x, a->y,
            c, s
        );
    }

    // Connect all vertices
    for (int i = 0; i < ASTEROID_VERTICES; i++)
    {
        int next = (i + 1) % ASTEROID_VERTICES;

        lcd_line(
            points[i].x,
            points[i].y,
            points[next].x,
            points[next].y,
            ASTEROID_COLOR
        );
    }
}

static void draw_asteroids(void)
{
    for (int i = 0; i < MAX_ASTEROIDS; i++)
    {
        if (asteroids[i].active)
            draw_asteroid(&asteroids[i]);
    }
}

static void spawn_asteroid(float x, float y, float radius)
{
    for (int i = 0; i < MAX_ASTEROIDS; i++)
    {
        if (asteroids[i].active)
            continue;

        float angle = rand_float(0.0f, 2.0f * PI);

        float speed;
        int health;

        if (radius >= ASTEROID_LARGE_RADIUS)
        {
            speed = rand_float(20.0f, 40.0f);
            health = 6;
        }
        else if (radius >= ASTEROID_MEDIUM_RADIUS)
        {
            speed = rand_float(40.0f, 65.0f);
            health = 3;
        }
        else
        {
            speed = rand_float(65.0f, 100.0f);
            health = 1;
        }

        // Wave Number to Asteroid Speed
        float speedMultiplier =
            1.0f + WAVE_SPEED_GROWTH * (wave - 1);

        speed *= speedMultiplier * ASTEROID_SPEED_SCALE;

        Asteroid *a = &asteroids[i];

        *a = (Asteroid) {
            .x = x,
            .y = y,

            .vx = sinf(angle) * speed,
            .vy = -cosf(angle) * speed,

            .theta = rand_float(0.0f, 2.0f * PI),
            .omega = rand_float(-1.5f, 1.5f),

            .radius = radius,
            .health = health,
            .active = true
        };

        // Generate irregular shape
        for (int j = 0; j < ASTEROID_VERTICES; j++)
        {
            a->vertices[j] =
                radius * rand_float(0.7f, 1.0f);
        }

        return;
    }
}

static int count_asteroids(void)
{
    int count = 0;

    for (int i = 0; i < MAX_ASTEROIDS; i++)
    {
        if (asteroids[i].active)
            count++;
    }

    return count;
}

static void spawn_wave(int count)
{
    for (int i = 0; i < count; i++)
    {
        float x, y;

        switch (rand_int(0, 3))
        {
            case 0: // Left
                x = 0;
                y = rand_float(0, LCD_HEIGHT);
                break;

            case 1: // Right
                x = LCD_WIDTH - 1;
                y = rand_float(0, LCD_HEIGHT);
                break;

            case 2: // Top
                x = rand_float(0, LCD_WIDTH);
                y = 0;
                break;

            default: // Bottom
                x = rand_float(0, LCD_WIDTH);
                y = LCD_HEIGHT - 1;
                break;
        }

        spawn_asteroid(x, y, 24.0f);
    }
}

static void start_wave(void)
{
    int count = WAVE_START_COUNT + wave - 1;

    if (count > WAVE_MAX_COUNT)
        count = WAVE_MAX_COUNT;

    waveComplete = false;
    waveTimer = 0.0f;

    spawn_wave(count);
}

static void update_wave(float dt)
{
    if (!waveComplete)
    {
        if (count_asteroids() == 0)
        {
            waveComplete = true;
            waveTimer = WAVE_DELAY;
        }
    }
    else
    {
        waveTimer -= dt;

        if (waveTimer <= 0.0f)
        {
            // Health Regen
            if (wave % 3 == 0 && player.health < PLAYER_MAX_HP) player.health++;

            wave++;
            start_wave();
        }

        player.score += wave * 100;
    }
}

static void fire_bullet(float charge)
{
    charge = fmaxf(0.0f, fminf(1.0f, charge));

    float dx = sinf(player.theta);
    float dy = -cosf(player.theta);

    float speed    = NORMAL_BULLET_SPEED - 100.0f * charge;
    float radius   = NORMAL_BULLET_RADIUS + 8.0f * charge;
    float lifetime = NORMAL_BULLET_LIFETIME + 1.3f * charge;

    int burst_count = charge > 0.0f
        ? MIN_BURST_BULLETS + (int)roundf(
            (MAX_BURST_BULLETS - MIN_BURST_BULLETS) * charge)
        : 0;

    int damage = (int)roundf(
        1.0f + 11.0f * charge * charge
    );

    for (int i = 0; i < MAX_BULLETS; i++)
    {
        if (bullets[i].active)
            continue;

        bullets[i] = (Bullet) {
            .x = player.x + dx * (10.0f + radius),
            .y = player.y + dy * (10.0f + radius),

            .vx = player.vx + dx * speed,
            .vy = player.vy + dy * speed,

            .radius = radius,
            .lifetime = lifetime,
            .damage = damage,
            .burst_count = burst_count,
            .active = true
        };

        // Apply recoil
        float recoil = BULLET_RECOIL * charge * charge;

        player.vx -= dx * recoil;
        player.vy -= dy * recoil;

        // Only play a shot if a bullet slot was actually allocated.
        audio_play_shot((uint8_t)roundf(charge * 255.0f));
        if (charge > 0.0f)
            vibration_charged_shot(VIB_LAUNCH, charge);
        return;
    }
}

void update_charge(AnalogInput analog, float dt)
{
    if (analog.activated & (1u << POT1_CHANNEL))
    {
        charging = true;
        chargeTime = 0.0f;
    }

    if (charging)
    {
        float pressure =
            -analog.delta[POT1_CHANNEL] / 4095.0f;

        chargeTime += dt * pressure;

        chargeTime = fmaxf(0.0f, fminf(MAX_CHARGE_TIME, chargeTime));

        // Update the sustained hum without restarting its oscillator.
        audio_set_charge(true, (uint8_t)roundf(
            255.0f * chargeTime / MAX_CHARGE_TIME));
    }
    
    if (analog.released & (1u << POT1_CHANNEL))
    {
        if (charging)
        {
            fire_bullet(
                chargeTime / MAX_CHARGE_TIME
            );
        }
        charging = false;
        chargeTime = 0.0f;
        audio_set_charge(false, 0);
    }
}

static void wrap_position(float *x, float *y)
{
    if (*x >= LCD_WIDTH + WRAPPING_PADDING)
        *x -= LCD_WIDTH + 2 * WRAPPING_PADDING;
    else if (*x < -WRAPPING_PADDING)
        *x += LCD_WIDTH + 2 * WRAPPING_PADDING;

    if (*y >= LCD_HEIGHT + WRAPPING_PADDING)
        *y -= LCD_HEIGHT + 2 * WRAPPING_PADDING;
    else if (*y < -WRAPPING_PADDING)
        *y += LCD_HEIGHT + 2 * WRAPPING_PADDING;
}

static void destroy_asteroid(int index)
{
    // Save the original asteroid
    Asteroid a = asteroids[index];

    // Larger rocks give a stronger kick. All three sizes trigger feedback.
    if (a.radius >= ASTEROID_LARGE_RADIUS)
        vibration_play(VIB_ASTEROID, 75, 150);
    else if (a.radius >= ASTEROID_MEDIUM_RADIUS)
        vibration_play(VIB_ASTEROID, 60, 120);
    else
        vibration_play(VIB_ASTEROID, 45, 90);

    // Free its array slot
    asteroids[index].active = false;

    float childRadius;

    if (a.radius >= ASTEROID_LARGE_RADIUS)
    {
        player.score += 20;
        childRadius = ASTEROID_MEDIUM_RADIUS;
    }
    else if (a.radius >= ASTEROID_MEDIUM_RADIUS)
    {
        player.score += 50;
        childRadius = ASTEROID_SMALL_RADIUS;
    }
    else
    {
        player.score += 100;
        return;
    }

    // Random splitting direction
    float angle = rand_float(0.0f, 2.0f * PI);

    float dx = cosf(angle);
    float dy = sinf(angle);

    // Spawn two fragments
    spawn_asteroid(
        a.x + dx * childRadius,
        a.y + dy * childRadius,
        childRadius
    );

    spawn_asteroid(
        a.x - dx * childRadius,
        a.y - dy * childRadius,
        childRadius
    );
}

// Spawn normal bullets in a radial burst without applying player recoil.
static void burst_bullet(float x, float y, float radius, int count)
{
    if (count <= 0)
        return;

    // Recover the exact original charge from the projectile radius,
    // rather than from the rounded fragment count.
    vibration_charged_shot(VIB_EXPLOSION,
                           (radius - NORMAL_BULLET_RADIUS) / 8.0f);

    float angle_offset = rand_float(0.0f, 2.0f * PI);
    float angle_step = 2.0f * PI / count;
    float spawn_radius = radius + NORMAL_BULLET_RADIUS;
    int spawned = 0;

    // Reuse inactive slots, never overwrite live bullets.
    for (int i = 0; i < MAX_BULLETS && spawned < count; i++)
    {
        if (bullets[i].active)
            continue;

        float angle = angle_offset + spawned * angle_step;
        float dx = cosf(angle);
        float dy = sinf(angle);

        bullets[i] = (Bullet) {
            .x = x + dx * spawn_radius,
            .y = y + dy * spawn_radius,
            .vx = dx * NORMAL_BULLET_SPEED,
            .vy = dy * NORMAL_BULLET_SPEED,
            .radius = NORMAL_BULLET_RADIUS,
            .lifetime = NORMAL_BULLET_LIFETIME,
            .damage = 1,
            .burst_count = 0,
            .active = true
        };

        spawned++;
    }
}

static void check_bullet_collisions(void)
{
    // New fragments must not be collision-tested until the next frame,
    // regardless of which bullet array slots they occupy.
    bool active_at_start[MAX_BULLETS];
    for (int i = 0; i < MAX_BULLETS; i++)
        active_at_start[i] = bullets[i].active;

    for (int i = 0; i < MAX_BULLETS; i++)
    {
        Bullet *b = &bullets[i];

        if (!active_at_start[i] || !b->active)
            continue;

        for (int j = 0; j < MAX_ASTEROIDS; j++)
        {
            Asteroid *a = &asteroids[j];

            if (!a->active)
                continue;

            if (check_collision(
                b->x, b->y, b->radius,
                a->x, a->y, a->radius))
            {
                // Save the impact data before releasing the bullet slot.
                Bullet impact = *b;
                a->health -= impact.damage;
                b->active = false;

                // One explosion sound for a destroyed rock or charged impact.
                // Read the radius before destroy_asteroid reuses its slot.
                if (a->health <= 0 || impact.burst_count > 0)
                {
                    float size = fmaxf(a->radius / ASTEROID_LARGE_RADIUS,
                                      impact.burst_count / (float)MAX_BURST_BULLETS);
                    audio_play_explosion((uint8_t)roundf(
                        255.0f * fminf(1.0f, size)));
                }
                if (a->health <= 0)
                    destroy_asteroid(j);

                // A charged shot bursts even if the asteroid survives.
                burst_bullet(impact.x, impact.y,
                             impact.radius, impact.burst_count);

                break;
            }
        }
    }
}

static void check_player_collisions(void)
{
    if (player.invulnTime > 0.0f)
        return;

    for (int i = 0; i < MAX_ASTEROIDS; i++)
    {
        Asteroid *a = &asteroids[i];

        if (!a->active)
            continue;

        if (check_collision(
            player.x, player.y, PLAYER_RADIUS,
            a->x, a->y, a->radius))
        {
            player.health--;
            vibration_play(VIB_DAMAGE, 100, 350);
            if (player.health > 0)
                audio_play_hit();
            player.invulnTime = PLAYER_INVULN_TIME;

            // Apply knockback
            float dx = player.x - a->x;
            float dy = player.y - a->y;

            // Account for screen wrapping
            if (dx > LCD_WIDTH / 2.0f)
                dx -= LCD_WIDTH;
            else if (dx < -LCD_WIDTH / 2.0f)
                dx += LCD_WIDTH;

            if (dy > LCD_HEIGHT / 2.0f)
                dy -= LCD_HEIGHT;
            else if (dy < -LCD_HEIGHT / 2.0f)
                dy += LCD_HEIGHT;

            float dist = sqrtf(dx*dx + dy*dy);

            if (dist > 0.001f)
            {
                player.vx += dx / dist * PLAYER_KNOCKBACK;
                player.vy += dy / dist * PLAYER_KNOCKBACK;
            }

            break;
        }
    }
}

static void asteroid_game_over(void)
{
    audio_set_charge(false, 0);
    audio_music_stop();
    audio_play_death();
    charging = false;
    chargeTime = 0.0f;
    screen = ASTEROID_GAME_OVER;

    char buffer[32];

    lcd_clear(MENU_BG);

    lcd_draw_text(
        70, 40, "GAME OVER", MENU_TEXT, 2
    );

    snprintf(buffer, sizeof(buffer),
             "Final Score: %d", player.score);

    lcd_draw_text(
        40, 95, buffer, MENU_TEXT, 1
    );

    lcd_draw_text(
        30, 150, "[BT1] Retry", MENU_TEXT, 1
    );

    lcd_draw_text(
        30, 180, "[BT2] Menu", MENU_TEXT, 1
    );

    lcd_update();
}

void asteroid_game_over_update(int button)
{
    if (button == 1)
    {
        asteroid_game_init();
        screen = ASTEROID_GAME;
    }
    else if (button == 2)
    {
        asteroid_init();
    }
}

void asteroid_game_init()
{
    vibration_init();
    vibration_stop();
    //printf("Starting Asteroid Game\n");
    player = (Player) {
        .x = 160.0f,
        .y = 120.0f,
        .vx = 0.0f,
        .vy = 0.0f,
        .theta = 0.0f,

        .chargeTime = 0.0f,
        .fireCooldown = 0.0f,
        .charging = false,

        .health = 3,
        .score = 0
    };
    player.health = PLAYER_MAX_HP;
    player.invulnTime = 0.0f;

    // Initial Asteroid Wave
    srand(time(0));
    memset(asteroids, 0, sizeof(asteroids));
    memset(bullets, 0, sizeof(bullets));
    chargeTime = 0.0f;
    charging = false;

    wave = 1;
    firstGameFrame = true;
    start_wave();
#if ASTEROID_DEBUG
    debugStartX = player.x;
    debugStartY = player.y;
    debugRockX = asteroids[0].x;
    debugRockY = asteroids[0].y;
    debugBadDt = debugFrames = 0;
#endif
    audio_set_charge(false, 0);
    audio_music_start_asteroid();
}

static void draw_hud(void)
{
    char buffer[32];

    snprintf(buffer, sizeof(buffer),
             "%06d PTS", player.score);

    lcd_draw_text(8, 4, buffer, 0xFFFF, 1);

    for (int i = 0; i < player.health; i++)
    {
        draw_ship(
            16 + i * 22,
            32,
            0.0f,
            0.0f,
            SHIP_COLOR
        );
    }

    snprintf(buffer, sizeof(buffer), "WAVE %02d", wave);
    lcd_draw_text(230, 4, buffer, 0xFFFF, 1);
}

static void draw_wave_overlay(void)
{
    if (!waveComplete)
        return;

    char buffer[32];

    lcd_draw_text(
        30, 80,
        "WAVE CLEARED!",
        0xFFFF, 2
    );

    snprintf(
        buffer, sizeof(buffer),
        "Next wave in %d",
        (int)ceilf(waveTimer)
    );

    lcd_draw_text(
        90, 125,
        buffer, 0xFFFF, 1
    );
}

void asteroid_game_update(int button, AnalogInput analog, float dt)
{
    if (button == 3)
    {
        asteroid_init();
        return; // No more collisions or motor effects after leaving the game.
    }

    // Draw freshly initialized objects BEFORE any input or physics.
    // If they're already at the corner, timestep cannot be the cause.
    if (firstGameFrame)
    {
        firstGameFrame = false;
        lcd_clear(GAME_BG);
        draw_asteroids();
        draw_hud();
        draw_ship(player.x, player.y, player.theta, 0.0f, SHIP_COLOR);
        lcd_update();
        lastAsteroidTickUs = time_us_64();
        return;
    }

#if ASTEROID_SINGLE_STEP
    if (button != 2 && button != 4)
        return;
#else
    // Wait on the hardware clock even if main calls us at full speed.
    // Never run catch-up steps after a slow LCD transfer.
    uint64_t elapsed = time_us_64() - lastAsteroidTickUs;
    while (elapsed < ASTEROID_TICK_US)
    {
        sleep_us(ASTEROID_TICK_US - elapsed);
        elapsed = time_us_64() - lastAsteroidTickUs;
    }
    lastAsteroidTickUs = time_us_64();
#endif

#if ASTEROID_DEBUG
    debugRawDt = dt;
    debugFrames++;
    if (!asteroid_finite(dt) || dt < 0.0f || dt > 0.05f)
        debugBadDt++;
#endif
    dt = ASTEROID_FIXED_DT;
#if ASTEROID_DEBUG
    debugUsedDt = dt;
#endif

    float thrust = analog.delta[POT2_CHANNEL] / 4095.0f;

    if(analog.delta[2]*analog.delta[2] + analog.delta[3]*analog.delta[3] > JOY_DIR_TH)
    {
        player.theta = atan2f(analog.delta[2], -analog.delta[3]);
        thrust += JOY_THRUST / 100.0;
    }

    // Physics Update
    float dx = sinf(player.theta);
    float dy = -cosf(player.theta);

    player.vx += dx * thrust * THRUST_ACCEL * dt;
    player.vy += dy * thrust * THRUST_ACCEL * dt;

    player.vx -= player.vx * DRAG_COEFF * dt;
    player.vy -= player.vy * DRAG_COEFF * dt;

    player.x += player.vx * dt;
    player.y += player.vy * dt;
    wrap_position(&player.x, &player.y); // Wrap Postion

    // Update weapon charging
    update_charge(analog, dt);

    // Weapons
    if (button == 4)
    {
        fire_bullet(0.0f);
    }

    // Update all asteroids
    for (int i = 0; i < MAX_ASTEROIDS; i++)
    {
        Asteroid *a = &asteroids[i];

        if (!a->active)
            continue;

        a->x += a->vx * dt;
        a->y += a->vy * dt;

        a->theta += a->omega * dt;

        if (a->theta >= 2.0f * PI)
            a->theta -= 2.0f * PI;
        else if (a->theta < 0.0f)
            a->theta += 2.0f * PI;

        wrap_position(&a->x, &a->y);
    }

    // Check Asteroid-Bullet
    check_bullet_collisions();

    // Damage Check
    if (player.invulnTime > 0.0f)
    {
        player.invulnTime = fmaxf(
            0.0f,
            player.invulnTime - dt
        );
    }
    check_player_collisions();
    if (player.health <= 0)
    {
        asteroid_game_over();
        return;
    }

    // Wave Progression
    update_wave(dt);

    // Redraw Scene
    lcd_clear(GAME_BG);
    draw_asteroids();
    draw_hud();

    // Render charging bullet
    if(chargeTime > 0){
        float radius = 2.0f + 8.0f * (chargeTime / MAX_CHARGE_TIME);

        fill_circle(
            (int) player.x + dx * (10.0f + radius),
            (int) player.y + dy * (10.0f + radius),
            (int) radius,
            0x07FF
        );
    }
    
    // Update and render all bullets
    for (int i = 0; i < MAX_BULLETS; i++)
    {
        Bullet *b = &bullets[i];

        if (!b->active)
            continue;

        b->lifetime -= dt;

        if (b->lifetime <= 0.0f)
        {
            b->active = false;
            continue;
        }

        b->x += b->vx * dt;
        b->y += b->vy * dt;

        //wrap_position(&b->x, &b->y);

        if (!b->active)
            continue;

        fill_circle(
            (int)b->x,
            (int)b->y,
            (int)b->radius,
            0x07FF
        );
    }

    bool shipVisible =
    player.invulnTime <= 0.0f ||
    ((int)(player.invulnTime * 10.0f) % 2 == 0);

    if (shipVisible)
    {
        draw_ship(
            player.x,
            player.y,
            player.theta,
            thrust,
            SHIP_COLOR
        );
    }

    // Wave Intermission
    draw_wave_overlay();

#if ASTEROID_DEBUG
    // Show integer coordinates to avoid relying on printf float support.
    char debugText[48];
    int px = asteroid_finite(player.x) && fabsf(player.x) < 10000.0f ? (int)player.x : -9999;
    int py = asteroid_finite(player.y) && fabsf(player.y) < 10000.0f ? (int)player.y : -9999;
    int ax = asteroid_finite(asteroids[0].x) && fabsf(asteroids[0].x) < 10000.0f ? (int)asteroids[0].x : -9999;
    int ay = asteroid_finite(asteroids[0].y) && fabsf(asteroids[0].y) < 10000.0f ? (int)asteroids[0].y : -9999;
    int rawMs = asteroid_finite(debugRawDt) && fabsf(debugRawDt) < 1000.0f ? (int)(debugRawDt * 1000.0f) : -9999;
    lcd_fill_rect(0, 170, LCD_WIDTH, 70, 0x0000);
    snprintf(debugText, sizeof debugText, "INIT P:%d,%d R:%d,%d",
             (int)debugStartX, (int)debugStartY, (int)debugRockX, (int)debugRockY);
    lcd_draw_text(2, 172, debugText, 0xFFFF, 1);
    snprintf(debugText, sizeof debugText, "NOW  P:%d,%d R:%d,%d", px, py, ax, ay);
    lcd_draw_text(2, 188, debugText, 0xFFFF, 1);
    snprintf(debugText, sizeof debugText, "DT:%d/%d ms BAD:%u", rawMs, (int)(debugUsedDt*1000.0f), debugBadDt);
    lcd_draw_text(2, 204, debugText, 0xFFFF, 1);
    snprintf(debugText, sizeof debugText, "FRAME:%u", debugFrames);
    lcd_draw_text(2, 220, debugText, 0xFFFF, 1);
    // Green mark at the fixed center; red mark at the actual ship position.
    lcd_fill_rect(158, 118, 5, 5, 0x07E0);
    if (px >= 0 && px < LCD_WIDTH - 2 && py >= 0 && py < LCD_HEIGHT - 2)
        lcd_fill_rect(px, py, 3, 3, 0xF800);
#endif

    lcd_update();
}