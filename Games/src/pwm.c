/* RP2350 game audio and vibration: 25 kHz wavetable mixer on SDK core 1.
 * The hardware PWM carrier runs independently of the sample timer.
 * Asteroid: user-composed High and Long Story Building (Hyperdrive remix).
 * Foosball: Kickoff Club.
 * Delivery Dash: Thaid (driving remix).
 */
#include "pwm.h"
#include "Chess.h"

#ifdef PWM_AUDIO_DISABLED
/* Desktop simulator: build this same source with -DPWM_AUDIO_DISABLED. */
void vibration_init(void) {}
void vibration_play(VibrationEvent event, uint8_t duty, uint32_t ms)
{
    (void)event;
    (void)duty;
    (void)ms;
}
void vibration_stop(void) {}
void vibration_set_idle(uint8_t duty) { (void)duty; }
void vibration_set_preferences(bool idle_enabled,bool effects_enabled) { (void)idle_enabled;(void)effects_enabled; }
void audio_init(void) {}
void audio_core1_init(void) {}
void audio_play_shot(uint8_t charge) { (void)charge; }
void audio_play_explosion(uint8_t size) { (void)size; }
void audio_play_hit(void) {}
void audio_play_death(void) {}
void audio_set_charge(bool active, uint8_t amount) { (void)active; (void)amount; }
void audio_delivery_set_drive(bool active, uint8_t rpm, uint8_t load, uint8_t brake)
{ (void)active; (void)rpm; (void)load; (void)brake; }

void audio_delivery_honk(void) {}
void audio_music_start_asteroid(void) {}
void audio_music_start_selector(void) {}
void audio_music_start_asteroid_menu(void) {}
void audio_music_stop(void) {}
void audio_music_set_enabled(bool enabled) { (void)enabled; }
void audio_music_start_foosball(void) {}
void audio_music_start_delivery(void) {}
void audio_foosball_kick(uint8_t strength) { (void)strength; }
void audio_chess_slam(uint8_t strength) { (void)strength; }
void audio_foosball_bounce(uint8_t strength) { (void)strength; }
void audio_foosball_cue(AudioFoosballCue cue) { (void)cue; }
void audio_countdown_beep(bool start) { (void)start; }
void audio_countdown_stop(void) {}
#else

#include <stdatomic.h>
#include <stddef.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/time.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "hardware/clocks.h"
#include "pico/critical_section.h"

#ifndef AUDIO_PIN
#define AUDIO_PIN 25u
#endif
/* Motor PWM is independent of the speaker's audio sample IRQ.
 * A lightweight timer on the default SDK alarm pool expires pulses even
 * when the current game is no longer being updated. */
#define VIBRATION_PWM_COUNTS 1000u
#ifndef VIBRATION_PIN_2
// GPIO22 (PWM3 A) and GPIO23 (PWM3 B) share the same counter.
// Use the adjacent paired pin by default if VIBRATION_PIN is overridden.
#define VIBRATION_PIN_2 (VIBRATION_PIN ^ 1u)
#endif

typedef struct {
    uint64_t end_us;
    uint8_t duty;
} VibrationPulse;

static VibrationPulse vibration_pulses[VIB_EVENT_COUNT];
static critical_section_t vibration_lock;
static repeating_timer_t vibration_timer;
static bool vibration_ready = false;
static uint8_t vibration_output = 0;
static uint vibration_slice;
static uint8_t vibration_idle = 0;
static bool vibration_idle_enabled = true;
static bool vibration_effects_enabled = true;
static bool vibration_was_pulsing = false;
static uint64_t vibration_coast_until = 0;
static uint64_t vibration_start_until = 0;

// Called with the lock held. Independent pulse deadlines allow a stronger
// short pulse to finish without prematurely silencing a weaker, longer one.
static void vibration_refresh(uint64_t now)
{
    uint8_t duty = 0;
    for (int i = 0; i < VIB_EVENT_COUNT; i++)
    {
        VibrationPulse *pulse = &vibration_pulses[i];
        if (now >= pulse->end_us)
            pulse->duty = 0;
        if (pulse->duty > duty)
            duty = pulse->duty;
    }

    // Coast without drive once ALL overlapping event pulses expire.
    // A new event always interrupts the coast immediately.
    if (duty)
    {
        vibration_was_pulsing = true;
        vibration_coast_until = 0;
        vibration_start_until = 0;
    }
    else
    {
        if (vibration_was_pulsing)
        {
            vibration_was_pulsing = false;
            vibration_coast_until = now + (uint64_t)VIBRATION_COAST_MS * 1000u;
        }
        if (vibration_idle)
        {
            if (now < vibration_start_until)
                duty = VIBRATION_START_DUTY;
            else if (now >= vibration_coast_until)
                duty = vibration_idle;
        }
    }

    if (duty != vibration_output)
    {
        uint16_t level = (uint16_t)(VIBRATION_PWM_COUNTS * duty / 100u);

        // Both channels latch at the same PWM wrap: identical duty and phase.
        pwm_set_both_levels(vibration_slice, level, level);
        vibration_output = duty;
    }
}

static bool vibration_timer_callback(repeating_timer_t *timer)
{
    (void)timer;
    critical_section_enter_blocking(&vibration_lock);
    vibration_refresh(time_us_64());
    critical_section_exit(&vibration_lock);
    return true;
}

void vibration_init(void)
{
    if (vibration_ready)
        return;

    uint slice = pwm_gpio_to_slice_num(VIBRATION_PIN);

    // Both channels of a slice share its clock divider and period.
    // Never reconfigure the speaker's PWM slice.
    if (slice == pwm_gpio_to_slice_num(AUDIO_PIN) ||
        slice != pwm_gpio_to_slice_num(VIBRATION_PIN_2) ||
        pwm_gpio_to_channel(VIBRATION_PIN) == pwm_gpio_to_channel(VIBRATION_PIN_2))
        return; // Both vibration GPIOs must use opposite channels of one slice.

    vibration_slice = slice;

    // Start with a low output before switching the GPIO to PWM.
    gpio_init(VIBRATION_PIN);
    gpio_put(VIBRATION_PIN, false);
    gpio_set_dir(VIBRATION_PIN, GPIO_OUT);
    gpio_init(VIBRATION_PIN_2);
    gpio_put(VIBRATION_PIN_2, false);
    gpio_set_dir(VIBRATION_PIN_2, GPIO_OUT);

    // RP2350 PWM divider range: 1.0 to 255 + 15/16.
    if (VIBRATION_HZ == 0u)
        return;
    float divider = (float)clock_get_hz(clk_sys) /
                    ((float)VIBRATION_HZ * VIBRATION_PWM_COUNTS);
    if (divider < 1.0f || divider > 255.9375f)
        return;

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_wrap(&cfg, VIBRATION_PWM_COUNTS - 1u);
    pwm_config_set_clkdiv(&cfg, divider);
    pwm_init(slice, &cfg, false);
    pwm_set_both_levels(slice, 0, 0);
    gpio_set_function(VIBRATION_PIN, GPIO_FUNC_PWM);
    gpio_set_function(VIBRATION_PIN_2, GPIO_FUNC_PWM);
    pwm_set_enabled(slice, true);

    critical_section_init(&vibration_lock);
    // Use the SDK default alarm pool, not a new hardware alarm.
    // If no timer slot is available, leave the motor safely off.
    vibration_ready = add_repeating_timer_ms(5, vibration_timer_callback,
                                             NULL, &vibration_timer);
    if (!vibration_ready)
        critical_section_deinit(&vibration_lock);
}

void vibration_play(VibrationEvent event, uint8_t duty, uint32_t ms)
{
    if (!vibration_ready || (unsigned)event >= VIB_EVENT_COUNT || !duty || !ms)
        return;

    if (duty > 100u) duty = 100u;
    critical_section_enter_blocking(&vibration_lock);
    uint64_t now = time_us_64();
    if (!vibration_effects_enabled) { critical_section_exit(&vibration_lock); return; }
    VibrationPulse *pulse = &vibration_pulses[event];
    if (now >= pulse->end_us || duty >= pulse->duty)
    {
        pulse->duty = duty;
        pulse->end_us = now + (uint64_t)ms * 1000u;
    }
    vibration_refresh(now);
    critical_section_exit(&vibration_lock);
}

void vibration_set_idle(uint8_t duty)
{
    if (!vibration_ready)
        return;
    if (duty > 100u) duty = 100u;
    critical_section_enter_blocking(&vibration_lock);
    uint64_t now = time_us_64();
    if (!vibration_idle_enabled) duty = 0;
    if (duty != vibration_idle)
    {
        // Only kick when entering idle from a genuinely undriven state.
        if (duty && !vibration_idle && !vibration_output)
        {
            vibration_start_until = now + (uint64_t)VIBRATION_START_MS * 1000u;
            vibration_coast_until = 0;
        }
        if (!duty)
        {
            vibration_start_until = 0;
            vibration_coast_until = 0;
        }
        vibration_idle = duty;
    }
    vibration_refresh(now);
    critical_section_exit(&vibration_lock);
}

/* Global preferences survive game transitions, but not a reboot.
 * Called from the game selector, where no game requests an idle baseline. */
void vibration_set_preferences(bool idle_enabled,bool effects_enabled)
{
    if (!vibration_ready) {
        vibration_idle_enabled=idle_enabled;
        vibration_effects_enabled=effects_enabled;
        return;
    }
    critical_section_enter_blocking(&vibration_lock);
    vibration_idle_enabled=idle_enabled;
    vibration_effects_enabled=effects_enabled;
    if (!idle_enabled) {
        vibration_idle=0;
        vibration_start_until=0;
        vibration_coast_until=0;
    }
    if (!effects_enabled) memset(vibration_pulses,0,sizeof vibration_pulses);
    vibration_refresh(time_us_64());
    critical_section_exit(&vibration_lock);
}

void vibration_stop(void)
{
    if (!vibration_ready)
        return;

    critical_section_enter_blocking(&vibration_lock);
    memset(vibration_pulses, 0, sizeof(vibration_pulses));
    vibration_idle = 0;
    vibration_was_pulsing = false;
    vibration_coast_until = vibration_start_until = 0;
    vibration_refresh(time_us_64());
    critical_section_exit(&vibration_lock);
}
#define SAMPLE_RATE 25000u
#define SAMPLE_US 40
#define PWM_TOP 511u
#define PWM_CENTER 256
#define CONTROL_DIV 25u   /* 1 ms envelope and sequencer updates */
#ifndef MASTER_VOLUME
#define MASTER_VOLUME 200  /* percent; override with -DMASTER_VOLUME=200 */
#endif
/* Independent mix buses, relative to the original per-voice gains.
 * MASTER_VOLUME still controls the overall speaker output. */
#ifndef MUSIC_VOLUME
#define MUSIC_VOLUME 45
#endif
#ifndef SFX_VOLUME
#define SFX_VOLUME 135
#endif
#ifndef HORN_VOLUME
#define HORN_VOLUME 200
#endif
#ifndef HORN_MUSIC_VOLUME
#define HORN_MUSIC_VOLUME 20
#endif
#define PHASE_PER_HZ 171799u /* round(2^32 / 25000), < 2 ppm error */

/* Stored in flash; copied to SRAM before the first audio IRQ. */
static const int8_t sine_rom[256] = {
    0, 3, 6, 9, 12, 16, 19, 22, 25, 28, 31, 34, 37, 40, 43, 46,
    49, 51, 54, 57, 60, 63, 65, 68, 71, 73, 76, 78, 81, 83, 85, 88,
    90, 92, 94, 96, 98, 100, 102, 104, 106, 107, 109, 111, 112, 113, 115, 116,
    117, 118, 120, 121, 122, 122, 123, 124, 125, 125, 126, 126, 126, 127, 127, 127,
    127, 127, 127, 127, 126, 126, 126, 125, 125, 124, 123, 122, 122, 121, 120, 118,
    117, 116, 115, 113, 112, 111, 109, 107, 106, 104, 102, 100, 98, 96, 94, 92,
    90, 88, 85, 83, 81, 78, 76, 73, 71, 68, 65, 63, 60, 57, 54, 51,
    49, 46, 43, 40, 37, 34, 31, 28, 25, 22, 19, 16, 12, 9, 6, 3,
    0, -3, -6, -9, -12, -16, -19, -22, -25, -28, -31, -34, -37, -40, -43, -46,
    -49, -51, -54, -57, -60, -63, -65, -68, -71, -73, -76, -78, -81, -83, -85, -88,
    -90, -92, -94, -96, -98, -100, -102, -104, -106, -107, -109, -111, -112, -113, -115, -116,
    -117, -118, -120, -121, -122, -122, -123, -124, -125, -125, -126, -126, -126, -127, -127, -127,
    -127, -127, -127, -127, -126, -126, -126, -125, -125, -124, -123, -122, -122, -121, -120, -118,
    -117, -116, -115, -113, -112, -111, -109, -107, -106, -104, -102, -100, -98, -96, -94, -92,
    -90, -88, -85, -83, -81, -78, -76, -73, -71, -68, -65, -63, -60, -57, -54, -51,
    -49, -46, -43, -40, -37, -34, -31, -28, -25, -22, -19, -16, -12, -9, -6, -3,
};
static const int8_t triangle_rom[256] = {
    0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30,
    32, 34, 36, 38, 40, 42, 44, 46, 48, 50, 52, 54, 56, 58, 60, 62,
    63, 65, 67, 69, 71, 73, 75, 77, 79, 81, 83, 85, 87, 89, 91, 93,
    95, 97, 99, 101, 103, 105, 107, 109, 111, 113, 115, 117, 119, 121, 123, 125,
    127, 125, 123, 121, 119, 117, 115, 113, 111, 109, 107, 105, 103, 101, 99, 97,
    95, 93, 91, 89, 87, 85, 83, 81, 79, 77, 75, 73, 71, 69, 67, 65,
    64, 62, 60, 58, 56, 54, 52, 50, 48, 46, 44, 42, 40, 38, 36, 34,
    32, 30, 28, 26, 24, 22, 20, 18, 16, 14, 12, 10, 8, 6, 4, 2,
    0, -2, -4, -6, -8, -10, -12, -14, -16, -18, -20, -22, -24, -26, -28, -30,
    -32, -34, -36, -38, -40, -42, -44, -46, -48, -50, -52, -54, -56, -58, -60, -62,
    -63, -65, -67, -69, -71, -73, -75, -77, -79, -81, -83, -85, -87, -89, -91, -93,
    -95, -97, -99, -101, -103, -105, -107, -109, -111, -113, -115, -117, -119, -121, -123, -125,
    -127, -125, -123, -121, -119, -117, -115, -113, -111, -109, -107, -105, -103, -101, -99, -97,
    -95, -93, -91, -89, -87, -85, -83, -81, -79, -77, -75, -73, -71, -69, -67, -65,
    -64, -62, -60, -58, -56, -54, -52, -50, -48, -46, -44, -42, -40, -38, -36, -34,
    -32, -30, -28, -26, -24, -22, -20, -18, -16, -14, -12, -10, -8, -6, -4, -2,
};
static const int8_t pulse_rom[256] = {
    0, 6, 12, 18, 24, 29, 35, 40, 45, 50, 54, 59, 62, 66, 69, 72,
    75, 77, 79, 80, 81, 82, 83, 83, 83, 83, 83, 82, 82, 81, 80, 79,
    78, 77, 76, 75, 74, 73, 73, 72, 71, 71, 71, 70, 70, 70, 70, 70,
    71, 71, 72, 72, 73, 73, 74, 74, 75, 75, 76, 76, 77, 77, 77, 77,
    77, 77, 77, 77, 77, 76, 76, 75, 75, 74, 74, 73, 73, 72, 72, 71,
    71, 70, 70, 70, 70, 70, 71, 71, 71, 72, 73, 73, 74, 75, 76, 77,
    78, 79, 80, 81, 82, 82, 83, 83, 83, 83, 83, 82, 81, 80, 79, 77,
    75, 72, 69, 66, 62, 59, 54, 50, 45, 40, 35, 29, 24, 18, 12, 6,
    0, -6, -12, -18, -24, -29, -35, -40, -45, -50, -54, -59, -62, -66, -69, -72,
    -75, -77, -79, -80, -81, -82, -83, -83, -83, -83, -83, -82, -82, -81, -80, -79,
    -78, -77, -76, -75, -74, -73, -73, -72, -71, -71, -71, -70, -70, -70, -70, -70,
    -71, -71, -72, -72, -73, -73, -74, -74, -75, -75, -76, -76, -77, -77, -77, -77,
    -77, -77, -77, -77, -77, -76, -76, -75, -75, -74, -74, -73, -73, -72, -72, -71,
    -71, -70, -70, -70, -70, -70, -71, -71, -71, -72, -73, -73, -74, -75, -76, -77,
    -78, -79, -80, -81, -82, -82, -83, -83, -83, -83, -83, -82, -81, -80, -79, -77,
    -75, -72, -69, -66, -62, -59, -54, -50, -45, -40, -35, -29, -24, -18, -12, -6,
};
static const int8_t noise_rom[256] = {
    23, 1, 27, -65, -22, 123, 21, -88, -47, -42, -115, -69, -107, 40, 46, 122,
    -12, 40, -27, -126, 16, 27, 82, -120, 95, 75, 1, 95, -14, 103, -32, -95,
    22, 10, -75, 66, 59, 23, -33, 46, 123, 40, -24, 43, 74, 67, 112, 45,
    64, 71, -83, -66, -37, 53, 17, -44, -27, -26, 8, -43, -41, 121, -122, 26,
    -8, 73, -63, -56, -71, 34, 95, -51, 24, -27, 0, 103, 1, 91, 126, 94,
    -68, -83, 121, 82, -106, -106, -122, 66, -86, 103, 81, -92, -126, 62, -29, -22,
    -68, -64, 5, -63, 41, -68, 118, 116, 15, -10, 28, 117, -92, 12, -121, 116,
    117, 80, -106, 71, -15, -60, -96, -81, -106, -107, 56, 28, -111, 23, -108, 111,
    38, 16, 40, -97, 49, 32, -122, 0, 65, -12, 79, -10, -20, -80, -24, 82,
    87, 90, -45, -95, 55, -23, -10, -14, 123, 100, 83, -115, 64, -11, 99, 61,
    120, -72, 46, -86, -80, -118, -79, -9, -29, -1, -115, -26, -51, 100, -7, -117,
    66, -22, 56, -29, 58, 20, 80, 112, 37, 120, 111, 50, 74, -21, -108, 1,
    -41, 47, 23, -43, -50, 32, -112, -9, 6, -8, -69, 88, 118, -125, -117, 30,
    16, -113, 72, 22, 71, -30, -3, -109, -127, 86, 127, -102, 34, 121, -51, -69,
    -126, 82, -2, -77, -3, -71, -60, 97, 31, -99, 103, -27, 61, -42, -24, -76,
    91, 117, -44, -2, 100, 88, -14, -30, -22, -113, -62, 49, 24, -90, -2, -26,
};
static const uint32_t note_steps_rom[96] = {
    0, 1488113, 1576601, 1670350, 1769674, 1874905, 1986392, 2104509,
    2229650, 2362232, 2502698, 2651516, 2809183, 2976226, 3153201, 3340701,
    3539349, 3749810, 3972785, 4209019, 4459300, 4724464, 5005395, 5303032,
    5618366, 5952452, 6306403, 6681401, 7078698, 7499619, 7945570, 8418038,
    8918600, 9448928, 10010791, 10606063, 11236732, 11904903, 12612806, 13362802,
    14157396, 14999238, 15891139, 16836076, 17837201, 18897856, 20021581, 21212126,
    22473465, 23809807, 25225611, 26725604, 28314792, 29998477, 31782279, 33672152,
    35674402, 37795712, 40043162, 42424253, 44946930, 47619613, 50451223, 53451209,
    56629583, 59996953, 63564558, 67344303, 71348804, 75591424, 80086324, 84848505,
    89893860, 95239227, 100902446, 106902418, 113259166, 119993907, 127129116, 134688606,
    142697608, 151182849, 160172649, 169697010, 179787719, 190478454, 201804892, 213804835,
    226518332, 239987813, 254258231, 269377212, 285395215, 302365698, 320345298, 339394020,
};

/* Music assets live separately from the synthesizer. */
#include "music_asteroid.h"
#include "music_foosball.h"
#include "music_delivery.h"
#include "music_selector.h"

/* SRAM copies are sized from their ROM data, not hard-coded bar counts. */
static uint8_t asteroid_patterns[sizeof asteroid_patterns_rom / sizeof asteroid_patterns_rom[0]][16][2];
static uint8_t asteroid_order[sizeof asteroid_order_rom];
static uint8_t asteroid_menu_order[sizeof asteroid_menu_order_rom];
static uint8_t foosball_patterns[sizeof foosball_patterns_rom / sizeof foosball_patterns_rom[0]][16][2];
static uint8_t foosball_order[sizeof foosball_order_rom];
static uint8_t delivery_patterns[sizeof delivery_patterns_rom / sizeof delivery_patterns_rom[0]][16][2];
static uint8_t delivery_order[sizeof delivery_order_rom];
static uint8_t selector_patterns[sizeof selector_patterns_rom / sizeof selector_patterns_rom[0]][16][2];
static uint8_t selector_order[sizeof selector_order_rom];
/* Brass-like wavetable: six harmonics, stored in flash and copied to SRAM. */
static const int8_t trumpet_rom[256] = {
    0, 17, 17, 34, 51, 68, 68, 85, 85, 102, 102, 102, 119, 119, 119, 119,
    119, 119, 119, 119, 102, 102, 102, 85, 85, 68, 68, 68, 51, 51, 51, 34,
    34, 34, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17,
    17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 0, 0, 0,
    0, 0, 0, -17, -17, -17, -17, -17, -17, -17, -17, -17, -17, -17, -17, -17,
    0, 0, 0, 0, 17, 17, 17, 17, 34, 34, 34, 34, 51, 51, 51, 51,
    51, 51, 51, 51, 51, 51, 51, 51, 34, 34, 34, 34, 17, 17, 17, 17,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, -17, -17, -17, -17, -34, -34, -34, -34, -51, -51, -51, -51, -51, -51, -51,
    -51, -51, -51, -51, -51, -34, -34, -34, -34, -17, -17, -17, -17, 0, 0, 0,
    0, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 17, 0, 0,
    0, 0, 0, 0, -17, -17, -17, -17, -17, -17, -17, -17, -17, -17, -17, -17,
    -17, -17, -17, -17, -17, -17, -17, -17, -17, -17, -17, -17, -17, -17, -17, -34,
    -34, -34, -51, -51, -51, -68, -68, -68, -85, -85, -102, -102, -102, -119, -119, -119,
    -119, -119, -119, -119, -119, -102, -102, -102, -85, -85, -68, -68, -51, -34, -17, -17,
};

static int8_t waves[8][256];
static uint32_t note_steps[96];
enum { SINE, TRIANGLE, PULSE, NOISE, PULSE25_4BIT, PULSE50_4BIT, TRUMPET, SELECTOR_PULSE };

/* Dedicated retro instruments. Keep existing effect and Foosball tables intact.
 * Bipolar 4-bit duty-cycle waves, scaled to the signed 8-bit mixer range.
 * The 25% wave uses asymmetric levels to keep its average near zero. */
static void init_retro_waves(void)
{
    for (unsigned i = 0; i < 256; ++i)
    {
        waves[PULSE25_4BIT][i] = i < 64 ? 119 : -40;
        waves[PULSE50_4BIT][i] = i < 128 ? 119 : -119;
    }
}

typedef struct {
    uint32_t phase, step;
    uint8_t wave;
    uint8_t gain, target;
} Voice;
typedef struct {
    Voice v;
    uint16_t elapsed, duration, start_hz, end_hz;
    uint8_t peak;
    bool active;
} Effect;

/* Mailboxes: each has exactly one writer (core 0) and reader (core 1).
 * Sequence in high 24 bits; payload in low 8. Aligned 32-bit atomic
 * load/store only, no spinlocks, no FIFO stalls, no allocations in IRQ. */
_Static_assert(ATOMIC_INT_LOCK_FREE == 2, "Audio needs lock-free 32-bit atomics");
static _Atomic uint32_t shot_cmd, explosion_cmd, damage_cmd, music_cmd;
static _Atomic uint32_t fb_kick_cmd, fb_bounce_cmd, fb_cue_cmd, countdown_cmd;
static _Atomic uint32_t chess_slam_cmd;
static uint32_t seen_chess_slam;
static uint32_t seen_countdown;
static uint16_t countdown_tone_ms;
static Voice countdown_voice;
static _Atomic uint32_t charge_cmd; /* 0 = off, 1..256 = active amount + 1 */
static uint32_t seen_shot, seen_explosion, seen_damage, seen_music;
static uint32_t seen_fb_kick, seen_fb_bounce, seen_fb_cue;
static Voice lead, bass, charge_voice;

/* Dedicated Delivery Dash voices: no changes to music or vibration. */
static _Atomic uint32_t delivery_drive_cmd;
static Voice delivery_engine, delivery_skid;
static _Atomic uint32_t delivery_horn_cmd;
static uint32_t seen_delivery_horn;
static uint16_t delivery_horn_ms;
static Voice delivery_horn_low, delivery_horn_high;
void audio_delivery_set_drive(bool active, uint8_t rpm, uint8_t load, uint8_t brake)
{
    uint32_t cmd = active ? (0x01000000u | (uint32_t)rpm |
                    ((uint32_t)load << 8) | ((uint32_t)brake << 16)) : 0u;
    atomic_store_explicit(&delivery_drive_cmd, cmd, memory_order_release);
}

static Effect fb_kick, fb_bounce, fb_cue;
static uint8_t cue_id, cue_index;
static bool cue_active;
static uint16_t cue_ms;
static uint8_t music_track;
static Effect shot, explosion, damage, drum, music_hat;
static bool music_on;
static int music_mix_gain = MUSIC_VOLUME;
static uint8_t bar, beat, control_count;
static uint16_t music_ms;
static uint audio_slice, audio_channel;
static repeating_timer_t audio_timer;
static bool launched; /* accessed only by core 0 */
static bool installed; /* accessed only by core 1 */

static void publish(_Atomic uint32_t *mailbox, uint8_t payload)
{
    uint32_t old = atomic_load_explicit(mailbox, memory_order_relaxed);
    uint32_t next = ((old + 256u) & 0xffffff00u) | payload;
    atomic_store_explicit(mailbox, next, memory_order_release);
}

void audio_delivery_honk(void) { publish(&delivery_horn_cmd, 1u); }
void audio_play_shot(uint8_t amount) { publish(&shot_cmd, amount); }
void audio_play_explosion(uint8_t size) { publish(&explosion_cmd, size); }
void audio_play_hit(void) { publish(&damage_cmd, 0); }
void audio_play_death(void) { publish(&damage_cmd, 1); }
void audio_set_charge(bool active, uint8_t amount)
{
    atomic_store_explicit(&charge_cmd, active ? (uint32_t)amount + 1u : 0u,
                          memory_order_release);
}
/* Preference and playback requests are produced on core 0 only.
 * Stop uses the existing atomic music mailbox, never an SFX mailbox.
 * Re-enabling music permits the next game to start its own soundtrack. */
static bool background_music_enabled = true;
static void music_request(uint8_t track)
{
    if (background_music_enabled) publish(&music_cmd, track);
}
void audio_music_start_asteroid(void) { music_request(1); }
void audio_music_start_selector(void) { music_request(5); }
void audio_music_start_asteroid_menu(void) { music_request(4); }
void audio_music_stop(void) { publish(&music_cmd, 0); }
void audio_music_start_foosball(void) { music_request(2); }
void audio_music_start_delivery(void) { music_request(3); }
void audio_music_set_enabled(bool enabled)
{
    background_music_enabled = enabled;
    if (!enabled) audio_music_stop();
}
void audio_foosball_kick(uint8_t strength) { publish(&fb_kick_cmd, strength); }
void audio_chess_slam(uint8_t strength) { publish(&chess_slam_cmd, strength); }
void audio_foosball_bounce(uint8_t strength) { publish(&fb_bounce_cmd, strength); }
void audio_foosball_cue(AudioFoosballCue cue) {
    if ((unsigned)cue <= AUDIO_FB_LOSE) publish(&fb_cue_cmd, (uint8_t)cue);
}

static inline uint32_t hz_step(uint32_t hz) { return hz * PHASE_PER_HZ; }
void audio_countdown_beep(bool start) { publish(&countdown_cmd, start ? 2u : 1u); }
void audio_countdown_stop(void) { publish(&countdown_cmd, 0); }

static inline int voice_sample(Voice *v)
{
    /* Slew volume by one PWM amplitude unit per sample to suppress clicks. */
    if (v->gain < v->target) ++v->gain;
    else if (v->gain > v->target) --v->gain;
    if (!v->gain) return 0;
    v->phase += v->step;
    return ((int)waves[v->wave][v->phase >> 24] * v->gain) / 128;
}

static void start_effect(Effect *e, uint8_t wave, uint16_t from,
                         uint16_t to, uint16_t ms, uint8_t peak)
{
    e->v.wave = wave;
    e->v.step = hz_step(from);
    e->elapsed = 0;
    e->duration = ms;
    e->start_hz = from;
    e->end_hz = to;
    e->peak = peak;
    e->active = true;
}

static void tick_effect(Effect *e)
{
    if (!e->active) return;
    if (e->elapsed >= e->duration) {
        e->active = false;
        e->v.target = 0;
        return;
    }
    int32_t delta = (int32_t)e->end_hz - e->start_hz;
    uint32_t hz = (uint32_t)((int32_t)e->start_hz +
                           delta * e->elapsed / e->duration);
    uint32_t left = e->duration - e->elapsed;
    e->v.step = hz_step(hz);
    /* Quadratic decay for a more percussive sound. */
    e->v.target = (uint8_t)((uint32_t)e->peak * left * left /
                            ((uint32_t)e->duration * e->duration));
    ++e->elapsed;
}

static void set_note(Voice *v, uint8_t note, uint8_t wave, uint8_t gain)
{
    if (note == 255u) return;
    if (note == 0 || note >= 96u) { v->target = 0; return; }
    v->wave = wave;
    v->step = note_steps[note];
    v->target = gain;
}

/* Each cue is a short monophonic jingle; zero terminates it.
 * Notes are MIDI numbers, duration is in 10 ms units. */
typedef struct { uint8_t note, ticks; } CueNote;
static const CueNote cues[][6] = {
    {{84,4}},                                      /* click */
    {{72,8},{76,8},{79,14}},                        /* connected */
    {{79,6},{84,12}},                              /* ready */
    {{76,9}},                                      /* countdown */
    {{88,22}},                                     /* kickoff */
    {{72,9},{76,9},{79,9},{84,22}},                 /* goal */
    {{67,12},{63,12},{60,22}},                      /* concede */
    {{72,10},{76,10},{79,10},{84,10},{88,35}},       /* win */
    {{72,14},{69,14},{65,14},{60,36}}               /* lose */
};
static void cue_tick(void)
{
    if (!cue_active) return;
    if (cue_ms == 0) {
        const CueNote *n = &cues[cue_id][cue_index++];
        if (!n->note) { cue_active = false; return; }
        cue_ms = (uint16_t)n->ticks * 10u;
        /* The wavetable oscillator and decay envelope are shared with SFX. */
        fb_cue.v.wave = cue_id == AUDIO_FB_START ? PULSE : TRIANGLE;
        fb_cue.v.step = note_steps[n->note];
        fb_cue.v.target = cue_id == AUDIO_FB_CLICK ? 38 : 72;
    }
    if (--cue_ms == 6u || cue_ms == 0u) fb_cue.v.target = 0;
}

/* All songs use the same two-voice sequencer and independent orders. */
static void music_tick(void)
{
    if (!music_on) return;

    bool selector = music_track == 5;
    bool fb = music_track == 2;
    bool delivery = music_track == 3;
    bool asteroid_menu = music_track == 4;
    bool asteroid_game = music_track == 1;
    bool trumpet = asteroid_menu || (asteroid_game && bar >= ASTEROID_SOLO_START_BAR);
    bool lead_only = asteroid_game && bar < ASTEROID_DRUM_START_BAR;
    bool drumstep = asteroid_game && bar >= ASTEROID_DRUM_START_BAR;
    const uint8_t (*song_patterns)[16][2];
    const uint8_t *song_order;
    unsigned order_length;
    uint16_t step_ms;

    if (selector)
    {
        song_patterns = selector_patterns;
        song_order = selector_order;
        order_length = sizeof selector_order;
        /* 15000/130 ms = 115 + 5/13; distribute fractional milliseconds. */
        unsigned step_index = (unsigned)bar * 16u + beat;
        step_ms = SELECTOR_STEP_MS + ((step_index * 5u) % 13u >= 8u);
    }
    else if (delivery)
    {
        song_patterns = delivery_patterns;
        song_order = delivery_order;
        order_length = sizeof delivery_order;
        step_ms = DELIVERY_STEP_MS;
    }
    else if (fb)
    {
        song_patterns = foosball_patterns;
        song_order = foosball_order;
        order_length = sizeof foosball_order;
        step_ms = FOOSBALL_STEP_MS;
    }
    else
    {
        song_patterns = asteroid_patterns;
        song_order = asteroid_menu ? asteroid_menu_order : asteroid_order;
        order_length = asteroid_menu ? sizeof asteroid_menu_order : sizeof asteroid_order;
        step_ms = ASTEROID_REMIX_STEP_MS;
    }

    unsigned bar_steps = selector && bar == order_length - 1u
                         ? SELECTOR_LAST_BAR_STEPS : 16u;

    if (music_ms == 0)
    {
        const uint8_t *notes = song_patterns[song_order[bar]][beat];
        if (selector)
        {
            set_note(&lead, notes[0], SELECTOR_PULSE, 40);
            set_note(&bass, notes[1], TRIANGLE, 30);
        }
        else if (trumpet)
        {
            set_note(&lead, notes[0], TRUMPET, 49);
            set_note(&bass, notes[1], PULSE50_4BIT, 25);
        }
        else
        {
            set_note(&lead, notes[0], fb ? TRIANGLE : PULSE25_4BIT, fb ? 47 : (delivery ? 43 : 35));
            set_note(&bass, lead_only ? 0 : notes[1],
                     (fb || delivery) ? TRIANGLE : PULSE50_4BIT, fb ? 35 : (delivery ? 37 : 25));
        }

        if (selector)
        {
            /* Quiet kick, snare and hats from the Peaceful Arcade preview. */
            if (beat == 0 || beat == 8)
                start_effect(&drum, SINE, 150, 51, 90, 9);
            else if (beat == 4 || beat == 12)
                start_effect(&drum, NOISE, 115, 80, 55, 5);
            if ((beat & 1u) == 0)
                start_effect(&music_hat, NOISE, 190, 125, 18, 2);
        }
        else if (fb)
        {
            /* Preserve Kickoff Club's existing drum pattern. */
            if ((beat & 3u) == 0)
                start_effect(&drum, SINE, 150, 46, 80, 14);
            else if ((beat & 3u) == 2)
                start_effect(&drum, NOISE, 95, 65, 32, 9);
        }
        else if (delivery)
        {
            /* Driving groove: kick on beats 1/3, snare on 2/4,
             * closed hats on eighth notes and an extra pickup kick. */
            if (beat == 0 || beat == 8 || beat == 11)
                start_effect(&drum, SINE, 160, 48, 78, 28);
            else if (beat == 4 || beat == 12)
                start_effect(&drum, NOISE, 110, 58, 70, 23);
            if ((beat & 1u) == 0)
                start_effect(&music_hat, NOISE, 160, 100, 22, 10);
        }
        else if (drumstep)
        {
            /* Half-time drumstep: punchy kick, snare on beat 3,
             * syncopated pickup kicks, eighth-note hats and turnaround fill. */
            if (beat == 8)
                start_effect(&drum, NOISE, 120, 55, 95, 45);
            else if (beat == 0 || beat == 3 || beat == 6 || beat == 11 ||
                     (beat == 14 && (bar & 1u)))
                start_effect(&drum, SINE, 190, 38, 95, 48);
            if ((beat & 1u) == 0 || (beat >= 13 && (bar & 3u) == 3u))
                start_effect(&music_hat, NOISE, 180, 100, 28, beat & 1u ? 12 : 16);
        }
    }

    /* Sustain (255) holds the previous pitch across tracker steps. */
    if (music_ms == step_ms - 13u)
    {
        uint8_t next_beat = (beat + 1u >= bar_steps) ? 0u : beat + 1u;
        unsigned next_bar = next_beat ? bar : (bar + 1u) % order_length;
        const uint8_t *next = song_patterns[song_order[next_bar]][next_beat];
        /* B is legato: no gap between distinct pitches, but still
         * release rests and the last note before returning to A. */
        bool legato = selector && bar >= SELECTOR_LEGATO_BAR &&
                      next_bar >= SELECTOR_LEGATO_BAR;
        if (next[0] != 255u && (!legato || next[0] == 0)) lead.target = 0;
        if (next[1] != 255u && (!legato || next[1] == 0)) bass.target = 0;
    }

    if (++music_ms >= step_ms)
    {
        music_ms = 0;
        if (++beat >= bar_steps)
        {
            beat = 0;
            bar = (bar + 1u) % order_length;
        }
    }
}

static void delivery_drive_tick(void)
{
    uint32_t cmd = atomic_load_explicit(&delivery_drive_cmd, memory_order_acquire);
    uint32_t horn = atomic_load_explicit(&delivery_horn_cmd, memory_order_acquire);
    if (!(cmd & 0x01000000u)) {
        delivery_engine.target = delivery_skid.target = 0;
        delivery_horn_low.target = delivery_horn_high.target = 0;
        delivery_horn_ms = 0;
        seen_delivery_horn = horn;
        return;
    }
    if (horn != seen_delivery_horn) {
        seen_delivery_horn = horn;
        delivery_horn_ms = 320u;
        delivery_horn_low.wave = PULSE25_4BIT;
        delivery_horn_low.step = hz_step(185u);
        delivery_horn_high.wave = TRIANGLE;
        delivery_horn_high.step = hz_step(247u);
    }
    if (delivery_horn_ms) {
        /* Two low notes with a brief tail, independent of music and engine. */
        unsigned envelope = delivery_horn_ms < 45u ? delivery_horn_ms : 45u;
        delivery_horn_low.target = (uint8_t)(30u * envelope / 45u);
        delivery_horn_high.target = (uint8_t)(20u * envelope / 45u);
        --delivery_horn_ms;
    } else delivery_horn_low.target = delivery_horn_high.target = 0;
    unsigned rpm = cmd & 255u, load = (cmd >> 8) & 255u, brake = (cmd >> 16) & 255u;
    /* Low engine note rises with RPM. Gear changes alter RPM without
     * restarting the oscillator. The existing mixer slews gains. */
    delivery_engine.wave = TRIANGLE;
    delivery_engine.step = hz_step(90u + 300u * rpm / 255u);
    delivery_engine.target = (uint8_t)(5u + 13u * load / 255u + 5u * rpm / 255u);
    delivery_skid.wave = NOISE;
    delivery_skid.step = hz_step(170u + 250u * brake / 255u);
    delivery_skid.target = (uint8_t)(24u * brake / 255u);
}

static void control_tick(void)
{
    delivery_drive_tick();
    /* Duck only the music bus, with a quick attack and a gentler release.
     * The horn is independent of the background-music preference. */
    int target = MUSIC_VOLUME;
    if ((delivery_horn_ms || delivery_horn_low.gain || delivery_horn_high.gain) &&
        HORN_MUSIC_VOLUME < target)
        target = HORN_MUSIC_VOLUME;
    if (music_mix_gain > target) {
        music_mix_gain -= 5;
        if (music_mix_gain < target) music_mix_gain = target;
    } else if (music_mix_gain < target) {
        ++music_mix_gain;
    }
    uint32_t cmd = atomic_load_explicit(&music_cmd, memory_order_acquire);
    if (cmd != seen_music) {
        seen_music = cmd;
        music_track = (uint8_t)cmd;
        music_on = music_track != 0;
        lead.target = bass.target = drum.v.target = 0;
        drum.active = music_hat.active = false;
        music_hat.v.target = 0;
        if (music_on) {
            bar = beat = 0;
            music_ms = 0;
            /* Retry: cancel lingering effects from the preceding game. */
            shot.active = explosion.active = damage.active = false;
            shot.v.target = explosion.v.target = damage.v.target = 0;
            fb_kick.active = fb_bounce.active = cue_active = false;
            fb_kick.v.target = fb_bounce.v.target = fb_cue.v.target = 0;
        }
    }
    cmd = atomic_load_explicit(&shot_cmd, memory_order_acquire);
    if (cmd != seen_shot) {
        seen_shot = cmd;
        uint32_t a = cmd & 255u;
        start_effect(&shot, a ? TRIANGLE : PULSE,
                     1900u - 1160u * a / 255u,
                     280u - 185u * a / 255u,
                     90u + 130u * a / 255u, 55);
    }
    cmd = atomic_load_explicit(&explosion_cmd, memory_order_acquire);
    if (cmd != seen_explosion) {
        seen_explosion = cmd;
        uint32_t a = cmd & 255u;
        start_effect(&explosion, NOISE, 115u - 35u * a / 255u,
                     18u, 90u + 160u * a / 255u, 38);
    }
    cmd = atomic_load_explicit(&damage_cmd, memory_order_acquire);
    if (cmd != seen_damage) {
        seen_damage = cmd;
        if (cmd & 255u)
            start_effect(&damage, PULSE, 420, 55, 850, 50);
        else
            start_effect(&damage, PULSE, 650, 120, 240, 50);
    }
    cmd = atomic_load_explicit(&charge_cmd, memory_order_acquire);
    if (cmd) {
        uint32_t a = cmd - 1u;
        charge_voice.wave = SINE;
        charge_voice.step = hz_step(900u - 720u * a / 255u);
        charge_voice.target = 13u + 13u * a / 255u;
    } else charge_voice.target = 0;

    cmd = atomic_load_explicit(&fb_kick_cmd, memory_order_acquire);
    if (cmd != seen_fb_kick) {
        seen_fb_kick = cmd;
        unsigned a = cmd & 255u;
        start_effect(&fb_kick, TRIANGLE, 360u + a, 95, 65u + a/5u, 55u + a/10u);
    }
    /* Reuse the kick voice; Chess and Foosball never run together. */
    cmd = atomic_load_explicit(&chess_slam_cmd, memory_order_acquire);
    if(cmd!=seen_chess_slam) {
        seen_chess_slam=cmd;
        unsigned a=cmd&255u;
        start_effect(&fb_kick,TRIANGLE,330u-a*130u/255u,
                     125u-a*25u/255u,65u+a*155u/255u,42u+a*62u/255u);
        /* Add the sharp wooden crack and a little rattle on forceful slams. */
        if(a>=48u)start_effect(&fb_bounce,NOISE,950u-a*340u/255u,
                               170u,22u+a*65u/255u,8u+a*43u/255u);
    }
    cmd = atomic_load_explicit(&fb_bounce_cmd, memory_order_acquire);
    if (cmd != seen_fb_bounce) {
        seen_fb_bounce = cmd;
        unsigned a = cmd & 255u;
        start_effect(&fb_bounce, SINE, 680u + a*2u, 220, 42, 22u + a/8u);
    }
    cmd = atomic_load_explicit(&fb_cue_cmd, memory_order_acquire);
    if (cmd != seen_fb_cue) {
        seen_fb_cue = cmd;
        uint8_t next = (uint8_t)cmd;
        /* Score jingles take priority over short UI/countdown cues. */
        if (!cue_active || cue_id < AUDIO_FB_GOAL || next >= AUDIO_FB_GOAL) {
            cue_id = next; cue_index = 0; cue_ms = 0; cue_active = true;
        }
    }
    /* Replay the original Foosball countdown/kickoff note, duration and
     * six-ms release on an independent voice (no score-jingle suppression).
     * Motor pulse durations are independent of these audio durations. */
    cmd = atomic_load_explicit(&countdown_cmd, memory_order_acquire);
    if (cmd != seen_countdown) {
        seen_countdown = cmd;
        uint8_t kind = (uint8_t)cmd;
        if (kind == 1u || kind == 2u) {
            AudioFoosballCue id = kind == 2u ? AUDIO_FB_START : AUDIO_FB_COUNTDOWN;
            const CueNote *n = &cues[id][0];
            countdown_tone_ms = (uint16_t)n->ticks * 10u;
            countdown_voice.wave = id == AUDIO_FB_START ? PULSE : TRIANGLE;
            countdown_voice.step = note_steps[n->note];
            countdown_voice.target = 72u;
        } else {
            countdown_tone_ms = 0;
            countdown_voice.target = 0;
        }
    }
    if (countdown_tone_ms && (--countdown_tone_ms == 6u || countdown_tone_ms == 0u))
        countdown_voice.target = 0;
    cue_tick();
    tick_effect(&fb_kick);
    tick_effect(&fb_bounce);
    music_tick();
    tick_effect(&shot);
    tick_effect(&explosion);
    tick_effect(&damage);
    tick_effect(&drum);
    tick_effect(&music_hat);
}

/* Add a lower-priority bus without exceeding the signed PWM range.
 * Reserve headroom for the horn first, then other SFX, then music. */
static inline int mix_add(int base, int extra)
{
    int sum = base + extra;
    if (sum < -PWM_CENTER) return -PWM_CENTER;
    if (sum > (int)PWM_TOP - PWM_CENTER) return (int)PWM_TOP - PWM_CENTER;
    return sum;
}

/* SDK calls this from a hardware alarm IRQ on core 1, every 40 us.
 * Audio control is updated only every 25 samples; the fast path is
 * up to sixteen table lookups, phase additions, gains and a single CC write. */
static bool __not_in_flash_func(audio_sample_irq)(repeating_timer_t *timer)
{
    (void)timer;
    if (control_count == 0) control_tick();
    if (++control_count == CONTROL_DIV) control_count = 0;
    /* Music percussion belongs to the music bus, not the SFX bus. */
    int music = voice_sample(&lead) + voice_sample(&bass) +
                voice_sample(&drum.v) + voice_sample(&music_hat.v);
    int sfx = voice_sample(&shot.v) + voice_sample(&explosion.v) +
              voice_sample(&damage.v) + voice_sample(&charge_voice) +
              voice_sample(&fb_kick.v) + voice_sample(&fb_bounce.v) +
              voice_sample(&fb_cue.v) + voice_sample(&countdown_voice) +
              voice_sample(&delivery_engine) + voice_sample(&delivery_skid);
    int horn = voice_sample(&delivery_horn_low) + voice_sample(&delivery_horn_high);

    /* Apply master gain before allocating headroom. All samples and gains
     * are signed here, preserving the negative half of each waveform. */
    horn = horn * HORN_VOLUME * MASTER_VOLUME / 10000;
    sfx = sfx * SFX_VOLUME * MASTER_VOLUME / 10000;
    music = music * music_mix_gain * MASTER_VOLUME / 10000;
    int mixed = mix_add(0, horn);
    mixed = mix_add(mixed, sfx);
    mixed = mix_add(mixed, music);
    int cc = PWM_CENTER + mixed;
    if (cc < 0) cc = 0;
    if (cc > (int)PWM_TOP) cc = PWM_TOP;
    pwm_set_chan_level(audio_slice, audio_channel, (uint16_t)cc);
    return true;
}

void audio_core1_init(void)
{
    if (installed) return;
    if (get_core_num() != 1) panic("Audio timer must be installed on core 1");
    memcpy(waves[SINE], sine_rom, sizeof sine_rom);
    memcpy(waves[TRIANGLE], triangle_rom, sizeof triangle_rom);
    memcpy(waves[PULSE], pulse_rom, sizeof pulse_rom);
    memcpy(waves[NOISE], noise_rom, sizeof noise_rom);
    memcpy(waves[TRUMPET], trumpet_rom, sizeof trumpet_rom);
    memcpy(waves[SELECTOR_PULSE], selector_pulse_rom, sizeof selector_pulse_rom);
    memcpy(note_steps, note_steps_rom, sizeof note_steps);
    init_retro_waves();
    memcpy(asteroid_patterns, asteroid_patterns_rom, sizeof asteroid_patterns);
    memcpy(asteroid_order, asteroid_order_rom, sizeof asteroid_order);
    memcpy(asteroid_menu_order, asteroid_menu_order_rom, sizeof asteroid_menu_order);
    memcpy(foosball_patterns, foosball_patterns_rom, sizeof foosball_patterns);
    memcpy(foosball_order, foosball_order_rom, sizeof foosball_order);
    memcpy(delivery_patterns, delivery_patterns_rom, sizeof delivery_patterns);
    memcpy(delivery_order, delivery_order_rom, sizeof delivery_order);
    memcpy(selector_patterns, selector_patterns_rom, sizeof selector_patterns);
    memcpy(selector_order, selector_order_rom, sizeof selector_order);
    audio_slice = pwm_gpio_to_slice_num(AUDIO_PIN);
    audio_channel = pwm_gpio_to_channel(AUDIO_PIN);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_wrap(&cfg, PWM_TOP);
    pwm_config_set_clkdiv(&cfg, 1.0f);
    pwm_init(audio_slice, &cfg, false);
    pwm_set_chan_level(audio_slice, audio_channel, PWM_CENTER);
    gpio_set_function(AUDIO_PIN, GPIO_FUNC_PWM);
    pwm_set_enabled(audio_slice, true);

    /* A new pool binds its hardware alarm IRQ to the creating core. */
    alarm_pool_t *pool = alarm_pool_create_with_unused_hardware_alarm(1);
    if (!alarm_pool_add_repeating_timer_us(pool, -SAMPLE_US, audio_sample_irq,
                                          NULL, &audio_timer))
        panic("Cannot start audio timer");
    installed = true;
}

/* Extra stack for the recursive chess search and audio IRQ frames. */
static uint32_t __attribute__((aligned(8))) audio_core1_stack[4096];

static void audio_core1_main(void)
{
    audio_core1_init();
    for (;;) {
        if (!chess_ai_core1_work()) __wfi();
    }
}

void audio_init(void)
{
    if (launched) return;
    vibration_init(); // Start the motor output safely off at console startup.
    launched = true;
    multicore_launch_core1_with_stack(audio_core1_main, audio_core1_stack,
                                      sizeof audio_core1_stack);
}
#endif