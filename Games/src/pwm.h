#ifndef GAME_AUDIO_PWM_H
#define GAME_AUDIO_PWM_H

#include <stdbool.h>
#include <stdint.h>

/* Call once on core 0, with SDK core 1 otherwise unused. */
void audio_init(void);

/* Alternative: call once on core 1 if your application launches it itself.
 * Returns after installing the timer; do not call audio_init() as well. */
void audio_core1_init(void);

/* All playback functions are non-blocking, and must be called from core 0
 * (one producer). Amount is 0..255. Repeated events of the same kind within
 * one 1 ms audio-control interval are coalesced into the newest event. */
void audio_play_shot(uint8_t charge);
void audio_play_explosion(uint8_t size);
void audio_play_hit(void);
void audio_play_death(void);
void audio_set_charge(bool active, uint8_t amount);
void audio_music_start_asteroid(void);
/* Loop the main game selector soundtrack. */
void audio_music_start_selector(void);
/* Loop the trumpet theme in the Asteroid menu. */
void audio_music_start_asteroid_menu(void);
void audio_music_stop(void);
/* Core 0 preference: music only; sound effects remain enabled. */
void audio_music_set_enabled(bool enabled);

/* Foosball: strength is 0..255; UI and score cues are one-shot. */
typedef enum {
    AUDIO_FB_CLICK, AUDIO_FB_CONNECTED, AUDIO_FB_READY,
    AUDIO_FB_COUNTDOWN, AUDIO_FB_START, AUDIO_FB_GOAL,
    AUDIO_FB_CONCEDE, AUDIO_FB_WIN, AUDIO_FB_LOSE
} AudioFoosballCue;
void audio_music_start_foosball(void);
void audio_foosball_kick(uint8_t strength);
void audio_chess_slam(uint8_t strength);
void audio_foosball_bounce(uint8_t strength);
void audio_foosball_cue(AudioFoosballCue cue);
/* Shared match countdown: original E5/E6 audio cue; motor timing is separate. */
void audio_countdown_beep(bool start);
void audio_countdown_stop(void);

/* Delivery Dash music is implemented by pwm.c. */
void audio_music_start_delivery(void);

/* Shared vibration motor PWM (active-high logic input; 5 V motor supply).
 * Override at build time if the board/module uses a different configuration. */
#ifndef VIBRATION_PIN
#define VIBRATION_PIN 22u
#endif
#ifndef VIBRATION_HZ
#define VIBRATION_HZ 20000u
#endif

/* Optional idle rotation envelope; tune for the actual motor and supply. */
#ifndef VIBRATION_COAST_MS
#define VIBRATION_COAST_MS 150u
#endif
#ifndef VIBRATION_START_MS
#define VIBRATION_START_MS 50u
#endif
#ifndef VIBRATION_START_DUTY
#define VIBRATION_START_DUTY 100u
#endif

typedef enum {
    VIB_DAMAGE,
    VIB_ASTEROID,
    VIB_LAUNCH,
    VIB_EXPLOSION,
    VIB_EVENT_COUNT
} VibrationEvent;

/* Call from core 0. Safe to initialize more than once.
 * Duty is 0..100 percent; duration is milliseconds.
 * The strongest active pulse wins; a weaker pulse of the same type is
 * ignored while that type's stronger pulse is active.
 * No sleeps, delays, or screen-update calls are needed. */
void vibration_init(void);
void vibration_play(VibrationEvent event, uint8_t duty, uint32_t ms);
/* Enable a baseline (0 disables it without cancelling active event pulses).
 * After all event pulses finish, coast at 0% before resuming the baseline.
 * A new event preempts coasting. Stop clears both pulses and baseline. */
void vibration_set_idle(uint8_t duty);
void vibration_stop(void);
/* Independent local preferences; configure from the game selector. */
void vibration_set_preferences(bool idle_enabled,bool effects_enabled);

/* Delivery Dash: continuously updated engine RPM/load and brake skid (0..255).
 * Call on core 0; active=false fades both voices out. */
#define PWM_DELIVERY_DRIVE_SFX 1
void audio_delivery_set_drive(bool active, uint8_t rpm, uint8_t load, uint8_t brake);
/* Short two-tone truck horn; core 0, non-blocking. */
#define PWM_DELIVERY_HORN_SFX 1
void audio_delivery_honk(void);

#endif
