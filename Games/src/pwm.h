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
void audio_music_stop(void);

/* Foosball: strength is 0..255; UI and score cues are one-shot. */
typedef enum {
    AUDIO_FB_CLICK, AUDIO_FB_CONNECTED, AUDIO_FB_READY,
    AUDIO_FB_COUNTDOWN, AUDIO_FB_START, AUDIO_FB_GOAL,
    AUDIO_FB_CONCEDE, AUDIO_FB_WIN, AUDIO_FB_LOSE
} AudioFoosballCue;
void audio_music_start_foosball(void);
void audio_foosball_kick(uint8_t strength);
void audio_foosball_bounce(uint8_t strength);
void audio_foosball_cue(AudioFoosballCue cue);

/* Delivery Dash music is implemented by pwm.c. */
void audio_music_start_delivery(void);

/* Shared vibration motor PWM (active-high logic input; 5 V motor supply).
 * Override at build time if the board/module uses a different configuration. */
#ifndef VIBRATION_PIN
#define VIBRATION_PIN 22u
#endif
#ifndef VIBRATION_HZ
#define VIBRATION_HZ 1000u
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
void vibration_stop(void);

#endif
