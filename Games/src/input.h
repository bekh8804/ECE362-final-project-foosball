#ifndef INPUT_H
#define INPUT_H

#include <stdint.h>

#define POT1_CHANNEL  0
#define POT2_CHANNEL  1
#define JOY_X_CHANNEL 2
#define JOY_Y_CHANNEL 3

typedef struct {
    int delta[4];
    uint8_t activated;
    uint8_t released;
} AnalogInput;

AnalogInput analog_get_input(void);

#endif