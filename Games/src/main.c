#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "console.h"
#include "console_spi.h"
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/sync.h"
#include "hardware/irq.h"
#include "hardware/adc.h"
#include "hardware/timer.h"

#define CONSOLE_SIM
#ifndef CONSOLE_SIM
#include "hardware/dma.h"
#include "hardware/structs/adc.h"
#endif

#include "Foosball.h"
#include "Delivery.h"
#include "asteroid.h"
#include "screen.h"
#include "input.h"
#include "pwm.h"


//////////////////////////////////////////////////////////////////////////////
// I/O PINS
#define BT1_PIN 19 // 19
#define BT2_PIN 18 // 18
#define BT3_PIN 16 // 16
#define BT4_PIN 17 // 17

#define UART_ID uart1
#define UART_BAUD 115200
#define UART_TX_PIN 4
#define UART_RX_PIN 5

#define JOY_X_PIN 42 //28
#define JOY_Y_PIN 43 //29
#define JOY_SW_PIN 39 //20

#define POT1_PIN 26
#define POT2_PIN 27
#define BUTTON_EDGE GPIO_IRQ_EDGE_RISE
#define ANALOG_PERIOD_US 5000u

#define DEADZONE_ENTER 200
#define DEADZONE_EXIT  150

// MENU PARAM
#define NUM_GAMES 3

// PINK THEME
#define MENU_BG          0xFF3D
#define MENU_PANEL       0xF63A
#define MENU_SELECTED    0xBA0F
#define MENU_BORDER      0xEBD4
#define MENU_INACTIVE    0x822C
#define MENU_TEXT        0xFFFF
#define MENU_SELECTED_TEXT 0xFFFF
#define MENU_HEADER_TEXT 0x822C

#define MENU_X        24
#define MENU_Y        60
#define MENU_WIDTH    272
#define MENU_HEIGHT   40
#define MENU_SPACING  48
#define GAME_PERIOD_US 16667u
#define GAME_DT        (GAME_PERIOD_US / 1000000.0f)

//////////////////////////////////////////////////////////////////////////////

// UART PARAM
#define UART_HELLO_INTERVAL 250
#define UART_TIMEOUT 1500

bool peerConnected = false;
bool peerReady = false;

uint32_t lastUARTSend = 0;
uint32_t lastUARTReceive = 0;

typedef enum {
    UART_HOST_REQUEST = 0xA1,
    UART_JOIN_ACK     = 0xA2,
    UART_START_GAME   = 0xA3
} UARTMessage;

typedef enum {
    ANALOG_ACTIVATE,
    ANALOG_UPDATE,
    ANALOG_RELEASE
} AnalogEvent;

// Constants
const char *gameList[NUM_GAMES] = {
    "Asteroid",
    "Delivery Dash",
    "Foosball"
};

// Global Var
void lcd_pc_service(void);
void printMenu();
void menu_select_up();
void menu_select_down();
void selector_update(int button);

enum Screen screen = SELECTOR;

// Menu Selector
volatile int lastPressed = 0;
int menuCurrentSelect = 0;
int menuLength = 5;
const char** menuList;

// Input Potentiometers/Joystick
static volatile uint16_t adcValues[4];

static volatile int analogDelta[4];
static volatile uint8_t analogEventMask = 0;
static volatile uint8_t analogReleaseMask = 0;
static uint analogAlarm;
static absolute_time_t nextAnalogAlarm;
bool analogActive[4] = {false};

const int analogRest[4] = {
    4095, 0, 2048, 2048
};

void analog_callback(
    int channel,
    int value,
    AnalogEvent event
);

// Gameticks
static volatile uint32_t pendingGameTicks = 0;

static int gameAlarm;
static absolute_time_t nextGameAlarm;

static void game_alarm_isr(uint alarm_num)
{
    pendingGameTicks++;

    do
    {
        nextGameAlarm = delayed_by_us(
            nextGameAlarm,
            GAME_PERIOD_US
        );

    } while (
        hardware_alarm_set_target(
            alarm_num,
            nextGameAlarm
        )
    );
}

bool button_pressed(int button)
{
    switch (button)
    {
        case 1: return gpio_get(BT1_PIN);
        case 2: return gpio_get(BT2_PIN);
        case 3: return gpio_get(BT3_PIN);
        case 4: return gpio_get(BT4_PIN);
        case 5: return !gpio_get(JOY_SW_PIN);

        default: return false;
    }
}

static void game_timer_init(void)
{
    gameAlarm = hardware_alarm_claim_unused(true);

    hardware_alarm_set_callback(
        gameAlarm,
        game_alarm_isr
    );

    nextGameAlarm = delayed_by_us(
        get_absolute_time(),
        GAME_PERIOD_US
    );

    hardware_alarm_set_target(
        gameAlarm,
        nextGameAlarm
    );
}

// PUSH BUTTONS
void pb_init()
{
    gpio_init(BT1_PIN);
    gpio_init(BT2_PIN);
    gpio_init(BT3_PIN);
    gpio_init(BT4_PIN);

    gpio_set_dir(BT1_PIN, false);
    gpio_set_dir(BT2_PIN, false);
    gpio_set_dir(BT3_PIN, false);
    gpio_set_dir(BT4_PIN, false);

    gpio_init(JOY_SW_PIN);
    gpio_set_dir(JOY_SW_PIN, GPIO_IN);
    //gpio_pull_up(JOY_SW_PIN);
    //gpio_pull_up(BT1_PIN);
    //gpio_pull_up(BT2_PIN);
    //gpio_pull_up(BT3_PIN);
    //gpio_pull_up(BT4_PIN);
}

void pb_isr(uint gpio, uint32_t events)
{
    if (!(events & BUTTON_EDGE))
        return;

    switch (gpio)
    {
        case BT1_PIN:
            lastPressed = 1;
            break;

        case BT2_PIN:
            lastPressed = 2;
            break;

        case BT3_PIN:
            lastPressed = 3;
            break;

        case BT4_PIN:
            lastPressed = 4;
            break;

        case JOY_SW_PIN:
            lastPressed = 5;
            break;
    }
}

void pb_irq_init()
{
    gpio_set_irq_enabled_with_callback(BT1_PIN, BUTTON_EDGE, true, &pb_isr);
    gpio_set_irq_enabled(BT2_PIN, BUTTON_EDGE, true);
    gpio_set_irq_enabled(BT3_PIN, BUTTON_EDGE, true);
    gpio_set_irq_enabled(BT4_PIN, BUTTON_EDGE, true);
    gpio_set_irq_enabled(JOY_SW_PIN, GPIO_IRQ_EDGE_FALL, true);
}

// JOYSTICK AND POTENTIOMETERS
// Runs in interrupt context: publish state/events, never draw or block.
uint16_t pot_read(int pot)
{
    if (pot < 1 || pot > 4)
        return 0;

    uint32_t raw = adcValues[pot - 1] & 0x0FFFu;

    return (uint16_t)((raw * 10000u + 2047u) / 4095u);
}

void analog_callback(int channel, int value, AnalogEvent event)
{
    analogDelta[channel] = value;
    if (event == ANALOG_ACTIVATE)
    {
        // When joystick exits the deadzone
        analogEventMask |= (1u << channel);
        /*
        if (channel == 3 && screen == SELECTOR)
        {
            if (value > 0)
            {
                selector_update(2);
            }
            else if (value < 0)
            {
                selector_update(1);
            }
        }
        */
    }
    else if (event == ANALOG_RELEASE)
    {
        // When Joystick enters the deadzone
        analogReleaseMask |= (1u << channel);
    }
}

static void analog_isr(uint alarm_num)
{
    // Fixed-period schedule, skipping missed deadlines.
    do {
        nextAnalogAlarm = delayed_by_us(nextAnalogAlarm, ANALOG_PERIOD_US);
    } while (hardware_alarm_set_target(alarm_num, nextAnalogAlarm));

#ifdef CONSOLE_SIM
    // Simulator does not yet implement ADC FIFO or DMA.
    for (int i = 0; i < 4; i++) {
        adc_select_input(i);
        adcValues[i] = adc_read();
    }
#endif

    for (int i = 0; i < 4; i++) {
        int delta = (int)adcValues[i] - analogRest[i];
        int deviation = abs(delta);
        if (!analogActive[i]) {
            if (deviation > DEADZONE_ENTER) {
                analogActive[i] = true;
                analog_callback(i, delta, ANALOG_ACTIVATE);
            }
        } else if (deviation < DEADZONE_EXIT) {
            analogActive[i] = false;
            analog_callback(i, 0, ANALOG_RELEASE);
        } else {
            analog_callback(i, delta, ANALOG_UPDATE);
        }
    }
}

void analog_init(void)
{
    adc_init();
    adc_gpio_init(POT1_PIN);
    adc_gpio_init(POT2_PIN);
    adc_gpio_init(JOY_X_PIN);
    adc_gpio_init(JOY_Y_PIN);

    // Start from neutral values until the first readings arrive.
    for (int i = 0; i < 4; i++)
        adcValues[i] = analogRest[i];

#ifndef CONSOLE_SIM
    adc_run(false);
    adc_fifo_drain();
    adc_select_input(0);
    adc_set_round_robin(0x0F);
    adc_fifo_setup(true, true, 1, false, false);
    adc_set_clkdiv(11999.0f);

    int channel = dma_claim_unused_channel(true);
    dma_channel_config config = dma_channel_get_default_config(channel);
    channel_config_set_transfer_data_size(&config, DMA_SIZE_16);
    channel_config_set_read_increment(&config, false);
    channel_config_set_write_increment(&config, true);
    channel_config_set_dreq(&config, DREQ_ADC);
    channel_config_set_ring(&config, true, 3);
    dma_channel_configure(channel, &config, adcValues, &adc_hw->fifo,
                          dma_encode_endless_transfer_count(), true);
    adc_run(true);
#endif

    // Claim an unused alarm to avoid conflicts with other SDK users.
    analogAlarm = (uint)hardware_alarm_claim_unused(true);
    hardware_alarm_set_callback(analogAlarm, analog_isr);
    nextAnalogAlarm = get_absolute_time();
    do {
        nextAnalogAlarm = delayed_by_us(nextAnalogAlarm, ANALOG_PERIOD_US);
    } while (hardware_alarm_set_target(analogAlarm, nextAnalogAlarm));
}

// Read a consistent software snapshot and consume pending event flags.
AnalogInput analog_get_input(void)
{
    AnalogInput input;
    uint32_t flags = save_and_disable_interrupts();
    for (int i = 0; i < 4; i++)
        input.delta[i] = analogDelta[i];
    input.activated = analogEventMask;
    input.released = analogReleaseMask;
    analogEventMask = 0;
    analogReleaseMask = 0;
    restore_interrupts(flags);
    return input;
}

// UTILITIES
void menu_select_down()
{
    if(screen != SELECTOR) return;
    if(menuCurrentSelect >= menuLength) return;
    menuCurrentSelect++;
    audio_foosball_cue(AUDIO_FB_CLICK);
}

void menu_select_up()
{
    if(screen != SELECTOR) return;
    if(menuCurrentSelect <= 1) return;
    menuCurrentSelect--;
    audio_foosball_cue(AUDIO_FB_CLICK);
}

void printMenu()
{
    lcd_clear(MENU_BG);

    // Header
    lcd_fill_rect(0, 0, 320, 46, MENU_PANEL);

    lcd_draw_text(142, 8, "Haitham Player 420", MENU_TEXT, 1);
    lcd_draw_text(94, 22, "GAME SELECT", MENU_INACTIVE, 2);

    // Menu options
    for (int i = 0; i < menuLength; i++)
    {
        int y = MENU_Y + i * MENU_SPACING;
        bool selected = (i + 1 == menuCurrentSelect);

        uint16_t bg = selected ? MENU_SELECTED : MENU_PANEL;
        uint16_t fg = selected ? MENU_TEXT : MENU_INACTIVE;

        lcd_fill_rect(
            MENU_X, y,
            MENU_WIDTH, MENU_HEIGHT,
            bg
        );

        // Center game name (assuming 6x8 bitmap font)
        int textWidth = strlen(menuList[i]) * 6 * 2;
        int textX = (320 - textWidth) / 2;

        lcd_draw_text(
            textX, y + 12,
            menuList[i], fg, 1
        );

        // Selection indicator
        if (selected)
        {
            lcd_draw_text(
                MENU_X + 12, y + 12,
                ">", MENU_TEXT, 1
            );
        }
    }

    // Footer
    lcd_fill_rect(0, 216, 320, 24, MENU_PANEL);

    lcd_draw_text(
        40, 224,
        "BT1/2: MOVE    BT4: SELECT",
        MENU_TEXT, 1
    );

    lcd_update();
}

void selectorMenu(const char **list, int listLength)
{
    screen = SELECTOR;

    menuList = list;
    menuLength = listLength;
    menuCurrentSelect = 1;

    printMenu();
}

void selector_update(int button)
{
    // Ignore queued selector input once a game has been opened.
    if (screen != SELECTOR) return;

    if(button == 1)
    {
        menu_select_up();
        printMenu();
    }
    else if(button == 2)
    {
        menu_select_down();
        printMenu();
    }
    else if(button == 4 || button == 5)
    {
        uint32_t now_ms = (uint32_t)(time_us_64() / 1000);
        switch(menuCurrentSelect)
        {
            case 1:
                asteroid_init();
                break;

            case 2:
                screen = DELIVERY_MENU;
                delivery_init(now_ms);
                audio_music_start_delivery();
                break;

            case 3:
                screen = FOOSBALL_MENU;
                foosball_init(now_ms);
                break;

            default:
                return;
        }

        // Play after game initialization, which may start a new music track.
        audio_foosball_cue(AUDIO_FB_READY);
    }
}


// SCREEN TESTER
/*
int main(void)
{
    stdio_init_all();
    sleep_ms(1000);

    printf("Starting LCD init\n");

    lcd_init();

    printf("LCD init complete\n");

    while (true)
    {
        lcd_clear(0xF800); // Red
        lcd_update();
        printf("RED\n");
        sleep_ms(1000);

        lcd_clear(0x07E0); // Green
        lcd_update();
        printf("GREEN\n");
        sleep_ms(1000);

        lcd_clear(0x001F); // Blue
        lcd_update();
        printf("BLUE\n");
        sleep_ms(1000);
    }
}
*/

int main()
{
    stdio_init_all();
    lcd_init();
    pb_init();
    pb_irq_init();
    game_uart_init();
    analog_init();
    game_timer_init();
    audio_init();

    //printf("Welcome to ");
    sleep_ms(800);
    //printf("HaithamPlayer420!\n");
    sleep_ms(800);
    //printf("Please select the game you wish to play today.\n");

    // Initialize game selector
    selectorMenu(gameList, NUM_GAMES);

    enum Screen previousScreen = screen;
    uint64_t lastGameUpdate = time_us_64();
    while(true)
    {
        uint32_t now_ms = (uint32_t)(time_us_64() / 1000);
        lcd_pc_service();

        // Screen transitions
        if(screen != previousScreen)
        {
            previousScreen = screen;

            switch(screen)
            {
                case SELECTOR:
                    selectorMenu(gameList, NUM_GAMES);
                    break;

                default:
                    break;
            }
        }

        // Retrieve button event
        uint32_t irq_state = save_and_disable_interrupts();

        int button = lastPressed;
        lastPressed = 0;

        restore_interrupts(irq_state);

        AnalogInput analog = analog_get_input();
        // TODO: use analog.delta[] and event masks in gameplay.
        (void)analog;

        // Run the current screen
        switch(screen)
        {
            case SELECTOR:
                if(button > 0)
                selector_update(button);

            if(analog.activated & (1u << 3))
            {
                if(analog.delta[3] > 0)
                    selector_update(2);
                else if(analog.delta[3] < 0)
                    selector_update(1);
            }
            break;

            case ASTEROID_MENU:
                if(button > 0)
                    asteroid_menu_update(button);
                break;

            case ASTEROID_CONTROLS:
                if(button > 0)
                    asteroid_controls_update(button);
                break;

            case ASTEROID_GAME:
            {
                uint64_t now = time_us_64();

                float dt = (now - lastGameUpdate) / 1000000.0f;
                lastGameUpdate = now;

                // Prevent enormous physics steps after a stall.
                if (dt > 0.05f)
                    dt = 0.05f;

                asteroid_game_update(button, analog, dt);
                break;
            }
                        
            case ASTEROID_GAME_OVER:
                // TODO asteroid game update
                if(button > 0)
                    asteroid_game_over_update(button);
                break;

            case DELIVERY_MENU:
                if (delivery_update(now_ms))
                {
                    audio_music_stop();
                    screen = SELECTOR;
                    // The screen-transition handler redraws the selector.
                }
                break;
            case FOOSBALL_MENU:
                if (foosball_update(now_ms))
                {
                    screen = SELECTOR;
                    // Redraw your selector here if needed.
                }
                break;
        }

        tight_loop_contents();
    }
}
