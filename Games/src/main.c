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
#include "Chess.h"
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
#define ANALOG_PERIOD_US 5000u

#define DEADZONE_ENTER 200
#define DEADZONE_EXIT  150

// MENU PARAM
#define NUM_GAMES 4

// PINK THEME
#define MENU_BG          0xFF3D
#define MENU_PANEL       0xF63A
#define MENU_SELECTED    0xBA0F
#define MENU_BORDER      0xEBD4
#define MENU_INACTIVE    0x822C
#define MENU_TEXT        0xFFFF
#define MENU_SELECTED_TEXT 0xFFFF
#define MENU_HEADER_TEXT 0x822C

#define MENU_TILE      86
#define MENU_X         62
#define MENU_Y         38
#define MENU_STEP_X    110
#define MENU_STEP_Y    90

// Game launch animation (target duration and maximum refresh rate).
#define MENU_LAUNCH_MS       420u
#define MENU_LAUNCH_FRAME_US 33333u
#define MENU_LAUNCH_HOLD_MS  45u
#define MENU_ICON_W          62
#define MENU_ICON_H          52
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
    "Foosball",
    "Chess"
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
static bool haptics_menu=false;
static bool idle_rotation_enabled=true, vibration_effects_enabled=true;
static bool background_music_enabled=true;
int menuLength = NUM_GAMES;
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

#define BUTTON_DEBOUNCE_US 25000u
static volatile uint8_t stable_buttons;
static uint8_t raw_buttons;
static uint8_t armed_buttons;
static bool buttons_enabled;
static uint32_t button_changed[5];

// Accept the first press immediately; require a stable release before rearming.
// Called from the existing 5 ms analog timer ISR.
static void buttons_sample(void)
{
    if (!buttons_enabled) return;
    const uint pins[5] = {BT1_PIN, BT2_PIN, BT3_PIN, BT4_PIN, JOY_SW_PIN};
    uint32_t now = (uint32_t)time_us_64();
    for (unsigned i = 0; i < 5; i++) {
        uint8_t mask = (uint8_t)(1u << i);
        bool raw = gpio_get(pins[i]);
        if (i == 4) raw = !raw;  // Joystick switch is active low.

        if (raw != ((raw_buttons & mask) != 0)) {
            if (raw) raw_buttons |= mask;
            else raw_buttons &= (uint8_t)~mask;
            button_changed[i] = now;
        }

        // Ignore held or unsettled buttons until a stable release is seen.
        if (!(armed_buttons & mask)) {
            if (!raw && (uint32_t)(now - button_changed[i]) >= BUTTON_DEBOUNCE_US)
                armed_buttons |= mask;
            continue;
        }

        if (raw) {
            if (!(stable_buttons & mask)) {
                stable_buttons |= mask;
                lastPressed = (int)i + 1;
            }
        } else if ((stable_buttons & mask) &&
                   (uint32_t)(now - button_changed[i]) >= BUTTON_DEBOUNCE_US) {
            stable_buttons &= (uint8_t)~mask;
        }
    }
}

bool button_pressed(int button)
{
    return button>=1&&button<=5&&(stable_buttons&(1u<<(button-1)))!=0;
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
    gpio_pull_up(JOY_SW_PIN); // Active-low joystick switch.
    gpio_pull_down(BT1_PIN); // Active-high face buttons.
    gpio_pull_down(BT2_PIN);
    gpio_pull_down(BT3_PIN);
    gpio_pull_down(BT4_PIN);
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
    buttons_sample();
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

static void menu_outline(int x, int y, int w, int h, uint16_t color)
{
    lcd_fill_rect(x,y,w,1,color);
    lcd_fill_rect(x,y+h-1,w,1,color);
    lcd_fill_rect(x,y,1,h,color);
    lcd_fill_rect(x+w-1,y,1,h,color);
}

static void menu_center_text(int cx, int y, const char *text, uint16_t color, int scale)
{
    lcd_draw_text(cx-(int)strlen(text)*6*scale/2,y,text,color,scale);
}

static const uint16_t menu_icon_fields[NUM_GAMES] = {
    0x18C8, 0xAD75, 0x356B, 0x5A65
};

static void menu_icon(int i, int cx, int cy)
{
    // Each icon has a colored field. Reuse the actual game drawing routines.
    lcd_fill_rect(cx-MENU_ICON_W/2,cy-MENU_ICON_H/2,
                  MENU_ICON_W,MENU_ICON_H,menu_icon_fields[i]);
    switch(i) {
        case 0: draw_ship_icon(cx,cy+1,2,0x07FF); break;
        case 1: delivery_draw_icon(cx,cy); break;
        case 2: foosball_draw_icon(cx,cy,23); break;
        case 3: chess_draw_icon(cx,cy); break;
    }
}

static void print_haptics_menu(void)
{
    lcd_clear(MENU_BG);
    lcd_fill_rect(0,0,320,34,MENU_PANEL);
    menu_center_text(160,5,"AnalogPlayer420",MENU_INACTIVE,2);
    menu_center_text(160,23,"CONSOLE SETTINGS",MENU_INACTIVE,1);
    lcd_fill_rect(24,43,272,49,MENU_PANEL);
    lcd_fill_rect(24,99,272,49,MENU_PANEL);
    lcd_fill_rect(24,155,272,49,MENU_PANEL);
    menu_center_text(160,49,"BT1: Idle rotation",MENU_INACTIVE,2);
    menu_center_text(160,74,idle_rotation_enabled?"ON - responsive":"OFF - save battery",MENU_INACTIVE,1);
    menu_center_text(160,105,"BT2: Vibration effects",MENU_INACTIVE,2);
    menu_center_text(160,130,vibration_effects_enabled?"ON":"OFF",MENU_INACTIVE,1);
    menu_center_text(160,161,"BT4: Game music",MENU_INACTIVE,2);
    menu_center_text(160,186,background_music_enabled?"ON":"OFF - SFX still on",MENU_INACTIVE,1);
    lcd_fill_rect(0,218,320,22,MENU_PANEL);
    menu_center_text(160,225,"BT3 / JOY PUSH: Back",MENU_INACTIVE,1);
    lcd_update();
}

static void draw_selector_frame(void)
{
    lcd_clear(MENU_BG);
    lcd_fill_rect(0,0,320,34,MENU_PANEL);
    menu_center_text(160,5,"AnalogPlayer420",MENU_INACTIVE,2);
    menu_center_text(160,23,"GAME SELECT",MENU_INACTIVE,1);

    for(int i=0;i<menuLength && i<NUM_GAMES;i++) {
        int x=MENU_X+(i%2)*MENU_STEP_X;
        int y=MENU_Y+(i/2)*MENU_STEP_Y;
        bool selected=(i+1==menuCurrentSelect);
        lcd_fill_rect(x,y,MENU_TILE,MENU_TILE,selected?MENU_SELECTED:MENU_PANEL);
        menu_outline(x,y,MENU_TILE,MENU_TILE,selected?MENU_SELECTED:MENU_BORDER);
        if(selected)menu_outline(x+2,y+2,MENU_TILE-4,MENU_TILE-4,MENU_TEXT);
        menu_icon(i,x+MENU_TILE/2,y+32);
        menu_center_text(x+MENU_TILE/2,y+69,menuList[i],selected?MENU_TEXT:MENU_INACTIVE,1);
    }
    lcd_fill_rect(0,218,320,22,MENU_PANEL);
    menu_center_text(160,220,"JOY / BT1,2: MOVE  BT4: SELECT",MENU_INACTIVE,1);
    menu_center_text(160,230,"BT3: SETTINGS",MENU_INACTIVE,1);
}

// Optional LCD driver hook. Returns one RGB565 pixel from the draw buffer,
// NOT from the physical LCD. Add the small driver helper to enable true zoom.
// Weak linkage keeps this file compatible with the previous LCD drivers.
extern uint16_t lcd_read_frame_pixel(int x, int y) __attribute__((weak));

static uint16_t launch_icon[MENU_ICON_H][MENU_ICON_W];

static int launch_lerp(int a, int b, int t)
{
    return a + (b-a)*t/1024;
}

// Nearest-neighbor scaling: merge adjacent pixels of the same color into
// rectangles to reduce draw calls (especially for large solid backgrounds).
static void launch_draw_scaled(int x, int y, int w, int h)
{
    for (int sy=0; sy<MENU_ICON_H; sy++) {
        int top = y + sy*h/MENU_ICON_H;
        int bottom = y + (sy+1)*h/MENU_ICON_H;
        for (int sx=0; sx<MENU_ICON_W;) {
            uint16_t color = launch_icon[sy][sx];
            int end = sx+1;
            while (end<MENU_ICON_W && launch_icon[sy][end]==color)
                end++;
            int left = x + sx*w/MENU_ICON_W;
            int right = x + end*w/MENU_ICON_W;
            lcd_fill_rect(left,top,right-left,bottom-top,color);
            sx=end;
        }
    }
}

static void launch_draw_frame(int i, int t, bool captured)
{
    // Start at the actual icon's position and expand to all four LCD edges.
    int x0 = MENU_X+(i%2)*MENU_STEP_X+MENU_TILE/2-MENU_ICON_W/2;
    int y0 = MENU_Y+(i/2)*MENU_STEP_Y+32-MENU_ICON_H/2;
    int x = launch_lerp(x0,0,t);
    int y = launch_lerp(y0,0,t);
    int right = launch_lerp(x0+MENU_ICON_W,320,t);
    int bottom = launch_lerp(y0+MENU_ICON_H,240,t);
    int w = right-x, h = bottom-y;

    if (t<1024) {
        draw_selector_frame();
        // Remove the old icon before drawing its moving/scaling copy.
        lcd_fill_rect(x0,y0,MENU_ICON_W,MENU_ICON_H,MENU_SELECTED);
    }

    if (captured) {
        launch_draw_scaled(x,y,w,h);
    } else {
        // Older drivers without framebuffer readback still get a launch
        // transition; the two icons with scale arguments also grow.
        lcd_fill_rect(x,y,w,h,menu_icon_fields[i]);
        int cx=x+w/2, cy=y+h/2;
        switch (i) {
            case 0: draw_ship_icon(cx,cy+1,2*h/MENU_ICON_H,0x07FF); break;
            case 1: delivery_draw_icon(cx,cy); break;
            case 2: foosball_draw_icon(cx,cy,23*h/MENU_ICON_H); break;
            case 3: chess_draw_icon(cx,cy); break;
        }
    }
}

static void menu_launch_animation(int i)
{
    // Ignore button events during the transition. IRQ-driven audio and
    // analog sampling continue; this animation runs only on the main core.
    uint32_t irq = save_and_disable_interrupts();
    buttons_enabled = false;
    lastPressed = 0;
    restore_interrupts(irq);

    bool captured = lcd_read_frame_pixel != NULL;
    if (captured) {
        int x0=MENU_X+(i%2)*MENU_STEP_X+MENU_TILE/2-MENU_ICON_W/2;
        int y0=MENU_Y+(i/2)*MENU_STEP_Y+32-MENU_ICON_H/2;
        // The selector is already drawn; capture only the selected icon.
        for (int y=0;y<MENU_ICON_H;y++)
            for (int x=0;x<MENU_ICON_W;x++)
                launch_icon[y][x]=lcd_read_frame_pixel(x0+x,y0+y);
    }

    uint64_t start = time_us_64();
    uint64_t next = start;
    for (;;) {
        uint64_t now = time_us_64();
        uint64_t age = now-start;
        if (age >= MENU_LAUNCH_MS*1000u) break;

        if (now >= next) {
            int t = (int)(age*1024u/(MENU_LAUNCH_MS*1000u));
            // Cubic ease-out: expand quickly, then settle into fullscreen.
            int remaining = 1024-t;
            t = 1024 - remaining*remaining/1024*remaining/1024;
            launch_draw_frame(i,t,captured);
            lcd_update();
            // Slow SPI panels skip missed frames instead of catching up.
            next = now+MENU_LAUNCH_FRAME_US;
        }
        lcd_pc_service();
        tight_loop_contents();
    }

    // Always render the exact fullscreen endpoint, even on slow displays.
    launch_draw_frame(i,1024,captured);
    lcd_update();
    uint64_t hold_until=time_us_64()+MENU_LAUNCH_HOLD_MS*1000u;
    while (time_us_64()<hold_until) {
        lcd_pc_service();
        tight_loop_contents();
    }

    // Re-arm only on release so the launch press cannot enter the game menu.
    irq = save_and_disable_interrupts();
    lastPressed=0;
    stable_buttons=raw_buttons=armed_buttons=0;
    uint32_t now=(uint32_t)time_us_64();
    for (unsigned b=0;b<5;b++) button_changed[b]=now;
    analogEventMask=analogReleaseMask=0;
    buttons_enabled=true;
    restore_interrupts(irq);
}

void printMenu()
{
    if(haptics_menu){print_haptics_menu();return;}
    draw_selector_frame();
    lcd_update();
}

// Joystick moves spatially within the grid; buttons retain previous/next.
static void selector_move_grid(int dx, int dy)
{
    if(screen!=SELECTOR||haptics_menu) return;
    int i=menuCurrentSelect-1;
    int x=i%2+dx,y=i/2+dy;
    if(x<0||x>1||y<0||y>1) return;
    int next=y*2+x+1;
    if(next>menuLength||next==menuCurrentSelect) return;
    menuCurrentSelect=next;
    audio_foosball_cue(AUDIO_FB_CLICK);
    printMenu();
}

void selectorMenu(const char **list, int listLength)
{
    uint32_t irq = save_and_disable_interrupts();
    buttons_enabled = false;
    restore_interrupts(irq);
    screen = SELECTOR;

    menuList = list;
    menuLength = listLength;
    menuCurrentSelect = 1;
    haptics_menu=false;

    audio_music_start_selector();
    printMenu();

    // Discard boot/previous-game events; arm buttons only after release.
    irq = save_and_disable_interrupts();
    lastPressed = 0;
    stable_buttons = raw_buttons = armed_buttons = 0;
    uint32_t now = (uint32_t)time_us_64();
    for (unsigned i = 0; i < 5; ++i) button_changed[i] = now;
    analogEventMask = analogReleaseMask = 0;
    buttons_enabled = true;
    restore_interrupts(irq);
}

void selector_update(int button)
{
    // Ignore queued selector input once a game has been opened.
    if (screen != SELECTOR) return;
    if(haptics_menu) {
        if(button==1) idle_rotation_enabled=!idle_rotation_enabled;
        else if(button==2) vibration_effects_enabled=!vibration_effects_enabled;
        else if(button==4) {
            background_music_enabled=!background_music_enabled;
            audio_music_set_enabled(background_music_enabled);
            if (background_music_enabled) audio_music_start_selector();
        }
        else if(button==3||button==5) haptics_menu=false;
        else return;
        vibration_set_preferences(idle_rotation_enabled,vibration_effects_enabled);
        audio_foosball_cue(AUDIO_FB_CLICK);
        printMenu();return;
    }
    if(button==3){haptics_menu=true;printMenu();return;}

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
        if (menuCurrentSelect<1 || menuCurrentSelect>NUM_GAMES ||
            menuCurrentSelect>menuLength) return;

        menu_launch_animation(menuCurrentSelect-1);
        audio_music_stop(); // Let the selected game choose its own music.
        // Timestamp AFTER animation so game timers start at the right time.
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

            case 4:
                screen = CHESS_MENU_SCREEN;
                chess_init(now_ms);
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


// Pixel assembly startup: Core 0 draws; Core 1 plays the existing audio cues.
// No images, extra framebuffer, floating-point math or new peripherals needed.
#define BOOT_FRAME_US 33333u
#define BOOT_DURATION_MS 2350u
#define BOOT_REVEAL_MS 1900u
#define BOOT_BG RGB565(20,12,29)
#define BOOT_TITLE RGB565(255,235,245)
#define BOOT_DIGITS RGB565(245,111,183)
#define BOOT_DIM RGB565(110,43,91)

typedef struct {
    int16_t sx,sy,cx,cy,tx,ty;
    uint16_t delay,duration;
    uint8_t size;
} BootPixel;

static BootPixel boot_pixels[224];
static unsigned boot_count;
static const uint8_t boot_glyphs[15][7]={
    {14,17,17,31,17,17,17}, /* A */
    {0,0,22,25,17,17,17}, /* n */
    {0,0,14,1,15,17,15}, /* a */
    {12,4,4,4,4,4,14}, /* l */
    {0,0,14,17,17,17,14}, /* o */
    {0,0,15,17,15,1,14}, /* g */
    {30,17,17,30,16,16,16}, /* P */
    {12,4,4,4,4,4,14}, /* l */
    {0,0,14,1,15,17,15}, /* a */
    {0,0,17,17,15,1,14}, /* y */
    {0,0,14,17,31,16,14}, /* e */
    {0,0,22,25,16,16,16}, /* r */
    {2,6,10,18,31,2,2}, /* 4 */
    {14,17,1,2,4,8,31}, /* 2 */
    {14,17,19,21,25,17,14}, /* 0 */
};

static uint32_t boot_hash(uint32_t n)
{
    n ^= n >> 16; n *= 0x7feb352du;
    n ^= n >> 15; n *= 0x846ca68bu;
    return n ^ (n >> 16);
}

static void boot_prepare(void)
{
    boot_count=0;
    for(unsigned g=0;g<15;g++) {
        int size=g<12?4:8;
        int x0=g<12?(320-(12*6-1)*4)/2+(int)g*24:
                   (320-(3*6-1)*8)/2+(int)(g-12)*48;
        int y0=g<12?72:112;
        for(int y=0;y<7;y++) for(int x=0;x<5;x++) {
            if(!(boot_glyphs[g][y] & (1u<<(4-x)))) continue;
            if(boot_count>=sizeof boot_pixels/sizeof boot_pixels[0]) return;
            uint32_t h=boot_hash(boot_count+1729u);
            BootPixel *p=&boot_pixels[boot_count++];
            p->size=(uint8_t)size;
            p->tx=(int16_t)(x0+x*size); p->ty=(int16_t)(y0+y*size);
            p->sx=(int16_t)((h>>8)%320u); p->sy=(int16_t)((h>>18)%240u);
            switch(h&3u) {
                case 0:p->sx=-12;break;
                case 1:p->sx=332;break;
                case 2:p->sy=-12;break;
                default:p->sy=252;break;
            }
            // Curved paths converge from all four edges.
            p->cx=(int16_t)((p->sx+p->tx)/2+(int)((h>>3)%141u)-70);
            p->cy=(int16_t)((p->sy+p->ty)/2+(int)((h>>12)%121u)-60);
            p->delay=(uint16_t)((h>>5)%350u+(g<12?0u:240u));
            p->duration=(uint16_t)(630u+(h>>16)%250u);
        }
    }
}

static int boot_lerp(int a,int b,int t)
{
    return a+(b-a)*t/1024;
}

static void boot_position(const BootPixel *p,uint32_t age,int *x,int *y)
{
    int t=age>=p->duration?1024:(int)(age*1024u/p->duration);
    // Cubic ease-out; quadratic Bezier interpolation, entirely integer.
    int left=1024-t;
    t=1024-(int)((int32_t)left*left/1024*left/1024);
    *x=boot_lerp(boot_lerp(p->sx,p->cx,t),boot_lerp(p->cx,p->tx,t),t);
    *y=boot_lerp(boot_lerp(p->sy,p->cy,t),boot_lerp(p->cy,p->ty,t),t);
}

static void boot_draw(uint32_t ms)
{
    if(ms>=BOOT_REVEAL_MS) {
        // Reveal the actual selector with a staggered 8x8 pixel dissolve.
        draw_selector_frame();
        uint32_t threshold=(ms-BOOT_REVEAL_MS)*256u/(BOOT_DURATION_MS-BOOT_REVEAL_MS);
        for(int y=0;y<240;y+=8) for(int x=0;x<320;x+=8) {
            uint32_t rank=boot_hash((uint32_t)(y*40+x/8)+830u)&255u;
            if(rank>=threshold) lcd_fill_rect(x,y,8,8,BOOT_BG);
        }
        return;
    }
    lcd_clear(BOOT_BG);
    // Fixed star field with a few moving glints, not a random redraw flicker.
    for(unsigned i=0;i<42;i++) {
        uint32_t h=boot_hash(i+984u);
        int x=(int)((h>>8)%320u),y=(int)((h>>19)%240u);
        lcd_fill_rect(x,y,1+(int)(h&1u),1,BOOT_DIM);
    }
    for(unsigned i=0;i<boot_count;i++) {
        const BootPixel *p=&boot_pixels[i];
        if(ms<p->delay) continue;
        uint32_t age=ms-p->delay;
        int x,y;
        boot_position(p,age,&x,&y);
        if(age<p->duration) {
            int tail_x,tail_y;
            boot_position(p,age>70u?age-70u:0u,&tail_x,&tail_y);
            lcd_line(tail_x,tail_y,x,y,BOOT_DIM);
            int size=2+(int)(age*p->size/p->duration)/2;
            lcd_fill_rect(x,y,size,size,(i&3u)?BOOT_DIGITS:BOOT_TITLE);
        } else {
            lcd_fill_rect(p->tx,p->ty,p->size,p->size,p->size==4?BOOT_TITLE:BOOT_DIGITS);
        }
    }
    if(ms>=1450u) {
        // A brief, moving gleam across the assembled logo; no full-screen flash.
        int sweep=(int)((ms-1450u)*340u/350u)-10;
        if(ms<1800u) for(unsigned i=0;i<boot_count;i++) {
            const BootPixel *p=&boot_pixels[i];
            if(abs(p->tx-sweep)<12) lcd_fill_rect(p->tx,p->ty,p->size,p->size,0xffff);
        }
        menu_center_text(160,188,"PORTABLE GAMING SYSTEM",BOOT_TITLE,1);
        menu_center_text(160,210,"POWERED BY RP2350",BOOT_DIM,1);
    }
    menu_center_text(160,22,"A N A L O G   /   D I G I T A L",BOOT_DIM,1);
}

static void boot_animation(void)
{
    boot_prepare();
    // Prepare the real selector for the final dissolve, but don't launch it.
    menuList=gameList; menuLength=NUM_GAMES; menuCurrentSelect=1;
    haptics_menu=false;
    // Use the existing debouncer to allow a deliberate press to skip the intro.
    uint32_t irq=save_and_disable_interrupts();
    lastPressed=0;
    stable_buttons=raw_buttons=armed_buttons=0;
    uint32_t now=(uint32_t)time_us_64();
    for(unsigned i=0;i<5;i++) button_changed[i]=now;
    buttons_enabled=true;
    restore_interrupts(irq);
    uint64_t start=time_us_64(), next=start;
    bool chime=false;
    for(;;) {
        uint64_t now_us=time_us_64();
        uint32_t ms=(uint32_t)((now_us-start)/1000u);
        if(lastPressed||ms>=BOOT_DURATION_MS) break;
        if(ms>=1450u&&!chime) {
            audio_foosball_cue(AUDIO_FB_CONNECTED); // Existing ascending C/E/G SFX.
            chime=true;
        }
        if(now_us>=next) {
            boot_draw(ms);
            lcd_update();
            // Don't attempt to catch up with missed frames on a slower panel.
            next=now_us+BOOT_FRAME_US;
        }
        lcd_pc_service();
        tight_loop_contents();
    }
    // selectorMenu() clears any queued skip press and waits for release.
}

int main()
{
    stdio_init_all();
    lcd_init();
    pb_init();
    game_uart_init();
    analog_init();
    audio_init();
    boot_animation();
    game_timer_init();

    // Force the first selector frame to overwrite every startup pixel.
    lcd_force_full_refresh();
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

            if(screen==SELECTOR && button==0)
            {
                int dx=0,dy=0;
                if(analog.activated & (1u << JOY_X_CHANNEL))
                    dx=(analog.delta[JOY_X_CHANNEL]>0)-(analog.delta[JOY_X_CHANNEL]<0);
                if(analog.activated & (1u << JOY_Y_CHANNEL))
                    dy=(analog.delta[JOY_Y_CHANNEL]>0)-(analog.delta[JOY_Y_CHANNEL]<0);
                if(dx||dy) selector_move_grid(dx,dy);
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
            case CHESS_MENU_SCREEN:
                if (chess_update(now_ms))
                    screen = SELECTOR;
                break;
        }

        tight_loop_contents();
    }
}