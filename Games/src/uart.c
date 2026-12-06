#include "console.h"
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/irq.h"
#include "hardware/sync.h"

#define UART_ID      uart1
#define UART_BAUD    115200
#define UART_TX_PIN  4
#define UART_RX_PIN  5

#define UART_RX_SIZE 2048u

static uint8_t uart_rx_buffer[UART_RX_SIZE];

static volatile uint32_t rx_head = 0;
static volatile uint32_t rx_tail = 0;
static volatile uint32_t rx_dropped = 0;

// UART receive interrupt
static void uart_rx_isr(void)
{
    while (uart_is_readable(UART_ID))
    {
        uint8_t byte = (uint8_t)uart_getc(UART_ID);

        if (rx_head - rx_tail < UART_RX_SIZE)
        {
            uart_rx_buffer[rx_head % UART_RX_SIZE] = byte;
            rx_head++;
        }
        else
        {
            rx_dropped++;
        }
    }
}

// Initialize hardware UART
void game_uart_init(void)
{
    uart_init(UART_ID, UART_BAUD);

    gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(UART_RX_PIN, GPIO_FUNC_UART);

    gpio_pull_up(UART_RX_PIN);

    uart_set_hw_flow(UART_ID, false, false);
    uart_set_format(UART_ID, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(UART_ID, true);

    rx_head = 0;
    rx_tail = 0;
    rx_dropped = 0;

    // Configure receive interrupt
    irq_set_exclusive_handler(UART1_IRQ, uart_rx_isr);
    irq_set_enabled(UART1_IRQ, true);

    uart_set_irqs_enabled(UART_ID, true, false);
}

// Non-blocking transmission
bool uart_send(uint8_t byte)
{
    if (!uart_is_writable(UART_ID))
        return false;

    uart_putc_raw(UART_ID, (char)byte);

    return true;
}

// Check software receive buffer
bool uart_available(void)
{
    return rx_head != rx_tail;
}

// Non-blocking reception
int uart_receive(void)
{
    uint32_t flags = save_and_disable_interrupts();

    int value = -1;

    if (rx_head != rx_tail)
    {
        value = uart_rx_buffer[rx_tail % UART_RX_SIZE];
        rx_tail++;
    }

    restore_interrupts(flags);

    return value;
}