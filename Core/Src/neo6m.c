/*
 * neo6m.c
 *
 *  Created on: Dec 10, 2026
 *      Author: hector
 */


#include "neo6m.h"

static UART_HandleTypeDef *gps_uart;
static uint8_t rx_byte;
static uint8_t rx_buffer[256];
static volatile uint8_t head;
static volatile uint8_t tail;

volatile uint32_t gps_bytes;
volatile uint32_t gps_lines;
volatile char gps_sentence[96];


HAL_StatusTypeDef NEO6M_Init(UART_HandleTypeDef *uart){

    gps_uart = uart;
    return HAL_UART_Receive_IT(uart, &rx_byte, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart){

    if (uart != gps_uart) {
        return;
    }

    ++gps_bytes;
    uint8_t next = (uint8_t)(head + 1U);
    if (next != tail) {
        rx_buffer[head] = rx_byte;
        head = next;
    }

    (void)HAL_UART_Receive_IT(uart, &rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart){

    if (uart == gps_uart && uart->RxState == HAL_UART_STATE_READY) {
        (void)HAL_UART_Receive_IT(uart, &rx_byte, 1);
    }
}

void NEO6M_Poll(void){

    static char line[sizeof gps_sentence];
    static unsigned length;

    for (unsigned i = 0; i < 32U && tail != head; ++i) {

        char ch = (char)rx_buffer[tail];
        tail = (uint8_t)(tail + 1U);

        if (ch == '$') {
            line[0] = ch;
            length = 1;

        } else if (ch == '\n' && length > 0U) {

            for (unsigned j = 0; j < length; ++j) {
                gps_sentence[j] = line[j];
            }

            gps_sentence[length] = '\0';
            ++gps_lines;
            length = 0;

        } else if (ch != '\r' && length > 0U) {
            if (length < sizeof line - 1U) {
                line[length++] = ch;
            } else {
                length = 0;
            }
        }
    }
}
