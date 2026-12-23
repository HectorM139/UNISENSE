/*
 * neo6m.h
 *
 *  Created on: Dec 10, 2026
 *      Author: hector
 */

#ifndef INC_NEO6M_H_
#define INC_NEO6M_H_

#include "stm32h7xx_hal.h"


extern volatile uint32_t gps_bytes;
extern volatile uint32_t gps_lines;
extern volatile char gps_sentence[96];

HAL_StatusTypeDef NEO6M_Init(UART_HandleTypeDef *uart);
void NEO6M_Poll(void);


#endif /* INC_NEO6M_H_ */
