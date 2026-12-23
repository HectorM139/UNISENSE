/*
 * pmw3901.h
 *
 *  Created on: Dec 11, 2026
 *      Author: hector
 */

#ifndef INC_PMW3901_H_
#define INC_PMW3901_H_



#include "stm32h7xx_hal.h"

typedef struct {
    int16_t dx;
    int16_t dy;
} PMW3901_Sample;

HAL_StatusTypeDef PMW3901_Init(SPI_HandleTypeDef *bus);
HAL_StatusTypeDef PMW3901_Read(SPI_HandleTypeDef *bus, PMW3901_Sample *sample);



#endif /* INC_PMW3901_H_ */
