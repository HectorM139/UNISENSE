/*
 * lis3mdl.h
 *
 *  Created on: Dec 10, 2026
 *      Author: hector
 */

#ifndef INC_LIS3MDL_H_
#define INC_LIS3MDL_H_


#include "stm32h7xx_hal.h"

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} LIS3MDL_Sample;

HAL_StatusTypeDef LIS3MDL_Init(SPI_HandleTypeDef *bus);
HAL_StatusTypeDef LIS3MDL_Read(SPI_HandleTypeDef *bus, LIS3MDL_Sample *sample);


#endif /* INC_LIS3MDL_H_ */
