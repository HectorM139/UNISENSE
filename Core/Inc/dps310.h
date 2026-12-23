/*
 * dps310.h
 *
 *  Created on: Dec 10, 2026
 *      Author: hector
 */

#ifndef INC_DPS310_H_
#define INC_DPS310_H_



#include "stm32h7xx_hal.h"

typedef struct {
    int32_t pressure_raw;
    int32_t temperature_raw;
} DPS310_Sample;

HAL_StatusTypeDef DPS310_Init(I2C_HandleTypeDef *bus);
HAL_StatusTypeDef DPS310_Read(I2C_HandleTypeDef *bus, DPS310_Sample *sample);



#endif /* INC_DPS310_H_ */
