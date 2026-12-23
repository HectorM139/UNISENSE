/*
 * bmi323.h
 *
 *  Created on: Dec 10, 2026
 *      Author: hector
 */

#ifndef INC_BMI323_H_
#define INC_BMI323_H_


#include "stm32h7xx_hal.h"

typedef struct {
    int16_t accel[3];
    int16_t gyro[3];
} BMI323_Sample;

HAL_StatusTypeDef BMI323_Init(I2C_HandleTypeDef *bus);
HAL_StatusTypeDef BMI323_Read(I2C_HandleTypeDef *bus, BMI323_Sample *sample);



#endif /* INC_BMI323_H_ */
