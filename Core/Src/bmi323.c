/*
 * bmi323.c
 *
 *  Created on: Dec 10, 2026
 *      Author: hector
 */


#include "bmi323.h"

#define BMI323_ADDR (0x68U << 1)  // Use 0x69 if SDO is high.


HAL_StatusTypeDef BMI323_Init(I2C_HandleTypeDef *bus){

    uint8_t accel[] = {0x28, 0x40};
    uint8_t gyro[] = {0x48, 0x40};

    HAL_Delay(10);
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(
        bus, BMI323_ADDR, 0x20, I2C_MEMADD_SIZE_8BIT,
        accel, sizeof accel, 10);

    if (status != HAL_OK) {
        return status;
    }

    return HAL_I2C_Mem_Write(
        bus, BMI323_ADDR, 0x21, I2C_MEMADD_SIZE_8BIT,
        gyro, sizeof gyro, 10);
}


static int16_t ReadLE16(const uint8_t *data){
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

HAL_StatusTypeDef BMI323_Read(I2C_HandleTypeDef *bus, BMI323_Sample *sample){

    uint8_t data[14];  // Two dummy bytes followed by six readings.
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        bus, BMI323_ADDR, 0x03, I2C_MEMADD_SIZE_8BIT,
        data, sizeof data, 10);

    if (status == HAL_OK) {
        for (unsigned axis = 0; axis < 3; ++axis) {
            sample->accel[axis] = ReadLE16(&data[2 + 2 * axis]);
            sample->gyro[axis] = ReadLE16(&data[8 + 2 * axis]);
        }
    }

    return status;
}
