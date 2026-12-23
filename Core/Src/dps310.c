/*
 * dps310.c
 *
 *  Created on: Dec 10, 2026
 *      Author: hector
 */


#include "dps310.h"
#define DPS310_ADDR (0x77U << 1)


static HAL_StatusTypeDef Read(I2C_HandleTypeDef *bus, uint8_t reg, uint8_t *data, uint16_t length){

    return HAL_I2C_Mem_Read(bus, DPS310_ADDR, reg, I2C_MEMADD_SIZE_8BIT, data, length, 10);

}

HAL_StatusTypeDef DPS310_Init(I2C_HandleTypeDef *bus){

    uint8_t state;
    uint32_t start = HAL_GetTick();

    do {
        HAL_StatusTypeDef status = Read(bus, 0x08, &state, 1);

        if (status != HAL_OK) {
            return status;
        }

        if (HAL_GetTick() - start >= 100U) {
            return HAL_TIMEOUT;
        }

    } while ((state & 0xC0U) != 0xC0U);

    uint8_t source;
    HAL_StatusTypeDef status = Read(bus, 0x28, &source, 1);

    if (status != HAL_OK) {
        return status;
    }

    // Pressure and temperature at 4 Hz, single-sample precision.
    uint8_t config[] = {0x20, (uint8_t)((source & 0x80U) | 0x20U), 0x07};
    return HAL_I2C_Mem_Write(bus, DPS310_ADDR, 0x06, I2C_MEMADD_SIZE_8BIT, config, sizeof config, 10);

}

static int32_t ReadSigned24(const uint8_t *data){

    int32_t value = ((int32_t)data[0] << 16) |
                    ((int32_t)data[1] << 8) | data[2];
    return value >= 0x800000 ? value - 0x1000000 : value;

}

HAL_StatusTypeDef DPS310_Read(I2C_HandleTypeDef *bus, DPS310_Sample *sample){

    uint8_t state;
    HAL_StatusTypeDef status = Read(bus, 0x08, &state, 1);

    if (status != HAL_OK) {
        return status;
    }

    if ((state & 0x30U) != 0x30U) {
        return HAL_BUSY;
    }

    uint8_t data[6];
    status = Read(bus, 0x00, data, sizeof data);

    if (status == HAL_OK) {
        sample->pressure_raw = ReadSigned24(data);
        sample->temperature_raw = ReadSigned24(data + 3);
    }

    return status;

}
