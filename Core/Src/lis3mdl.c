/*
 * lis3mdl.c
 *
 *  Created on: Dec 10, 2026
 *      Author: hector
 */


#include "lis3mdl.h"
#include "main.h"

static HAL_StatusTypeDef Transfer(SPI_HandleTypeDef *bus, uint8_t *tx, uint8_t *rx, uint16_t size){

    HAL_GPIO_WritePin(LIS3MDL_CS_GPIO_Port, LIS3MDL_CS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(bus, tx, rx, size, 5);
    HAL_GPIO_WritePin(LIS3MDL_CS_GPIO_Port, LIS3MDL_CS_Pin, GPIO_PIN_SET);
    return status;

}


volatile uint8_t mag_id;
volatile uint8_t mag_ctrl3;

HAL_StatusTypeDef LIS3MDL_Init(SPI_HandleTypeDef *bus){

    // CTRL_REG1–5: 10 Hz, ±4 gauss, continuous mode, BDU enabled.
    uint8_t tx[] = {0x60, 0x70, 0x00, 0x00, 0x0C, 0x40};
    uint8_t rx[sizeof tx];
    //return Transfer(bus, tx, rx, sizeof tx);
    HAL_StatusTypeDef status = Transfer(bus, tx, rx, sizeof tx);
    if (status != HAL_OK) {
        return status;
    }

    uint8_t cmd[2] = {0x8F, 0};
    uint8_t reply[2];
    status = Transfer(bus, cmd, reply, sizeof cmd);
    if (status != HAL_OK) {
        return status;
    }
    mag_id = reply[1];

    cmd[0] = 0xA2;
    status = Transfer(bus, cmd, reply, sizeof cmd);
    if (status == HAL_OK) {
        mag_ctrl3 = reply[1];
    }
    return status;
}


static int16_t ReadLE16(const uint8_t *data){

    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}


HAL_StatusTypeDef LIS3MDL_Read(SPI_HandleTypeDef *bus, LIS3MDL_Sample *sample){

    uint8_t status_tx[] = {0xA7, 0};
    uint8_t status_rx[2];
    HAL_StatusTypeDef status = Transfer(bus, status_tx, status_rx, 2);

    if (status != HAL_OK) {
        return status;
    }

    if ((status_rx[1] & 0x08U) == 0U) {
        return HAL_BUSY;
    }

    uint8_t tx[7] = {0xE8};  // Read six bytes starting at OUT_X_L.
    uint8_t rx[7];
    status = Transfer(bus, tx, rx, sizeof tx);

    if (status == HAL_OK) {
        sample->x = ReadLE16(&rx[1]);
        sample->y = ReadLE16(&rx[3]);
        sample->z = ReadLE16(&rx[5]);
    }

    return status;
}
