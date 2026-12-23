/*
 * pmw3901.c
 *
 *  Created on: Dec 11, 2026
 *      Author: hector
 */


#include "pmw3901.h"
#include "main.h"

static void DelayUs(uint32_t us){

    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * (SystemCoreClock / 1000000U);
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {
    }
}

static void Select(GPIO_PinState state){

    HAL_GPIO_WritePin(PMW3901_CS_GPIO_Port, PMW3901_CS_Pin, state);
}

static HAL_StatusTypeDef Transfer(SPI_HandleTypeDef *bus, uint8_t command, uint8_t *value){

    Select(GPIO_PIN_RESET);
    DelayUs(50);

    HAL_StatusTypeDef status = HAL_SPI_Transmit(bus, &command, 1, 5);

    if (status == HAL_OK) {
        if ((command & 0x80U) != 0U) {
            status = HAL_SPI_Transmit(bus, value, 1, 5);
        } else {
            DelayUs(50);
            uint8_t dummy = 0;
            status = HAL_SPI_TransmitReceive(bus, &dummy, value, 1, 5);
        }
    }

    DelayUs(100);
    Select(GPIO_PIN_SET);
    DelayUs(200);
    return status;
}

static HAL_StatusTypeDef Setup(SPI_HandleTypeDef *bus){

    static const uint8_t config[][2] = {
        {0x7F,0x00}, {0x61,0xAD}, {0x7F,0x03}, {0x40,0x00},
        {0x7F,0x05}, {0x41,0xB3}, {0x43,0xF1}, {0x45,0x14},
        {0x5B,0x32}, {0x5F,0x34}, {0x7B,0x08}, {0x7F,0x06},
        {0x44,0x1B}, {0x40,0xBF}, {0x4E,0x3F}, {0x7F,0x08},
        {0x65,0x20}, {0x6A,0x18}, {0x7F,0x09}, {0x4F,0xAF},
        {0x5F,0x40}, {0x48,0x80}, {0x49,0x80}, {0x57,0x77},
        {0x60,0x78}, {0x61,0x78}, {0x62,0x08}, {0x63,0x50},
        {0x7F,0x0A}, {0x45,0x60}, {0x7F,0x00}, {0x4D,0x11},
        {0x55,0x80}, {0x74,0x1F}, {0x75,0x1F}, {0x4A,0x78},
        {0x4B,0x78}, {0x44,0x08}, {0x45,0x50}, {0x64,0xFF},
        {0x65,0x1F}, {0x7F,0x14}, {0x65,0x60}, {0x66,0x08},
        {0x63,0x78}, {0x7F,0x15}, {0x48,0x58}, {0x7F,0x07},
        {0x41,0x0D}, {0x43,0x14}, {0x4B,0x0E}, {0x45,0x0F},
        {0x44,0x42}, {0x4C,0x80}, {0x7F,0x10}, {0x5B,0x02},
        {0x7F,0x07}, {0x40,0x41}, {0x70,0x00},
        {0x32,0x44}, {0x7F,0x07}, {0x40,0x40}, {0x7F,0x06},
        {0x62,0xF0}, {0x63,0x00}, {0x7F,0x0D}, {0x48,0xC0},
        {0x6F,0xD5}, {0x7F,0x00}, {0x5B,0xA0}, {0x4E,0xA8},
        {0x5A,0x50}, {0x40,0x80}
    };

    Select(GPIO_PIN_SET);
    HAL_Delay(1);
    Select(GPIO_PIN_RESET);
    HAL_Delay(1);
    Select(GPIO_PIN_SET);
    HAL_Delay(1);

    uint8_t data = 0x5A;
    HAL_StatusTypeDef status = Transfer(bus, 0xBA, &data);

    if (status != HAL_OK) {
        return status;
    }
    HAL_Delay(5);

    uint8_t id, inverse_id;
    if (Transfer(bus, 0x00, &id) != HAL_OK || id != 0x49 || Transfer(bus, 0x5F, &inverse_id) != HAL_OK || inverse_id != 0xB6) {
        return HAL_ERROR;
    }

    for (uint8_t reg = 0x02; reg <= 0x06; ++reg) {
        status = Transfer(bus, reg, &data);
        if (status != HAL_OK) {
            return status;
        }
    }
    HAL_Delay(1);

    for (unsigned i = 0; i < sizeof config / sizeof config[0]; ++i) {
        if (i == 59U) {
            HAL_Delay(100);
        }
        data = config[i][1];
        status = Transfer(bus, config[i][0] | 0x80U, &data);
        if (status != HAL_OK) {
            return status;
        }
    }
    return HAL_OK;
}

static HAL_StatusTypeDef ReadMotion(SPI_HandleTypeDef *bus, PMW3901_Sample *sample){

    uint8_t data[5];
    for (unsigned i = 0; i < sizeof data; ++i) {
        HAL_StatusTypeDef status = Transfer(bus, (uint8_t)(0x02U + i), &data[i]);
        if (status != HAL_OK) {
            return status;
        }
    }

    sample->dx = (int16_t)((uint16_t)data[1] | ((uint16_t)data[2] << 8));
    sample->dy = (int16_t)((uint16_t)data[3] | ((uint16_t)data[4] << 8));
    return HAL_OK;
}

static HAL_StatusTypeDef Run(SPI_HandleTypeDef *bus, PMW3901_Sample *sample)
{
    SPI_InitTypeDef saved = bus->Init;
    bus->Init.CLKPolarity = SPI_POLARITY_HIGH;
    bus->Init.CLKPhase = SPI_PHASE_2EDGE;

    HAL_StatusTypeDef status = HAL_SPI_Init(bus);
    if (status == HAL_OK) {
        status = sample ? ReadMotion(bus, sample) : Setup(bus);
    }

    bus->Init = saved;
    HAL_StatusTypeDef restored = HAL_SPI_Init(bus);
    return restored == HAL_OK ? status : restored;
}

HAL_StatusTypeDef PMW3901_Init(SPI_HandleTypeDef *bus)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    return Run(bus, NULL);
}

HAL_StatusTypeDef PMW3901_Read(SPI_HandleTypeDef *bus, PMW3901_Sample *sample)
{
    return Run(bus, sample);
}
