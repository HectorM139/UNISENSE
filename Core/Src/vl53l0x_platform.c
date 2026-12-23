#include "main.h"
#include "vl53l0x_platform.h"

extern I2C_HandleTypeDef hi2c1;

#define VL53L0X_I2C_TIMEOUT_MS 50U

VL53L0X_Error VL53L0X_WriteMulti(VL53L0X_DEV dev, uint8_t index,
                                 uint8_t *data, uint32_t count)
{
    if (count == 0U || count > UINT16_MAX)
        return VL53L0X_ERROR_INVALID_PARAMS;

    /* I2cDevAddr is already shifted for STM32 HAL (0x52). */
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(
        &hi2c1, dev->I2cDevAddr, index, I2C_MEMADD_SIZE_8BIT,
        data, (uint16_t)count, VL53L0X_I2C_TIMEOUT_MS);
    return status == HAL_OK ? VL53L0X_ERROR_NONE
                            : VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_ReadMulti(VL53L0X_DEV dev, uint8_t index,
                                uint8_t *data, uint32_t count)
{
    if (count == 0U || count > UINT16_MAX)
        return VL53L0X_ERROR_INVALID_PARAMS;

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        &hi2c1, dev->I2cDevAddr, index, I2C_MEMADD_SIZE_8BIT,
        data, (uint16_t)count, VL53L0X_I2C_TIMEOUT_MS);
    return status == HAL_OK ? VL53L0X_ERROR_NONE
                            : VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_WrByte(VL53L0X_DEV dev, uint8_t index, uint8_t data)
{
    return VL53L0X_WriteMulti(dev, index, &data, 1);
}

VL53L0X_Error VL53L0X_WrWord(VL53L0X_DEV dev, uint8_t index, uint16_t data)
{
    uint8_t bytes[] = { (uint8_t)(data >> 8), (uint8_t)data };
    return VL53L0X_WriteMulti(dev, index, bytes, sizeof bytes);
}

VL53L0X_Error VL53L0X_WrDWord(VL53L0X_DEV dev, uint8_t index, uint32_t data)
{
    uint8_t bytes[] = {
        (uint8_t)(data >> 24), (uint8_t)(data >> 16),
        (uint8_t)(data >> 8), (uint8_t)data
    };
    return VL53L0X_WriteMulti(dev, index, bytes, sizeof bytes);
}

VL53L0X_Error VL53L0X_RdByte(VL53L0X_DEV dev, uint8_t index, uint8_t *data)
{
    return VL53L0X_ReadMulti(dev, index, data, 1);
}

VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV dev, uint8_t index, uint16_t *data)
{
    uint8_t bytes[2];
    VL53L0X_Error status = VL53L0X_ReadMulti(dev, index, bytes, sizeof bytes);
    if (status == VL53L0X_ERROR_NONE)
        *data = (uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
    return status;
}

VL53L0X_Error VL53L0X_RdDWord(VL53L0X_DEV dev, uint8_t index, uint32_t *data)
{
    uint8_t bytes[4];
    VL53L0X_Error status = VL53L0X_ReadMulti(dev, index, bytes, sizeof bytes);
    if (status == VL53L0X_ERROR_NONE)
        *data = ((uint32_t)bytes[0] << 24) | ((uint32_t)bytes[1] << 16)
              | ((uint32_t)bytes[2] << 8) | bytes[3];
    return status;
}

VL53L0X_Error VL53L0X_UpdateByte(VL53L0X_DEV dev, uint8_t index,
                                 uint8_t and_mask, uint8_t or_mask)
{
    uint8_t data;
    VL53L0X_Error status = VL53L0X_RdByte(dev, index, &data);
    if (status != VL53L0X_ERROR_NONE)
        return status;

    return VL53L0X_WrByte(dev, index, (uint8_t)((data & and_mask) | or_mask));
}

VL53L0X_Error VL53L0X_PollingDelay(VL53L0X_DEV dev)
{
    (void)dev;
    HAL_Delay(1);
    return VL53L0X_ERROR_NONE;
}
