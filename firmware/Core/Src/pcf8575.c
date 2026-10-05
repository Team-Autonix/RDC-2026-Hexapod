#include "pcf8575.h"

HAL_StatusTypeDef PCF8575_Init(PCF8575_HandleTypeDef *pcf)
{
    pcf->port_state = 0xFFFF;  // All pins HIGH (input)
    return HAL_I2C_Master_Transmit(pcf->hi2c, (pcf->address << 1),
                                  (uint8_t*)&pcf->port_state, 2, HAL_MAX_DELAY);
}

HAL_StatusTypeDef PCF8575_WriteAll(PCF8575_HandleTypeDef *pcf, uint16_t value)
{
    pcf->port_state = value;
    uint8_t data[2];
    data[0] = value & 0xFF;       // Low byte
    data[1] = (value >> 8) & 0xFF; // High byte
    return HAL_I2C_Master_Transmit(pcf->hi2c, (pcf->address << 1), data, 2, HAL_MAX_DELAY);
}

HAL_StatusTypeDef PCF8575_WritePin(PCF8575_HandleTypeDef *pcf, uint8_t pin, uint8_t value)
{
    if (pin > 15) return HAL_ERROR;

    if (value) pcf->port_state |= (1 << pin);
    else pcf->port_state &= ~(1 << pin);

    return PCF8575_WriteAll(pcf, pcf->port_state);
}

HAL_StatusTypeDef PCF8575_ReadAll(PCF8575_HandleTypeDef *pcf, uint16_t *value)
{
    uint8_t data[2];
    HAL_StatusTypeDef status = HAL_I2C_Master_Receive(pcf->hi2c, (pcf->address << 1), data, 2, HAL_MAX_DELAY);
    if (status == HAL_OK)
    {
        *value = data[0] | (data[1] << 8);
        pcf->port_state = *value;  // Keep local copy
    }
    return status;
}

HAL_StatusTypeDef PCF8575_ReadPin(PCF8575_HandleTypeDef *pcf, uint8_t pin, uint8_t *value)
{
    if (pin > 15) return HAL_ERROR;

    uint16_t port;
    if (PCF8575_ReadAll(pcf, &port) != HAL_OK) return HAL_ERROR;

    *value = (port >> pin) & 0x01;
    return HAL_OK;
}
