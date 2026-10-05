/*
 * pcf8575.h
 *
 *  Created on: Mar 13, 2026
 *      Author: lenovo
 */

#ifndef INC_PCF8575_H_
#define INC_PCF8575_H_



#include "stm32f4xx_hal.h"   // Change according to your STM32 series
#include <stdint.h>

typedef struct {
    I2C_HandleTypeDef *hi2c;   // STM32 I2C handle
    uint8_t address;            // 7-bit I2C address of PCF8575
    uint16_t port_state;        // Keep track of current pin states
} PCF8575_HandleTypeDef;

// Initialize the PCF8575 (sets all pins HIGH by default)
HAL_StatusTypeDef PCF8575_Init(PCF8575_HandleTypeDef *pcf);

// Write all 16 pins at once
HAL_StatusTypeDef PCF8575_WriteAll(PCF8575_HandleTypeDef *pcf, uint16_t value);

// Write a single pin (0–15)
HAL_StatusTypeDef PCF8575_WritePin(PCF8575_HandleTypeDef *pcf, uint8_t pin, uint8_t value);

// Read all 16 pins
HAL_StatusTypeDef PCF8575_ReadAll(PCF8575_HandleTypeDef *pcf, uint16_t *value);

// Read a single pin
HAL_StatusTypeDef PCF8575_ReadPin(PCF8575_HandleTypeDef *pcf, uint8_t pin, uint8_t *value);





#endif /* INC_PCF8575_H_ */
