/*
 * pca9685.h
 *
 *  Created on: Mar 18, 2026
 *      Author: lenovo
 */

#ifndef INC_PCA9685_H_
#define INC_PCA9685_H_


#include "stm32f4xx_hal.h"   // change based on your MCU

// Default I2C address (A0–A5 = GND)
#define PCA9685_ADDR        (0x40 << 1)

// Registers
#define MODE1               0x00
#define MODE2               0x01
#define PRESCALE            0xFE

#define LED0_ON_L           0x06

// API
void PCA9685_Init(I2C_HandleTypeDef *hi2c);
void PCA9685_SetPWMFreq(I2C_HandleTypeDef *hi2c, float freq);
void PCA9685_SetPWM(I2C_HandleTypeDef *hi2c, uint8_t channel, uint16_t on, uint16_t off);

// Servo helper
void PCA9685_SetServoAngle(I2C_HandleTypeDef *hi2c, uint8_t channel, float angle);


#endif /* INC_PCA9685_H_ */
