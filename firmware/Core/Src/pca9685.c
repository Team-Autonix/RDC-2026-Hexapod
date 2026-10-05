/*
 * pca9685.c
 *
 *  Created on: Mar 18, 2026
 *      Author: lenovo
 */

#include "pca9685.h"
#include <math.h>

static void PCA9685_Write(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t data)
{
    HAL_I2C_Mem_Write(hi2c, PCA9685_ADDR, reg, 1, &data, 1, HAL_MAX_DELAY);
}

static uint8_t PCA9685_Read(I2C_HandleTypeDef *hi2c, uint8_t reg)
{
    uint8_t data;
    HAL_I2C_Mem_Read(hi2c, PCA9685_ADDR, reg, 1, &data, 1, HAL_MAX_DELAY);
    return data;
}

// Init
void PCA9685_Init(I2C_HandleTypeDef *hi2c)
{
    PCA9685_Write(hi2c, MODE1, 0x00); // Normal mode
    HAL_Delay(10);

    PCA9685_SetPWMFreq(hi2c, 50); // Servo frequency (50 Hz)
}

// Set PWM frequency
void PCA9685_SetPWMFreq(I2C_HandleTypeDef *hi2c, float freq)
{
    float prescaleval = 25000000.0; // 25MHz
    prescaleval /= 4096.0;
    prescaleval /= freq;
    prescaleval -= 1.0;

    uint8_t prescale = (uint8_t)(prescaleval + 0.5);

    uint8_t oldmode = PCA9685_Read(hi2c, MODE1);
    uint8_t sleep = (oldmode & 0x7F) | 0x10;

    PCA9685_Write(hi2c, MODE1, sleep);
    PCA9685_Write(hi2c, PRESCALE, prescale);
    PCA9685_Write(hi2c, MODE1, oldmode);

    HAL_Delay(5);
    PCA9685_Write(hi2c, MODE1, oldmode | 0xA1);
}

// Set PWM for channel
void PCA9685_SetPWM(I2C_HandleTypeDef *hi2c, uint8_t channel, uint16_t on, uint16_t off)
{
    uint8_t data[4];

    data[0] = on & 0xFF;
    data[1] = on >> 8;
    data[2] = off & 0xFF;
    data[3] = off >> 8;

    HAL_I2C_Mem_Write(hi2c,
                      PCA9685_ADDR,
                      LED0_ON_L + 4 * channel,
                      1,
                      data,
                      4,
                      HAL_MAX_DELAY);
}

// Servo control (0°–180°)
void PCA9685_SetServoAngle(I2C_HandleTypeDef *hi2c, uint8_t channel, float angle)
{
    // Map angle to pulse (500us–2500us)
    float pulse_us = 500.0 + (angle / 180.0) * 2000.0;

    // Convert to 12-bit value (4096 steps, 20ms period)
    float tick = (pulse_us / 20000.0) * 4096.0;

    PCA9685_SetPWM(hi2c, channel, 0, (uint16_t)tick);
}


