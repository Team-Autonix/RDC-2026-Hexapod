/*
 * mpu6050.h
 *
 * Created on: Nov 13, 2019
 * Author: Bulanov Konstantin  (original library, GPL-3.0)
 *
 * Modified: works with any existing I2C handle (e.g. hi2c2 shared with the
 * SSD1306 OLED). No dependency on the CubeMX-generated "i2c.h" any more.
 */

#ifndef INC_MPU6050_H_
#define INC_MPU6050_H_

#include <stdint.h>
#include "main.h"   /* pulls in stm32f4xx_hal.h and the HAL I2C types */

/*
 * 8-bit (already shifted) I2C address used by the HAL.
 *   AD0 pin low / floating  -> 7-bit 0x68 -> 0xD0
 *   AD0 pin high            -> 7-bit 0x69 -> 0xD2
 * Your I2C_Scan() prints the 7-bit address; shift it left by 1 here.
 */
#ifndef MPU6050_ADDR
#define MPU6050_ADDR (0x68 << 1)
#endif

// MPU6050 structure
typedef struct
{
    int16_t Accel_X_RAW;
    int16_t Accel_Y_RAW;
    int16_t Accel_Z_RAW;
    double Ax;
    double Ay;
    double Az;

    int16_t Gyro_X_RAW;
    int16_t Gyro_Y_RAW;
    int16_t Gyro_Z_RAW;
    double Gx;
    double Gy;
    double Gz;

    float Temperature;

    double KalmanAngleX;
    double KalmanAngleY;
} MPU6050_t;

// Kalman structure
typedef struct
{
    double Q_angle;
    double Q_bias;
    double R_measure;
    double angle;
    double bias;
    double P[2][2];
} Kalman_t;

/* Returns 0 on success, 1 if the sensor did not answer / wrong WHO_AM_I. */
uint8_t MPU6050_Init(I2C_HandleTypeDef *I2Cx);

/* The read functions return HAL_OK on success. Existing code that ignores the
 * return value keeps working unchanged. On failure the struct is not touched. */
HAL_StatusTypeDef MPU6050_Read_Accel(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct);
HAL_StatusTypeDef MPU6050_Read_Gyro(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct);
HAL_StatusTypeDef MPU6050_Read_Temp(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct);
HAL_StatusTypeDef MPU6050_Read_All(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct);

double Kalman_getAngle(Kalman_t *Kalman, double newAngle, double newRate, double dt);

#endif /* INC_MPU6050_H_ */
