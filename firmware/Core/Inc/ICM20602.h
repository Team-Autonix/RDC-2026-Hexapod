#ifndef ICM20602_H
#define ICM20602_H

#include "main.h"

#define ICM20602_ADDR       (0x69 << 1)

#define WHO_AM_I            0x75
#define PWR_MGMT_1          0x6B
#define PWR_MGMT_2          0x6C
#define SMPLRT_DIV          0x19
#define CONFIG              0x1A
#define GYRO_CONFIG         0x1B
#define ACCEL_CONFIG        0x1C
#define ACCEL_CONFIG2       0x1D
#define INT_ENABLE          0x38
#define GYRO_XOUT_H         0x43

#define GYRO_SENSITIVITY    16.4f

HAL_StatusTypeDef ICM20602_Init(I2C_HandleTypeDef *hi2c);

HAL_StatusTypeDef ICM20602_ReadGyro(int16_t *gyro);

HAL_StatusTypeDef ICM20602_Calibrate(void);

void ICM20602_UpdateYaw(float dt);

float ICM20602_GetYaw(void);

void ICM20602_ResetYaw(void);

#endif
