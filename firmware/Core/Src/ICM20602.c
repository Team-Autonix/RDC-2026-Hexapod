
#include "ICM20602.h"
#include <math.h>

static I2C_HandleTypeDef *icm_i2c;

static float gyroZ_offset = 0.0f;
static float gyroZ_dps = 0.0f;
static float yaw = 0.0f;

// I2C register write
static HAL_StatusTypeDef ICM_Write(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(
        icm_i2c,
        ICM20602_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        &value,
        1,
        100
    );
}

// I2C register read
static HAL_StatusTypeDef ICM_Read(uint8_t reg,
                                  uint8_t *data,
                                  uint16_t length)
{
    return HAL_I2C_Mem_Read(
        icm_i2c,
        ICM20602_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        length,
        100
    );
}

// Initialize ICM20602
HAL_StatusTypeDef ICM20602_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t id;

    icm_i2c = hi2c;

    // Check sensor ID
    if (ICM_Read(WHO_AM_I, &id, 1) != HAL_OK)
        return HAL_ERROR;

    if (id != 0x12)
        return HAL_ERROR;

    // Reset sensor
    if (ICM_Write(PWR_MGMT_1, 0x80) != HAL_OK)
        return HAL_ERROR;

    HAL_Delay(100);

    // Wake up sensor and select PLL clock
    if (ICM_Write(PWR_MGMT_1, 0x01) != HAL_OK)
        return HAL_ERROR;

    HAL_Delay(50);

    // Enable gyroscope, disable accelerometer
    if (ICM_Write(PWR_MGMT_2, 0x38) != HAL_OK)
        return HAL_ERROR;

    HAL_Delay(50);

    // Sample rate = 1 kHz
    if (ICM_Write(SMPLRT_DIV, 0x00) != HAL_OK)
        return HAL_ERROR;

    // Gyro low-pass filter = 20 Hz
    if (ICM_Write(CONFIG, 0x05) != HAL_OK)
        return HAL_ERROR;

    // Gyroscope range = +/-2000 dps
    if (ICM_Write(GYRO_CONFIG, 0x18) != HAL_OK)
        return HAL_ERROR;

    HAL_Delay(50);

    return HAL_OK;
}

// Read gyroscope X, Y and Z
HAL_StatusTypeDef ICM20602_ReadGyro(int16_t *gyro)
{
    uint8_t data[6];

    if (ICM_Read(GYRO_XOUT_H, data, 6) != HAL_OK)
        return HAL_ERROR;

    gyro[0] = (int16_t)((data[0] << 8) | data[1]);
    gyro[1] = (int16_t)((data[2] << 8) | data[3]);
    gyro[2] = (int16_t)((data[4] << 8) | data[5]);

    return HAL_OK;
}

// Gyroscope calibration
HAL_StatusTypeDef ICM20602_Calibrate(void)
{
    int16_t gyro[3];
    int64_t sum = 0;

    const uint16_t samples = 1000;

    gyroZ_offset = 0;

    for (uint16_t i = 0; i < samples; i++)
    {
        if (ICM20602_ReadGyro(gyro) != HAL_OK)
            return HAL_ERROR;

        sum += gyro[2];

        HAL_Delay(2);
    }

    gyroZ_offset = (float)sum / samples;

    return HAL_OK;
}

// Update yaw angle
void ICM20602_UpdateYaw(float dt)
{
    int16_t gyro[3];

    if (ICM20602_ReadGyro(gyro) != HAL_OK)
        return;

    gyroZ_dps = ((float)gyro[2] - gyroZ_offset)
                / GYRO_SENSITIVITY;

    // Noise deadband
    if (fabsf(gyroZ_dps) < 0.05f)
        gyroZ_dps = 0.0f;

    if (dt > 0.0f && dt < 0.1f)
        yaw += gyroZ_dps * dt;
}

float ICM20602_GetYaw(void)
{
    return yaw;
}

void ICM20602_ResetYaw(void)
{
    yaw = 0.0f;
}
