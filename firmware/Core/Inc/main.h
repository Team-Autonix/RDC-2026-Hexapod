/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
void Smooth_Move(int8_t *channels, int16_t *from_vals, int16_t *to_vals, int8_t count, int16_t steps, int32_t step_delay_ms);
void Gait_Init(void);
void Gait_Step_Forward(void);
void Gait_Step_Backward(void);
void Gait_Turn_Left(void);
void Gait_Turn_Right(void);
void Gait_Step_Forward_With_Line(float line_error, float Kp);
void LineSensor_RequestAnalog(UART_HandleTypeDef *huart);
void ParseAnalog(char *msg, uint16_t values[8]);
float Calculate_Line_Error(void);
uint8_t Is_Junction_Detected_Analog(void);
void Task1_new_Run(void);
//uint8_t Walk_To_Next_Junction_with_contineous_detections();
//uint8_t Walk_To_Next_Junction_with_contineous_detections(Point target, uint8_t check_cylinder);
void Gait_Init_new(void);
void LidarInit(void);
void Light_on_the_Front_Col(void);
void Light_off_the_Front_Col(void);

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
