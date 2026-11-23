/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "uart_transmit.h"
#include "pcf8575.h"
#include "pca9685.h"
#include <string.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include "tcs3472.h"
#include <math.h>
#include "ICM20602.h"
#include <stdbool.h>
#include "ssd1306.h"
#include "vl53l0x_api.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MAX_STEER_TRIM  40
#define RX_BUFFER_SIZE 125
#define DEBOUNCE_TIME 20



/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;
I2C_HandleTypeDef hi2c3;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */

VL53L0X_RangingMeasurementData_t RangingData;
uint8_t isReady = 0;
VL53L0X_Dev_t  vl53l0x_c;
VL53L0X_DEV Dev = &vl53l0x_c;

uint8_t vhv_settings;        // Very High Voltage settings
uint8_t phase_cal;           // Phase calibration data
uint32_t refSpadCount;       // Number of Reference SPADs found
uint8_t isApertureSpads;

PCF8575_HandleTypeDef pcf;

typedef struct {
    uint8_t state;       // 0 = idle, 1 = debounce, 2 = pressed
    uint32_t lastTick;
} Button_t;

TCS3472 tcs;
//statInfo_t_VL53L0X tofStats;
char msg[64];
char btMsg[64];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_I2C3_Init(void);
/* USER CODE BEGIN PFP */

void Button1_Color_And_Wall_Sequence(const char* target_color);
void Check_Color_And_Turn(const char* target_color);
uint8_t Is_Cylinder_Detected(void);
void Gait_Turn_Proportional(float line_error);
void Line_Follow_Step(float line_error);
uint8_t Button_UpdateMulti(uint8_t idx);
static const char* detectColorName(const TCS3472_Color* c);
void I2C_Scan(I2C_HandleTypeDef *hi2c);
void DISPLAY(char *First, char *Second);
void Color_Sensor_Check();
void Print_IR_Array(void);
void Update_Sensors();
void Sensors_Init(void);
void Task1_Run(void);
void Task2_Run(void);
float Get_Yaw_Continuously(void);
void Get_the_ball(void);
void Drop_the_ball(void);
void Gait_Step_Forward_With_Yaw(void);
static float Calibrate_Side_Offset(uint8_t front_addr, uint8_t rear_addr);
static void Delay_With_Yaw(uint32_t ms);
float Yaw_GetError(void);
void Gait_Turn_Proportional_Yaw(float yaw_error);
void Gait_Yaw_Step(void);
static void Turn_Run(int16_t *pos1, int16_t *pos2, float angle_deg);
void Gait_Turn_Left_90(void);
void Gait_Turn_Right_90(void);
#define YAW_STOP_TOL  1.0f
static uint8_t Turn_Done(float start_err);
static uint8_t Smooth_Move_Turn(int8_t *channels, int16_t *from_vals, int16_t *to_vals,
                                int8_t count, int16_t steps, int32_t step_delay_ms, float start_err);
static void Turn_Run(int16_t *pos1, int16_t *pos2, float angle_deg);
int16_t Read_ToF(uint8_t addr);
void Gait_Turn_Proportional_Wall(float wall_error, uint8_t tof_addr, float setpoint);
void Gait_Turn_Small_Step(int8_t turn_dir);
void Gait_Turn_Proportional_Wall_Dual(float wall_error, uint8_t front_addr, uint8_t rear_addr, float setpoint, int8_t side_sign);
//uint8_t Is_Cylinder_Detected(void)
//{
//    return 0; // Always returns 0 so the robot completes the full yellow S-path
//}
#define LINE_THRESHOLD  500       // tune: analog value that separates line / floor
#define LINE_IS_HIGH       0      // 1 = line gives HIGH values, 0 = line gives LOW values
#define JUNCTION_MIN_ACTIVE 5     // sensors that must see the line
#define JUNCTION_CONFIRM    1     // consecutive readings needed

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


void LidarInit() {
	uint32_t refSpadCount;
	uint8_t isApertureSpads;
	uint8_t VhvSettings;
	uint8_t PhaseCal;
	VL53L0X_WaitDeviceBooted( Dev );
	VL53L0X_DataInit( Dev );
	VL53L0X_StaticInit( Dev );
	VL53L0X_PerformRefCalibration(Dev, &VhvSettings, &PhaseCal);
	VL53L0X_PerformRefSpadManagement(Dev, &refSpadCount, &isApertureSpads);
	VL53L0X_SetDeviceMode(Dev, VL53L0X_DEVICEMODE_CONTINUOUS_TIMED_RANGING);

	VL53L0X_SetLimitCheckEnable(Dev, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, 1);
	VL53L0X_SetLimitCheckEnable(Dev, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, 1);
	VL53L0X_SetLimitCheckValue(Dev, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, (FixPoint1616_t)(0.25*65536));
	VL53L0X_SetLimitCheckValue(Dev, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, (FixPoint1616_t)(60*65536));
	VL53L0X_SetMeasurementTimingBudgetMicroSeconds(Dev, 33000);
	VL53L0X_SetInterMeasurementPeriodMilliSeconds(Dev, 33);
	VL53L0X_SetVcselPulsePeriod(Dev, VL53L0X_VCSEL_PERIOD_PRE_RANGE, 18);
	VL53L0X_SetVcselPulsePeriod(Dev, VL53L0X_VCSEL_PERIOD_FINAL_RANGE, 14);
}


#define LINE_DEADBAND     2.5f    // |error| below this -> walk straight
#define TURN_GAIN         0.25f   // scale per unit of error (full turn at ~ deadband + 20)
#define TURN_MIN_SCALE    0.30f   // smallest turn amplitude once outside the deadband
#define TURN_DIR          -1       // flip to -1 if the robot turns the wrong way

#define YAW_DEADBAND     6.0f    // |error| below this -> walk straight (degrees)
#define YAW_TURN_GAIN    0.20f   // scale per degree beyond the deadband (full turn at ~deadband + 30°)
#define YAW_TURN_MIN     0.30f   // smallest turn amplitude once outside the deadband
#define YAW_DIR          1       // change to -1 if it turns the wrong way

// --- Wall Following Tuning Constants (place in USER CODE BEGIN 0) ---
#define WALL_DEADBAND       8.0f   // +/- 10 mm tolerance around setpoint
#define WALL_TURN_GAIN      0.3f  // 0.015 * 60 mm error = 0.90 scale
#define WALL_TURN_MIN_SCALE 0.25f   // minimum turn amplitude
#define WALL_TURN_DIR       1       // flip to -1 if right-wall error turns the wrong way

#define ICM_ADDR (0x69 << 1)

int16_t pwm_last[16];             // last commanded PWM value per PCA9685 channel

uint8_t rx_char;
volatile uint8_t start = 0;
volatile uint8_t message_ready = 0;
volatile uint8_t message_ready_analog = 0;
volatile uint8_t message_ready_digital = 0;
volatile uint8_t  message_ready_analog_1 = 0;

Button_t buttons[4] = {0};

GPIO_TypeDef* BUTTON_PORT[4] = {GPIOA, GPIOB, GPIOB, GPIOA};
uint16_t BUTTON_PIN[4] = {GPIO_PIN_6, GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_5};

uint16_t sensor_analog[8];
uint16_t sensor_digital[8];

uint8_t buffer_index = 0;
uint8_t final_buffer_index = 0;

uint32_t previousTime = 0;

int32_t step_count = 0;
int32_t target_step_count = 0;
uint8_t break_phase = 1;

static uint32_t last_ir_print = 0;

char buffer[RX_BUFFER_SIZE];
char final_buffer[RX_BUFFER_SIZE];
char final_buffer_analog[RX_BUFFER_SIZE];
char final_buffer_digital[RX_BUFFER_SIZE];

const uint8_t sensor_weights[8] = {10, 20, 30, 40, 50, 60, 70, 80};
const float SETPOINT = 45.0f;          // Ideal center line position
const float ERROR_TOLERANCE = 2.5f;

TCS3472 tcs;

int _write(int file, char *ptr, int len)
{
    HAL_UART_Transmit(&huart6, (uint8_t*)ptr, len, 100);
    return len;
}

static const char* detectColorName(const TCS3472_Color* c) {
  if (c->c < 50)    return "NO OBJECT / DARK";
  if (c->c > 60000) return "TOO BRIGHT";


  uint32_t r = (uint32_t)c->r * 100 / c->c;
  uint32_t g = (uint32_t)c->g * 100 / c->c;
  uint32_t b = (uint32_t)c->b * 100 / c->c;

  //const uint32_t margin = 8;                     // calibrate

  if (r > g && r > b) return "RED";
  if (g > r && g > b) return "GREEN";
  if (b > r && b > g) return "BLUE";
  return "UNKNOWN";
}
// --- Swing Offset (40 ticks = 15 degrees) ---
const int16_t SWING_OFFSET = 40;

// --- Neutral Calibrated Center for Horizontal Servos ---
// Channels:                 CH1   CH5   CH3   CH6   CH2   CH4
int8_t  swing_channels[6] = {  1,    5,    3,    6,    2,    4};
int16_t swing_neutral[6]  = {490,  375,  270,  300,  375,  490};

// Working arrays for gait interpolation
int16_t swing_pos1[6]; // Tripod A Backward, Tripod B Forward
int16_t swing_pos2[6]; // Tripod A Forward,  Tripod B Backward

// --- Vertical Servos (Up = 250, Down = 375) ---
// Tripod A (Legs 1, 5, 3) -> Verticals: 7, 11, 9
int8_t  vertA_channels[3] = {7, 11, 9};
int16_t vertA_up[3]       = {320, 250, 250};
int16_t vertA_down[3]     = {445, 375, 375};

// Tripod B (Legs 6, 2, 4) -> Verticals: 12, 8, 10
int8_t  vertB_channels[3] = {12, 8, 10};
int16_t vertB_up[3]       = {350, 250, 225};
int16_t vertB_down[3]     = {475, 375, 350};

  // Turn Left arrays
int16_t turnL_pos1[6];
int16_t turnL_pos2[6];

// Turn Right arrays
int16_t turnR_pos1[6];
int16_t turnR_pos2[6];


#define MAX_STEER_TRIM 40

float target_yaw = 0.0f;
float YAW_KP = 5.0f;

// Light_on_the_Front_Col();
// Light_off_the_Front_Col();

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART6_UART_Init();
  MX_I2C3_Init();
  /* USER CODE BEGIN 2 */

  PCA9685_Init(&hi2c2);
  PCA9685_SetPWMFreq(&hi2c2, 50);
  Gait_Init();
  I2C_Scan(&hi2c1);
  I2C_Scan(&hi2c2);
  I2C_Scan(&hi2c3);

  ICM20602_ResetYaw();


  SSD1306_Init(&hi2c2);

  DISPLAY("TEAM", "AUTONIX");

  previousTime = HAL_GetTick();

//  PCA9685_SetPWM(&hi2c2, 7, 0, 445);
//
//  PCA9685_SetPWM(&hi2c2, 9, 0, 375);
//
//  PCA9685_SetPWM(&hi2c2, 11, 0, 300);
//  PCA9685_SetPWM(&hi2c2, 8, 0, 250);
//  PCA9685_SetPWM(&hi2c2, 10, 0, 250);
//  PCA9685_SetPWM(&hi2c2, 12, 0, 275);

/* USER CODE BEGIN 2 */

  /* USER CODE END 2 */
  if (HAL_UART_Receive_IT(&huart2, &rx_char, 1) != HAL_OK)
  {
      printf("UART RX start failed\r\n");
  }
  LineSensor_RequestAnalog(&huart2);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  //setTimeout(500);


  Dev->I2cHandle = &hi2c1;
  Dev->I2cDevAddr = 0x52;

  pcf.hi2c = &hi2c1;
  pcf.address = 0x27;  // A0–A2 pins = GND

  PCF8575_Init(&pcf);
  PCF8575_WriteAll(&pcf, 0x0000);
  HAL_Delay(100);

  Dev->I2cDevAddr = 0x52;


        PCF8575_WriteAll(&pcf, 0x0002);
        HAL_Delay(100);
        LidarInit();
        VL53L0X_SetDeviceAddress(Dev, 0x30);
        HAL_Delay(100);

        Dev->I2cDevAddr = 0x52;

        PCF8575_WriteAll(&pcf, 0x0006);
        HAL_Delay(100);
        LidarInit();
        VL53L0X_SetDeviceAddress(Dev, 0x32);
        HAL_Delay(100);

        Dev->I2cDevAddr = 0x52;

        PCF8575_WriteAll(&pcf, 0x000E);
        HAL_Delay(100);
        LidarInit();
        VL53L0X_SetDeviceAddress(Dev, 0x34);
        HAL_Delay(100);

        Dev->I2cDevAddr = 0x52;

        PCF8575_WriteAll(&pcf, 0x001E);
        HAL_Delay(100);
        LidarInit();
        VL53L0X_SetDeviceAddress(Dev, 0x36);
        HAL_Delay(100);

        Dev->I2cDevAddr = 0x52;

                PCF8575_WriteAll(&pcf, 0x003E);
                HAL_Delay(100);
                LidarInit();
                VL53L0X_SetDeviceAddress(Dev, 0x38);
                HAL_Delay(100);


  uint8_t exit_idle_mode = 0;

  Sensors_Init();

	Gait_Init_new();
/*
	 Dev->I2cDevAddr = 0x30;
	 VL53L0X_StartMeasurement(Dev);

	 while(1){
		 VL53L0X_GetMeasurementDataReady(Dev, &isReady);
		 if (isReady)
		 {
			  VL53L0X_GetRangingMeasurementData(Dev, &RangingData);
			  VL53L0X_ClearInterruptMask(Dev, 0);
			  if (RangingData.RangeStatus == 0){
			   	 int16_t distance = RangingData.RangeMilliMeter;
			   	printf("Distance: %d mm\r\n", distance);

			  }

		 }
	 }
*/


  while (!exit_idle_mode) {

      Update_Sensors();
      printf("%d %d %d %d %d %d %d %d\r\n", sensor_analog[0], sensor_analog[1], sensor_analog[2], sensor_analog[3],
             sensor_analog[4], sensor_analog[5], sensor_analog[6], sensor_analog[7]);

      for (uint8_t i = 0; i < 4; i++) {
          if (Button_UpdateMulti(i)) {

              if (i == 0) {
                  exit_idle_mode = 1;
                  HAL_Delay(2000);
              }

              if (i == 1) {

            	  Button1_Color_And_Wall_Sequence("GREEN");
            	  while(1){

            	  }

            	  Light_on_the_Front_Col();

            	  while(1){
                      printf("Button 1 pressed - Checking color...\r\n");
                      HAL_Delay(300); // debounce button press

                      //Change "RED" to "GREEN" or "BLUE" depending on your target color
                      Check_Color_And_Turn("RED");
                      HAL_Delay(300);
            	  }

            	  /*
                    HAL_Delay(300); // prevent accidental double trigger
                 printf("Button 1 pressed - color mode ON\r\n");
                  HAL_Delay(300);
                  // debounce the entry press
                  Light_on_the_Front_Col();



                  while (1) {
                      // press button 1 again -> leave this mode
                      if (Button_UpdateMulti(2)||Button_UpdateMulti(1)) {
                          printf("Button 1 pressed - color mode OFF\r\n");
                          HAL_Delay(300);               // debounce the exit press
                          break;
                      }



                      TCS3472_Color col;
                      if (TCS3472_readColor(&tcs, &col) == HAL_OK) {
                          printf("C=%u R=%u G=%u B=%u -> %s\r\n",
                                 col.c, col.r, col.g, col.b, detectColorName(&col));
                      } else {
                          printf("read error\r\n");
                      }
                      HAL_Delay(200);
                  } */
              }
                if (i == 2) {
                    printf("Button 2 pressed - distance mode ON\r\n");
                    HAL_Delay(300); // debounce the entry press


                    while (1) {
                        // press button 2 or 1 again -> leave this mode
                        if (Button_UpdateMulti(2) || Button_UpdateMulti(1)) {
                            printf("Button 2 pressed - distance mode OFF\r\n");
                            HAL_Delay(300); // debounce the exit press
                            break;
                        }

                        if (Is_Cylinder_Detected()) {
                            printf("there is a obstacle\r\n");
                            // e.g., Get_the_ball();
                        } else {
                            printf("Clear\r\n");
                        }

                        HAL_Delay(100);
                    }
                }



              if (i == 3) {

            	  // Start continuous ranging on all 4 side sensors once before the loop

            	  Task2_Run();

            	  while(1){
            	  }

                  Dev->I2cDevAddr = 0x30;
                  VL53L0X_StartMeasurement(Dev);
            	  HAL_Delay(300);

            	  Task1_Run();


            	  //Gait_Turn_Left_90();
            	  //HAL_Delay(500);
            	  //Gait_Turn_Right_90();
            	  // HAL_Delay(500);
            	  // Task1_Run();
            	  /*
            	  while (1)
            	  {
            	      float yaw = Get_Yaw_Continuously();

            	      printf("Yaw: %.2f\r\n", yaw);

            	      HAL_Delay(5);
              } */

              }
          }
      }
  }






  while (1)
  {



//	  PCA9685_SetPWM(&hi2c2, 8, 0, 375);
//	  PCA9685_SetPWM(&hi2c2, 10, 0, 375);
//	  PCA9685_SetPWM(&hi2c2, 12, 0, 40);
//
//	  HAL_Delay(2000);
//
//	  PCA9685_SetPWM(&hi2c2, 7, 0, 320);
//
//	  PCA9685_SetPWM(&hi2c2, 9, 0, 250);
//
//	  PCA9685_SetPWM(&hi2c2, 11, 0, 175);
//
//	  HAL_Delay(2000);
//
//	  PCA9685_SetPWM(&hi2c2, 7, 0, 445);
//
//	  PCA9685_SetPWM(&hi2c2, 9, 0, 375);
//
//	  PCA9685_SetPWM(&hi2c2, 11, 0, 300);
//	  HAL_Delay(2000);
//
//	  PCA9685_SetPWM(&hi2c2, 8, 0, 250);
//	  PCA9685_SetPWM(&hi2c2, 10, 0, 250);
//	  PCA9685_SetPWM(&hi2c2, 12, 0, 275);
//
//	  HAL_Delay(2000);
	  DISPLAY("TASK", "MODE");

      for (uint8_t i = 0; i < 4; i++) {
          if (Button_UpdateMulti(i)) {
              if (i == 0) {
            	  DISPLAY("FROM","TASK 1");
            	  HAL_Delay(1000);

            	  DISPLAY("TEAM","AUTONIX");
            	  Task1_Run();
            	  /*
            	   *
            	   *
            	  HAL_Delay(1000);
            	  Task2_Run();
            	  HAL_Delay(1000);
            	  Task3_Run();
            	  HAL_Delay(1000);
            	  Task4_Run();
            	  HAL_Delay(1000); */
              }
            if(i==1){
            	DISPLAY("FROM","TASK 3");
            	HAL_Delay(1000);
            	/*
            	DISPLAY("TEAM","AUTONIX");
          	    Task3_Run();
          	    HAL_Delay(1000);
          	    Task4_Run();
          	    HAL_Delay(1000);
          	    */


            	}

            if(i==2){
            	DISPLAY("FROM","TASK 4");
            	HAL_Delay(1000);
            	/*
            	DISPLAY("TEAM","AUTONIX");
          	    Task4_Run();
          	    HAL_Delay(1000);
          	    */

            }
            if(i==3){
            	DISPLAY("FROM","TASK 2");
            	HAL_Delay(1000);
            	/*
            	DISPLAY("TEAM","AUTONIX");
          	    Task2_Run();
          	    HAL_Delay(1000);
          	    Task3_Run();
          	    HAL_Delay(1000);
          	    Task4_Run();
          	    HAL_Delay(1000); */
            }


          }


      }


	//Gait_Step_Forward();
	  //Gait_Turn_Right();

	//Gait_Step_Forward();
//	  Gait_Turn_Right();
//	  HAL_Delay(5000);


	   //printf("hello\r\n");



/*
	  	  if (message_ready_analog == 1){
	  		  ParseAnalog(final_buffer_analog, sensor_analog);

	  		    //  printf("%c", final_buffer_analog[i]);

	  		  //printf("\r\n");
	  		message_ready_analog = 0;

	  
	  	//printf("%f\r\n", error);

	  	if (error > ERROR_TOLERANCE) {
	  		// Line is significantly to the left -> Execute one left rotation step
	  		Gait_Turn_Right();
	  	}
	  	else if (error < -ERROR_TOLERANCE) {
	  		// Line is significantly to the right -> Execute one right rotation step
	  		Gait_Turn_Left();
	  	}
	  	else {
	  		// Error is near zero -> We are centered, walk straight
	  		Gait_Step_Backward();
	  	}


	  	  }

*/


    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.ClockSpeed = 100000;
  hi2c3.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 9600;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA5 PA6 */
  GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB2 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

}

/* USER CODE BEGIN 4 */

void Smooth_Move(int8_t *channels, int16_t *from_vals, int16_t *to_vals, int8_t count, int16_t steps, int32_t step_delay_ms)
{
    for (int16_t i = 1; i <= steps; i++)
    {
        for (int8_t ch = 0; ch < count; ch++)
        {
            int32_t current_val = (int32_t)from_vals[ch] + (((int32_t)to_vals[ch] - (int32_t)from_vals[ch]) * i) / steps;
            PCA9685_SetPWM(&hi2c2, (uint8_t)channels[ch], 0, (uint16_t)current_val);
            pwm_last[channels[ch]] = (int16_t)current_val;
        }
        Delay_With_Yaw(step_delay_ms);
    }
}

void Smooth_Move_new(int8_t *channels,
                     int16_t *from_vals,
                     int16_t *to_vals,
                     int8_t count,
                     int16_t step_size,
                     int32_t step_delay_ms)
{
    if (count <= 0 || step_size <= 0)
    {
        return;
    }

    int32_t step_val = (int32_t)step_size;
    int32_t max_steps = 0;

    // Find the maximum number of steps needed across all channels
    for (int8_t ch = 0; ch < count; ch++)
    {
        int32_t diff = (int32_t)to_vals[ch] - (int32_t)from_vals[ch];
        int32_t dist = (diff >= 0) ? diff : -diff;

        // Ceiling division: (dist + step_val - 1) / step_val
        int32_t ch_steps = (dist + step_val - 1) / step_val;
        if (ch_steps > max_steps)
        {
            max_steps = ch_steps;
        }
    }

    for (int32_t i = 1; i <= max_steps; i++)
    {
        int32_t delta_mag = i * step_val;

        for (int8_t ch = 0; ch < count; ch++)
        {
            int32_t start_val  = (int32_t)from_vals[ch];
            int32_t target_val = (int32_t)to_vals[ch];
            int32_t diff       = target_val - start_val;
            int32_t current_val;

            if (diff > 0)
            {
                current_val = start_val + delta_mag;
                if (current_val > target_val)
                {
                    current_val = target_val;
                }
            }
            else if (diff < 0)
            {
                current_val = start_val - delta_mag;
                if (current_val < target_val)
                {
                    current_val = target_val;
                }
            }
            else
            {
                current_val = target_val;
            }

            PCA9685_SetPWM(&hi2c2, (uint8_t)channels[ch], 0, (uint16_t)current_val);
            pwm_last[channels[ch]] = (int16_t)current_val;
        }

        Delay_With_Yaw(step_delay_ms);
    }
}


uint8_t Smooth_Move_with_detections(int8_t *channels,
                                    int16_t *from_vals,
                                    int16_t *to_vals,
                                    int8_t count,
                                    int16_t step_size,
                                    int32_t step_delay_ms)
{
    if (count <= 0 || step_size <= 0)
    {
        return 0;
    }

    int32_t step_val = (int32_t)step_size;
    int32_t max_steps = 0;

    // Find the maximum number of steps needed across all channels
    for (int8_t ch = 0; ch < count; ch++)
    {
        int32_t diff = (int32_t)to_vals[ch] - (int32_t)from_vals[ch];
        int32_t dist = (diff >= 0) ? diff : -diff;

        // Ceiling division so partial remainder still reaches target
        int32_t ch_steps = (dist + step_val - 1) / step_val;
        if (ch_steps > max_steps)
        {
            max_steps = ch_steps;
        }
    }

    for (int32_t i = 1; i <= max_steps; i++)
    {
        int32_t delta_mag = i * step_val;

        for (int8_t ch = 0; ch < count; ch++)
        {
            int32_t start_val  = (int32_t)from_vals[ch];
            int32_t target_val = (int32_t)to_vals[ch];
            int32_t diff       = target_val - start_val;
            int32_t current_val;

            if (diff > 0)
            {
                current_val = start_val + delta_mag;
                if (current_val > target_val)
                {
                    current_val = target_val;
                }
            }
            else if (diff < 0)
            {
                current_val = start_val - delta_mag;
                if (current_val < target_val)
                {
                    current_val = target_val;
                }
            }
            else
            {
                current_val = target_val;
            }

            PCA9685_SetPWM(&hi2c2, (uint8_t)channels[ch], 0, (uint16_t)current_val);
            pwm_last[channels[ch]] = (int16_t)current_val;
        }

        // Refresh IR data, then check for junction
        Update_Sensors();

                // Throttled debug print (every 200 ms)
        if (HAL_GetTick() - last_ir_print >= 200)
        {
        	last_ir_print = HAL_GetTick();
            Print_IR_Array();
        }

        //printf("is_Junction detected: \r\n");
        if (Is_Junction_Detected_Analog())
        {
            printf("Junction detected: \r\n");
            return 1;
        }

        Delay_With_Yaw(step_delay_ms);
    }

    return 0;
}



uint8_t Smooth_Move_with_counting(int8_t *channels,
                                  int16_t *from_vals,
                                  int16_t *to_vals,
                                  int8_t count,
                                  int16_t step_size,
                                  int32_t step_delay_ms)
{
    if (count <= 0 || step_size <= 0)
    {
        return 0;
    }

    int32_t step_val = (int32_t)step_size;
    int32_t max_steps = 0;

    // Find the maximum number of steps needed across all channels
    for (int8_t ch = 0; ch < count; ch++)
    {
        int32_t diff = (int32_t)to_vals[ch] - (int32_t)from_vals[ch];
        int32_t dist = (diff >= 0) ? diff : -diff;

        // Ceiling division so partial remainder still reaches target
        int32_t ch_steps = (dist + step_val - 1) / step_val;
        if (ch_steps > max_steps)
        {
            max_steps = ch_steps;
        }
    }

    for (int32_t i = 1; i <= max_steps; i++)
    {
        int32_t delta_mag = i * step_val;

        for (int8_t ch = 0; ch < count; ch++)
        {
            int32_t start_val  = (int32_t)from_vals[ch];
            int32_t target_val = (int32_t)to_vals[ch];
            int32_t diff       = target_val - start_val;
            int32_t current_val;

            if (diff > 0)
            {
                current_val = start_val + delta_mag;
                if (current_val > target_val)
                {
                    current_val = target_val;
                }
            }
            else if (diff < 0)
            {
                current_val = start_val - delta_mag;
                if (current_val < target_val)
                {
                    current_val = target_val;
                }
            }
            else
            {
                current_val = target_val;
            }

            PCA9685_SetPWM(&hi2c2, (uint8_t)channels[ch], 0, (uint16_t)current_val);
            pwm_last[channels[ch]] = (int16_t)current_val;
        }

        if (step_count > target_step_count)
        {
            printf("count satisfied:\r\n");
            return 1;
        }

        Delay_With_Yaw(step_delay_ms);
        step_count++;
    }

    return 0;
}

void Gait_Init(void)
{
   // pos1: Tripod A (CH1, CH5, CH3) moves FORWARD | Tripod B (CH6, CH2, CH4) moves BACKWARD
    swing_pos1[0] = swing_neutral[0] - SWING_OFFSET; // CH1 (Tripod A - Fwd):  490 - 40
    swing_pos1[1] = swing_neutral[1] + SWING_OFFSET+5; // CH5 (Tripod A - Fwd):  375 + 40
    swing_pos1[2] = swing_neutral[2] - SWING_OFFSET; // CH3 (Tripod A - Fwd):  270 - 40
    swing_pos1[3] = swing_neutral[3] - SWING_OFFSET; // CH6 (Tripod B - Back): 300 - 40
    swing_pos1[4] = swing_neutral[4] + SWING_OFFSET; // CH2 (Tripod B - Back): 375 + 40
    swing_pos1[5] = swing_neutral[5] - SWING_OFFSET; // CH4 (Tripod B - Back): 490 - 40

    // pos2: Tripod A (CH1, CH5, CH3) moves BACKWARD | Tripod B (CH6, CH2, CH4) moves FORWARD
    swing_pos2[0] = swing_neutral[0] + SWING_OFFSET; // CH1 (Tripod A - Back): 490 + 40
    swing_pos2[1] = swing_neutral[1] - SWING_OFFSET-5; // CH5 (Tripod A - Back): 375 - 40
    swing_pos2[2] = swing_neutral[2] + SWING_OFFSET; // CH3 (Tripod A - Back): 270 + 40
    swing_pos2[3] = swing_neutral[3] + SWING_OFFSET; // CH6 (Tripod B - Fwd):  300 + 40
    swing_pos2[4] = swing_neutral[4] - SWING_OFFSET; // CH2 (Tripod B - Fwd):  375 - 40
    swing_pos2[5] = swing_neutral[5] + SWING_OFFSET; // CH4 (Tripod B - Fwd):  490 + 40

    /* --- Turn Right Configurations --- */
    // Left side legs push backward / swing forward, Right side legs push forward / swing backward
    // Pos 1: Tripod A in air, Tripod B on ground
    turnR_pos1[0] = swing_neutral[0] - SWING_OFFSET; // CH1 (Left Front - A):  Fwd
    turnR_pos1[1] = swing_neutral[1] - SWING_OFFSET; // CH5 (Right Mid - A):   Back
    turnR_pos1[2] = swing_neutral[2] - SWING_OFFSET; // CH3 (Left Rear - A):   Fwd
    turnR_pos1[3] = swing_neutral[3] + SWING_OFFSET; // CH6 (Right Front - B): Fwd
    turnR_pos1[4] = swing_neutral[4] + SWING_OFFSET; // CH2 (Left Mid - B):    Back
    turnR_pos1[5] = swing_neutral[5] + SWING_OFFSET; // CH4 (Right Rear - B):  Fwd

    // Pos 2: Inverse of Pos 1
    turnR_pos2[0] = swing_neutral[0] + SWING_OFFSET; // CH1: Back
    turnR_pos2[1] = swing_neutral[1] + SWING_OFFSET; // CH5: Fwd
    turnR_pos2[2] = swing_neutral[2] + SWING_OFFSET; // CH3: Back
    turnR_pos2[3] = swing_neutral[3] - SWING_OFFSET; // CH6: Back
    turnR_pos2[4] = swing_neutral[4] - SWING_OFFSET; // CH2: Fwd
    turnR_pos2[5] = swing_neutral[5] - SWING_OFFSET; // CH4: Back

    // Pos 1: Tripod A in air, Tripod B on ground
    turnL_pos1[0] = swing_neutral[0] + SWING_OFFSET; // CH1 (Left Front - A):  Back
    turnL_pos1[1] = swing_neutral[1] + SWING_OFFSET; // CH5 (Right Mid - A):   Fwd
    turnL_pos1[2] = swing_neutral[2] + SWING_OFFSET; // CH3 (Left Rear - A):   Back
    turnL_pos1[3] = swing_neutral[3] - SWING_OFFSET; // CH6 (Right Front - B): Back
    turnL_pos1[4] = swing_neutral[4] - SWING_OFFSET; // CH2 (Left Mid - B):    Fwd
    turnL_pos1[5] = swing_neutral[5] - SWING_OFFSET; // CH4 (Right Rear - B):  Back

    // Pos 2: Inverse of Pos 1
    turnL_pos2[0] = swing_neutral[0] - SWING_OFFSET; // CH1: Fwd
    turnL_pos2[1] = swing_neutral[1] - SWING_OFFSET; // CH5: Back
    turnL_pos2[2] = swing_neutral[2] - SWING_OFFSET; // CH3: Fwd
    turnL_pos2[3] = swing_neutral[3] + SWING_OFFSET; // CH6: Fwd
    turnL_pos2[4] = swing_neutral[4] + SWING_OFFSET; // CH2: Back
    turnL_pos2[5] = swing_neutral[5] + SWING_OFFSET; // CH4: Fwd

    // Set all horizontal servos to calibrated neutral
    for (int8_t i = 0; i < 6; i++) {
        PCA9685_SetPWM(&hi2c2, (uint8_t)swing_channels[i], 0, (uint16_t)swing_neutral[i]);
    }

    // Initial stance: Tripod A lifted in air (250), Tripod B planted on ground (375)
    for (int8_t i = 0; i < 3; i++) {
        PCA9685_SetPWM(&hi2c2, (uint8_t)vertA_channels[i], 0, (uint16_t)vertA_up[i]);   // 250 (UP)
        PCA9685_SetPWM(&hi2c2, (uint8_t)vertB_channels[i], 0, (uint16_t)vertB_down[i]); // 375 (DOWN)
    }

    for (int8_t i = 0; i < 6; i++) {
        pwm_last[swing_channels[i]] = swing_neutral[i];
    }
    HAL_Delay(500);
}

void Gait_Init_new(void)
{
   // pos1: Tripod A (CH1, CH5, CH3) moves FORWARD | Tripod B (CH6, CH2, CH4) moves BACKWARD
    swing_pos1[0] = swing_neutral[0] - SWING_OFFSET; // CH1 (Tripod A - Fwd):  490 - 40
    swing_pos1[1] = swing_neutral[1] + SWING_OFFSET+5; // CH5 (Tripod A - Fwd):  375 + 40
    swing_pos1[2] = swing_neutral[2] - SWING_OFFSET; // CH3 (Tripod A - Fwd):  270 - 40
    swing_pos1[3] = swing_neutral[3] - SWING_OFFSET; // CH6 (Tripod B - Back): 300 - 40
    swing_pos1[4] = swing_neutral[4] + SWING_OFFSET; // CH2 (Tripod B - Back): 375 + 40
    swing_pos1[5] = swing_neutral[5] - SWING_OFFSET; // CH4 (Tripod B - Back): 490 - 40

    // pos2: Tripod A (CH1, CH5, CH3) moves BACKWARD | Tripod B (CH6, CH2, CH4) moves FORWARD
    swing_pos2[0] = swing_neutral[0] + SWING_OFFSET; // CH1 (Tripod A - Back): 490 + 40
    swing_pos2[1] = swing_neutral[1] - SWING_OFFSET-5; // CH5 (Tripod A - Back): 375 - 40
    swing_pos2[2] = swing_neutral[2] + SWING_OFFSET; // CH3 (Tripod A - Back): 270 + 40
    swing_pos2[3] = swing_neutral[3] + SWING_OFFSET; // CH6 (Tripod B - Fwd):  300 + 40
    swing_pos2[4] = swing_neutral[4] - SWING_OFFSET; // CH2 (Tripod B - Fwd):  375 - 40
    swing_pos2[5] = swing_neutral[5] + SWING_OFFSET; // CH4 (Tripod B - Fwd):  490 + 40

    /* --- Turn Right Configurations --- */
    // Left side legs push backward / swing forward, Right side legs push forward / swing backward
    // Pos 1: Tripod A in air, Tripod B on ground
    turnR_pos1[0] = swing_neutral[0] - SWING_OFFSET; // CH1 (Left Front - A):  Fwd
    turnR_pos1[1] = swing_neutral[1] - SWING_OFFSET; // CH5 (Right Mid - A):   Back
    turnR_pos1[2] = swing_neutral[2] - SWING_OFFSET; // CH3 (Left Rear - A):   Fwd
    turnR_pos1[3] = swing_neutral[3] + SWING_OFFSET; // CH6 (Right Front - B): Fwd
    turnR_pos1[4] = swing_neutral[4] + SWING_OFFSET; // CH2 (Left Mid - B):    Back
    turnR_pos1[5] = swing_neutral[5] + SWING_OFFSET; // CH4 (Right Rear - B):  Fwd

    // Pos 2: Inverse of Pos 1
    turnR_pos2[0] = swing_neutral[0] + SWING_OFFSET; // CH1: Back
    turnR_pos2[1] = swing_neutral[1] + SWING_OFFSET; // CH5: Fwd
    turnR_pos2[2] = swing_neutral[2] + SWING_OFFSET; // CH3: Back
    turnR_pos2[3] = swing_neutral[3] - SWING_OFFSET; // CH6: Back
    turnR_pos2[4] = swing_neutral[4] - SWING_OFFSET; // CH2: Fwd
    turnR_pos2[5] = swing_neutral[5] - SWING_OFFSET; // CH4: Back

    // Pos 1: Tripod A in air, Tripod B on ground
    turnL_pos1[0] = swing_neutral[0] + SWING_OFFSET; // CH1 (Left Front - A):  Back
    turnL_pos1[1] = swing_neutral[1] + SWING_OFFSET; // CH5 (Right Mid - A):   Fwd
    turnL_pos1[2] = swing_neutral[2] + SWING_OFFSET; // CH3 (Left Rear - A):   Back
    turnL_pos1[3] = swing_neutral[3] - SWING_OFFSET; // CH6 (Right Front - B): Back
    turnL_pos1[4] = swing_neutral[4] - SWING_OFFSET; // CH2 (Left Mid - B):    Fwd
    turnL_pos1[5] = swing_neutral[5] - SWING_OFFSET; // CH4 (Right Rear - B):  Back

    // Pos 2: Inverse of Pos 1
    turnL_pos2[0] = swing_neutral[0] - SWING_OFFSET; // CH1: Fwd
    turnL_pos2[1] = swing_neutral[1] - SWING_OFFSET; // CH5: Back
    turnL_pos2[2] = swing_neutral[2] - SWING_OFFSET; // CH3: Fwd
    turnL_pos2[3] = swing_neutral[3] + SWING_OFFSET; // CH6: Fwd
    turnL_pos2[4] = swing_neutral[4] + SWING_OFFSET; // CH2: Back
    turnL_pos2[5] = swing_neutral[5] + SWING_OFFSET; // CH4: Fwd

    // Set all horizontal servos to calibrated neutral
    for (int8_t i = 0; i < 6; i++) {
        PCA9685_SetPWM(&hi2c2, (uint8_t)swing_channels[i], 0, (uint16_t)swing_neutral[i]);
    }

    // Initial stance: Tripod A lifted in air (250), Tripod B planted on ground (375)
    for (int8_t i = 0; i < 3; i++) {
        PCA9685_SetPWM(&hi2c2, (uint8_t)vertA_channels[i], 0, (uint16_t)vertA_down[i]);   // 250 (UP)
        PCA9685_SetPWM(&hi2c2, (uint8_t)vertB_channels[i], 0, (uint16_t)vertB_down[i]); // 375 (DOWN)
    }

    for (int8_t i = 0; i < 6; i++) {
        pwm_last[swing_channels[i]] = swing_neutral[i];
    }
    HAL_Delay(500);
}


void I2C_Scan(I2C_HandleTypeDef *hi2c)
{
    uint8_t i;
    HAL_StatusTypeDef result;

    printf("Scanning I2C bus...\r\n");

    for (i = 1; i < 128; i++)
    {
        /* HAL expects 7-bit address left-shifted by 1 */
        result = HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(i << 1), 2, 10);

        if (result == HAL_OK)
        {
            printf("I2C device found at address: 0x%02X\r\n", i);
        }
    }

    printf("I2C scan complete\r\n");
}
/*
void Task2_Run(void) {
    const float BOX_THRESHOLD = 50.0f;
    const int16_t CONFIRM_COUNT = 0;
    const float K_DIST = 1.2f;
    const float WALL_END_THRESHOLD = 600.0f;

    int16_t right_overshoot_count = 0;
    int16_t left_overshoot_count = 0;
    int16_t box_appearing_count = 0;

    // --- Phase 1: Follow right wall until wall ends ---
    Dev->I2cDevAddr = 0x32;
    VL53L0X_StartMeasurement(Dev);
    Dev->I2cDevAddr = 0x34;
    VL53L0X_StartMeasurement(Dev);

    // Wait for first valid sample from both right sensors
    int16_t r_front = -1;
    int16_t r_rear  = -1;
    uint32_t t0 = HAL_GetTick();
    while ((r_front < 0 || r_rear < 0) && (HAL_GetTick() - t0 < 200)) {
        if (r_front < 0) r_front = Read_ToF(0x32);
        if (r_rear  < 0) r_rear  = Read_ToF(0x34);
        HAL_Delay(5);
    }
    if (r_front < 0) r_front = 60;
    if (r_rear  < 0) r_rear  = 60;

    float right_wall_setpoint = ((float)r_front + (float)r_rear) * 0.5f;
    printf("Initial right setpoint: %.1f mm\r\n", right_wall_setpoint);

    while (1) {
        int16_t rf_new = Read_ToF(0x32);
        int16_t rr_new = Read_ToF(0x34);
        if (rf_new >= 0) r_front = rf_new;
        if (rr_new >= 0) r_rear  = rr_new;

        float avg_right = ((float)r_front + (float)r_rear) * 0.5f;
        float wall_error = ((float)r_front - (float)r_rear) + K_DIST * (avg_right - right_wall_setpoint);

        printf("R_F:%d R_R:%d Avg:%.1f Set:%.1f Err:%.1f\r\n",
               r_front, r_rear, avg_right, right_wall_setpoint, wall_error);

        if (r_front > WALL_END_THRESHOLD) {
            break; // Move to Phase 2
        } else {
            right_overshoot_count = 0;

            if (fabsf(wall_error) <= WALL_DEADBAND) {
                Gait_Step_Forward();
            } else {
                Gait_Turn_Proportional_Wall_Dual(wall_error, 0x32, 0x34, right_wall_setpoint, 1);
            }
        }
    }

    printf("phase 1 done\r\n");

    // --- Phase 2: Follow left wall until wall ends ---
    Dev->I2cDevAddr = 0x38;
    VL53L0X_StartMeasurement(Dev);
    Dev->I2cDevAddr = 0x36;
    VL53L0X_StartMeasurement(Dev);

    int16_t l_front = -1;
    int16_t l_rear  = -1;
    t0 = HAL_GetTick();
    while ((l_front < 0 || l_rear < 0) && (HAL_GetTick() - t0 < 200)) {
        if (l_front < 0) l_front = Read_ToF(0x38);
        if (l_rear  < 0) l_rear  = Read_ToF(0x36);
        HAL_Delay(5);
    }
    if (l_front < 0) l_front = 60;
    if (l_rear  < 0) l_rear  = 60;

    float left_wall_setpoint = ((float)l_front + (float)l_rear) * 0.5f;
    printf("Initial left setpoint: %.1f mm\r\n", left_wall_setpoint);

    while (1) {
        int16_t lf_new = Read_ToF(0x38);
        int16_t lr_new = Read_ToF(0x36);
        if (lf_new >= 0) l_front = lf_new;
        if (lr_new >= 0) l_rear  = lr_new;

        float avg_left = ((float)l_front + (float)l_rear) * 0.5f;
        float wall_error = ((float)l_front - (float)l_rear) + K_DIST * (avg_left - left_wall_setpoint);

        printf("L_F:%d L_R:%d Avg:%.1f Set:%.1f Err:%.1f\r\n",
               l_front, l_rear, avg_left, left_wall_setpoint, wall_error);

        if (l_front > WALL_END_THRESHOLD) {
            left_overshoot_count++;
            Gait_Step_Forward();
            if (left_overshoot_count > CONFIRM_COUNT) {
                break; // Move to Phase 3
            }
        } else {
            left_overshoot_count = 0;

            if (fabsf(wall_error) <= WALL_DEADBAND) {
                Gait_Step_Forward();
            } else {
                Gait_Turn_Proportional_Wall_Dual(wall_error, 0x38, 0x36, left_wall_setpoint, -1);
            }
        }
    }

    while (1) {
        printf("phase 2 done\r\n");
    }

    // --- Phase 3: Advance until box is detected in front ---
    Dev->I2cDevAddr = 0x30;
    VL53L0X_StartMeasurement(Dev);
    int16_t front_distance = 500;

    while (1) {
        int16_t fd_new = Read_ToF(0x30);
        if (fd_new >= 0) front_distance = fd_new;

        Gait_Step_Forward();

        if (front_distance < BOX_THRESHOLD) {
            box_appearing_count++;
            if (box_appearing_count > CONFIRM_COUNT) {
                break; // Box confirmed; exit Task2_Run
            }
        } else {
            box_appearing_count = 0;
        }
    }
}

void Task2_Run(void)
{
    const float WALL_END_THRESHOLD = 200.0f;
    const float BOX_THRESHOLD = 50.0f;
    const int16_t CONFIRM_COUNT = 0;

    int16_t left_overshoot_count = 0;
    int16_t box_appearing_count = 0;

    // =========================================================
    // PHASE 1: Follow RIGHT wall (0x32 = Front-Right, 0x34 = Rear-Right)
    // =========================================================
    Dev->I2cDevAddr = 0x32;
    VL53L0X_StartMeasurement(Dev);
    Dev->I2cDevAddr = 0x34;
    VL53L0X_StartMeasurement(Dev);

    int16_t r_front = 60;
    int16_t r_rear  = 60;

    while (1)
    {
        int16_t rf_new = Read_ToF(0x32);
        int16_t rr_new = Read_ToF(0x34);
        if (rf_new >= 0) r_front = rf_new;
        if (rr_new >= 0) r_rear  = rr_new;

        printf("R_Front: %d mm | R_Rear: %d mm | Diff: %d\r\n",
               r_front, r_rear, (r_front - r_rear));

        // 1. Check if right wall ended
        if ((float)r_front > WALL_END_THRESHOLD) {
            break;
        }

        // 2. Use rear-right sensor as reference for front-right sensor
        if ((float)r_front < ((float)r_rear - WALL_DEADBAND)) {
            // Front is closer than rear -> turn outward (LEFT = -1)
            Gait_Turn_Small_Step(-1);
        }
        else if ((float)r_front > ((float)r_rear + WALL_DEADBAND)) {
            // Front is farther than rear -> turn toward right wall (RIGHT = 1)
            Gait_Turn_Small_Step(1);
        }
        else {
            // Parallel within deadband -> walk straight
            Gait_Step_Forward();
        }
    }

    printf("Phase 1 done!\r\n");

    // =========================================================
    // PHASE 2: Follow LEFT wall (0x38 = Front-Left, 0x36 = Rear-Left)
    // =========================================================
    Dev->I2cDevAddr = 0x38;
    VL53L0X_StartMeasurement(Dev);
    Dev->I2cDevAddr = 0x36;
    VL53L0X_StartMeasurement(Dev);

    int16_t l_front = 60;
    int16_t l_rear  = 60;

    while (1)
    {
        int16_t lf_new = Read_ToF(0x38);
        int16_t lr_new = Read_ToF(0x36);
        if (lf_new >= 0) l_front = lf_new;
        if (lr_new >= 0) l_rear  = lr_new;

        printf("L_Front: %d mm | L_Rear: %d mm | Diff: %d\r\n",
               l_front, l_rear, (l_front - l_rear));

        // 1. Check if left wall ended
        if ((float)l_front > WALL_END_THRESHOLD) {
            left_overshoot_count++;
            Gait_Step_Forward();
            if (left_overshoot_count > CONFIRM_COUNT) {
                break;
            }
        }
        else {
            left_overshoot_count = 0;

            // 2. Use rear-left sensor as reference for front-left sensor
            if ((float)l_front < ((float)l_rear - WALL_DEADBAND)) {
                // Front is closer than rear -> turn outward (RIGHT = 1)
                Gait_Turn_Small_Step(1);
            }
            else if ((float)l_front > ((float)l_rear + WALL_DEADBAND)) {
                // Front is farther than rear -> turn toward left wall (LEFT = -1)
                Gait_Turn_Small_Step(-1);
            }
            else {
                // Parallel within deadband -> walk straight
                Gait_Step_Forward();
            }
        }
    }

    printf("Phase 2 done!\r\n");

    // =========================================================
    // PHASE 3: Advance until box is detected in front (0x30)
    // =========================================================
    Dev->I2cDevAddr = 0x30;
    VL53L0X_StartMeasurement(Dev);
    int16_t front_distance = 500;

    while (1)
    {
        int16_t val = Read_ToF(0x30);
        if (val >= 0) front_distance = val;

        Gait_Step_Forward();

        if ((float)front_distance < BOX_THRESHOLD) {
            box_appearing_count++;
            if (box_appearing_count > CONFIRM_COUNT) {
                break;
            }
        } else {
            box_appearing_count = 0;
        }
    }
}

void Task2_Run(void)
{
    const float WALL_END_THRESHOLD = 600.0f;
    const float BOX_THRESHOLD = 50.0f;
    const int16_t CONFIRM_COUNT = 0;

    int16_t left_overshoot_count = 0;
    int16_t box_appearing_count = 0;

    // =========================================================
    // PHASE 1: Follow RIGHT wall (0x32 = Front-Right sensor)
    // =========================================================
    Dev->I2cDevAddr = 0x32;
    VL53L0X_StartMeasurement(Dev);

    int16_t r_front = -1;
    uint32_t t0 = HAL_GetTick();
    while (r_front < 0 && (HAL_GetTick() - t0 < 200)) {
        r_front = Read_ToF(0x32);
        HAL_Delay(5);
    }
    if (r_front < 0) r_front = 60;

    float right_setpoint = (float)r_front;
    printf("Initial Right Setpoint: %.1f mm\r\n", right_setpoint);

    while (1)
    {
        int16_t val = Read_ToF(0x32);
        if (val >= 0) r_front = val;

        printf("R_Front: %d mm (Setpoint: %.1f)\r\n", r_front, right_setpoint);

        // 1. Check if right wall ended
        if ((float)r_front > WALL_END_THRESHOLD) {
            break;
        }

        // 2. Compare front-right sensor directly against initial setpoint
        if ((float)r_front < (right_setpoint - WALL_DEADBAND)) {
            // Too close to right wall -> turn opposite (LEFT = -1)
            Gait_Turn_Small_Step(-1);
        }
        else if ((float)r_front > (right_setpoint + WALL_DEADBAND)) {
            // Too far from right wall -> turn toward wall (RIGHT = 1)
            Gait_Turn_Small_Step(1);
        }
        else {
            // Inside deadband -> walk straight
            Gait_Step_Forward();
        }
    }

    printf("Phase 1 done!\r\n");

    // =========================================================
    // PHASE 2: Follow LEFT wall (0x38 = Front-Left sensor)
    // =========================================================
    Dev->I2cDevAddr = 0x38;
    VL53L0X_StartMeasurement(Dev);

    int16_t l_front = -1;
    t0 = HAL_GetTick();
    while (l_front < 0 && (HAL_GetTick() - t0 < 200)) {
        l_front = Read_ToF(0x38);
        HAL_Delay(5);
    }
    if (l_front < 0) l_front = 60;

    float left_setpoint = (float)l_front;
    printf("Initial Left Setpoint: %.1f mm\r\n", left_setpoint);

    while (1)
    {
        int16_t val = Read_ToF(0x38);
        if (val >= 0) l_front = val;

        printf("L_Front: %d mm (Setpoint: %.1f)\r\n", l_front, left_setpoint);

        // 1. Check if left wall ended
        if ((float)l_front > WALL_END_THRESHOLD) {
            left_overshoot_count++;
            Gait_Step_Forward();
            if (left_overshoot_count > CONFIRM_COUNT) {
                break;
            }
        }
        else {
            left_overshoot_count = 0;

            // 2. Compare front-left sensor directly against initial setpoint
            if ((float)l_front < (left_setpoint - WALL_DEADBAND)) {
                // Too close to left wall -> turn opposite (RIGHT = 1)
                Gait_Turn_Small_Step(1);
            }
            else if ((float)l_front > (left_setpoint + WALL_DEADBAND)) {
                // Too far from left wall -> turn toward wall (LEFT = -1)
                Gait_Turn_Small_Step(-1);
            }
            else {
                // Inside deadband -> walk straight
                Gait_Step_Forward();
            }
        }
    }

    printf("Phase 2 done!\r\n");

    // =========================================================
    // PHASE 3: Advance until box is detected in front (0x30)
    // =========================================================
    Dev->I2cDevAddr = 0x30;
    VL53L0X_StartMeasurement(Dev);
    int16_t front_distance = 500;

    while (1)
    {
        int16_t val = Read_ToF(0x30);
        if (val >= 0) front_distance = val;

        Gait_Step_Forward();

        if ((float)front_distance < BOX_THRESHOLD) {
            box_appearing_count++;
            if (box_appearing_count > CONFIRM_COUNT) {
                break;
            }
        } else {
            box_appearing_count = 0;
        }
    }
} */

void Task2_Run(void)
{
    const float WALL_END_THRESHOLD = 200.0f;
    const float BOX_THRESHOLD = 50.0f;
    const int16_t CONFIRM_COUNT = 0;

    int16_t box_appearing_count = 0;

    // =========================================================
    // PHASE 1: Follow RIGHT wall (0x32 = Front-Right, 0x34 = Rear-Right)
    // =========================================================
    Dev->I2cDevAddr = 0x32;
    VL53L0X_StartMeasurement(Dev);
    Dev->I2cDevAddr = 0x34;
    VL53L0X_StartMeasurement(Dev);

    // Auto-calibrate right sensor offset while stationary & parallel
    float right_offset = Calibrate_Side_Offset(0x32, 0x34);

    int16_t r_front = 60;
    int16_t r_rear  = 60;

    while (1)
    {
        int16_t rf_new = Read_ToF(0x32);
        int16_t rr_new = Read_ToF(0x34);
        if (rf_new >= 0) r_front = rf_new;
        if (rr_new >= 0) r_rear  = rr_new;

        // Apply auto-calibrated offset to front sensor
        float r_front_cal = (float)r_front - right_offset;

        printf("R_F_cal: %.1f (raw %d) | R_R: %d | Diff: %.1f\r\n",
               r_front_cal, r_front, r_rear, (r_front_cal - (float)r_rear));

        // 1. Check if right wall ended (directional check so only front clearing wall triggers)
        if (((float)r_front > WALL_END_THRESHOLD) || ((r_front_cal - (float)r_rear) > 100.0f)) {
            break;
        }

        // 2. Compare calibrated front-right sensor against rear-right reference
        if (r_front_cal < ((float)r_rear - WALL_DEADBAND)) {
            // Front is closer than rear -> turn outward (LEFT = -1)
            Gait_Turn_Small_Step(-1);
        }
        else if (r_front_cal > ((float)r_rear + WALL_DEADBAND)) {
            // Front is farther than rear -> turn toward right wall (RIGHT = 1)
            Gait_Turn_Small_Step(1);
        }
        else {
            // Parallel within deadband -> walk straight
            Gait_Step_Forward();
        }
    }

    printf("Phase 1 done!\r\n");

    // =========================================================
    // PHASE 2: Follow LEFT wall (0x38 = Front-Left, 0x36 = Rear-Left)
    // =========================================================
    Dev->I2cDevAddr = 0x38;
    VL53L0X_StartMeasurement(Dev);
    Dev->I2cDevAddr = 0x36;
    VL53L0X_StartMeasurement(Dev);

    // Auto-calibrate left sensor offset as soon as the left wall appears
    float left_offset = Calibrate_Side_Offset(0x38, 0x36);

    int16_t l_front = 60;
    int16_t l_rear  = 60;

    while (1)
    {
        int16_t lf_new = Read_ToF(0x38);
        int16_t lr_new = Read_ToF(0x36);
        if (lf_new >= 0) l_front = lf_new;
        if (lr_new >= 0) l_rear  = lr_new;

        // Apply auto-calibrated offset to front sensor
        float l_front_cal = (float)l_front - left_offset;

        printf("L_F_cal: %.1f (raw %d) | L_R: %d | Diff: %.1f\r\n",
               l_front_cal, l_front, l_rear, (l_front_cal - (float)l_rear));

        // 1. Check if left wall ended
        if (((float)l_front > WALL_END_THRESHOLD) || ((l_front_cal - (float)l_rear) > 150.0f)) {
            printf("Left wall ended! Moving to Phase 3.\r\n");
            break;
        }

        // 2. Compare calibrated front-left sensor against rear-left reference
        if (l_front_cal < ((float)l_rear - WALL_DEADBAND)) {
            // Front is closer than rear -> turn outward (RIGHT = 1)
            Gait_Turn_Small_Step(1);
        }
        else if (l_front_cal > ((float)l_rear + WALL_DEADBAND)) {
            // Front is farther than rear -> turn toward left wall (LEFT = -1)
            Gait_Turn_Small_Step(-1);
        }
        else {
            // Parallel within deadband -> walk straight
            Gait_Step_Forward();
        }
    }

    printf("Phase 2 done!\r\n");

    // =========================================================
    // PHASE 3: Advance until box is detected in front (0x30)
    // =========================================================
    Dev->I2cDevAddr = 0x30;
    VL53L0X_StartMeasurement(Dev);
    int16_t front_distance = 500;

    while (1)
    {
        int16_t val = Read_ToF(0x30);
        if (val >= 0) front_distance = val;

        Gait_Step_Forward();

        if ((float)front_distance < BOX_THRESHOLD) {
            box_appearing_count++;
            if (box_appearing_count > CONFIRM_COUNT) {
                break;
            }
        } else {
            box_appearing_count = 0;
        }
    }
}

/**
 * @brief Samples front and rear side ToF sensors at startup (robot placed parallel to wall)
 *        and returns (front_avg - rear_avg) to cancel sensor-to-sensor bias.
 */
static float Calibrate_Side_Offset(uint8_t front_addr, uint8_t rear_addr)
{
    int32_t sum_f = 0;
    int32_t sum_r = 0;
    uint8_t valid_samples = 0;
    uint32_t t0 = HAL_GetTick();

    while (valid_samples < 8 && (HAL_GetTick() - t0 < 600))
    {
        int16_t f = Read_ToF(front_addr);
        int16_t r = Read_ToF(rear_addr);

        if (f > 0 && f < 500 && r > 0 && r < 500)
        {
            sum_f += f;
            sum_r += r;
            valid_samples++;
        }
        HAL_Delay(35); // Wait ~1 VL53L0X timing budget (33 ms) per sample
    }

    if (valid_samples == 0)
    {
        printf("Calib failed (no valid samples), using offset = 0\r\n");
        return 0.0f;
    }

    float avg_f = (float)sum_f / (float)valid_samples;
    float avg_r = (float)sum_r / (float)valid_samples;
    float offset = avg_f - avg_r;

    printf("Calibrated [0x%02X - 0x%02X]: F_avg=%.1f, R_avg=%.1f, Offset=%.1f mm\r\n",
           front_addr, rear_addr, avg_f, avg_r, offset);

    return offset;
}



/**
 * @brief Proportional wall-following turn using Front and Rear sensors on the same side.
 * @param front_addr: 8-bit I2C address of front-side ToF
 * @param rear_addr:  8-bit I2C address of rear-side ToF
 * @param setpoint:   desired average distance from wall (mm)
 * @param side_sign:  +1 for Right wall, -1 for Left wall
 */
void Gait_Turn_Proportional_Wall_Dual(float wall_error, uint8_t front_addr, uint8_t rear_addr, float setpoint, int8_t side_sign)
{
    const float K_DIST = 0.7f;

    float err = wall_error * side_sign * WALL_TURN_DIR;
    float mag = fabsf(err);

    float scale = (mag - WALL_DEADBAND) * WALL_TURN_GAIN;
    if (scale < WALL_TURN_MIN_SCALE) scale = WALL_TURN_MIN_SCALE;
    if (scale > 0.75f)               scale = 0.75f;

    int16_t *tpl1 = (err > 0) ? turnR_pos1 : turnL_pos1;
    int16_t *tpl2 = (err > 0) ? turnR_pos2 : turnL_pos2;

    int16_t p1[6], p2[6], start[6];
    for (int8_t i = 0; i < 6; i++) {
        p1[i]    = swing_neutral[i] + (int16_t)((float)(tpl1[i] - swing_neutral[i]) * scale);
        p2[i]    = swing_neutral[i] + (int16_t)((float)(tpl2[i] - swing_neutral[i]) * scale);
        start[i] = pwm_last[swing_channels[i]];
    }

    // Phase 1: Tripod A swings
    Smooth_Move(swing_channels, start, p1, 6, 25, 10);
    HAL_Delay(20);

    // Mid-turn early exit check using Read_ToF()
    int16_t f_cur = Read_ToF(front_addr);
    int16_t r_cur = Read_ToF(rear_addr);
    if (f_cur >= 0 && r_cur >= 0)
    {
        float avg_cur = ((float)f_cur + (float)r_cur) * 0.5f;
        float new_err = ((float)f_cur - (float)r_cur) + K_DIST * (avg_cur - setpoint);

        if (fabsf(new_err) <= WALL_DEADBAND || (new_err * wall_error) < 0.0f)
        {
            return;
        }
    }

    // Weight transfer: A down, B up
    Smooth_Move(vertA_channels, vertA_up, vertA_down, 3, 12, 15);
    Smooth_Move(vertB_channels, vertB_down, vertB_up, 3, 12, 15);
    HAL_Delay(20);

    // Phase 2: Tripod B swings
    Smooth_Move(swing_channels, p1, p2, 6, 25, 10);
    HAL_Delay(20);

    // Weight transfer: B down, A up
    Smooth_Move(vertB_channels, vertB_up, vertB_down, 3, 12, 15);
    Smooth_Move(vertA_channels, vertA_down, vertA_up, 3, 12, 15);
    HAL_Delay(20);
}

/**
 * @brief Executes one gentle micro-turn step toward or away from a wall.
 * @param turn_dir:  1 = Turn Right, -1 = Turn Left
 */
void Gait_Turn_Small_Step(int8_t turn_dir)
{
    const float TURN_SCALE = 0.30f; // Tune: 0.20f for smaller nudge, 0.35f for stronger nudge

    int16_t *tpl1 = (turn_dir > 0) ? turnR_pos1 : turnL_pos1;
    int16_t *tpl2 = (turn_dir > 0) ? turnR_pos2 : turnL_pos2;

    int16_t p1[6], p2[6], start[6];
    for (int8_t i = 0; i < 6; i++) {
        p1[i]    = swing_neutral[i] + (int16_t)((float)(tpl1[i] - swing_neutral[i]) * TURN_SCALE);
        p2[i]    = swing_neutral[i] + (int16_t)((float)(tpl2[i] - swing_neutral[i]) * TURN_SCALE);
        start[i] = pwm_last[swing_channels[i]];
    }

    // Phase 1: Tripod A swings
    Smooth_Move(swing_channels, start, p1, 6, 25, 10);
    HAL_Delay(20);

    // Weight transfer: A down, B up
    Smooth_Move(vertA_channels, vertA_up, vertA_down, 3, 12, 15);
    Smooth_Move(vertB_channels, vertB_down, vertB_up, 3, 12, 15);
    HAL_Delay(20);

    // Phase 2: Tripod B swings
    Smooth_Move(swing_channels, p1, p2, 6, 25, 10);
    HAL_Delay(20);

    // Weight transfer: B down, A up
    Smooth_Move(vertB_channels, vertB_up, vertB_down, 3, 12, 15);
    Smooth_Move(vertA_channels, vertA_down, vertA_up, 3, 12, 15);
    HAL_Delay(20);
}



int16_t Read_ToF(uint8_t addr)
{
    Dev->I2cDevAddr = addr;
    VL53L0X_GetMeasurementDataReady(Dev, &isReady);

    if (isReady)
    {
        VL53L0X_GetRangingMeasurementData(Dev, &RangingData);
        VL53L0X_ClearInterruptMask(Dev, 0);

        if (RangingData.RangeStatus == 0)
        {
            return (int16_t)RangingData.RangeMilliMeter;
        }
        return 999; // Measurement finished, no target in range (wall ended)
    }

    return -1; // Measurement still in progress
}

void Gait_Turn_Proportional_Wall(float wall_error, uint8_t tof_addr, float setpoint)
{
    // For right wall: positive error (too far from wall) -> turn RIGHT
    //                 negative error (too close to wall) -> turn LEFT
    float err = wall_error * WALL_TURN_DIR;
    float mag = fabsf(err);

    float scale = (mag - WALL_DEADBAND) * WALL_TURN_GAIN;
    if (scale < WALL_TURN_MIN_SCALE) scale = WALL_TURN_MIN_SCALE;
    if (scale > 1.0f)                scale = 1.0f;

    // err > 0 (too far from right wall) -> turnR; err < 0 (too close) -> turnL
    int16_t *tpl1 = (err > 0) ? turnR_pos1 : turnL_pos1;
    int16_t *tpl2 = (err > 0) ? turnR_pos2 : turnL_pos2;

    int16_t p1[6], p2[6], start[6];
    for (int8_t i = 0; i < 6; i++) {
        p1[i]    = swing_neutral[i] + (int16_t)((float)(tpl1[i] - swing_neutral[i]) * scale);
        p2[i]    = swing_neutral[i] + (int16_t)((float)(tpl2[i] - swing_neutral[i]) * scale);
        start[i] = pwm_last[swing_channels[i]];
    }

    // Phase 1: Tripod A in air swings to p1, Tripod B pushes on ground
    Smooth_Move(swing_channels, start, p1, 6, 40, 10);
    HAL_Delay(30);

    // Mid-turn early exit check using the ToF sensor (instead of IR line sensor)
    int16_t cur_dist = Read_VL53L0X_mm(tof_addr, (int16_t)(setpoint + wall_error), 0);
    float new_err = fabsf((float)cur_dist - setpoint);
    if (new_err <= WALL_DEADBAND)
    {
        return; // Already back inside the wall deadband!
    }

    // Weight transfer: A down, B up
    Smooth_Move(vertA_channels, vertA_up, vertA_down, 3, 12, 15);
    Smooth_Move(vertB_channels, vertB_down, vertB_up, 3, 12, 15);
    HAL_Delay(30);

    // Phase 2: Tripod B in air swings to p2, Tripod A pushes on ground
    Smooth_Move(swing_channels, p1, p2, 6, 40, 10);
    HAL_Delay(30);

    // Weight transfer: B down, A up
    Smooth_Move(vertB_channels, vertB_up, vertB_down, 3, 12, 15);
    Smooth_Move(vertA_channels, vertA_down, vertA_up, 3, 12, 15);
    HAL_Delay(30);
}

void Gait_Turn_Proportional(float line_error)
{
    float err = line_error * TURN_DIR;
    float mag = (err < 0) ? -err : err;

    // Scale 0..1 : 0 at the deadband edge, 1 at full turn
    float scale = (mag - LINE_DEADBAND) * TURN_GAIN;
    if (scale < TURN_MIN_SCALE) scale = TURN_MIN_SCALE;
    if (scale > 1.0f)           scale = 1.0f;

    // Pick direction: use the existing, already-working turn arrays as the template
    int16_t *tpl1 = (err > 0) ? turnL_pos1 : turnR_pos1;
    int16_t *tpl2 = (err > 0) ? turnL_pos2 : turnR_pos2;

    int16_t p1[6], p2[6], start[6];
    for (int8_t i = 0; i < 6; i++) {
        p1[i]    = swing_neutral[i] + (int16_t)((float)(tpl1[i] - swing_neutral[i]) * scale);
        p2[i]    = swing_neutral[i] + (int16_t)((float)(tpl2[i] - swing_neutral[i]) * scale);
        start[i] = pwm_last[swing_channels[i]];       // begin from where the legs really are
    }

    // Phase 1: Tripod A in air swings to p1, Tripod B pushes on ground
    Smooth_Move(swing_channels, start, p1, 6, 40, 10);
    HAL_Delay(30);

    Update_Sensors();
    float new_err = Calculate_Line_Error();
    if (new_err < 0) new_err = -new_err;
    if (new_err <= LINE_DEADBAND)
    {
        return;   // positions are already saved in pwm_last[]; main loop will call Gait_Step_Forward()
    }

    // Weight transfer: A down, B up
    Smooth_Move(vertA_channels, vertA_up, vertA_down, 3, 12, 15);
    Smooth_Move(vertB_channels, vertB_down, vertB_up, 3, 12, 15);
    HAL_Delay(30);

    // Phase 2: Tripod B in air swings to p2, Tripod A pushes on ground
    Smooth_Move(swing_channels, p1, p2, 6, 40, 10);
    HAL_Delay(30);

    // Weight transfer: B down, A up
    Smooth_Move(vertB_channels, vertB_up, vertB_down, 3, 12, 15);
    Smooth_Move(vertA_channels, vertA_down, vertA_up, 3, 12, 15);
    HAL_Delay(30);
}


uint8_t Button_UpdateMulti(uint8_t idx)
{
    // read the button state
	uint8_t pressed;
	if (HAL_GPIO_ReadPin(BUTTON_PORT[idx], BUTTON_PIN[idx]) == GPIO_PIN_RESET){
		pressed = 1;
	}
	else{
		pressed = 0;
	}
    uint32_t now = HAL_GetTick();

    // IDLE
    if (buttons[idx].state == 0)
    {
        if (pressed)
        {
            buttons[idx].state = 1;
            buttons[idx].lastTick = now;
        }
    }

    // DEBOUNCE
    if (buttons[idx].state == 1)
    {
        if ((now - buttons[idx].lastTick) >= DEBOUNCE_TIME)
        {
            if (pressed)
            {
                buttons[idx].state = 2;
                return 1;  // one press detected
            }
            else
            {
                buttons[idx].state = 0;  // false trigger
            }
        }
    }

    // PRESSED
    if (buttons[idx].state == 2)
    {
        if (!pressed)
        {
            buttons[idx].state = 0;  // released
        }
    }

    return 0;
}

void Line_Follow_Step(float line_error)
{
    float mag = (line_error < 0) ? -line_error : line_error;

    if (mag <= LINE_DEADBAND) {
        Gait_Step_Forward();
    } else {
        Gait_Turn_Proportional(line_error);
    }
}

void Print_IR_Array(void)
{
    printf("IR: %4u %4u %4u %4u %4u %4u %4u %4u\r\n",
           (unsigned)sensor_analog[0], (unsigned)sensor_analog[1],
           (unsigned)sensor_analog[2], (unsigned)sensor_analog[3],
           (unsigned)sensor_analog[4], (unsigned)sensor_analog[5],
           (unsigned)sensor_analog[6], (unsigned)sensor_analog[7]);
}

void Gait_Step_Forward(void)
{
    int16_t start[6];
    for (int8_t i = 0; i < 6; i++) start[i] = pwm_last[swing_channels[i]];

    // 1. Tripod A swings FORWARD in air, Tripod B pushes BACKWARD on ground
    Smooth_Move(swing_channels, start, swing_pos1, 6, 70, 10);   // <-- was swing_pos2
    HAL_Delay(50);
    // 1. Tripod A swings FORWARD in air, Tripod B pushes BACKWARD on ground
    //Smooth_Move(swing_channels, swing_pos2, swing_pos1, 6, 70, 10);
    //HAL_Delay(50);

    // 2. Transfer weight: Tripod A touches DOWN (375), Tripod B lifts UP (250)
    Smooth_Move(vertA_channels, vertA_up, vertA_down, 3, 12, 5);
    Smooth_Move(vertB_channels, vertB_down, vertB_up, 3, 12, 5);
    HAL_Delay(50);

    // 3. Tripod B swings FORWARD in air, Tripod A pushes BACKWARD on ground
    Smooth_Move(swing_channels, swing_pos1, swing_pos2, 6, 70, 10);
    HAL_Delay(50);

    // 4. Transfer weight: Tripod B touches DOWN (375), Tripod A lifts UP (250)
    Smooth_Move(vertB_channels, vertB_up, vertB_down, 3, 12, 5);
    Smooth_Move(vertA_channels, vertA_down, vertA_up, 3, 12, 5);
    HAL_Delay(50);
}

void Gait_Step_Backward(void)
{
    // 1. Tripod A swings BACKWARD in air, Tripod B pushes FORWARD on ground
    Smooth_Move(swing_channels, swing_pos1, swing_pos2, 6, 70, 10);
    HAL_Delay(50);

    // 2. Transfer weight: Tripod A touches DOWN (375), Tripod B lifts UP (250)
    Smooth_Move(vertA_channels, vertA_up, vertA_down, 3, 12, 5);
    Smooth_Move(vertB_channels, vertB_down, vertB_up, 3, 12, 5);
    HAL_Delay(50);

    // 3. Tripod B swings BACKWARD in air, Tripod A pushes FORWARD on ground
    Smooth_Move(swing_channels, swing_pos2, swing_pos1, 6, 70, 10);
    HAL_Delay(50);

    // 4. Transfer weight: Tripod B touches DOWN (375), Tripod A lifts UP (250)
    Smooth_Move(vertB_channels, vertB_up, vertB_down, 3, 12, 5);
    Smooth_Move(vertA_channels, vertA_down, vertA_up, 3, 12, 5);
    HAL_Delay(50);
}

/*
 * @brief Executes one step rotating counter-clockwise (Left)
 */
void Gait_Turn_Left(void)
{
    // Phase 1: Tripod A moves in air to turnL_pos1, Tripod B pushes on ground
    Smooth_Move(swing_channels, turnL_pos2, turnL_pos1, 6, 70, 10);
    HAL_Delay(50);

    // Transfer weight: Tripod A down (375), Tripod B up (250)
    Smooth_Move(vertA_channels, vertA_up, vertA_down, 3, 12, 15);
    Smooth_Move(vertB_channels, vertB_down, vertB_up, 3, 12, 15);
    HAL_Delay(50);

    // Phase 2: Tripod B moves in air to turnL_pos2, Tripod A pushes on ground
    Smooth_Move(swing_channels, turnL_pos1, turnL_pos2, 6, 70, 10);
    HAL_Delay(50);

    // Transfer weight: Tripod B down (375), Tripod A up (250)
    Smooth_Move(vertB_channels, vertB_up, vertB_down, 3, 12, 15);
    Smooth_Move(vertA_channels, vertA_down, vertA_up, 3, 12, 15);
    HAL_Delay(50);
}


void Gait_Turn_Right(void)
{
    // Phase 1: Tripod A moves in air to turnR_pos1, Tripod B pushes on ground
    Smooth_Move(swing_channels, turnR_pos2, turnR_pos1, 6, 70, 10);
    HAL_Delay(50);

    // Transfer weight: Tripod A down (375), Tripod B up (250)
    Smooth_Move(vertA_channels, vertA_up, vertA_down, 3, 12, 15);
    Smooth_Move(vertB_channels, vertB_down, vertB_up, 3, 12, 15);
    HAL_Delay(50);

    // Phase 2: Tripod B moves in air to turnR_pos2, Tripod A pushes on ground
    Smooth_Move(swing_channels, turnR_pos1, turnR_pos2, 6, 70, 10);
    HAL_Delay(50);

    // Transfer weight: Tripod B down (375), Tripod A up (250)
    Smooth_Move(vertB_channels, vertB_up, vertB_down, 3, 12, 15);
    Smooth_Move(vertA_channels, vertA_down, vertA_up, 3, 12, 15);
    HAL_Delay(50);
}


/**
 * @brief Walks forward while steering using error from the IR array with a deadband of [-2, 2].
 * @param line_error Float error from Calculate_Line_Error()
 * @param Kp Proportional scaling factor
 */

void Update_Sensors(void)
{
    if (message_ready_analog)
    {
        char local[RX_BUFFER_SIZE];

        __disable_irq();
        strcpy(local, final_buffer_analog);
        message_ready_analog = 0;
        __enable_irq();

        ParseAnalog(local, sensor_analog);
    }
}

void Gait_Step_Forward_With_Line(float line_error, float Kp)
{
    int16_t steer_trim = 0;

    // Apply correction ONLY when error is outside the [-2, 2] deadband
    if (line_error > -2.0f) {
        // Line is to the left (robot steers Left)
        steer_trim = (int16_t)((line_error - 2.0f) * Kp);
    } 
    else if (line_error < 2.0f) {
        // Line is to the right (robot steers Right)
        steer_trim = (int16_t)((line_error + 2.0f) * Kp);
    } 
    else {
        // Within acceptable range: keep robot moving straight
        steer_trim = 0;
    }

    // Clamp trim to prevent servos from exceeding limits
    if (steer_trim > MAX_STEER_TRIM)  steer_trim = MAX_STEER_TRIM;
    if (steer_trim < -MAX_STEER_TRIM) steer_trim = -MAX_STEER_TRIM;

    // Prepare dynamic swing targets
    int16_t dynamic_pos1[6];
    int16_t dynamic_pos2[6];

    for (int8_t i = 0; i < 6; i++) {
        dynamic_pos1[i] = swing_pos1[i];
        dynamic_pos2[i] = swing_pos2[i];
    }

    // Modulate middle legs (CH5 = index 1, CH2 = index 4)
    dynamic_pos1[4] -= steer_trim; // CH2
    dynamic_pos1[1] += steer_trim; // CH5

    dynamic_pos2[1] -= steer_trim; // CH5
    dynamic_pos2[4] += steer_trim; // CH2

    // --- PHASE 1 ---
    Smooth_Move(swing_channels, dynamic_pos2, dynamic_pos1, 6, 25, 20);
    HAL_Delay(30);

    // Weight transfer: Tripod A DOWN (375), Tripod B UP (250)
    Smooth_Move(vertA_channels, vertA_up, vertA_down, 3, 12, 15);
    Smooth_Move(vertB_channels, vertB_down, vertB_up, 3, 12, 15);
    HAL_Delay(30);

    // --- PHASE 2 ---
    Smooth_Move(swing_channels, dynamic_pos1, dynamic_pos2, 6, 25, 20);
    HAL_Delay(30);

    // Weight transfer: Tripod B DOWN (375), Tripod A UP (250)
    Smooth_Move(vertB_channels, vertB_up, vertB_down, 3, 12, 15);
    Smooth_Move(vertA_channels, vertA_down, vertA_up, 3, 12, 15);
    HAL_Delay(30);
}

float Yaw_GetError(void)
{
    float err = YAW_DIR * (target_yaw - ICM20602_GetYaw());

    // wrap to -180..180
    while (err > 180.0f)  err -= 360.0f;
    while (err < -180.0f) err += 360.0f;

    return err;
}

void Gait_Turn_Proportional_Yaw(float yaw_error)
{
    float mag = (yaw_error < 0) ? -yaw_error : yaw_error;

    // Scale: bigger error -> bigger turn
    float scale = (mag - YAW_DEADBAND) * YAW_TURN_GAIN;
    if (scale < YAW_TURN_MIN) scale = YAW_TURN_MIN;
    if (scale > 1.0f)         scale = 1.0f;

    // error > 0 -> turn left, error < 0 -> turn right
    int16_t *tpl1 = (yaw_error > 0) ? turnL_pos1 : turnR_pos1;
    int16_t *tpl2 = (yaw_error > 0) ? turnL_pos2 : turnR_pos2;

    int16_t p1[6], p2[6], start[6];
    for (int8_t i = 0; i < 6; i++) {
        p1[i]    = swing_neutral[i] + (int16_t)((float)(tpl1[i] - swing_neutral[i]) * scale);
        p2[i]    = swing_neutral[i] + (int16_t)((float)(tpl2[i] - swing_neutral[i]) * scale);
        start[i] = pwm_last[swing_channels[i]];
    }

    // Phase 1: Tripod A in air swings to p1, Tripod B pushes
    Smooth_Move(swing_channels, start, p1, 6, 40, 10);
    Delay_With_Yaw(30);

    // Already straight again? Stop turning. Positions are saved in pwm_last[]
    float e = Yaw_GetError();
    if (e < 0) e = -e;
    if (e <= YAW_DEADBAND) return;

    // Weight transfer: A down, B up
    Smooth_Move(vertA_channels, vertA_up, vertA_down, 3, 12, 15);
    Smooth_Move(vertB_channels, vertB_down, vertB_up, 3, 12, 15);
    Delay_With_Yaw(30);

    // Phase 2: Tripod B in air swings to p2, Tripod A pushes
    Smooth_Move(swing_channels, p1, p2, 6, 40, 10);
    Delay_With_Yaw(30);

    // Weight transfer: B down, A up
    Smooth_Move(vertB_channels, vertB_up, vertB_down, 3, 12, 15);
    Smooth_Move(vertA_channels, vertA_down, vertA_up, 3, 12, 15);
    Delay_With_Yaw(30);
}

void Gait_Yaw_Step(void)
{
    float err = Yaw_GetError();
    float mag = (err < 0) ? -err : err;

    printf("Target: %.1f | Err: %.1f\r\n", target_yaw, err);

    if (mag <= YAW_DEADBAND) {
        Gait_Step_Forward();              // straight
    } else {
    	printf("correcting\r\n");
        Gait_Turn_Proportional_Yaw(err);  // turn, then next call re-checks
    }
}

static void Delay_With_Yaw(uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < ms)
    {
        Get_Yaw_Continuously();
        //printf("Err: %.1f\r\n", Yaw_GetError());
        HAL_Delay(2);
    }
}





static uint8_t Turn_Done(float start_err)
{
    float e = Yaw_GetError();

    if (e * start_err <= 0.0f) return 1;    // crossed zero
    if (fabsf(e) <= YAW_STOP_TOL) return 1; // close enough
    return 0;
}

// Same as Smooth_Move, but returns 1 if it stopped early
static uint8_t Smooth_Move_Turn(int8_t *channels, int16_t *from_vals, int16_t *to_vals,
                                int8_t count, int16_t steps, int32_t step_delay_ms, float start_err)
{
    for (int16_t i = 1; i <= steps; i++)
    {
        for (int8_t ch = 0; ch < count; ch++)
        {
            int32_t cur = (int32_t)from_vals[ch] +
                          (((int32_t)to_vals[ch] - (int32_t)from_vals[ch]) * i) / steps;
            PCA9685_SetPWM(&hi2c2, (uint8_t)channels[ch], 0, (uint16_t)cur);
            pwm_last[channels[ch]] = (int16_t)cur;
        }
        Delay_With_Yaw(step_delay_ms);

        if (Turn_Done(start_err)) return 1;
    }
    return 0;
}





// Repeats the turn gait until the yaw has changed by angle_deg (+ = left, - = right)
static void Turn_Run(int16_t *pos1, int16_t *pos2, float angle_deg)
{
    // fresh dt, then set the target relative to the current heading
    previousTime = HAL_GetTick();
    Get_Yaw_Continuously();
    target_yaw = ICM20602_GetYaw() + YAW_DIR * angle_deg;

    float start_err = Yaw_GetError();     // about +90 or -90

    printf("START yaw=%.1f target=%.1f start_err=%.1f\r\n",
           ICM20602_GetYaw(), target_yaw, start_err);

    uint32_t t0 = HAL_GetTick();
    int16_t start[6];

    while (!Turn_Done(start_err))
    {
        if (HAL_GetTick() - t0 > 20000)   // safety timeout
        {
            printf("Turn timeout\r\n");
            break;
        }

        for (int8_t i = 0; i < 6; i++) start[i] = pwm_last[swing_channels[i]];

        // Phase 1: Tripod A in air swings, Tripod B pushes
        if (Smooth_Move_Turn(swing_channels, start, pos1, 6, 70, 10, start_err))
            break;                        // stopped early: legs already in rest state
        Delay_With_Yaw(50);

        // Weight transfer: A down, B up
        Smooth_Move(vertA_channels, vertA_up, vertA_down, 3, 12, 15);
        Smooth_Move(vertB_channels, vertB_down, vertB_up, 3, 12, 15);
        Delay_With_Yaw(50);

        // Phase 2: Tripod B in air swings, Tripod A pushes
        uint8_t stopped = Smooth_Move_Turn(swing_channels, pos1, pos2, 6, 70, 10, start_err);
        Delay_With_Yaw(50);

        // Weight transfer back: B down, A up (always, even after an early stop)
        Smooth_Move(vertB_channels, vertB_up, vertB_down, 3, 12, 15);
        Smooth_Move(vertA_channels, vertA_down, vertA_up, 3, 12, 15);
        Delay_With_Yaw(50);

        if (stopped) break;
    }

    printf("END yaw=%.1f\r\n", ICM20602_GetYaw());
    printf("Turn done. Err: %.1f\r\n", Yaw_GetError());
}

void Gait_Turn_Left_90(void)
{
    Turn_Run(turnL_pos1, turnL_pos2, 82.0f);
}

void Gait_Turn_Right_90(void)
{
    Turn_Run(turnR_pos1, turnR_pos2, -80.0f);
}


void Color_Sensor_Check(){
	  HAL_StatusTypeDef st = TCS3472_setup(&tcs, &hi2c2, TCS34725_I2C_ADDRESS);
	  if (st != HAL_OK) {
	      printf("TCS3472 setup failed: %d (I2C err 0x%lX)\r\n", st, HAL_I2C_GetError(&hi2c2));
	  } else {
	      TCS3472_setIntegrationTime(&tcs, 0xD5);
	      TCS3472_setGain(&tcs, TCS3472_REG_CONTROL_AGAIN_4X);
	      TCS3472_enable(&tcs);
	      HAL_Delay(120);
	      printf("TCS3472 ready\r\n");
	  }
}


float Calculate_Line_Error(void) {
    uint32_t weighted_sum = 0;
    uint32_t total_sum = 0;

    for (int i = 0; i < 8; i++) {
        // NOTE: If lower ADC values mean "line detected", invert it: (4095 - ir_analog[i])
        weighted_sum += sensor_analog[i] * sensor_weights[i];
        total_sum += sensor_analog[i];
    }

    if (total_sum == 0) {
        return 0; // No line detected (lost)
    }

    float position = (float)weighted_sum / (float)total_sum;
    return SETPOINT - position; // Positive = line is left, Negative = line is right


}
    void ParseAnalog(char *msg, uint16_t values[8])
{
    int v[8];

    sscanf(msg,
           "$A,x1:%d,x2:%d,x3:%d,x4:%d,x5:%d,x6:%d,x7:%d,x8:%d#",
           &v[0], &v[1], &v[2], &v[3],
           &v[4], &v[5], &v[6], &v[7]);

    for(int i = 0; i < 8; i++)
    {
        values[i] = (uint16_t)v[i];
    }
}

void ParseDigital(char *msg, uint16_t values[8])
{
    int v[8];

    sscanf(msg,
           "$D,x1:%d,x2:%d,x3:%d,x4:%d,x5:%d,x6:%d,x7:%d,x8:%d#",
           &v[0], &v[1], &v[2], &v[3],
           &v[4], &v[5], &v[6], &v[7]);

    for(int i = 0; i < 8; i++)
    {
        values[i] = (uint16_t)v[i];
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == USART2)
    {
        if(rx_char == '$')
        {
            start = 1;
            buffer_index = 0;

        }

        if(start)
        {
            buffer[buffer_index++] = rx_char;
        }

        if(rx_char == '#')
        {
            buffer[buffer_index] = '\0';
            if(buffer[1] == 'A')   // Analog frame
            {
                  strcpy(final_buffer_analog, buffer);
                  message_ready_analog = 1;
            }
            else if(buffer[1] == 'D')   // Digital frame
            {
                  strcpy(final_buffer_digital, buffer);
                  message_ready_digital = 1;
            }
            message_ready = 1;
            start = 0;
        }

        HAL_UART_Receive_IT(&huart2, &rx_char, 1);
    }
}

void LineSensor_RequestAnalog(UART_HandleTypeDef *huart)
{
    char cmd[] = "$0,1,0#";   // command for digital output
    HAL_UART_Transmit(huart, (uint8_t*)cmd, sizeof(cmd)-1, 100);
}

void Get_the_ball(void)
{

	for (int16_t i = 600; i >= 150; i--)
    {

		 PCA9685_SetPWM(&hi2c2, 13, 0, i);
		 HAL_Delay(10);
    }
	for (int16_t i = 290; i <= 430; i++)
	    {

			 PCA9685_SetPWM(&hi2c2, 14, 0, i);
			 HAL_Delay(15);
	    }

    for (int16_t i = 150; i <= 600; i++)
	    {

	        PCA9685_SetPWM(&hi2c2, 13, 0, i);
	        HAL_Delay(10);
	    }
}

void Drop_the_ball(void)
{
	for (int16_t i = 600; i >= 150; i--)
    {

		 PCA9685_SetPWM(&hi2c2, 13, 0, i);
		 HAL_Delay(10);
    }
	for (int16_t i = 430; i >= 290; i--)
	    {

			 PCA9685_SetPWM(&hi2c2, 14, 0, i);
			 HAL_Delay(15);
	    }

    for (int16_t i = 150; i <= 600; i++)
	    {

	        PCA9685_SetPWM(&hi2c2, 13, 0, i);
	        HAL_Delay(10);
	    }
}

void Sensors_Init(void){

	// ICM20602 Initialization
	  if (ICM20602_Init(&hi2c3) != HAL_OK)
	  {
	      printf("ICM20602 initialization failed!\r\n");
	      Error_Handler();
	  }

	  printf("ICM20602 detected!\r\n");

	  printf("Keep robot stationary...\r\n");

	  if (ICM20602_Calibrate() != HAL_OK)
	  {
	      printf("Calibration failed!\r\n");
	      Error_Handler();
	  }

	  printf("Calibration completed!\r\n");

	// Color Sensor Initialization

	  HAL_StatusTypeDef st = TCS3472_setup(&tcs, &hi2c3, TCS34725_I2C_ADDRESS);
	    printf("TCS setup: %d\r\n", (int)st);
	    if (st == HAL_OK) {
	        TCS3472_setIntegrationTime(&tcs, 0xEB);
	        TCS3472_setGain(&tcs, TCS3472_REG_CONTROL_AGAIN_4X);
	        TCS3472_enable(&tcs);
	        HAL_Delay(60);
	     }



}

float Get_Yaw_Continuously(void)
{
    uint32_t currentTime = HAL_GetTick();

    float dt = (currentTime - previousTime) / 1000.0f;
    previousTime = currentTime;

    ICM20602_UpdateYaw(dt);

    return ICM20602_GetYaw();
}

/**
 * @brief Checks if a cylinder/obstacle is within 10 cm (100 mm) of the VL53L0X sensor.
 * @return true if obstacle detected (<= 100 mm), false otherwise.
 */
//bool Is_cylinder_detected(void)
//{
//    uint8_t ready = 0;
//    VL53L0X_RangingMeasurementData_t data;
//
//    Dev->I2cDevAddr = 0x30;   // the sensor you want to read
//
//    VL53L0X_GetMeasurementDataReady(Dev, &ready);
//    if (!ready) return false;
//
//    VL53L0X_GetRangingMeasurementData(Dev, &data);
//    VL53L0X_ClearInterruptMask(Dev, 0);
//
//    if (data.RangeStatus != 0) return false;   // invalid reading
//
//    int32_t dist = (int32_t)data.RangeMilliMeter - 40;
//    if (dist < 0) dist = 0;
//
//    printf("Distance: %ld mm\r\n", dist);
//
//    return (dist <= 100);
//}

uint8_t Is_Cylinder_Detected(void)
{
	 VL53L0X_GetMeasurementDataReady(Dev, &isReady);
	 if (isReady)
	 {
		  VL53L0X_GetRangingMeasurementData(Dev, &RangingData);
		  VL53L0X_ClearInterruptMask(Dev, 0);
		  if (RangingData.RangeStatus == 0){
		   	 int16_t distance = RangingData.RangeMilliMeter;
		   	printf("Distance: %d mm\r\n", distance);
		   	if (distance <= 100){
		   		return 1; // Cylinder detected
		   	}

		  }

	 }


}
/*
bool Is_cylinder_detected(void)
{
    //int32_t raw_dist = (int32_t)readRangeContinuousMillimeters(&tofStats);

    if (timeoutOccurred()) {
        return false; // Ignore invalid timeout readings
    }

    //int32_t dist = raw_dist - 40;
    if (dist < 0) {
        dist = 0;
    }

    // Return true if object is within 10 cm (100 mm)
    if (dist <= 100) {
        printf("cylinder detected!\r\n");

        return true;
    }
     // printf("dist: %.2f\r\n", dist);
    return false;
}
*/
extern void Gait_Turn_Left_90(void);
extern void Gait_Turn_Right_90(void);
extern uint8_t Is_Cylinder_Detected(void); // Returns 1 if cylinder is in front
//extern void Grab_Ball_And_Store(void);     // Reads color, grabs & stores ball

// Returns 1 when the IR bar crosses a junction (T or +)
uint8_t Is_Junction_Detected(void)
{
    uint8_t active = 0;
    for (int i = 0; i < 8; i++) {
        // Using digital array (change to == 0 if your module is active-LOW)
        if (sensor_digital[i] == 1) {
            active++;
        }
    }
    return (active >= 5);
}


typedef enum { NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3 } Heading;
typedef struct { int8_t x, y; } Point;

// Yellow S-path from START -> (2,0) ... -> (0,2) -> END
static const Point search_path[] = {
    {2,0}, {1,0}, {0,0}, {0,1}, {1,1}, {2,1}, {2,2}, {1,2}, {0,2}
};
#define SEARCH_LEN 9

// Returns the compass heading from 'a' to adjacent node 'b'
static Heading Get_Heading(Point a, Point b)
{
    if (b.y > a.y) return NORTH;
    if (b.y < a.y) return SOUTH;
    if (b.x > a.x) return EAST;
    return WEST;
}


static float yaw_offset = 0.0f;

// Keeps any angle within -180 to +180 degrees
static float Normalize_Angle(float a)
{
    while (a > 180.0f)  a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

// Map grid compass headings to absolute yaw angles
// NOTE: This assumes turning LEFT increases yaw (+90).
// If turning LEFT decreases yaw (-90) on your IMU, swap WEST and EAST below.
static float Heading_To_Yaw(Heading h)
{
    switch (h) {
        case NORTH: return 0.0f;
        case WEST:  return 90.0f;
        case SOUTH: return 180.0f;
        case EAST:  return -90.0f;
        default:    return 0.0f;
    }
}

static void Turn_To_Absolute_Yaw(float target_deg)
{
    while (1) {
        float current = Normalize_Angle(Get_Yaw_Continuously() - yaw_offset);
        float diff = Normalize_Angle(target_deg - current);

        printf("Yaw cur=%.1f | target=%.1f | diff=%.1f\r\n", current, target_deg, diff);

        // Stop when aligned within +/- 5 degrees
        if (diff > -5.0f && diff < 5.0f) {
            break;
        }

        // Turn left if diff > 0, right if diff < 0
        // (Flip the sign of 1.5f if it turns the wrong way)
        if (diff > 0) {
            Gait_Turn_Proportional(-1.5f);
        } else {
            Gait_Turn_Proportional(1.5f);
        }
    }
}


static void Turn_To_Heading(Heading *cur_dir, Heading target_dir)
{
    if (*cur_dir == target_dir) {
        return; // Already facing the right direction
    }

    Turn_To_Absolute_Yaw(Heading_To_Yaw(target_dir));
    *cur_dir = target_dir;
}

// Turns the robot from cur_dir to target_dir using your 90-degree functions
//static void Turn_To_Heading(Heading *cur_dir, Heading target)
//{
//    int diff = (target - *cur_dir + 4) % 4;
//    if (diff == 1) {
//        Gait_Turn_Right_90();
//    } else if (diff == 3) {
//        Gait_Turn_Left_90();
//    } else if (diff == 2) {
//        Gait_Turn_Right_90();
//        Gait_Turn_Right_90();
//    }
//    *cur_dir = target;
//}

// Loads the shortest clear path from cur_pos to (0,2) avoiding the cylinder at blocked_pos
static int Load_Exit_Path(Point blocked_pos, Point *out_path)
{
    if (blocked_pos.x == 1 && blocked_pos.y == 0) {
        Point p[] = {{2,1}, {2,2}, {1,2}, {0,2}};
        memcpy(out_path, p, sizeof(p)); return 4;
    }
    if (blocked_pos.x == 0 && blocked_pos.y == 0) {
        Point p[] = {{1,1}, {1,2}, {0,2}};
        memcpy(out_path, p, sizeof(p)); return 3;
    }
    if (blocked_pos.x == 0 && blocked_pos.y == 1) {
        Point p[] = {{1,0}, {1,1}, {1,2}, {0,2}};
        memcpy(out_path, p, sizeof(p)); return 4;
    }
    if (blocked_pos.x == 1 && blocked_pos.y == 1) {
        Point p[] = {{0,2}};
        memcpy(out_path, p, sizeof(p)); return 1;
    }
    if (blocked_pos.x == 2 && blocked_pos.y == 1) {
        Point p[] = {{1,2}, {0,2}};
        memcpy(out_path, p, sizeof(p)); return 2;
    }
    if (blocked_pos.x == 2 && blocked_pos.y == 2) {
        Point p[] = {{1,1}, {0,1}, {0,2}};
        memcpy(out_path, p, sizeof(p)); return 3;
    }
    if (blocked_pos.x == 1 && blocked_pos.y == 2) {
        Point p[] = {{2,1}, {1,1}, {0,1}, {0,2}};
        memcpy(out_path, p, sizeof(p)); return 4;
    }
    return 0;
}

// Walks forward along the line until a junction is hit.
// Returns 1 if junction reached, or 2 if cylinder detected first.
/*
static uint8_t Walk_To_Next_Junction(Point target, uint8_t check_cylinder)
{
    // Step slightly forward first so we clear the junction we are currently standing on
    Gait_Step_Forward();

    while (1) {
        Update_Sensors();

        if (check_cylinder && Is_Cylinder_Detected()) {
            printf("Cylinder detected at (%d, %d)\r\n", target.x, target.y);
            return 2; // Cylinder detected ahead
        }

        if (Is_Junction_Detected()) {
            printf("Junction detected: (%d, %d)\r\n", target.x, target.y);
            return 1; // Reached next intersection
        }

        float err = Calculate_Line_Error();
        Line_Follow_Step(err);
    }
}
*/
/*
void Task1_Run(void)
{
    Point cur_pos = {2, -1}; // Start below (2,0)
    Heading cur_dir = NORTH;
    Point cylinder_pos = {-1, -1};
    uint8_t ball_found = 0;

    // --- PHASE 1: SEARCH ALONG YELLOW S-PATH ---
    for (int i = 0; i < SEARCH_LEN; i++) {
        Point target = search_path[i];

        // Turn toward next waypoint (skip turn on very first entry from START to (2,0))
        if (i > 0) {
            Heading next_h = Get_Heading(cur_pos, target);
            Turn_To_Heading(&cur_dir, next_h);
        }

        // Walk toward 'target' while watching for the cylinder
        uint8_t result = Walk_To_Next_Junction(target, 1);

        if (result == 2) {
            // Cylinder is sitting at 'target'
            cylinder_pos = target;
            printf("Cylinder found at (%d, %d)\r\n", cylinder_pos.x, cylinder_pos.y);

            // Grab ball and store color
            //Grab_Ball_And_Store();
            HAL_Delay(500);
            ball_found = 1;

            // --- PHASE 2: REVERSE BACK TO PREVIOUS JUNCTION (cur_pos) ---
            Gait_Step_Backward(); // Step away from cylinder
            while (1) {
                Update_Sensors();
                if (Is_Junction_Detected()) {
                    break; // Back at cur_pos
                }
                Gait_Step_Backward();
            }
            break; // Exit search loop
        }

        // No cylinder here: update current position to the junction we just reached
        cur_pos = target;
        printf("Reached junction (%d, %d)\r\n", cur_pos.x, cur_pos.y);
    }

    // --- PHASE 3: NAVIGATE AROUND CYLINDER TO (0,2) ---
    if (ball_found) {
        Point exit_path[6];
        int exit_len = Load_Exit_Path(cylinder_pos, exit_path);

        for (int i = 0; i < exit_len; i++) {
            Heading next_h = Get_Heading(cur_pos, exit_path[i]);
            Turn_To_Heading(&cur_dir, next_h);

            Walk_To_Next_Junction(exit_path[i], 0); // Cylinder already grabbed, no need to check // Cylinder already grabbed, no need to check
            cur_pos = exit_path[i];
            printf("Exit step: (%d, %d)\r\n", cur_pos.x, cur_pos.y);
        }
    }

    // --- PHASE 4: AT (0,2), FACE NORTH AND EXIT TO END ---
    Turn_To_Heading(&cur_dir, NORTH);
    printf("Exiting Task 1 grid...\r\n");

    // Continue following the exit guideline
    while (1) {
        Update_Sensors();
        float err = Calculate_Line_Error();
        Line_Follow_Step(err);
    }
}
*/





// External functions implemented elsewhere
//extern void Gait_Turn_Left_90(void);
//extern void Gait_Turn_Right_90(void);
//extern uint8_t Is_Cylinder_Detected(void); // Returns 1 if cylinder is in front
//extern void Grab_Ball_And_Store(void);     // Reads color, grabs & stores ball

// Returns 1 when the IR bar crosses a junction (T or +)
//uint8_t Is_Junction_Detected(void)
//{
//    uint8_t active = 0;
//    for (int i = 0; i < 8; i++) {
//        // Using digital array (change to == 0 if your module is active-LOW)
//        if (sensor_digital[i] == 0) {
//            active++;
//        }
//    }
//    return (active >= 5);
//}
//#define LINE_THRESHOLD     2000   // tune: analog value that separates line / floor
//#define LINE_IS_HIGH       1      // 1 = line gives HIGH values, 0 = line gives LOW values
//#define JUNCTION_MIN_ACTIVE 5     // sensors that must see the line
//#define JUNCTION_CONFIRM    2     // consecutive readings needed

static uint8_t Count_Active_Sensors(void)
{
    uint8_t active = 0;
    for (int i = 0; i < 8; i++) {
    	Update_Sensors();
#if LINE_IS_HIGH
        if (sensor_analog[i] > LINE_THRESHOLD) active++;
#else
        if (sensor_analog[i] < LINE_THRESHOLD) active++;
#endif
    }
    return active;
}

// Returns 1 when the bar crosses a junction (T or +)
//uint8_t Is_Junction_Detected_Analog(void)
//{
//    static uint8_t count = 0;
//    uint8_t active = Count_Active_Sensors();
//    //printf("active=%d count=%d\r\n", active, count);
//
//    if (Count_Active_Sensors() >= JUNCTION_MIN_ACTIVE) {
//        if (count < 255) count++;
//        //printf("Junction detected not yet: \r\n");
//    } else {
//        count = 0;
//    }
//
//
//    if (count >= JUNCTION_CONFIRM) {
//        count = 0;
//        //printf("Junction detected yes: \r\n");
//        return 1;
//    }
//    return 0;
//}
//
// Make sure JUNCTION_MIN_ACTIVE is set to 6
#define JUNCTION_MIN_ACTIVE 5

static uint8_t Is_Sensor_Active(uint8_t idx)
{
    return LINE_IS_HIGH ? (sensor_analog[idx] >= LINE_THRESHOLD)
                        : (sensor_analog[idx] <= LINE_THRESHOLD);
}

uint8_t Is_Junction_Detected_Analog(void)
{
    static uint8_t count = 0;
    uint8_t active = Count_Active_Sensors();

    // Must hit BOTH extreme outer sensors AND the middle
    uint8_t left_outer  = Is_Sensor_Active(0);
    uint8_t right_outer = Is_Sensor_Active(7);
    uint8_t center      = Is_Sensor_Active(3) || Is_Sensor_Active(4);

    if (active >= JUNCTION_MIN_ACTIVE && left_outer && right_outer && center) {
        if (count < 255) count++;
    } else {
        count = 0;
    }

    if (count >= JUNCTION_CONFIRM) {
        count = 0;
        return 1;
    }
    return 0;
}
/*
typedef enum { NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3 } Heading;
typedef struct { int8_t x, y; } Point;

// Yellow S-path from START -> (2,0) ... -> (0,2) -> END
static const Point search_path[] = {
    {2,0}, {1,0}, {0,0}, {0,1}, {1,1}, {2,1}, {2,2}, {1,2}, {0,2}
};
#define SEARCH_LEN 9

// Returns the compass heading from 'a' to adjacent node 'b'
static Heading Get_Heading(Point a, Point b)
{
    if (b.y > a.y) return NORTH;
    if (b.y < a.y) return SOUTH;
    if (b.x > a.x) return EAST;
    return WEST;
}

// Turns the robot from cur_dir to target_dir using your 90-degree functions
static void Turn_To_Heading(Heading *cur_dir, Heading target)
{
    int diff = (target - *cur_dir + 4) % 4;
    if (diff == 1) {
        Gait_Turn_Right_90();
    } else if (diff == 3) {
        Gait_Turn_Left_90();
    } else if (diff == 2) {
        Gait_Turn_Right_90();
        Gait_Turn_Right_90();
    }
    *cur_dir = target;
}

// Loads the shortest clear path from cur_pos to (0,2) avoiding the cylinder at blocked_pos
static int Load_Exit_Path(Point blocked_pos, Point *out_path)
{
    if (blocked_pos.x == 1 && blocked_pos.y == 0) {
        Point p[] = {{2,1}, {2,2}, {1,2}, {0,2}};
        memcpy(out_path, p, sizeof(p)); return 4;
    }
    if (blocked_pos.x == 0 && blocked_pos.y == 0) {
        Point p[] = {{1,1}, {1,2}, {0,2}};
        memcpy(out_path, p, sizeof(p)); return 3;
    }
    if (blocked_pos.x == 0 && blocked_pos.y == 1) {
        Point p[] = {{1,0}, {1,1}, {1,2}, {0,2}};
        memcpy(out_path, p, sizeof(p)); return 4;
    }
    if (blocked_pos.x == 1 && blocked_pos.y == 1) {
        Point p[] = {{0,2}};
        memcpy(out_path, p, sizeof(p)); return 1;
    }
    if (blocked_pos.x == 2 && blocked_pos.y == 1) {
        Point p[] = {{1,2}, {0,2}};
        memcpy(out_path, p, sizeof(p)); return 2;
    }
    if (blocked_pos.x == 2 && blocked_pos.y == 2) {
        Point p[] = {{1,1}, {0,1}, {0,2}};
        memcpy(out_path, p, sizeof(p)); return 3;
    }
    if (blocked_pos.x == 1 && blocked_pos.y == 2) {
        Point p[] = {{2,1}, {1,1}, {0,1}, {0,2}};
        memcpy(out_path, p, sizeof(p)); return 4;
    }
    return 0;
}

// Walks forward along the line until a junction is hit.
// Returns 1 if junction reached, or 2 if cylinder detected first.
*/

#define JUNCTION_CENTER_STEPS      2
//#define MIN_STEPS_BEFORE_JUNCTION  3   // <-- ADD: ignore junctions for the first 3 steps

static uint8_t Walk_To_Next_Junction(Point target, uint8_t check_cylinder)
{
    printf("WALK to (%d,%d)\r\n", target.x, target.y);
    // Step slightly forward first so we clear the junction we are currently standing on
    Gait_Step_Forward();

    uint8_t cylinder_detected = 0;
    uint8_t steps_taken = 0;           // <-- ADD: step counter for this cell

    while (1) {
        Update_Sensors();
        VL53L0X_GetMeasurementDataReady(Dev, &isReady);
        if (isReady)
        {
            VL53L0X_GetRangingMeasurementData(Dev, &RangingData);
            VL53L0X_ClearInterruptMask(Dev, 0);
            if (RangingData.RangeStatus == 0) {
                int16_t distance = RangingData.RangeMilliMeter;
                printf("Distance: %d mm\r\n", distance);
                if (distance <= 150) {
                    cylinder_detected = 1; // Cylinder detected
                }
            }
        }

        uint8_t act = Count_Active_Sensors();
        printf("step=%u | act=%u | %u %u %u %u %u %u %u %u\r\n", steps_taken, act,
               sensor_analog[0], sensor_analog[1], sensor_analog[2], sensor_analog[3],
               sensor_analog[4], sensor_analog[5], sensor_analog[6], sensor_analog[7]);

        if (check_cylinder && (cylinder_detected == 1)) {
            printf("Cylinder detected at (%d, %d)\r\n", target.x, target.y);
            return 2; // Cylinder detected ahead
        }

        // <-- UPDATE: only allow junction detection after MIN_STEPS_BEFORE_JUNCTION
        if (Is_Junction_Detected_Analog()) {
            printf("Junction detected at step %u: (%d, %d)\r\n", steps_taken, target.x, target.y);

            for (uint8_t s = 0; s < JUNCTION_CENTER_STEPS; s++) {
                Gait_Step_Forward();
            }
            return 1; // Reached next intersection
        }

        float err = Calculate_Line_Error();
        Line_Follow_Step(err);
        steps_taken++;                 // <-- ADD: increment after each line-follow step
    }
}
//uint8_t Walk_To_Next_Junction_with_contineous_detections()
//{
//	printf("WALK start\r\n");
//	uint8_t comming_to_junction = 1;
//
//	Smooth_Move_new(vertB_channels, vertB_up, vertB_down, 3, 2, 5);
//	Smooth_Move_new(vertA_channels, vertA_down, vertA_up, 3, 2, 5);
//
//    while(comming_to_junction){
//    	int16_t start[6];
//    	for (int8_t i = 0; i < 6; i++) start[i] = pwm_last[swing_channels[i]];
//    	if(Smooth_Move_with_detections(swing_channels, start, swing_pos1, 6, 1, 10) == 1){
//    		break_phase = 1;
//    		break;
//    	}
//    	HAL_Delay(50);
//    	Smooth_Move_new(vertA_channels, vertA_up, vertA_down, 3, 2, 5);
//    	HAL_Delay(50);
//    	Smooth_Move_new(vertB_channels, vertB_down, vertB_up, 3, 2, 5);
//    	HAL_Delay(50);
//    	if(Smooth_Move_with_detections(swing_channels, swing_pos1, swing_pos2, 6, 1, 10) == 1){
//    		break_phase = 2;
//    	    break;
//    	}
//    	HAL_Delay(50);
//    	Smooth_Move_new(vertB_channels, vertB_up, vertB_down, 3, 2, 5);
//    	HAL_Delay(50);
//    	Smooth_Move_new(vertA_channels, vertA_down, vertA_up, 3, 2, 5);
//    	HAL_Delay(50);
//
//    }
//    printf("junction_detected\r\n");
//
//    uint8_t passing_the_junction = 1;
//    step_count = 0;
//    target_step_count = 400;
//    while(passing_the_junction){
//        int16_t start[6];
//
//        if(break_phase == 1){
//        	for (int8_t i = 0; i < 6; i++) start[i] = pwm_last[swing_channels[i]];
//        	        if(Smooth_Move_with_counting(swing_channels, start, swing_pos1, 6, 1, 10) == 1){
//        	        	        break_phase = 1;
//        	        			break;
//        	        	}
//
//        	        	HAL_Delay(50);
//        	        	Smooth_Move_new(vertA_channels, vertA_up, vertA_down, 3, 2, 5);
//        	        	HAL_Delay(50);
//        	        	Smooth_Move_new(vertB_channels, vertB_down, vertB_up, 3, 2, 5);
//        	        	HAL_Delay(50);
//        	        	break_phase = 2;
//
//        }
//        if(break_phase == 2){
//        	for (int8_t i = 0; i < 6; i++) start[i] = pwm_last[swing_channels[i]];
//        	if(Smooth_Move_with_counting(swing_channels, start, swing_pos2, 6, 1, 10) == 1){
//        		break_phase = 2;
//        	     break;
//        	}
//        	HAL_Delay(50);
//        	Smooth_Move_new(vertB_channels, vertB_up, vertB_down, 3, 2, 5);
//        	HAL_Delay(50);
//        	Smooth_Move_new(vertA_channels, vertA_down, vertA_up, 3, 2, 5);
//        	HAL_Delay(50);
//        	break_phase = 1;
//        }
//
//    }
//    printf("came to center\r\n");
//
//    int16_t start[6];
//    for (int8_t i = 0; i < 6; i++) start[i] = pwm_last[swing_channels[i]];
//    Smooth_Move_new(swing_channels, start, swing_neutral, 6, 1, 10);
//    HAL_Delay(50);
//    Smooth_Move_new(vertA_channels, vertA_up, vertA_down, 3, 2, 5);
//
//    printf("came to neutral\r\n");
//
//    return 0;
//
//
//}

//uint8_t Walk_To_Next_Junction_with_contineous_detections(Point target, uint8_t check_cylinder)
//{
//    printf("WALK start -> (%d, %d)\r\n", target.x, target.y);
//    uint8_t comming_to_junction = 1;
//
//    Smooth_Move_new(vertB_channels, vertB_up, vertB_down, 3, 2, 5);
//    Smooth_Move_new(vertA_channels, vertA_down, vertA_up, 3, 2, 5);
//
//    while (comming_to_junction) {
//        if (check_cylinder && Is_Cylinder_Detected()) {
//            printf("Cylinder detected at (%d, %d)\r\n", target.x, target.y);
//            return 2;
//        }
//
//        int16_t start[6];
//        for (int8_t i = 0; i < 6; i++) start[i] = pwm_last[swing_channels[i]];
//        if (Smooth_Move_with_detections(swing_channels, start, swing_pos1, 6, 1, 10) == 1) {
//            break_phase = 1;
//            break;
//        }
//        HAL_Delay(50);
//        Smooth_Move_new(vertA_channels, vertA_up, vertA_down, 3, 2, 5);
//        HAL_Delay(50);
//        Smooth_Move_new(vertB_channels, vertB_down, vertB_up, 3, 2, 5);
//        HAL_Delay(50);
//
//        if (check_cylinder && Is_Cylinder_Detected()) {
//            printf("Cylinder detected at (%d, %d)\r\n", target.x, target.y);
//            return 2;
//        }
//
//        if (Smooth_Move_with_detections(swing_channels, swing_pos1, swing_pos2, 6, 1, 10) == 1) {
//            break_phase = 2;
//            break;
//        }
//        HAL_Delay(50);
//        Smooth_Move_new(vertB_channels, vertB_up, vertB_down, 3, 2, 5);
//        HAL_Delay(50);
//        Smooth_Move_new(vertA_channels, vertA_down, vertA_up, 3, 2, 5);
//        HAL_Delay(50);
//    }
//    printf("Junction detected: (%d, %d)\r\n", target.x, target.y);
//
//    // Initialize counters ONCE before the centering loop
//    step_count = 0;
//    target_step_count = 400;
//    uint8_t passing_the_junction = 1;
//
//    while (passing_the_junction) {
//        int16_t start[6];
//        if (break_phase == 1) {
//            for (int8_t i = 0; i < 6; i++) start[i] = pwm_last[swing_channels[i]];
//            if (Smooth_Move_with_counting(swing_channels, start, swing_pos1, 6, 1, 10) == 1) {
//                break_phase = 1;
//                break;
//            }
//            HAL_Delay(50);
//            Smooth_Move_new(vertA_channels, vertA_up, vertA_down, 3, 2, 5);
//            HAL_Delay(50);
//            Smooth_Move_new(vertB_channels, vertB_down, vertB_up, 3, 2, 5);
//            HAL_Delay(50);
//            break_phase = 2;
//        }
//        if (break_phase == 2) {
//            for (int8_t i = 0; i < 6; i++) start[i] = pwm_last[swing_channels[i]];
//            if (Smooth_Move_with_counting(swing_channels, start, swing_pos2, 6, 1, 10) == 1) {
//                break_phase = 2;
//                break;
//            }
//            HAL_Delay(50);
//            Smooth_Move_new(vertB_channels, vertB_up, vertB_down, 3, 2, 5);
//            HAL_Delay(50);
//            Smooth_Move_new(vertA_channels, vertA_down, vertA_up, 3, 2, 5);
//            HAL_Delay(50);
//            break_phase = 1;
//        }
//    }
//    printf("came to center\r\n");
//
//    int16_t start[6];
//    for (int8_t i = 0; i < 6; i++) start[i] = pwm_last[swing_channels[i]];
//    Smooth_Move_new(swing_channels, start, swing_neutral, 6, 1, 10);
//    HAL_Delay(50);
//    Smooth_Move_new(vertA_channels, vertA_up, vertA_down, 3, 2, 5);
//
//    printf("came to neutral\r\n");
//
//    return 1; // 1 = Reached junction
//}

#define ENTRY_LINE_MIN_ACTIVE  3   // Trigger as soon as 3+ sensors hit the white line
#define ENTRY_BACK_STEPS       1   // Increase to 2 if the IR bar is still touching (2,0)

static void Enter_Grid_From_Start(void)
{
    printf("Entering grid from START square...\r\n");

    // 1. Walk straight NORTH across black floor until hitting the horizontal white line
    while (1) {
        Update_Sensors();
        uint8_t act = Count_Active_Sensors();
        printf("Entry act=%u\r\n", act);

        if (act >= ENTRY_LINE_MIN_ACTIVE) {
            printf("Horizontal entry line detected! (act=%u)\r\n", act);
            break;
        }
        Gait_Step_Forward();
    }

    // 2. Center the chassis over the horizontal white line
    for (uint8_t s = 0; s < JUNCTION_CENTER_STEPS; s++) {
        Gait_Step_Forward();
    }

    // 3. Turn LEFT 90 degrees to face WEST toward (2,0)
    Gait_Turn_Left_90();

    // 4. Back up slightly so the front IR array is cleanly before (2,0)
    for (uint8_t s = 0; s < ENTRY_BACK_STEPS; s++) {
        Gait_Step_Backward();
    }

    printf("Aligned WEST before (2,0)\r\n");
}

#define REVERSE_CENTER_STEPS  2

void Task1_Run(void)
{
	 // Lock current NORTH orientation as 0 degrees
	 yaw_offset = Get_Yaw_Continuously();
     printf("Yaw zeroed at: %.2f\r\n", yaw_offset);

	 Enter_Grid_From_Start();

	 Point cur_pos = {3, 0};   // Virtually to the right of (2,0)
	 Heading cur_dir = WEST;   // Already facing WEST after the left 90 turn
	 Point cylinder_pos = {-1, -1};
	 uint8_t ball_found = 0;
//    Point cur_pos = {2, -1}; // Start below (2,0)
//    Heading cur_dir = NORTH;
//    Point cylinder_pos = {-1, -1};
//    uint8_t ball_found = 0;

    // --- PHASE 1: SEARCH ALONG YELLOW S-PATH ---
    for (int i = 0; i < SEARCH_LEN; i++) {
        Point target = search_path[i];

        // Turn toward next waypoint (skip turn on very first entry from START to (2,0))
        if (i > 0) {
            Heading next_h = Get_Heading(cur_pos, target);
            Turn_To_Heading(&cur_dir, next_h);
            printf("target\r\n");
        }

        // Walk toward 'target' while watching for the cylinder
        uint8_t result = Walk_To_Next_Junction(target, 1);

        if (result == 2) {
            // Cylinder is sitting at 'target'
            cylinder_pos = target;
            printf("Cylinder found at (%d, %d)\r\n", cylinder_pos.x, cylinder_pos.y);

            // Grab ball and store color
            //Grab_Ball_And_Store();
            HAL_Delay(500);
            ball_found = 1;

            // --- PHASE 2: REVERSE BACK TO PREVIOUS JUNCTION (cur_pos) ---
            // --- PHASE 2: REVERSE BACK TO PREVIOUS JUNCTION (cur_pos) ---
           while (1) {
           Gait_Step_Backward(); // Step away from cylinder
                Update_Sensors();
                if (Is_Junction_Detected_Analog()) {
                                // <--- ADD THIS LOOP HERE --->
                    for (uint8_t s = 0; s < REVERSE_CENTER_STEPS; s++) {
                        Gait_Step_Forward();
                    }
                    break; // Back and centered at cur_pos
                }
                Gait_Step_Backward();
            }
            break; // Exit search loop
//            Gait_Step_Backward(); // Step away from cylinder
//            while (1) {
//                Update_Sensors();
//                if (Is_Junction_Detected_Analog()) {
//                    break; // Back at cur_pos
//                }
//                Gait_Step_Backward();
//            }
//            break; // Exit search loop
        }

        // No cylinder here: update current position to the junction we just reached
        cur_pos = target;
        printf("Reached junction (%d, %d)\r\n", cur_pos.x, cur_pos.y);
    }

    // --- PHASE 3: NAVIGATE AROUND CYLINDER TO (0,2) ---
    if (ball_found) {
        Point exit_path[6];
        int exit_len = Load_Exit_Path(cylinder_pos, exit_path);

        for (int i = 0; i < exit_len; i++) {
            Heading next_h = Get_Heading(cur_pos, exit_path[i]);
            Turn_To_Heading(&cur_dir, next_h);

            Walk_To_Next_Junction(exit_path[i], 0); // Cylinder already grabbed, no need to check // Cylinder already grabbed, no need to check
            cur_pos = exit_path[i];
            printf("Exit step: (%d, %d)\r\n", cur_pos.x, cur_pos.y);
        }
    }

    // --- PHASE 4: AT (0,2), FACE NORTH AND EXIT TO END ---
    Turn_To_Heading(&cur_dir, NORTH);
    printf("Exiting Task 1 grid...\r\n");

    // Continue following the exit guideline
    while (1) {
        Update_Sensors();
        float err = Calculate_Line_Error();
        Line_Follow_Step(err);
    }
}

//void Task1_new_Run(void)
//{
//	Gait_Init_new();
//	Walk_To_Next_Junction_with_contineous_detections();
//
//
//}

//void Task1_Run(void)
//{
//    Point cur_pos = {2, -1}; // Start below (2,0)
//    Heading cur_dir = NORTH;
//    Point cylinder_pos = {-1, -1};
//    uint8_t ball_found = 0;
//
//    // --- PHASE 1: SEARCH ALONG YELLOW S-PATH ---
//    for (int i = 0; i < SEARCH_LEN; i++) {
//        Point target = search_path[i];
//
//        // Turn toward next waypoint (skip turn on very first entry from START to (2,0))
//        if (i > 0) {
//            Heading next_h = Get_Heading(cur_pos, target);
//            Turn_To_Heading(&cur_dir, next_h);
//            printf("Turned toward (%d, %d)\r\n", target.x, target.y);
//        }
//
//        // Walk toward 'target' using continuous detection
//        uint8_t result = Walk_To_Next_Junction_with_contineous_detections(target, 1);
//
//        if (result == 2) {
//            cylinder_pos = target;
//            printf("Cylinder found at (%d, %d)\r\n", cylinder_pos.x, cylinder_pos.y);
//
//            HAL_Delay(500);
//            ball_found = 1;
//
//            // --- PHASE 2: REVERSE BACK TO PREVIOUS JUNCTION (cur_pos) ---
//            Gait_Step_Backward();
//            while (1) {
//                Update_Sensors();
//                if (Is_Junction_Detected_Analog()) {
//                    printf("Junction detected (reverse): (%d, %d)\r\n", cur_pos.x, cur_pos.y);
//                    break;
//                }
//                Gait_Step_Backward();
//            }
//            break;
//        }
//
//        cur_pos = target;
//        printf("Reached junction (%d, %d)\r\n", cur_pos.x, cur_pos.y);
//    }
//
//    // --- PHASE 3: NAVIGATE AROUND CYLINDER TO (0,2) ---
//    if (ball_found) {
//        Point exit_path[6];
//        int exit_len = Load_Exit_Path(cylinder_pos, exit_path);
//
//        for (int i = 0; i < exit_len; i++) {
//            Heading next_h = Get_Heading(cur_pos, exit_path[i]);
//            Turn_To_Heading(&cur_dir, next_h);
//
//            Walk_To_Next_Junction_with_contineous_detections(exit_path[i], 0);
//            cur_pos = exit_path[i];
//            printf("Exit step: (%d, %d)\r\n", cur_pos.x, cur_pos.y);
//        }
//    }
//
//    // --- PHASE 4: AT (0,2), FACE NORTH AND EXIT TO END ---
//    Turn_To_Heading(&cur_dir, NORTH);
//    printf("Exiting Task 1 grid...\r\n");
//
//    while (1) {
//        Update_Sensors();
//        float err = Calculate_Line_Error();
//        Line_Follow_Step(err);
//    }
//}

void Light_on_the_Front_Col(void)
{
	PCF8575_WriteAll(&pcf, 0x103E);
}

void Light_off_the_Front_Col(void)
{
	PCF8575_WriteAll(&pcf, 0x003E);
}


/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

/**
 * @brief Reads the TCS3472 color sensor and turns 90 degrees left if it matches target_color.
 * @param target_color: Predefined color string ("RED", "GREEN", or "BLUE")
 */
void Check_Color_And_Turn(const char* target_color)
{
    TCS3472_Color col;

    if (TCS3472_readColor(&tcs, &col) == HAL_OK)
    {
        const char* detected = detectColorName(&col);
        printf("Detected: %s | Target: %s\r\n", detected, target_color);

        // Compare detected color with predefined target color
        if (strcmp(detected, target_color) == 0)
        {
            printf("Color matched! Turning Left 90 degrees...\r\n");
            Gait_Turn_Left_90();
        }
    }
    else
    {
        printf("TCS3472 read error\r\n");
    }
}

/**
 * @brief Sequence for Button 1:
 *        1. Walks forward until target_color is detected by TCS3472.
 *        2. Turns 90 degrees left using gyro + middle IR alignment.
 *        3. Walks forward until ToF sensor 0x30 detects a wall within 10 cm (100 mm).
 */
void Button1_Color_And_Wall_Sequence(const char* target_color)
{
    TCS3472_Color col;
    uint8_t ready = 0;
    VL53L0X_RangingMeasurementData_t tof_data;

    // Ensure ToF sensor 0x30 is started in continuous mode
    Dev->I2cDevAddr = 0x30;
    VL53L0X_StartMeasurement(Dev);

    // Turn on front color sensor LED
    Light_on_the_Front_Col();
    HAL_Delay(100);

    // --- STAGE 1: Walk forward until predefined color is detected ---
    printf("Stage 1: Walking forward, searching for %s...\r\n", target_color);
    while (1)
    {
        if (TCS3472_readColor(&tcs, &col) == HAL_OK)
        {
            const char* detected = detectColorName(&col);
            printf("Color: %s\r\n", detected);

            if (strcmp(detected, target_color) == 0)
            {
                printf("Target color %s detected!\r\n", target_color);
                break;
            }
        }

        float err = Calculate_Line_Error();
        Line_Follow_Step(err);
        //Gait_Step_Forward();
    }

    Light_off_the_Front_Col();

    // --- STAGE 2: Turn Left 90 degrees ---
    printf("Stage 2: Turning Left 90 degrees...\r\n");
    Gait_Turn_Left_90();
    HAL_Delay(200);

    // --- STAGE 3: Walk forward until ToF 0x30 detects wall <= 10 cm (100 mm) ---
    printf("Stage 3: Walking forward until wall <= 100 mm on ToF 0x30...\r\n");
    while (1)
    {
        Dev->I2cDevAddr = 0x30;
        VL53L0X_GetMeasurementDataReady(Dev, &ready);

        if (ready)
        {
            VL53L0X_GetRangingMeasurementData(Dev, &tof_data);
            VL53L0X_ClearInterruptMask(Dev, 0);

            if (tof_data.RangeStatus == 0)
            {
                int32_t dist_mm = (int32_t)tof_data.RangeMilliMeter - 40; // subtract mounting offset (remove '- 40' if raw mm is desired)
                if (dist_mm < 0) dist_mm = 0;

                printf("ToF 0x30 Dist: %ld mm\r\n", (long)dist_mm);

                if (dist_mm <= 130) // 10 cm = 100 mm
                {
                    printf("Wall detected within 10 cm! Stopping.\r\n");
                    break;
                }
            }
        }

        Gait_Step_Forward();
    }
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
