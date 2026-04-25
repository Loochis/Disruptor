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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <MPU6050_6Axis_MotionApps_V6_12.h>
#include "usbd_cdc_if.h"
#include "DRV8825.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define OUTPUT_READABLE_YAWPITCHROLL
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c3;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

// DEBUG
char dbg_msg[100] = { 0 };	// Reserve 100 bytes for USB debug messages

// USB INTERFACING

volatile uint8_t packetlistlen = 0;
volatile USBPacket packetlist[10];


// MPU6050 VARIABLES

// MPU control/status vars
uint8_t  MPU6050_dmpReady = 0;  // set true if DMP init was successful
uint8_t  MPU6050_mpuIntStatus;   // holds actual interrupt status byte from MPU
uint8_t  MPU6050_devStatus;      // return status after each device operation (0 = success, !0 = error)
uint16_t MPU6050_packetSize;    // expected DMP packet size (default is 42 bytes)
uint16_t MPU6050_fifoCount;     // count of all bytes currently in FIFO
uint8_t  MPU6050_fifoBuffer[64]; // FIFO storage buffer

// orientation/motion vars
Quaternion  MPU6050_q;          // [w, x, y, z]         quaternion container
VectorInt16 MPU6050_aa;         // [x, y, z]            accel sensor measurements
VectorInt16 MPU6050_gy;         // [x, y, z]            gyro sensor measurements
VectorInt16 MPU6050_aaReal;     // [x, y, z]            gravity-free accel sensor measurements
VectorInt16 MPU6050_aaWorld;    // [x, y, z]            world-frame accel sensor measurements
VectorFloat MPU6050_gravity;    // [x, y, z]            gravity vector
float       MPU6050_euler[3];   // [psi, theta, phi]    Euler angle container
float       MPU6050_ypr[3];     // [yaw, pitch, roll]   yaw/pitch/roll container and gravity vector

int16_t a_x, a_y, a_z, g_x, g_y, g_z; //6 motion

// DRV8825 VARIABLES

DRV8825_HandleTypeDef drv_azim;
DRV8825_HandleTypeDef drv_elev;
DRV8825_HandleTypeDef drv_chr1;
DRV8825_HandleTypeDef drv_chr2;

// CONTROL VARIABLES
uint32_t prev_t;

float desired_az = 0;
float desired_el = 0;

const float kp_az = 60000;
const float ki_az = 200;
const float kd_az = 400;

const float kp_el = 1000000;
const float ki_el = 2000;
const float kd_el = 1000;

float prev_ep_az = 0;
float ep_az = 0;
float ei_az = 0;
float ed_az = 0;

float ep_el = 0;
float ei_el = 0;
float ed_el = 0;

float DRV_EL_desiredFreq = 500;

// ROUTINE STATE MACHINE VARS
uint8_t  loadRT_state = 0;
uint8_t  fireRT_state = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C3_Init(void);
/* USER CODE BEGIN PFP */
void SerialPrint();

void LoadRoutine();
void FireRoutine();
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USB_DEVICE_Init();
  MX_USART2_UART_Init();
  MX_I2C3_Init();
  /* USER CODE BEGIN 2 */

  // Setup the DRVs
  drv_azim.ctrl_en_port  = EN_1_GPIO_Port;
  drv_azim.ctrl_en_pin   = EN_1_Pin;
  drv_azim.ctrl_dir_port = DIR_1_GPIO_Port;
  drv_azim.ctrl_dir_pin  = DIR_1_Pin;
  drv_azim.ctrl_ms2_port = M2_1_GPIO_Port;
  drv_azim.ctrl_ms2_pin  = M2_1_Pin;
  drv_azim.ctrl_ms1_port = M1_1_GPIO_Port;
  drv_azim.ctrl_ms1_pin  = M1_1_Pin;
  drv_azim.ctrl_ms0_port = M0_1_GPIO_Port;
  drv_azim.ctrl_ms0_pin  = M0_1_Pin;
  drv_azim.ctrl_step_htim    = &htim2;
  drv_azim.ctrl_step_channel = TIM_CHANNEL_1;

  drv_azim.ctrl_limit1_port  = LIMIT_AZ1_GPIO_Port;
  drv_azim.ctrl_limit1_pin   = LIMIT_AZ1_Pin;
  drv_azim.ctrl_limit2_port  = LIMIT_AZ2_GPIO_Port;
  drv_azim.ctrl_limit2_pin   = LIMIT_AZ2_Pin;

  drv_azim.freq_max = DRV8825_FREQ_MAX;
  drv_azim.freq_min = DRV8825_FREQ_MIN;
  drv_azim.freq_delta_max = DRV8825_FREQ_DELTA;
  drv_azim.direction_master = 1;

  DRV8825_SetMicrosteps(&drv_azim, 1, 1, 1);
  DRV8825_Initialize(&drv_azim);

  drv_elev.ctrl_en_port  = EN_4_GPIO_Port;
  drv_elev.ctrl_en_pin   = EN_4_Pin;
  drv_elev.ctrl_dir_port = DIR_4_GPIO_Port;
  drv_elev.ctrl_dir_pin  = DIR_4_Pin;
  drv_elev.ctrl_ms2_port = M2_4_GPIO_Port;
  drv_elev.ctrl_ms2_pin  = M2_4_Pin;
  drv_elev.ctrl_ms1_port = M1_4_GPIO_Port;
  drv_elev.ctrl_ms1_pin  = M1_4_Pin;
  drv_elev.ctrl_ms0_port = M0_4_GPIO_Port;
  drv_elev.ctrl_ms0_pin  = M0_4_Pin;
  drv_elev.ctrl_step_htim    = &htim3;
  drv_elev.ctrl_step_channel = TIM_CHANNEL_1;

  drv_elev.ctrl_limit1_port  = LIMIT_EL2_GPIO_Port;
  drv_elev.ctrl_limit1_pin   = LIMIT_EL2_Pin;
  drv_elev.ctrl_limit2_port  = LIMIT_EL1_GPIO_Port;
  drv_elev.ctrl_limit2_pin   = LIMIT_EL1_Pin;

  drv_elev.freq_max = DRV8825_FREQ_MAX;
  drv_elev.freq_min = DRV8825_FREQ_MIN;
  drv_elev.freq_delta_max = DRV8825_FREQ_DELTA;
  drv_elev.direction_master = 1;

  DRV8825_SetMicrosteps(&drv_elev, 1, 1, 1);
  DRV8825_Initialize(&drv_elev);
  //DRV8825_SetEnabled(&drv_elev, 0);

  drv_chr1.ctrl_en_port  = EN_2_GPIO_Port;
  drv_chr1.ctrl_en_pin   = EN_2_Pin;
  drv_chr1.ctrl_dir_port = DIR_2_GPIO_Port;
  drv_chr1.ctrl_dir_pin  = DIR_2_Pin;
  drv_chr1.ctrl_ms2_port = M2_2_GPIO_Port;
  drv_chr1.ctrl_ms2_pin  = M2_2_Pin;
  drv_chr1.ctrl_ms1_port = M1_2_GPIO_Port;
  drv_chr1.ctrl_ms1_pin  = M1_2_Pin;
  drv_chr1.ctrl_ms0_port = M0_2_GPIO_Port;
  drv_chr1.ctrl_ms0_pin  = M0_2_Pin;
  drv_chr1.ctrl_step_htim    = &htim4;
  drv_chr1.ctrl_step_channel = TIM_CHANNEL_1;

  drv_chr1.ctrl_limit2_port  = LIMIT_CRG12_GPIO_Port;
  drv_chr1.ctrl_limit2_pin   = LIMIT_CRG12_Pin;
  drv_chr1.ctrl_limit1_port  = LIMIT_CRG22_GPIO_Port;
  drv_chr1.ctrl_limit1_pin   = LIMIT_CRG22_Pin;

  drv_chr1.freq_max = DRV8825_FREQ_MAX;
  drv_chr1.freq_min = DRV8825_FREQ_MIN;
  drv_chr1.freq_delta_max = DRV8825_FREQ_DELTA;
  drv_chr1.direction_master = 0;

  DRV8825_SetMicrosteps(&drv_chr1, 1, 1, 1);
  DRV8825_Initialize(&drv_chr1);
  DRV8825_SetEnabled(&drv_chr1, 0);

  drv_chr2.ctrl_en_port  = EN_3_GPIO_Port;
  drv_chr2.ctrl_en_pin   = EN_3_Pin;
  drv_chr2.ctrl_dir_port = DIR_3_GPIO_Port;
  drv_chr2.ctrl_dir_pin  = DIR_3_Pin;
  drv_chr2.ctrl_ms2_port = M2_3_GPIO_Port;
  drv_chr2.ctrl_ms2_pin  = M2_3_Pin;
  drv_chr2.ctrl_ms1_port = M1_3_GPIO_Port;
  drv_chr2.ctrl_ms1_pin  = M1_3_Pin;
  drv_chr2.ctrl_ms0_port = M0_3_GPIO_Port;
  drv_chr2.ctrl_ms0_pin  = M0_3_Pin;
  drv_chr2.ctrl_step_htim    = &htim1;
  drv_chr2.ctrl_step_channel = TIM_CHANNEL_2;

  drv_chr2.ctrl_limit2_port  = LIMIT_CRG11_GPIO_Port;
  drv_chr2.ctrl_limit2_pin   = LIMIT_CRG11_Pin;
  drv_chr2.ctrl_limit1_port  = LIMIT_CRG21_GPIO_Port;
  drv_chr2.ctrl_limit1_pin   = LIMIT_CRG21_Pin;

  drv_chr2.freq_max = DRV8825_FREQ_MAX;
  drv_chr2.freq_min = DRV8825_FREQ_MIN;
  drv_chr2.freq_delta_max = DRV8825_FREQ_DELTA;
  drv_chr2.direction_master = 0;

  DRV8825_SetMicrosteps(&drv_chr2, 1, 1, 1);
  DRV8825_Initialize(&drv_chr2);
  DRV8825_SetEnabled(&drv_chr2, 0);


  sprintf(dbg_msg, "Initializing I2C devices...\n");
  SerialPrint();
  MPU6050_initialize();

  // verify connection
  sprintf(dbg_msg, "Testing device connections...\n");
  SerialPrint();

  sprintf(dbg_msg, MPU6050_testConnection() ? "MPU6050 connection successful\n" : "MPU6050 connection failed\n");
  SerialPrint();

  // load and configure the DMP
  sprintf(dbg_msg, "Initializing DMP...\n");
  SerialPrint();

  // supply your own gyro offsets here, scaled for min sensitivity
  MPU6050_setXGyroOffset(0);
  MPU6050_setYGyroOffset(0);
  MPU6050_setZGyroOffset(0);
  MPU6050_setXAccelOffset(0);
  MPU6050_setYAccelOffset(0);
  MPU6050_setZAccelOffset(0);

  MPU6050_devStatus = MPU6050_dmpInitialize();

  // make sure it worked (returns 0 if so)
  if (MPU6050_devStatus == 0)
  {
      // Calibration Time: generate offsets and calibrate our MPU6050
	  MPU6050_CalibrateAccel(6);
	  MPU6050_CalibrateGyro(6);
	  MPU6050_PrintActiveOffsets();
      // turn on the DMP, now that it's ready
      sprintf(dbg_msg, "Enabling DMP...\n");
      SerialPrint();

      MPU6050_setDMPEnabled(1);

      // enable Arduino interrupt detection
      MPU6050_mpuIntStatus = MPU6050_getIntStatus();

      // set our DMP Ready flag so the main loop() function knows it's okay to use it
      sprintf(dbg_msg, "DMP ready! Waiting for first interrupt...\n");
      SerialPrint();
//        float a;
//        printf("int is %d\n",sizeof(a));
      MPU6050_dmpReady = 1;

      // get expected DMP packet size for later comparison
      MPU6050_packetSize = MPU6050_dmpGetFIFOPacketSize();
  }
  else
  {
      // ERROR!
      // 1 = initial memory load failed
      // 2 = DMP configuration updates failed
      // (if it's going to break, usually the code will be 1)
      sprintf(dbg_msg, "DMP Initialization failed (code ");
      SerialPrint();
      sprintf(dbg_msg, "%d", MPU6050_devStatus);
      SerialPrint();
      sprintf(dbg_msg, ")\n");
      SerialPrint();
  }

  // Update the pt so it doesn't jump on startup
  prev_t = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	// Get the MPU data
	if (!MPU6050_dmpReady)
	    continue;
	if (MPU6050_dmpGetCurrentFIFOPacket(MPU6050_fifoBuffer))
	{
		MPU6050_dmpGetQuaternionQ(&MPU6050_q, MPU6050_fifoBuffer);
		MPU6050_dmpGetGravityVIQ(&MPU6050_gravity, &MPU6050_q);
		MPU6050_dmpGetYawPitchRoll(MPU6050_ypr, &MPU6050_q, &MPU6050_gravity);
		MPU6050_dmpGetGyroVI(&MPU6050_gy, MPU6050_fifoBuffer);
	}

	float delta_az = 0;
	float delta_el = 0;

	for (uint8_t i = 0; i < packetlistlen; i++) {
		uint8_t type = packetlist[i].type;
		if (type == 0x11) {
			int32_t datax = packetlist[i].data_b1;
			float new_az = (float)(datax) / 2147483647.0f;
			new_az *= 3.0f;
			delta_az = (new_az - desired_az) * 1000.0f;
			desired_az = new_az;

			int32_t datay = packetlist[i].data_b2;
			float new_el = -(float)(datay) / 2147483647.0f;
			delta_el = (new_el - desired_el) * 1000.0f;
			desired_el = new_el;
		} else if (type == 0x22) {
			if (loadRT_state == 7)
				fireRT_state = 1;
		}
	}

	// Update control variables
	uint32_t delta_t = HAL_GetTick() - prev_t;
	prev_t = HAL_GetTick();

	// proportional
	ep_az = MPU6050_ypr[0] - desired_az;
	ep_el = MPU6050_ypr[1] - desired_el;

	// integral
	ei_az += ep_az * ((float)(delta_t) / 1000.0f);
	ei_el += ep_el * ((float)(delta_t) / 1000.0f);

	// derivative
	ed_az = -(float)MPU6050_gy.z / 36.0f;
	ed_el = -(float)MPU6050_gy.y / 36.0f;

	ed_az += delta_az;
	ed_el += delta_el;

	// Reduce oscillations from D term near 0
	if (fabsf(ep_az) < 1)
		ed_az *= fabsf(ep_az);

	// Compute proportional error as a test
	float error_az = ep_az * kp_az + ei_az * ki_az + ed_az * kd_az;
	float error_el = ep_el * kp_el + ei_el * ki_el + ed_el * kd_el;

	if (fabsf(error_az) < 100) {
		DRV8825_Stop(&drv_azim);
	} else {
		DRV8825_SetFrequency(&drv_azim, error_az);
	}

	if (fabsf(error_el) < 100) {
		DRV8825_Stop(&drv_elev);
	} else {
		DRV8825_SetFrequency(&drv_elev, error_el);
	}

	// Async perform the routines
	LoadRoutine();
	FireRoutine();

	// Auto load
	if (loadRT_state == 0 && fireRT_state == 0)
		loadRT_state = 1;

	// Auto fire
//	if (loadRT_state == 7 && fireRT_state == 0)
//		fireRT_state = 1;


	DRV8825_UpdateTick(&drv_azim, delta_t);
	DRV8825_UpdateTick(&drv_elev, delta_t);
	HAL_Delay(1);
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 16;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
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
  hi2c3.Init.Timing = 0x00C0EAFF;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c3, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 9;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 299;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 4;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 9;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 299;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 4;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 9;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 299;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 4;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 9;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 299;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 4;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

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
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(DIR_4_GPIO_Port, DIR_4_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, M2_4_Pin|M1_4_Pin|M0_2_Pin|EN_2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, M0_4_Pin|EN_4_Pin|EN_3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, DIR_3_Pin|M2_3_Pin|M1_3_Pin|M0_3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, SOL_TRIG_Pin|DIR_2_Pin|M2_2_Pin|M1_2_Pin
                          |EN_1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, DIR_1_Pin|M2_1_Pin|M1_1_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(M0_1_GPIO_Port, M0_1_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : LIMIT_AZ2_Pin LIMIT_AZ1_Pin LIMIT_EL2_Pin LIMIT_EL1_Pin
                           LIMIT_CRG22_Pin */
  GPIO_InitStruct.Pin = LIMIT_AZ2_Pin|LIMIT_AZ1_Pin|LIMIT_EL2_Pin|LIMIT_EL1_Pin
                          |LIMIT_CRG22_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : LIMIT_CRG21_Pin LIMIT_CRG12_Pin LIMIT_CRG11_Pin */
  GPIO_InitStruct.Pin = LIMIT_CRG21_Pin|LIMIT_CRG12_Pin|LIMIT_CRG11_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : DIR_4_Pin */
  GPIO_InitStruct.Pin = DIR_4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(DIR_4_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : M2_4_Pin M1_4_Pin M0_2_Pin EN_2_Pin
                           DIR_1_Pin M2_1_Pin M1_1_Pin */
  GPIO_InitStruct.Pin = M2_4_Pin|M1_4_Pin|M0_2_Pin|EN_2_Pin
                          |DIR_1_Pin|M2_1_Pin|M1_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : M0_4_Pin EN_4_Pin EN_3_Pin */
  GPIO_InitStruct.Pin = M0_4_Pin|EN_4_Pin|EN_3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : DIR_3_Pin M2_3_Pin M1_3_Pin M0_3_Pin */
  GPIO_InitStruct.Pin = DIR_3_Pin|M2_3_Pin|M1_3_Pin|M0_3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : SOL_TRIG_Pin DIR_2_Pin M2_2_Pin M1_2_Pin
                           M0_1_Pin EN_1_Pin */
  GPIO_InitStruct.Pin = SOL_TRIG_Pin|DIR_2_Pin|M2_2_Pin|M1_2_Pin
                          |M0_1_Pin|EN_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : PC8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(LIMIT_AZ2_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(LIMIT_AZ2_EXTI_IRQn);

  HAL_NVIC_SetPriority(LIMIT_AZ1_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(LIMIT_AZ1_EXTI_IRQn);

  HAL_NVIC_SetPriority(LIMIT_EL2_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(LIMIT_EL2_EXTI_IRQn);

  HAL_NVIC_SetPriority(LIMIT_EL1_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(LIMIT_EL1_EXTI_IRQn);

  HAL_NVIC_SetPriority(LIMIT_CRG21_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(LIMIT_CRG21_EXTI_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

// ROUTUNES
// TODO: ASYNC THIS
uint32_t loadRT_timer = 0;
void LoadRoutine() {
	// This routine uses a state machine to asynchronously perform a move with delays without blocking

	// STATE 1 - Enable the Motors
	//         > Start moving the motors home

	// STATE 2 - Wait for the motors to hit their switches
	//         > Start timer

	// STATE 3 - Wait 100ms
	//         > Start moving the motors into the pulled back position

	// STATE 4 - Wait for the motors to finish the move
	//         > Start a timer

	// STATE 5 - Wait 100ms
	//         > Start moving the motors to their resting position

	// STATE 6 - Wait for the motors to finish the move
	//         > Disable the motors

	if (loadRT_state == 1) {
		// Start by homing the CRG motors
		DRV8825_SetEnabled(&drv_chr1, 1);
		DRV8825_SetEnabled(&drv_chr2, 1);
		DRV8825_SetFrequency(&drv_chr1, -drv_chr1.freq_max);
		DRV8825_SetFrequency(&drv_chr2, -drv_chr2.freq_max);
		loadRT_state = 2;

	} else if (loadRT_state == 2) {
		// Wait for limit switches to stop both motors
		if (drv_chr1.control_mode || drv_chr2.control_mode) {
			DRV8825_UpdateTick(&drv_chr1, 1);
			DRV8825_UpdateTick(&drv_chr2, 1);
		} else {
			// reset step counter
			drv_chr1.steps_current = 0;
			drv_chr2.steps_current = 0;
			drv_chr1.steps_desired = 0;
			drv_chr2.steps_desired = 0;
			loadRT_timer = 0;
			loadRT_state = 3;
		}

	} else if (loadRT_state == 3) {
		// Wait 100ms
		if (loadRT_timer >= 100) {
			// Queue the pull back move
			DRV8825_SetSteps(&drv_chr1, 46000);
			DRV8825_SetSteps(&drv_chr2, 46000);
			loadRT_timer = 0;
			loadRT_state = 4;
		} else {
			loadRT_timer++;
		}

	} else if (loadRT_state == 4) {
		// Wait for the move to finish
		if (drv_chr1.control_mode || drv_chr2.control_mode) {
			DRV8825_UpdateTick(&drv_chr1, 1);
			DRV8825_UpdateTick(&drv_chr2, 1);
		} else {
			loadRT_timer = 0;
			loadRT_state = 5;
		}

	} else if (loadRT_state == 5) {
		// Wait 100ms
		if (loadRT_timer >= 100) {
			// Queue the return move
			DRV8825_SetSteps(&drv_chr1, 500);
			DRV8825_SetSteps(&drv_chr2, 500);
			loadRT_timer = 0;
			loadRT_state = 6;
		} else {
			loadRT_timer++;
		}
	} else if (loadRT_state == 6) {
		// Wait for the move to finish
		if (drv_chr1.control_mode || drv_chr2.control_mode) {
			DRV8825_UpdateTick(&drv_chr1, 1);
			DRV8825_UpdateTick(&drv_chr2, 1);
		} else {
			// Disable the motors
			DRV8825_SetEnabled(&drv_chr1, 0);
			DRV8825_SetEnabled(&drv_chr2, 0);
			loadRT_timer = 0;
			loadRT_state = 7;
		}
	}
}

uint32_t fireRT_timer = 0;
void FireRoutine() {
	// This routine uses a state machine to asynchronously perform a move with delays without blocking

	// STATE 1 - Enable the solenoid
	//         > Start a timer

	// STATE 2 - Wait 200ms
	//         > Disable the solenoid
	//         > Set the loading FSM to the "unloaded" state (0)

	if (fireRT_state == 1) {
		// Trigeer the solenoid
		HAL_GPIO_WritePin(SOL_TRIG_GPIO_Port, SOL_TRIG_Pin, 1);
		fireRT_state = 2;
		fireRT_timer = 0;
	} else if (fireRT_state == 2) {
		// Wait 200ms and untrig the solenoid
		if (fireRT_timer >= 200) {
			HAL_GPIO_WritePin(SOL_TRIG_GPIO_Port, SOL_TRIG_Pin, 0);
			loadRT_state = 0;
			fireRT_timer = 0;
			fireRT_state = 0;
		} else {
			fireRT_timer++;
		}
	}
}

// HELPERS
void SerialPrint() {
	CDC_Transmit_FS(dbg_msg, strlen((char*)dbg_msg));
}

// INTERRUPT HANDLERS
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	// This one gets spammed for some reason
	if (GPIO_Pin == 256)
		return;

	DRV8825_CheckLimits(&drv_azim);
	DRV8825_CheckLimits(&drv_elev);
	DRV8825_CheckLimits(&drv_chr1);
	DRV8825_CheckLimits(&drv_chr2);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
	if (htim == drv_azim.ctrl_step_htim) {
		if (drv_azim.freq_current > 0)
			drv_azim.steps_current++;
		else
			drv_azim.steps_current--;
		if (drv_azim.control_mode == 1 && drv_azim.steps_current == drv_azim.steps_desired)
			DRV8825_Stop(&drv_azim);
	}
	else if (htim == drv_elev.ctrl_step_htim) {
		if (drv_elev.freq_current > 0)
			drv_elev.steps_current++;
		else
			drv_elev.steps_current--;
		if (drv_elev.control_mode == 1 && drv_elev.steps_current == drv_elev.steps_desired)
			DRV8825_Stop(&drv_elev);
	}
	else if (htim == drv_chr1.ctrl_step_htim) {
		if (drv_chr1.freq_current > 0)
			drv_chr1.steps_current++;
		else
			drv_chr1.steps_current--;
		if (drv_chr1.control_mode == 1 && drv_chr1.steps_current == drv_chr1.steps_desired)
			DRV8825_Stop(&drv_chr1);
	}
	else if (htim == drv_chr2.ctrl_step_htim) {
		if (drv_chr2.freq_current > 0)
			drv_chr2.steps_current++;
		else
			drv_chr2.steps_current--;
		if (drv_chr2.control_mode == 1 && drv_chr2.steps_current == drv_chr2.steps_desired)
			DRV8825_Stop(&drv_chr2);
	}
}

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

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
#ifdef USE_FULL_ASSERT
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
