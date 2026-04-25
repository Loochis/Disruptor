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
#include "stm32h7xx_hal.h"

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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LIMIT_AZ2_Pin GPIO_PIN_2
#define LIMIT_AZ2_GPIO_Port GPIOE
#define LIMIT_AZ2_EXTI_IRQn EXTI2_IRQn
#define LIMIT_AZ1_Pin GPIO_PIN_3
#define LIMIT_AZ1_GPIO_Port GPIOE
#define LIMIT_AZ1_EXTI_IRQn EXTI3_IRQn
#define LIMIT_EL2_Pin GPIO_PIN_4
#define LIMIT_EL2_GPIO_Port GPIOE
#define LIMIT_EL2_EXTI_IRQn EXTI4_IRQn
#define LIMIT_EL1_Pin GPIO_PIN_5
#define LIMIT_EL1_GPIO_Port GPIOE
#define LIMIT_EL1_EXTI_IRQn EXTI9_5_IRQn
#define LIMIT_CRG22_Pin GPIO_PIN_6
#define LIMIT_CRG22_GPIO_Port GPIOE
#define LIMIT_CRG22_EXTI_IRQn EXTI9_5_IRQn
#define LIMIT_CRG21_Pin GPIO_PIN_13
#define LIMIT_CRG21_GPIO_Port GPIOC
#define LIMIT_CRG21_EXTI_IRQn EXTI15_10_IRQn
#define LIMIT_CRG12_Pin GPIO_PIN_14
#define LIMIT_CRG12_GPIO_Port GPIOC
#define LIMIT_CRG12_EXTI_IRQn EXTI15_10_IRQn
#define LIMIT_CRG11_Pin GPIO_PIN_15
#define LIMIT_CRG11_GPIO_Port GPIOC
#define LIMIT_CRG11_EXTI_IRQn EXTI15_10_IRQn
#define DIR_4_Pin GPIO_PIN_7
#define DIR_4_GPIO_Port GPIOA
#define M2_4_Pin GPIO_PIN_4
#define M2_4_GPIO_Port GPIOC
#define M1_4_Pin GPIO_PIN_5
#define M1_4_GPIO_Port GPIOC
#define M0_4_Pin GPIO_PIN_0
#define M0_4_GPIO_Port GPIOB
#define EN_4_Pin GPIO_PIN_1
#define EN_4_GPIO_Port GPIOB
#define DIR_3_Pin GPIO_PIN_12
#define DIR_3_GPIO_Port GPIOE
#define M2_3_Pin GPIO_PIN_13
#define M2_3_GPIO_Port GPIOE
#define M1_3_Pin GPIO_PIN_14
#define M1_3_GPIO_Port GPIOE
#define M0_3_Pin GPIO_PIN_15
#define M0_3_GPIO_Port GPIOE
#define EN_3_Pin GPIO_PIN_10
#define EN_3_GPIO_Port GPIOB
#define SOL_TRIG_Pin GPIO_PIN_11
#define SOL_TRIG_GPIO_Port GPIOD
#define DIR_2_Pin GPIO_PIN_13
#define DIR_2_GPIO_Port GPIOD
#define M2_2_Pin GPIO_PIN_14
#define M2_2_GPIO_Port GPIOD
#define M1_2_Pin GPIO_PIN_15
#define M1_2_GPIO_Port GPIOD
#define M0_2_Pin GPIO_PIN_6
#define M0_2_GPIO_Port GPIOC
#define EN_2_Pin GPIO_PIN_7
#define EN_2_GPIO_Port GPIOC
#define DIR_1_Pin GPIO_PIN_10
#define DIR_1_GPIO_Port GPIOC
#define M2_1_Pin GPIO_PIN_11
#define M2_1_GPIO_Port GPIOC
#define M1_1_Pin GPIO_PIN_12
#define M1_1_GPIO_Port GPIOC
#define M0_1_Pin GPIO_PIN_0
#define M0_1_GPIO_Port GPIOD
#define EN_1_Pin GPIO_PIN_1
#define EN_1_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */
typedef struct {
	uint8_t type;

	int32_t data_b1;

	int32_t data_b2;

} USBPacket;
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
