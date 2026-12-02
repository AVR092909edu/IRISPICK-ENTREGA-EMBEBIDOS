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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED_Pin GPIO_PIN_13
#define LED_GPIO_Port GPIOC
#define KEY_Pin GPIO_PIN_0
#define KEY_GPIO_Port GPIOA
#define J4_PITCH_Pin GPIO_PIN_6
#define J4_PITCH_GPIO_Port GPIOA
#define J1_BASE_Pin GPIO_PIN_7
#define J1_BASE_GPIO_Port GPIOA
#define J2_HOMBRO_Pin GPIO_PIN_0
#define J2_HOMBRO_GPIO_Port GPIOB
#define J3_CODO_Pin GPIO_PIN_1
#define J3_CODO_GPIO_Port GPIOB
#define US_TRIG_Pin GPIO_PIN_12
#define US_TRIG_GPIO_Port GPIOB
#define US_ECHO_Pin GPIO_PIN_13
#define US_ECHO_GPIO_Port GPIOB
#define J5_ROT_Pin GPIO_PIN_8
#define J5_ROT_GPIO_Port GPIOA
#define BOMBA_Pin GPIO_PIN_6
#define BOMBA_GPIO_Port GPIOB
#define VALVULA_Pin GPIO_PIN_7
#define VALVULA_GPIO_Port GPIOB
#define RGB_SCL_Pin GPIO_PIN_8
#define RGB_SCL_GPIO_Port GPIOB
#define RGB_SDA_Pin GPIO_PIN_9
#define RGB_SDA_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
