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
#include "stm32g4xx_hal.h"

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

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define BTN_ESTOP_Pin GPIO_PIN_1
#define BTN_ESTOP_GPIO_Port GPIOB
#define BTN_ESTOP_EXTI_IRQn EXTI1_IRQn
#define BTN_STOP_Pin GPIO_PIN_2
#define BTN_STOP_GPIO_Port GPIOB
#define BTN_STOP_EXTI_IRQn EXTI2_IRQn
#define SONAR_FRONT_ECHO_Pin GPIO_PIN_8
#define SONAR_FRONT_ECHO_GPIO_Port GPIOA
#define SONAR_LEFT_ECHO_Pin GPIO_PIN_9
#define SONAR_LEFT_ECHO_GPIO_Port GPIOA
#define SONAR_RIGHT_ECHO_Pin GPIO_PIN_10
#define SONAR_RIGHT_ECHO_GPIO_Port GPIOA
#define SONAR_FRONT_TRIG_Pin GPIO_PIN_4
#define SONAR_FRONT_TRIG_GPIO_Port GPIOB
#define SONAR_LEFT_TRIG_Pin GPIO_PIN_5
#define SONAR_LEFT_TRIG_GPIO_Port GPIOB
#define SONAR_RIGHT_TRIG_Pin GPIO_PIN_6
#define SONAR_RIGHT_TRIG_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
