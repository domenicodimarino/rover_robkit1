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
#include "stm32g0xx_hal.h"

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
#define ENC_R_A_Pin GPIO_PIN_0
#define ENC_R_A_GPIO_Port GPIOA
#define VBAT_ADC_Pin GPIO_PIN_1
#define VBAT_ADC_GPIO_Port GPIOA
#define DBG_TX_Pin GPIO_PIN_2
#define DBG_TX_GPIO_Port GPIOA
#define DBG_RX_Pin GPIO_PIN_3
#define DBG_RX_GPIO_Port GPIOA
#define SW1_Pin GPIO_PIN_5
#define SW1_GPIO_Port GPIOA
#define SW2_Pin GPIO_PIN_6
#define SW2_GPIO_Port GPIOA
#define SW3_Pin GPIO_PIN_0
#define SW3_GPIO_Port GPIOB
#define IMU_INT1_Pin GPIO_PIN_1
#define IMU_INT1_GPIO_Port GPIOB
#define IMU_INT1_EXTI_IRQn EXTI0_1_IRQn
#define IMU_INT2_Pin GPIO_PIN_2
#define IMU_INT2_GPIO_Port GPIOB
#define MOT_R_PH_Pin GPIO_PIN_10
#define MOT_R_PH_GPIO_Port GPIOB
#define MOT_L_PH_Pin GPIO_PIN_11
#define MOT_L_PH_GPIO_Port GPIOB
#define LED3_Pin GPIO_PIN_13
#define LED3_GPIO_Port GPIOB
#define LED2_Pin GPIO_PIN_14
#define LED2_GPIO_Port GPIOB
#define LED1_Pin GPIO_PIN_15
#define LED1_GPIO_Port GPIOB
#define MOT_R_PWM_Pin GPIO_PIN_8
#define MOT_R_PWM_GPIO_Port GPIOA
#define ENC_L_B_Pin GPIO_PIN_6
#define ENC_L_B_GPIO_Port GPIOC
#define SW4_Pin GPIO_PIN_7
#define SW4_GPIO_Port GPIOC
#define IMU_SCL_Pin GPIO_PIN_11
#define IMU_SCL_GPIO_Port GPIOA
#define IMU_SDA_Pin GPIO_PIN_12
#define IMU_SDA_GPIO_Port GPIOA
#define MOT_EN_FAULT_Pin GPIO_PIN_15
#define MOT_EN_FAULT_GPIO_Port GPIOA
#define MOT_L_PWM_Pin GPIO_PIN_0
#define MOT_L_PWM_GPIO_Port GPIOD
#define MOT_REF_Pin GPIO_PIN_1
#define MOT_REF_GPIO_Port GPIOD
#define MOT_STBY_RESET_Pin GPIO_PIN_2
#define MOT_STBY_RESET_GPIO_Port GPIOD
#define ENC_R_B_Pin GPIO_PIN_3
#define ENC_R_B_GPIO_Port GPIOB
#define ENC_L_A_Pin GPIO_PIN_5
#define ENC_L_A_GPIO_Port GPIOB
#define LINK_TX_Pin GPIO_PIN_6
#define LINK_TX_GPIO_Port GPIOB
#define LINK_RX_Pin GPIO_PIN_7
#define LINK_RX_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
