/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32g0xx_it.c
  * @brief   Interrupt Service Routines.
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
#include "stm32g0xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "g0_tempi.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern TIM_HandleTypeDef htim17;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;
extern UART_HandleTypeDef huart1;
extern TIM_HandleTypeDef htim6;

/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M0+ Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
   while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */
  /* Driver dei motori in standby: l'interrupt di TIM17 non gira più */
  MOT_STBY_RESET_GPIO_Port->BRR = MOT_STBY_RESET_Pin;

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/******************************************************************************/
/* STM32G0xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32g0xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles EXTI line 0 and line 1 interrupts.
  */
void EXTI0_1_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI0_1_IRQn 0 */
#if (G0_MISURA_TEMPI != 0)
  uint32_t inizio = SysTick->VAL;
#endif

  /* USER CODE END EXTI0_1_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(IMU_INT1_Pin);
  /* USER CODE BEGIN EXTI0_1_IRQn 1 */
#if (G0_MISURA_TEMPI != 0)
  g0_tempi_pari(&g0_tempi, G0_TEMPI_EXTI, g0_tempi_cicli(inizio, SysTick->VAL));
#endif

  /* USER CODE END EXTI0_1_IRQn 1 */
}

/**
  * @brief This function handles DMA1 channel 1 interrupt.
  */
void DMA1_Channel1_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Channel1_IRQn 0 */
#if (G0_MISURA_TEMPI != 0)
  uint32_t inizio = SysTick->VAL;
#endif

  /* USER CODE END DMA1_Channel1_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart1_rx);
  /* USER CODE BEGIN DMA1_Channel1_IRQn 1 */
#if (G0_MISURA_TEMPI != 0)
  g0_tempi_pari(&g0_tempi, G0_TEMPI_DMA_RX, g0_tempi_cicli(inizio, SysTick->VAL));
#endif

  /* USER CODE END DMA1_Channel1_IRQn 1 */
}

/**
  * @brief This function handles DMA1 channel 2 and channel 3 interrupts.
  */
void DMA1_Channel2_3_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Channel2_3_IRQn 0 */
#if (G0_MISURA_TEMPI != 0)
  uint32_t inizio = SysTick->VAL;
#endif

  /* USER CODE END DMA1_Channel2_3_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart1_tx);
  /* USER CODE BEGIN DMA1_Channel2_3_IRQn 1 */
#if (G0_MISURA_TEMPI != 0)
  g0_tempi_pari(&g0_tempi, G0_TEMPI_DMA_TX, g0_tempi_cicli(inizio, SysTick->VAL));
#endif

  /* USER CODE END DMA1_Channel2_3_IRQn 1 */
}

/**
  * @brief This function handles TIM6, DAC1 and LPTIM1 interrupts (LPTIM1 interrupt through EXTI line 29).
  */
void TIM6_DAC_LPTIM1_IRQHandler(void)
{
  /* USER CODE BEGIN TIM6_DAC_LPTIM1_IRQn 0 */

  /* USER CODE END TIM6_DAC_LPTIM1_IRQn 0 */
  HAL_TIM_IRQHandler(&htim6);
  /* USER CODE BEGIN TIM6_DAC_LPTIM1_IRQn 1 */

  /* USER CODE END TIM6_DAC_LPTIM1_IRQn 1 */
}

/**
  * @brief This function handles TIM17 global interrupt.
  */
void TIM17_IRQHandler(void)
{
  /* USER CODE BEGIN TIM17_IRQn 0 */
#if (G0_MISURA_TEMPI != 0)
  uint32_t inizio = SysTick->VAL;
  uint32_t cnt = TIM17->CNT;
  uint32_t sr = TIM17->SR;
  uint32_t psc = TIM17->PSC;
  uint32_t fine;
#endif
  /* PHASE_A alto da inizio periodo fino a CCR1, poi basso. Il livello si
     decide dal contatore: un interrupt in ritardo non inverte la fase. */
  TIM17->SR = ~(TIM_SR_UIF | TIM_SR_CC1IF);
  if (TIM17->CNT < TIM17->CCR1)
  {
    MOT_R_PH_GPIO_Port->BSRR = MOT_R_PH_Pin;
  }
  else
  {
    MOT_R_PH_GPIO_Port->BRR = MOT_R_PH_Pin;
  }
#if (G0_MISURA_TEMPI != 0)
  fine = SysTick->VAL;
  /* Il ritardo si ricava solo a inizio periodo, dove l'evento è a contatore zero */
  g0_tempi_isr(&g0_tempi, g0_tempi_cicli(inizio, fine),
               ((sr & (TIM_SR_UIF | TIM_SR_CC1IF)) == TIM_SR_UIF) ? (cnt * (psc + 1U)) : 0U);
#endif
  /* USER CODE END TIM17_IRQn 0 */
  /* USER CODE BEGIN TIM17_IRQn 1 */

  /* USER CODE END TIM17_IRQn 1 */
}

/**
  * @brief This function handles USART1 global interrupt / USART1 wake-up interrupt through EXTI line 25.
  */
void USART1_IRQHandler(void)
{
  /* USER CODE BEGIN USART1_IRQn 0 */
#if (G0_MISURA_TEMPI != 0)
  uint32_t inizio = SysTick->VAL;
#endif

  /* USER CODE END USART1_IRQn 0 */
  HAL_UART_IRQHandler(&huart1);
  /* USER CODE BEGIN USART1_IRQn 1 */
#if (G0_MISURA_TEMPI != 0)
  g0_tempi_pari(&g0_tempi, G0_TEMPI_USART1, g0_tempi_cicli(inizio, SysTick->VAL));
#endif

  /* USER CODE END USART1_IRQn 1 */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
