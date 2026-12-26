/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "h7_rtsa_tasks.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
typedef StaticTask_t osStaticThreadDef_t;
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for task_stop */
osThreadId_t task_stopHandle;
uint32_t task_stopBuffer[ 256 ];
osStaticThreadDef_t task_stopControlBlock;
const osThreadAttr_t task_stop_attributes = {
  .name = "task_stop",
  .cb_mem = &task_stopControlBlock,
  .cb_size = sizeof(task_stopControlBlock),
  .stack_mem = &task_stopBuffer[0],
  .stack_size = sizeof(task_stopBuffer),
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for task_can */
osThreadId_t task_canHandle;
uint32_t task_canBuffer[ 512 ];
osStaticThreadDef_t task_canControlBlock;
const osThreadAttr_t task_can_attributes = {
  .name = "task_can",
  .cb_mem = &task_canControlBlock,
  .cb_size = sizeof(task_canControlBlock),
  .stack_mem = &task_canBuffer[0],
  .stack_size = sizeof(task_canBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal4,
};
/* Definitions for task_sensors */
osThreadId_t task_sensorsHandle;
uint32_t task_sensorsBuffer[ 512 ];
osStaticThreadDef_t task_sensorsControlBlock;
const osThreadAttr_t task_sensors_attributes = {
  .name = "task_sensors",
  .cb_mem = &task_sensorsControlBlock,
  .cb_size = sizeof(task_sensorsControlBlock),
  .stack_mem = &task_sensorsBuffer[0],
  .stack_size = sizeof(task_sensorsBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for task_superv */
osThreadId_t task_supervHandle;
uint32_t task_supervBuffer[ 1024 ];
osStaticThreadDef_t task_supervControlBlock;
const osThreadAttr_t task_superv_attributes = {
  .name = "task_superv",
  .cb_mem = &task_supervControlBlock,
  .cb_size = sizeof(task_supervControlBlock),
  .stack_mem = &task_supervBuffer[0],
  .stack_size = sizeof(task_supervBuffer),
  .priority = (osPriority_t) osPriorityNormal6,
};
/* Definitions for task_degraded */
osThreadId_t task_degradedHandle;
uint32_t task_degradedBuffer[ 512 ];
osStaticThreadDef_t task_degradedControlBlock;
const osThreadAttr_t task_degraded_attributes = {
  .name = "task_degraded",
  .cb_mem = &task_degradedControlBlock,
  .cb_size = sizeof(task_degradedControlBlock),
  .stack_mem = &task_degradedBuffer[0],
  .stack_size = sizeof(task_degradedBuffer),
  .priority = (osPriority_t) osPriorityNormal5,
};
/* Definitions for task_tof */
osThreadId_t task_tofHandle;
uint32_t task_tofBuffer[ 1024 ];
osStaticThreadDef_t task_tofControlBlock;
const osThreadAttr_t task_tof_attributes = {
  .name = "task_tof",
  .cb_mem = &task_tofControlBlock,
  .cb_size = sizeof(task_tofControlBlock),
  .stack_mem = &task_tofBuffer[0],
  .stack_size = sizeof(task_tofBuffer),
  .priority = (osPriority_t) osPriorityNormal3,
};
/* Definitions for task_uart */
osThreadId_t task_uartHandle;
uint32_t task_uartBuffer[ 384 ];
osStaticThreadDef_t task_uartControlBlock;
const osThreadAttr_t task_uart_attributes = {
  .name = "task_uart",
  .cb_mem = &task_uartControlBlock,
  .cb_size = sizeof(task_uartControlBlock),
  .stack_mem = &task_uartBuffer[0],
  .stack_size = sizeof(task_uartBuffer),
  .priority = (osPriority_t) osPriorityBelowNormal6,
};
/* Definitions for task_diag */
osThreadId_t task_diagHandle;
uint32_t task_diagBuffer[ 512 ];
osStaticThreadDef_t task_diagControlBlock;
const osThreadAttr_t task_diag_attributes = {
  .name = "task_diag",
  .cb_mem = &task_diagControlBlock,
  .cb_size = sizeof(task_diagControlBlock),
  .stack_mem = &task_diagBuffer[0],
  .stack_size = sizeof(task_diagBuffer),
  .priority = (osPriority_t) osPriorityLow4,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void task_stop_fn(void *argument);
void task_can_fn(void *argument);
void task_sensors_fn(void *argument);
void task_supervision_fn(void *argument);
void task_degraded_fn(void *argument);
void task_tof_fn(void *argument);
void task_uart_fn(void *argument);
void task_diag_fn(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, char *pcTaskName);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
	taskDISABLE_INTERRUPTS();
	for (;;) {}
}
/* USER CODE END 4 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of task_stop */
  task_stopHandle = osThreadNew(task_stop_fn, NULL, &task_stop_attributes);

  /* creation of task_can */
  task_canHandle = osThreadNew(task_can_fn, NULL, &task_can_attributes);

  /* creation of task_sensors */
  task_sensorsHandle = osThreadNew(task_sensors_fn, NULL, &task_sensors_attributes);

  /* creation of task_superv */
  task_supervHandle = osThreadNew(task_supervision_fn, NULL, &task_superv_attributes);

  /* creation of task_degraded */
  task_degradedHandle = osThreadNew(task_degraded_fn, NULL, &task_degraded_attributes);

  /* creation of task_tof */
  task_tofHandle = osThreadNew(task_tof_fn, NULL, &task_tof_attributes);

  /* creation of task_uart */
  task_uartHandle = osThreadNew(task_uart_fn, NULL, &task_uart_attributes);

  /* creation of task_diag */
  task_diagHandle = osThreadNew(task_diag_fn, NULL, &task_diag_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
#if (H7_RTSA_STUB == 1)
  h7_rtsa_init();
#endif
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_task_stop_fn */
/**
  * @brief  Function implementing the task_stop thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_task_stop_fn */
__weak void task_stop_fn(void *argument)
{
  /* USER CODE BEGIN task_stop_fn */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END task_stop_fn */
}

/* USER CODE BEGIN Header_task_can_fn */
/**
* @brief Function implementing the task_can thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_task_can_fn */
__weak void task_can_fn(void *argument)
{
  /* USER CODE BEGIN task_can_fn */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END task_can_fn */
}

/* USER CODE BEGIN Header_task_sensors_fn */
/**
* @brief Function implementing the task_sensors thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_task_sensors_fn */
__weak void task_sensors_fn(void *argument)
{
  /* USER CODE BEGIN task_sensors_fn */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END task_sensors_fn */
}

/* USER CODE BEGIN Header_task_supervision_fn */
/**
* @brief Function implementing the task_superv thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_task_supervision_fn */
__weak void task_supervision_fn(void *argument)
{
  /* USER CODE BEGIN task_supervision_fn */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END task_supervision_fn */
}

/* USER CODE BEGIN Header_task_degraded_fn */
/**
* @brief Function implementing the task_degraded thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_task_degraded_fn */
__weak void task_degraded_fn(void *argument)
{
  /* USER CODE BEGIN task_degraded_fn */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END task_degraded_fn */
}

/* USER CODE BEGIN Header_task_tof_fn */
/**
* @brief Function implementing the task_tof thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_task_tof_fn */
__weak void task_tof_fn(void *argument)
{
  /* USER CODE BEGIN task_tof_fn */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END task_tof_fn */
}

/* USER CODE BEGIN Header_task_uart_fn */
/**
* @brief Function implementing the task_uart thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_task_uart_fn */
__weak void task_uart_fn(void *argument)
{
  /* USER CODE BEGIN task_uart_fn */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END task_uart_fn */
}

/* USER CODE BEGIN Header_task_diag_fn */
/**
* @brief Function implementing the task_diag thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_task_diag_fn */
__weak void task_diag_fn(void *argument)
{
  /* USER CODE BEGIN task_diag_fn */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END task_diag_fn */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

