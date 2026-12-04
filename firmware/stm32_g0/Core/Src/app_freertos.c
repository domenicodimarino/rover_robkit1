/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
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
/* Definitions for tSafety */
osThreadId_t tSafetyHandle;
const osThreadAttr_t tSafety_attributes = {
  .name = "tSafety",
  .priority = (osPriority_t) osPriorityRealtime,
  .stack_size = 128 * 4
};
/* Definitions for tMotor */
osThreadId_t tMotorHandle;
const osThreadAttr_t tMotor_attributes = {
  .name = "tMotor",
  .priority = (osPriority_t) osPriorityHigh,
  .stack_size = 256 * 4
};
/* Definitions for tCommRx */
osThreadId_t tCommRxHandle;
const osThreadAttr_t tCommRx_attributes = {
  .name = "tCommRx",
  .priority = (osPriority_t) osPriorityAboveNormal,
  .stack_size = 256 * 4
};
/* Definitions for tTelemetry */
osThreadId_t tTelemetryHandle;
const osThreadAttr_t tTelemetry_attributes = {
  .name = "tTelemetry",
  .priority = (osPriority_t) osPriorityNormal7,
  .stack_size = 256 * 4
};
/* Definitions for tImuOdo */
osThreadId_t tImuOdoHandle;
const osThreadAttr_t tImuOdo_attributes = {
  .name = "tImuOdo",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 256 * 4
};
/* Definitions for tDiag */
osThreadId_t tDiagHandle;
const osThreadAttr_t tDiag_attributes = {
  .name = "tDiag",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 192 * 4
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void SafetyTask(void *argument);
void MotorTask(void *argument);
void CommRxTask(void *argument);
void TelemetryTask(void *argument);
void ImuOdoTask(void *argument);
void DiagTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);
void vApplicationMallocFailedHook(void);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
}
/* USER CODE END 4 */

/* USER CODE BEGIN 5 */
void vApplicationMallocFailedHook(void)
{
   /* vApplicationMallocFailedHook() will only be called if
   configUSE_MALLOC_FAILED_HOOK is set to 1 in FreeRTOSConfig.h. It is a hook
   function that will get called if a call to pvPortMalloc() fails.
   pvPortMalloc() is called internally by the kernel whenever a task, queue,
   timer or semaphore is created. It is also called by various parts of the
   demo application. If heap_1.c or heap_2.c are used, then the size of the
   heap available to pvPortMalloc() is defined by configTOTAL_HEAP_SIZE in
   FreeRTOSConfig.h, and the xPortGetFreeHeapSize() API function can be used
   to query the size of free heap space that remains (although it does not
   provide information on how the remaining heap might be fragmented). */
}
/* USER CODE END 5 */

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
  /* creation of tSafety */
  tSafetyHandle = osThreadNew(SafetyTask, NULL, &tSafety_attributes);

  /* creation of tMotor */
  tMotorHandle = osThreadNew(MotorTask, NULL, &tMotor_attributes);

  /* creation of tCommRx */
  tCommRxHandle = osThreadNew(CommRxTask, NULL, &tCommRx_attributes);

  /* creation of tTelemetry */
  tTelemetryHandle = osThreadNew(TelemetryTask, NULL, &tTelemetry_attributes);

  /* creation of tImuOdo */
  tImuOdoHandle = osThreadNew(ImuOdoTask, NULL, &tImuOdo_attributes);

  /* creation of tDiag */
  tDiagHandle = osThreadNew(DiagTask, NULL, &tDiag_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_SafetyTask */
/**
  * @brief  Function implementing the tSafety thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_SafetyTask */
void SafetyTask(void *argument)
{
  /* USER CODE BEGIN SafetyTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END SafetyTask */
}

/* USER CODE BEGIN Header_MotorTask */
/**
* @brief Function implementing the tMotor thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_MotorTask */
void MotorTask(void *argument)
{
  /* USER CODE BEGIN MotorTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END MotorTask */
}

/* USER CODE BEGIN Header_CommRxTask */
/**
* @brief Function implementing the tCommRx thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_CommRxTask */
void CommRxTask(void *argument)
{
  /* USER CODE BEGIN CommRxTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END CommRxTask */
}

/* USER CODE BEGIN Header_TelemetryTask */
/**
* @brief Function implementing the tTelemetry thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_TelemetryTask */
void TelemetryTask(void *argument)
{
  /* USER CODE BEGIN TelemetryTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END TelemetryTask */
}

/* USER CODE BEGIN Header_ImuOdoTask */
/**
* @brief Function implementing the tImuOdo thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ImuOdoTask */
void ImuOdoTask(void *argument)
{
  /* USER CODE BEGIN ImuOdoTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END ImuOdoTask */
}

/* USER CODE BEGIN Header_DiagTask */
/**
* @brief Function implementing the tDiag thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_DiagTask */
void DiagTask(void *argument)
{
  /* USER CODE BEGIN DiagTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END DiagTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

