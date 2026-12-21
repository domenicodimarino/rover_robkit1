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
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include "rover_params.h"
#include "iwdg.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "g0_deadline_check/g0_deadline_check.h"
#include "g0_motor_driver/g0_motor_driver.h"
#include "g0_imu/g0_imu.h"
#include "g0_ident_seq/g0_ident_seq.h"
#include "i2c.h"
#include "lsm6dsr_reg.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* Prove di g0_ident_seq (build_g0_ident_seq.m): al massimo 30 livelli e 1950 campioni */
#define G0_SEQ_MAX_LIVELLI    (30U)
#define G0_SEQ_CAMPIONI       (1950U)

typedef enum {
  G0_T_SAFETY = 0,
  G0_T_MOTOR,
  G0_T_COMMRX,
  G0_T_TELEM,
  G0_T_IMU_ODO,
  G0_T_DIAG,
  G0_T_COUNT
} g0_task_id_t;

/* Tempi di un task in us (TIM14 a 1 MHz, 16 bit: misure fino a 65 ms) */
typedef struct {
  uint16_t last_start;
  uint16_t per_min;
  uint16_t per_max;
  uint16_t exec_max;
  uint32_t runs;
  uint32_t misses;
} g0_task_time_t;

/* Istanza del controllo deadline generato (una per task controllato) */
typedef struct {
  RT_MODEL_g0_deadline_check_T model;
  DW_g0_deadline_check_T dwork;
  bool late;
  uint8_t max_miss;
  bool fail;
  uint8_t n_miss;
} g0_deadline_t;

/* Misure delle prove sui motori (G0-7), lette via SWD dopo la corsa.
   Per ogni campione (10 ms) i conteggi del periodo di ogni ruota (avanti positivo);
   il duty comandato è quello del livello = campione / per_livello.
   limitati: periodi in cui il driver ha ridotto il duty del canale A (limite sul gradino) */
typedef struct {
  uint32_t magic;
  uint16_t n;
  uint16_t saturati;
  uint16_t limitati;
  uint8_t stato;
  uint8_t livelli;
  uint16_t per_livello;
  uint8_t prova;
  uint8_t max_livelli;
  uint16_t vbatt_mv[G0_SEQ_MAX_LIVELLI];
  int16_t duty_deci[G0_SEQ_MAX_LIVELLI];
  int8_t ticks_r[G0_SEQ_CAMPIONI];
  int8_t ticks_l[G0_SEQ_CAMPIONI];
} g0_seq_log_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define G0_PERIOD_MOTOR_MS    (ROVER_PERIOD_FAST_MS)
#define G0_PERIOD_IMU_ODO_MS  (ROVER_PERIOD_SUPERVISOR_MS)
#define G0_PERIOD_TELEM_MS    (ROVER_PERIOD_SUPERVISOR_MS)
#define G0_PERIOD_DIAG_MS     (ROVER_PERIOD_SLOW_MS)
/* Timeout dei comandi dell'ESP32 (250 ms), distinto dall'IWDG (200 ms, iwdg.c) */
#define G0_COMM_TIMEOUT_MS    (ROVER_TIMEOUT_G0_CMD_MS)

/* Carico simulato di ogni task [us] per la prova di schedulabilità (1 = acceso).
   Spento, i tempi misurati sono quelli del solo lavoro vero */
#define G0_CARICO_SIMULATO    (0)
#if (G0_CARICO_SIMULATO != 0)
#define G0_LOAD_SAFETY_US     (50U)
#define G0_LOAD_MOTOR_US      (1500U)
#define G0_LOAD_COMMRX_US     (200U)
#define G0_LOAD_TELEM_US      (500U)
#define G0_LOAD_IMU_ODO_US    (2000U)
#define G0_LOAD_DIAG_US       (1000U)
#else
#define G0_LOAD_SAFETY_US     (0U)
#define G0_LOAD_MOTOR_US      (0U)
#define G0_LOAD_COMMRX_US     (0U)
#define G0_LOAD_TELEM_US      (0U)
#define G0_LOAD_IMU_ODO_US    (0U)
#define G0_LOAD_DIAG_US       (0U)
#endif

/* Canale A del driver (ruota destra) con PHASE modulato su TIM17: serve sulla nostra
   scheda motori, dove il canale A non funziona con PWM sotto il 100%. 0 = PWM normale.
   TIM17 a 1,25 kHz: a 10 kHz, con le due ruote insieme, interviene la protezione */
#define G0_CANALE_A_MODULATO  (1)

/* Task periodici che devono essere attivi per rinfrescare l'IWDG */
#define G0_ALIVE_BIT(id)      ((uint32_t)1U << (uint32_t)(id))
#define G0_ALIVE_MASK         (G0_ALIVE_BIT(G0_T_MOTOR) | G0_ALIVE_BIT(G0_T_TELEM) | G0_ALIVE_BIT(G0_T_IMU_ODO))

/* SW1 premuto (livello basso, pull-up R46): tMotor sfora la deadline, per provare il fail-silent */
#define G0_FORCE_OVERRUN_US   (G0_PERIOD_MOTOR_MS * 1000U)

/* Riepilogo su USART2 ogni secondo */
#define G0_REPORT_PERIOD_MS   (1000U)
#define G0_REPORT_CYCLES      (G0_REPORT_PERIOD_MS / G0_PERIOD_DIAG_MS)
#define G0_REPORT_LEN         (112U)
#define G0_UART_TIMEOUT_MS    (50U)

/* IMU LSM6DSR su I2C2 (SA0 a VDD) */
#define G0_I2C_TIMEOUT_MS     (2U)
/* Nuova configurazione dopo 5 cicli senza dati (100 ms); tentativi ogni 50 cicli (1 s) */
#define G0_IMU_MAX_SENZA      (5U)
#define G0_IMU_RIPROVA        (50U)
/* Sblocco del bus: al massimo 9 impulsi su SCL, mezzo periodo 5 us (100 kHz) */
#define G0_I2C_IMPULSI        (9U)
#define G0_I2C_MEZZO_US       (5U)

/* Prove sui motori: stato delle misure; in memoria i primi byte di g0_seq_log sono "G0G8" */
#define G0_SEQ_MAGIC          (0x38473047U)
#define G0_SEQ_VUOTA          (0U)
#define G0_SEQ_IN_CORSA       (1U)
#define G0_SEQ_COMPLETA       (2U)
#define G0_SEQ_INTERROTTA     (3U)
/* VBAT su PA1 con partitore 12 k / 10 k: mV = lettura * 3300 * 22 / (4095 * 10) */
#define G0_VBAT_NUM           (72600U)
#define G0_VBAT_DEN           (40950U)
#define G0_ADC_TIMEOUT_MS     (1U)
/* Canale A modulato: duty applicato = 2 * CCR1 / periodo di TIM17 - 1 (driver) */
#define G0_PH_PERIODO         (6400.0F)
#define G0_SEQ_TOLL_DUTY      (0.005F)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static g0_task_time_t g0_time[G0_T_COUNT];
static volatile uint32_t g0_alive;
static volatile uint32_t g0_comm_timeouts;
static uint32_t g0_iwdg_reset;
static g0_deadline_t g0_dl[G0_T_COUNT];
static volatile bool g0_fail_silent;
static volatile TickType_t g0_fail_tick;
static volatile TickType_t g0_safe_tick;
static volatile TickType_t g0_odo_release;
/* Duty con segno delle ruote [-1, 1], positivo = avanti; per ora scritto dal debugger,
   che incrementa g0_duty_seq a ogni scrittura: fermo per ROVER_TIMEOUT_G0_CMD_MS (250 ms), duty a zero */
static volatile float g0_duty_r;
static volatile float g0_duty_l;
static volatile uint32_t g0_duty_seq;
/* IMU: accesso ai registri per il driver ST; letture con dati nuovi, cicli senza, errori I2C */
static stmdev_ctx_t g0_imu_ctx;
static bool g0_imu_pronta;
static uint32_t g0_imu_letture;
static uint32_t g0_imu_senza;
static uint32_t g0_imu_err_i2c;
/* Prove sui motori: le pressioni di SW2 (o il debugger con g0_seq_avvia = 1..3) scelgono
   la prova; una sola corsa per accensione, le misure restano in g0_seq_log fino allo
   scarico via SWD */
static volatile uint8_t g0_seq_avvia;
static volatile g0_seq_log_t g0_seq_log;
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
  .stack_size = 384 * 4
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static uint16_t g0_task_begin(g0_task_id_t id, bool periodic);
static void g0_task_end(g0_task_id_t id, uint16_t t0);
static void g0_busy_wait_us(uint16_t t0, uint16_t us);
static bool g0_is_late(TickType_t release, uint32_t period_ms);
static void g0_deadline_job(g0_task_id_t id, bool late);
static void g0_report(void);
static void g0_motors_off(void);
static void g0_phase_a_stop(void);
static void g0_motor_step(void);
static bool g0_seq_step(void);
static void g0_seq_registra(const ExtY_g0_motor_driver_T *y, float duty_r);
static int8_t g0_seq_satura(int16_t ticks);
static void g0_seq_led(uint8_t n);
static uint16_t g0_vbatt_mv(void);
static int32_t g0_imu_write(void *handle, uint8_t reg, uint8_t *buf, uint16_t len);
static int32_t g0_imu_read(void *handle, uint8_t reg, uint8_t *buf, uint16_t len);
static bool g0_imu_init(void);
static void g0_i2c_sblocca(void);
static void g0_imu_leggi(void);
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
  /* Stack superato: motori fermi, poi si blocca tutto e l'IWDG resetta la scheda */
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  g0_motors_off();
  for (;;)
  {
  }
}
/* USER CODE END 4 */

/* USER CODE BEGIN 5 */
void vApplicationMallocFailedHook(void)
{
  /* Heap esaurito: motori fermi, poi si blocca tutto e l'IWDG resetta la scheda */
  taskDISABLE_INTERRUPTS();
  g0_motors_off();
  for (;;)
  {
  }
}
/* USER CODE END 5 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  /* Causa dell'ultimo reset, stampata nel riepilogo */
  g0_iwdg_reset = (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != 0U) ? 1U : 0U;
  __HAL_RCC_CLEAR_RESET_FLAGS();
#ifdef DEBUG
  /* IWDG fermo con il core in pausa nel debugger; TIM1 e TIM16 fermi con le uscite
     disattivate, perché senza l'interrupt di TIM17 il canale A andrebbe a tensione piena */
  __HAL_RCC_DBGMCU_CLK_ENABLE();
  __HAL_DBGMCU_FREEZE_IWDG();
  __HAL_DBGMCU_FREEZE_TIM1();
  __HAL_DBGMCU_FREEZE_TIM16();
#endif
  for (uint32_t i = 0U; i < (uint32_t)G0_T_COUNT; i++)
  {
    g0_time[i].per_min = UINT16_MAX;
    g0_dl[i].model.dwork = &g0_dl[i].dwork;
    g0_deadline_check_initialize(&g0_dl[i].model, &g0_dl[i].late, &g0_dl[i].max_miss,
                                 &g0_dl[i].fail, &g0_dl[i].n_miss);
  }
  (void)HAL_TIM_Base_Start(&htim14);
  g0_imu_initialize();
  g0_ident_seq_initialize();
  g0_seq_log.magic = G0_SEQ_MAGIC;
  g0_seq_log.max_livelli = (uint8_t)G0_SEQ_MAX_LIVELLI;
  (void)HAL_ADCEx_Calibration_Start(&hadc1);
  /* PWM a zero e driver in standby fino al primo passo di tMotor */
  g0_motor_driver_initialize();
  (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  (void)HAL_TIM_PWM_Start(&htim16, TIM_CHANNEL_1);
  (void)HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  (void)HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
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
  /* A evento: con il fail-silent driver in standby e PWM a zero */
  (void)argument;
  for (;;)
  {
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uint16_t t0 = g0_task_begin(G0_T_SAFETY, false);
    if (g0_fail_silent)
    {
      g0_motors_off();
      g0_safe_tick = xTaskGetTickCount();
    }
    g0_busy_wait_us(t0, G0_LOAD_SAFETY_US);
    g0_task_end(G0_T_SAFETY, t0);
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
  (void)argument;
  TickType_t last = xTaskGetTickCount();
  for (;;)
  {
    uint16_t t0 = g0_task_begin(G0_T_MOTOR, true);
    g0_motor_step();
    g0_busy_wait_us(t0, G0_LOAD_MOTOR_US);
    if ((!g0_fail_silent) &&
        (HAL_GPIO_ReadPin(SW1_GPIO_Port, SW1_Pin) == GPIO_PIN_RESET))
    {
      g0_busy_wait_us(t0, (uint16_t)(G0_LOAD_MOTOR_US + G0_FORCE_OVERRUN_US));
    }
    g0_task_end(G0_T_MOTOR, t0);
    g0_deadline_job(G0_T_MOTOR, g0_is_late(last, G0_PERIOD_MOTOR_MS));
    vTaskDelayUntil(&last, pdMS_TO_TICKS(G0_PERIOD_MOTOR_MS));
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
  /* A evento: comando dall'ESP32; senza comandi per 250 ms scatta il timeout.
     Per ora conta solo i timeout: il fermo motori arriva con il driver e il collegamento UART. */
  (void)argument;
  for (;;)
  {
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(G0_COMM_TIMEOUT_MS)) == 0U)
    {
      g0_comm_timeouts++;
    }
    else
    {
      uint16_t t0 = g0_task_begin(G0_T_COMMRX, false);
      g0_busy_wait_us(t0, G0_LOAD_COMMRX_US);
      g0_task_end(G0_T_COMMRX, t0);
    }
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
  /* Dopo tImuOdo nello stesso ciclo; deadline = rilascio di tImuOdo + periodo.
     Se tImuOdo si blocca, nessuno dei due rinfresca l'IWDG. */
  (void)argument;
  for (;;)
  {
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uint16_t t0 = g0_task_begin(G0_T_TELEM, true);
    if (!g0_fail_silent)
    {
      g0_busy_wait_us(t0, G0_LOAD_TELEM_US);
    }
    g0_task_end(G0_T_TELEM, t0);
    g0_deadline_job(G0_T_TELEM, g0_is_late(g0_odo_release, G0_PERIOD_TELEM_MS));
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
  (void)argument;
  TickType_t last = xTaskGetTickCount();
  for (;;)
  {
    uint16_t t0 = g0_task_begin(G0_T_IMU_ODO, true);
    g0_imu_leggi();
    g0_busy_wait_us(t0, G0_LOAD_IMU_ODO_US);
    g0_task_end(G0_T_IMU_ODO, t0);
    g0_deadline_job(G0_T_IMU_ODO, g0_is_late(last, G0_PERIOD_IMU_ODO_MS));
    g0_odo_release = last;
    (void)xTaskNotifyGive(tTelemetryHandle);
    vTaskDelayUntil(&last, pdMS_TO_TICKS(G0_PERIOD_IMU_ODO_MS));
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
  /* IWDG (200 ms) rinfrescato solo se tMotor, tImuOdo e tTelemetry hanno girato
     nell'ultimo periodo; le deadline mancate le gestisce il fail-silent, non l'IWDG */
  (void)argument;
  TickType_t last = xTaskGetTickCount();
  uint32_t cycle = 0U;
  for (;;)
  {
    uint16_t t0 = g0_task_begin(G0_T_DIAG, false);
    taskENTER_CRITICAL();
    uint32_t alive = g0_alive;
    g0_alive = 0U;
    taskEXIT_CRITICAL();
    if ((alive & G0_ALIVE_MASK) == G0_ALIVE_MASK)
    {
      (void)HAL_IWDG_Refresh(&hiwdg);
    }
    g0_busy_wait_us(t0, G0_LOAD_DIAG_US);
    cycle++;
    if (cycle >= G0_REPORT_CYCLES)
    {
      cycle = 0U;
      g0_report();
    }
    g0_task_end(G0_T_DIAG, t0);
    vTaskDelayUntil(&last, pdMS_TO_TICKS(G0_PERIOD_DIAG_MS));
  }
  /* USER CODE END DiagTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/* Driver in standby e PWM a zero; usata anche dagli hook, a interrupt disabilitati */
static void g0_motors_off(void)
{
  HAL_GPIO_WritePin(MOT_STBY_RESET_GPIO_Port, MOT_STBY_RESET_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOT_REF_GPIO_Port, MOT_REF_Pin, GPIO_PIN_RESET);
  g0_phase_a_stop();
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim16, TIM_CHANNEL_1, 0U);
  HAL_GPIO_WritePin(MOT_L_PH_GPIO_Port, MOT_L_PH_Pin, GPIO_PIN_RESET);
}

/* Assert di FreeRTOS: motori fermi, poi si blocca tutto e l'IWDG resetta la scheda */
void g0_assert_failed(void)
{
  taskDISABLE_INTERRUPTS();
  g0_motors_off();
  for (;;)
  {
  }
}

/* Registri dell'IMU su I2C2, per il driver ST (lsm6dsr_reg.c) */
static int32_t g0_imu_write(void *handle, uint8_t reg, uint8_t *buf, uint16_t len)
{
  return (HAL_I2C_Mem_Write((I2C_HandleTypeDef *)handle, LSM6DSR_I2C_ADD_H, reg,
                            I2C_MEMADD_SIZE_8BIT, buf, len, G0_I2C_TIMEOUT_MS) == HAL_OK) ? 0 : -1;
}

static int32_t g0_imu_read(void *handle, uint8_t reg, uint8_t *buf, uint16_t len)
{
  return (HAL_I2C_Mem_Read((I2C_HandleTypeDef *)handle, LSM6DSR_I2C_ADD_H, reg,
                           I2C_MEMADD_SIZE_8BIT, buf, len, G0_I2C_TIMEOUT_MS) == HAL_OK) ? 0 : -1;
}

/* Riconosce l'IMU e la configura come il driver ST (LSM6DSR_Init): 104 Hz, +-2 g, +-2000 dps.
   Prima il banco dei registri utente: un'inizializzazione interrotta può averlo lasciato cambiato.
   Si ferma al primo errore: con il bus bloccato ogni accesso costa un timeout I2C (2-3 ms),
   e gli otto accessi della configurazione supererebbero il periodo di tImuOdo */
static bool g0_imu_init(void)
{
  uint8_t id = 0U;
  int32_t err;

  g0_imu_ctx.write_reg = g0_imu_write;
  g0_imu_ctx.read_reg = g0_imu_read;
  g0_imu_ctx.handle = &hi2c2;
  err = lsm6dsr_mem_bank_set(&g0_imu_ctx, LSM6DSR_USER_BANK);
  if (err == 0)
  {
    err = lsm6dsr_device_id_get(&g0_imu_ctx, &id);
  }
  if ((err == 0) && (id != LSM6DSR_ID))
  {
    err = -1;
  }
  if (err == 0)
  {
    err = lsm6dsr_i3c_disable_set(&g0_imu_ctx, LSM6DSR_I3C_DISABLE);
  }
  if (err == 0)
  {
    err = lsm6dsr_auto_increment_set(&g0_imu_ctx, PROPERTY_ENABLE);
  }
  if (err == 0)
  {
    err = lsm6dsr_block_data_update_set(&g0_imu_ctx, PROPERTY_ENABLE);
  }
  if (err == 0)
  {
    err = lsm6dsr_fifo_mode_set(&g0_imu_ctx, LSM6DSR_BYPASS_MODE);
  }
  if (err == 0)
  {
    err = lsm6dsr_xl_full_scale_set(&g0_imu_ctx, LSM6DSR_2g);
  }
  if (err == 0)
  {
    err = lsm6dsr_gy_full_scale_set(&g0_imu_ctx, LSM6DSR_2000dps);
  }
  if (err == 0)
  {
    err = lsm6dsr_xl_data_rate_set(&g0_imu_ctx, LSM6DSR_XL_ODR_104Hz);
  }
  if (err == 0)
  {
    err = lsm6dsr_gy_data_rate_set(&g0_imu_ctx, LSM6DSR_GY_ODR_104Hz);
  }
  return (err == 0);
}

/* Bus I2C bloccato da un trasferimento interrotto (l'IMU tiene SDA basso aspettando
   altri impulsi di clock): con I2C2 spento, impulsi su SCL finché SDA si libera, al
   massimo 9, poi uno STOP. MX_I2C2_Init riporta i pin all'I2C */
static void g0_i2c_sblocca(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint8_t n = 0U;

  HAL_GPIO_WritePin(IMU_SCL_GPIO_Port, IMU_SCL_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(IMU_SDA_GPIO_Port, IMU_SDA_Pin, GPIO_PIN_SET);
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Pin = IMU_SCL_Pin;
  HAL_GPIO_Init(IMU_SCL_GPIO_Port, &gpio);
  gpio.Pin = IMU_SDA_Pin;
  HAL_GPIO_Init(IMU_SDA_GPIO_Port, &gpio);
  g0_busy_wait_us((uint16_t)__HAL_TIM_GET_COUNTER(&htim14), G0_I2C_MEZZO_US);

  while ((n < G0_I2C_IMPULSI) &&
         (HAL_GPIO_ReadPin(IMU_SDA_GPIO_Port, IMU_SDA_Pin) == GPIO_PIN_RESET))
  {
    HAL_GPIO_WritePin(IMU_SCL_GPIO_Port, IMU_SCL_Pin, GPIO_PIN_RESET);
    g0_busy_wait_us((uint16_t)__HAL_TIM_GET_COUNTER(&htim14), G0_I2C_MEZZO_US);
    HAL_GPIO_WritePin(IMU_SCL_GPIO_Port, IMU_SCL_Pin, GPIO_PIN_SET);
    g0_busy_wait_us((uint16_t)__HAL_TIM_GET_COUNTER(&htim14), G0_I2C_MEZZO_US);
    n++;
  }

  /* STOP: SDA sale mentre SCL è alto */
  HAL_GPIO_WritePin(IMU_SCL_GPIO_Port, IMU_SCL_Pin, GPIO_PIN_RESET);
  g0_busy_wait_us((uint16_t)__HAL_TIM_GET_COUNTER(&htim14), G0_I2C_MEZZO_US);
  HAL_GPIO_WritePin(IMU_SDA_GPIO_Port, IMU_SDA_Pin, GPIO_PIN_RESET);
  g0_busy_wait_us((uint16_t)__HAL_TIM_GET_COUNTER(&htim14), G0_I2C_MEZZO_US);
  HAL_GPIO_WritePin(IMU_SCL_GPIO_Port, IMU_SCL_Pin, GPIO_PIN_SET);
  g0_busy_wait_us((uint16_t)__HAL_TIM_GET_COUNTER(&htim14), G0_I2C_MEZZO_US);
  HAL_GPIO_WritePin(IMU_SDA_GPIO_Port, IMU_SDA_Pin, GPIO_PIN_SET);
  g0_busy_wait_us((uint16_t)__HAL_TIM_GET_COUNTER(&htim14), G0_I2C_MEZZO_US);
}

/* Passo del modello generato (g0_imu) con i dati grezzi, se l'IMU ne ha di nuovi.
   Dopo un errore I2C si sblocca il bus e si reinizializza la periferica (un timeout a metà
   trasferimento la lascia occupata) e l'IMU si riconfigura; anche dopo G0_IMU_MAX_SENZA cicli senza dati */
static void g0_imu_leggi(void)
{
  static uint8_t attesa;
  static uint8_t senza;
  lsm6dsr_status_reg_t st;
  bool nuovo = false;
  bool errore = false;

  if (!g0_imu_pronta)
  {
    if (attesa == 0U)
    {
      g0_imu_pronta = g0_imu_init();
      errore = !g0_imu_pronta;
      attesa = G0_IMU_RIPROVA - 1U;
    }
    else
    {
      attesa--;
    }
  }
  else if ((__HAL_I2C_GET_FLAG(&hi2c2, I2C_FLAG_BUSY) != RESET) ||
           (lsm6dsr_status_reg_get(&g0_imu_ctx, &st) != 0))
  {
    errore = true;
  }
  else if ((st.xlda != 0U) && (st.gda != 0U))
  {
    errore = (lsm6dsr_acceleration_raw_get(&g0_imu_ctx, g0_imu_U.acc_raw) != 0) ||
             (lsm6dsr_angular_rate_raw_get(&g0_imu_ctx, g0_imu_U.gyr_raw) != 0);
    nuovo = !errore;
  }
  else
  {
    /* Dati non ancora pronti */
  }

  if (errore)
  {
    g0_imu_err_i2c++;
    (void)HAL_I2C_DeInit(&hi2c2);
    g0_i2c_sblocca();
    MX_I2C2_Init();
    g0_imu_pronta = false;
  }
  if (nuovo)
  {
    g0_imu_letture++;
    senza = 0U;
  }
  else
  {
    g0_imu_senza++;
    senza++;
    if (senza >= G0_IMU_MAX_SENZA)
    {
      g0_imu_pronta = false;
      senza = 0U;
    }
  }
  g0_imu_U.nuovo = nuovo;
  g0_imu_step();
}

/* TIM17 fermo, interrupt annullati, PHASE_A basso */
static void g0_phase_a_stop(void)
{
  __HAL_TIM_DISABLE_IT(&htim17, TIM_IT_UPDATE | TIM_IT_CC1);
  TIM17->CR1 &= ~TIM_CR1_CEN;
  TIM17->SR = 0U;
  HAL_NVIC_ClearPendingIRQ(TIM17_IRQn);
  HAL_GPIO_WritePin(MOT_R_PH_GPIO_Port, MOT_R_PH_Pin, GPIO_PIN_RESET);
}

/* Passo del driver generato (g0_motor_driver): encoder in ingresso, registri in uscita */
static void g0_motor_step(void)
{
  const ExtY_g0_motor_driver_T *y = &g0_motor_driver_Y;
  static uint16_t seq_cmd;
  bool prova = g0_seq_step();

  g0_motor_driver_U.enable = !g0_fail_silent;
  if (prova)
  {
    /* Duty della sequenza; il contatore dei comandi avanza a ogni periodo */
    seq_cmd++;
    g0_motor_driver_U.duty_r = g0_ident_seq_Y.duty_r;
    g0_motor_driver_U.duty_l = g0_ident_seq_Y.duty_l;
    g0_motor_driver_U.cmd_seq = seq_cmd;
  }
  else
  {
    g0_motor_driver_U.duty_r = g0_duty_r;
    g0_motor_driver_U.duty_l = g0_duty_l;
    g0_motor_driver_U.cmd_seq = (uint16_t)g0_duty_seq;
  }
  g0_motor_driver_U.a_modulato = (G0_CANALE_A_MODULATO != 0);
  g0_motor_driver_U.enc_r = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
  g0_motor_driver_U.enc_l = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
  g0_motor_driver_step();

  /* In sezione critica: non si riaccendono i motori dopo il fermo di tSafety */
  taskENTER_CRITICAL();
  if (g0_fail_silent || (!y->stby))
  {
    g0_motors_off();
  }
  else
  {
    HAL_GPIO_WritePin(MOT_STBY_RESET_GPIO_Port, MOT_STBY_RESET_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOT_REF_GPIO_Port, MOT_REF_Pin, y->ref ? GPIO_PIN_SET : GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim16, TIM_CHANNEL_1, y->ccr_b);
    HAL_GPIO_WritePin(MOT_L_PH_GPIO_Port, MOT_L_PH_Pin, y->ph_b ? GPIO_PIN_SET : GPIO_PIN_RESET);
    if (y->mod_a)
    {
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, y->ccr_a);
      __HAL_TIM_SET_COMPARE(&htim17, TIM_CHANNEL_1, y->ccr_ph_a);
      if ((TIM17->CR1 & TIM_CR1_CEN) == 0U)
      {
        __HAL_TIM_SET_COUNTER(&htim17, 0U);
        TIM17->SR = 0U;
        __HAL_TIM_ENABLE_IT(&htim17, TIM_IT_UPDATE | TIM_IT_CC1);
        __HAL_TIM_ENABLE(&htim17);
      }
      /* Livello di PHASE_A con il CCR1 nuovo, come nell'interrupt: vale anche per il
         primo periodo e per un CCR1 sceso sotto il contatore */
      if (TIM17->CNT < TIM17->CCR1)
      {
        MOT_R_PH_GPIO_Port->BSRR = MOT_R_PH_Pin;
      }
      else
      {
        MOT_R_PH_GPIO_Port->BRR = MOT_R_PH_Pin;
      }
    }
    else
    {
      /* PWM normale o canale fermo. Da fermare: prima PWM_A a zero subito (CCR con
         preload: si forza l'aggiornamento), poi PHASE_A */
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, y->ccr_a);
      if (y->ccr_a == 0U)
      {
        TIM1->EGR = TIM_EGR_UG;
      }
      if ((TIM17->CR1 & TIM_CR1_CEN) != 0U)
      {
        g0_phase_a_stop();
      }
      HAL_GPIO_WritePin(MOT_R_PH_GPIO_Port, MOT_R_PH_Pin, y->ph_a ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
  }
  taskEXIT_CRITICAL();

  if (prova)
  {
    g0_seq_registra(y, g0_ident_seq_Y.duty_r);
  }
}

/* Passo delle prove sui motori: vero se in questo periodo comanda i motori.
   Ferma con il fail-silent (anche SW1); una nuova corsa solo con le misure vuote.
   LED accesi = pressioni contate, poi numero della prova; spenti se interrotta */
static bool g0_seq_step(void)
{
  const ExtY_g0_ident_seq_T *s = &g0_ident_seq_Y;
  bool vuota = (g0_seq_log.stato == G0_SEQ_VUOTA);

  g0_ident_seq_U.sw2 = (HAL_GPIO_ReadPin(SW2_GPIO_Port, SW2_Pin) == GPIO_PIN_RESET);
  g0_ident_seq_U.abilita = vuota;
  g0_ident_seq_U.prova_dbg = vuota ? g0_seq_avvia : 0U;
  g0_ident_seq_U.ferma = g0_fail_silent;
  g0_ident_seq_step();

  if (s->registra && vuota)
  {
    /* Dopo la corsa il driver torna ai duty del debugger: si riparte da fermo */
    g0_duty_r = 0.0F;
    g0_duty_l = 0.0F;
    g0_seq_log.prova = s->prova;
    g0_seq_log.livelli = s->livelli;
    g0_seq_log.per_livello = s->periodi;
    g0_seq_log.stato = G0_SEQ_IN_CORSA;
  }
  else if ((!s->registra) && (g0_seq_log.stato == G0_SEQ_IN_CORSA))
  {
    uint32_t attesi = (uint32_t)g0_seq_log.livelli * g0_seq_log.per_livello;
    g0_seq_log.stato = (s->fine && (g0_seq_log.n == attesi)) ? G0_SEQ_COMPLETA : G0_SEQ_INTERROTTA;
  }
  else
  {
    /* nessun cambio */
  }

  if (g0_seq_log.stato == G0_SEQ_VUOTA)
  {
    g0_seq_led(s->pressioni);
  }
  else
  {
    g0_seq_led((g0_seq_log.stato == G0_SEQ_INTERROTTA) ? 0U : g0_seq_log.prova);
  }
  return s->registra;
}

/* Accende i primi n LED (1..3); con un numero non valido li spegne tutti */
static void g0_seq_led(uint8_t n)
{
  uint8_t v = (n <= 3U) ? n : 0U;

  HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, (v >= 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, (v >= 2U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, (v >= 3U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* Salva i conteggi del periodo, il duty di ogni livello al suo inizio e, a metà di
   ogni livello, la tensione della batteria. Una sequenza più lunga del buffer
   risulta interrotta */
static void g0_seq_registra(const ExtY_g0_motor_driver_T *y, float duty_r)
{
  const ExtY_g0_ident_seq_T *s = &g0_ident_seq_Y;
  uint16_t n = g0_seq_log.n;

  if ((n < (uint16_t)G0_SEQ_CAMPIONI) && (s->livello >= 1U) &&
      (s->livello <= (uint8_t)G0_SEQ_MAX_LIVELLI) && (s->periodi > 0U))
  {
    uint8_t livello = (uint8_t)(s->livello - 1U);
    uint16_t passo = n % s->periodi;

    g0_seq_log.ticks_r[n] = g0_seq_satura(y->ticks_r);
    g0_seq_log.ticks_l[n] = g0_seq_satura(y->ticks_l);
    if (passo == 0U)
    {
      float deci = duty_r * 1000.0F;
      g0_seq_log.duty_deci[livello] = (int16_t)((deci >= 0.0F) ? (deci + 0.5F) : (deci - 0.5F));
    }
    if (passo == (uint16_t)(s->periodi / 2U))
    {
      g0_seq_log.vbatt_mv[livello] = g0_vbatt_mv();
    }
    if (y->mod_a)
    {
      float applicato = ((2.0F * (float)y->ccr_ph_a) / G0_PH_PERIODO) - 1.0F;
      if (fabsf(applicato - duty_r) > G0_SEQ_TOLL_DUTY)
      {
        g0_seq_log.limitati++;
      }
    }
    g0_seq_log.n = (uint16_t)(n + 1U);
  }
  else
  {
    g0_seq_log.stato = G0_SEQ_INTERROTTA;
  }
}

/* Conteggi del periodo in un byte (circa 14 a duty 0,9); i valori tagliati si contano */
static int8_t g0_seq_satura(int16_t ticks)
{
  int16_t v = ticks;

  if (v > (int16_t)INT8_MAX)
  {
    v = (int16_t)INT8_MAX;
    g0_seq_log.saturati++;
  }
  else if (v < (int16_t)INT8_MIN)
  {
    v = (int16_t)INT8_MIN;
    g0_seq_log.saturati++;
  }
  else
  {
    /* nel campo */
  }
  return (int8_t)v;
}

/* Tensione della batteria in mV (ADC1 canale 1, PA1); 0 se la conversione non riesce */
static uint16_t g0_vbatt_mv(void)
{
  uint32_t mv = 0U;

  if (HAL_ADC_Start(&hadc1) == HAL_OK)
  {
    if (HAL_ADC_PollForConversion(&hadc1, G0_ADC_TIMEOUT_MS) == HAL_OK)
    {
      mv = (HAL_ADC_GetValue(&hadc1) * G0_VBAT_NUM) / G0_VBAT_DEN;
    }
    (void)HAL_ADC_Stop(&hadc1);
  }
  return (uint16_t)mv;
}

static uint16_t g0_task_begin(g0_task_id_t id, bool periodic)
{
  uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim14);
  g0_task_time_t *t = &g0_time[id];

  if (periodic && (t->runs > 0U))
  {
    uint16_t per = (uint16_t)(now - t->last_start);
    if (per < t->per_min)
    {
      t->per_min = per;
    }
    if (per > t->per_max)
    {
      t->per_max = per;
    }
  }
  t->last_start = now;
  return now;
}

static void g0_task_end(g0_task_id_t id, uint16_t t0)
{
  uint16_t exec = (uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim14) - t0);
  g0_task_time_t *t = &g0_time[id];

  if (exec > t->exec_max)
  {
    t->exec_max = exec;
  }
  t->runs++;
  taskENTER_CRITICAL();
  g0_alive |= G0_ALIVE_BIT(id);
  taskEXIT_CRITICAL();
}

static void g0_busy_wait_us(uint16_t t0, uint16_t us)
{
  while ((uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim14) - t0) < us)
  {
  }
}

/* Deadline implicita = periodo, contata in tick da 1 ms dal rilascio */
static bool g0_is_late(TickType_t release, uint32_t period_ms)
{
  return ((TickType_t)(xTaskGetTickCount() - release) >= pdMS_TO_TICKS(period_ms));
}

/* Passa l'esito del job al controllo generato; al primo fail avvisa tSafety */
static void g0_deadline_job(g0_task_id_t id, bool late)
{
  g0_deadline_t *d = &g0_dl[id];

  if (late)
  {
    g0_time[id].misses++;
  }
  g0_deadline_check_step(&d->model, late, (uint8_t)ROVER_MAX_DEADLINE_MISS, &d->fail, &d->n_miss);

  taskENTER_CRITICAL();
  bool first = (d->fail && (!g0_fail_silent));
  if (first)
  {
    g0_fail_silent = true;
    g0_fail_tick = xTaskGetTickCount();
  }
  taskEXIT_CRITICAL();
  if (first)
  {
    (void)xTaskNotifyGive(tSafetyHandle);
  }
}

/* Per task: periodo min-max, tempo inizio-fine max [us], stack mai usato [byte], esecuzioni, deadline mancate */
static void g0_report(void)
{
  static const osThreadId_t *const handles[G0_T_COUNT] = {
    &tSafetyHandle, &tMotorHandle, &tCommRxHandle,
    &tTelemetryHandle, &tImuOdoHandle, &tDiagHandle
  };
  g0_task_time_t snap[G0_T_COUNT];
  char line[G0_REPORT_LEN];
  int len;

  taskENTER_CRITICAL();
  for (uint32_t i = 0U; i < (uint32_t)G0_T_COUNT; i++)
  {
    snap[i] = g0_time[i];
    g0_time[i].per_min = UINT16_MAX;
    g0_time[i].per_max = 0U;
    g0_time[i].exec_max = 0U;
  }
  taskEXIT_CRITICAL();

  len = snprintf(line, sizeof(line), "t=%lu ms timeout_rx=%lu reset_iwdg=%lu fail_silent=%u (%lu-%lu ms)\r\n",
                 (unsigned long)xTaskGetTickCount(), (unsigned long)g0_comm_timeouts,
                 (unsigned long)g0_iwdg_reset, (g0_fail_silent ? 1U : 0U),
                 (unsigned long)g0_fail_tick, (unsigned long)g0_safe_tick);
  if ((len > 0) && ((uint32_t)len < sizeof(line)))
  {
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)line, (uint16_t)len, G0_UART_TIMEOUT_MS);
  }

  /* IMU: letture con dati nuovi, cicli senza, errori I2C, guasto, accelerazione [mm/s^2] e
     velocità angolare [mrad/s] */
  taskENTER_CRITICAL();
  ExtY_g0_imu_T imu = g0_imu_Y;
  uint32_t imu_n = g0_imu_letture;
  uint32_t imu_s = g0_imu_senza;
  uint32_t imu_e = g0_imu_err_i2c;
  taskEXIT_CRITICAL();
  len = snprintf(line, sizeof(line), "IMU nuove=%lu senza=%lu i2c=%lu G=%u a=%ld,%ld,%ld w=%ld,%ld,%ld\r\n",
                 (unsigned long)imu_n, (unsigned long)imu_s, (unsigned long)imu_e, (imu.guasto ? 1U : 0U),
                 (long)(imu.acc[0] * 1000.0F), (long)(imu.acc[1] * 1000.0F), (long)(imu.acc[2] * 1000.0F),
                 (long)(imu.gyr[0] * 1000.0F), (long)(imu.gyr[1] * 1000.0F), (long)(imu.gyr[2] * 1000.0F));
  if ((len > 0) && ((uint32_t)len < sizeof(line)))
  {
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)line, (uint16_t)len, G0_UART_TIMEOUT_MS);
  }

  for (uint32_t i = 0U; i < (uint32_t)G0_T_COUNT; i++)
  {
    osThreadId_t h = *handles[i];
    len = snprintf(line, sizeof(line), "%-10s T=%u-%u E=%u S=%lu N=%lu M=%lu\r\n",
                   osThreadGetName(h),
                   (unsigned int)((snap[i].per_max > 0U) ? snap[i].per_min : 0U),
                   (unsigned int)snap[i].per_max,
                   (unsigned int)snap[i].exec_max,
                   (unsigned long)osThreadGetStackSpace(h),
                   (unsigned long)snap[i].runs,
                   (unsigned long)snap[i].misses);
    if ((len > 0) && ((uint32_t)len < sizeof(line)))
    {
      (void)HAL_UART_Transmit(&huart2, (uint8_t *)line, (uint16_t)len, G0_UART_TIMEOUT_MS);
    }
  }
}
/* USER CODE END Application */

