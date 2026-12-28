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
/* Prove sui motori con SW2 (g0_ident_seq): 0 = escluse dal firmware. Solo per le prove di
   identificazione si compila con 1, qui o con -D G0_PROVE_MOTORI=1 */
#ifndef G0_PROVE_MOTORI
#define G0_PROVE_MOTORI       (0)
#endif

/* 1 = SW2 sceglie le prove del controllo (1 marcia, 2 manovre) al posto di quelle a duty, solo con
   l'ESP32 collegato che comanda v = 0; vale con G0_PROVE_MOTORI a 1 */
#ifndef G0_PID_DA_SW2
#define G0_PID_DA_SW2         (0)
#endif

#if (G0_PID_DA_SW2 != 0) && (G0_PROVE_MOTORI == 0)
#error "G0_PID_DA_SW2 richiede G0_PROVE_MOTORI"
#endif

/* Controllo delle ruote: 0 = g0_ruote, con il PID scritto a mano; 1 = g0_motor_ctrl,
   generato da Simulink, per il confronto */
#ifndef G0_PID_GENERATO
#define G0_PID_GENERATO       (0)
#endif

#include <math.h>
#include <stdbool.h>
#include "rover_params.h"
#include "iwdg.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "g0_deadline_check/g0_deadline_check.h"
#include "g0_motor_driver/g0_motor_driver.h"
#include "g0_imu/g0_imu.h"
#if (G0_PROVE_MOTORI != 0)
#include "g0_ident_seq/g0_ident_seq.h"
#endif
#include "g0_comandi/g0_comandi.h"
#if (G0_PID_GENERATO != 0)
#include "g0_motor_ctrl/g0_motor_ctrl.h"
#endif
#include "g0_ruote.h"
#include "g0_fdir/g0_fdir.h"
#include "rover_braking_ramps/rover_braking_ramps.h"
#include "rover_unicycle/rover_unicycle.h"
#include "rover_odometry/rover_odometry.h"
#include "g0_uart_link.h"
#include "g0_vbatt.h"
#include "g0_testo.h"
#include "g0_tempi.h"
#include "i2c.h"
#include "lsm6dsr_reg.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#if (G0_PID_DA_SW2 != 0) && (G0_MISURA_TEMPI != 0)
#error "G0_PID_DA_SW2 non si usa con G0_MISURA_TEMPI"
#endif
/* Prove con misure estese: per ogni periodo anche duty applicato alla destra, batteria ed EN/FAULT.
   Non con la misura dei tempi: la batteria passa da tTelemetry a tMotor e i tempi dei due task
   cambierebbero */
#if (G0_PROVE_MOTORI != 0)
#if (G0_MISURA_TEMPI == 0)
#define G0_SEQ_ESTESO         (1)
#else
#define G0_SEQ_ESTESO         (0)
#endif
#else
#define G0_SEQ_ESTESO         (0)
#endif
#if (G0_PROVE_MOTORI != 0)
/* Prove di g0_ident_seq (build_g0_ident_seq.m): al massimo 30 livelli e 1950 campioni */
#define G0_SEQ_MAX_LIVELLI    (30U)
#define G0_SEQ_CAMPIONI       (1950U)
#define G0_SEQ_EN_PER_BYTE    (4U)
#define G0_SEQ_EN_BYTE        ((G0_SEQ_CAMPIONI + G0_SEQ_EN_PER_BYTE - 1U) / G0_SEQ_EN_PER_BYTE)
#endif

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

#if (G0_PROVE_MOTORI != 0)
/* Misure delle prove sui motori (G0-7), lette via SWD dopo la corsa.
   Per ogni campione (10 ms) i conteggi del periodo di ogni ruota (avanti positivo);
   il livello è campione / per_livello: duty nelle prove 1..3 (duty_deci in decimi di %),
   velocità in mm/s nelle prove del controllo, con il duty di ogni periodo in centesimi.
   limitati: periodi in cui il driver ha ridotto il duty del canale A (limite sul gradino).
   appl_r: duty applicato alla destra con il canale A modulato, in centesimi; vbatt_30: batteria in passi da 30 mV;
   en: due bit per campione (G0_EN_*); en_cadute e en_primo: periodi con una caduta di EN/FAULT
   e campione della prima; en_prova: 1 se la caduta di prova a inizio corsa è stata vista */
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
  int8_t duty_r[G0_SEQ_CAMPIONI];
  int8_t duty_l[G0_SEQ_CAMPIONI];
#if (G0_SEQ_ESTESO != 0)
  int8_t appl_r[G0_SEQ_CAMPIONI];
  uint8_t vbatt_30[G0_SEQ_CAMPIONI];
  uint8_t en[G0_SEQ_EN_BYTE];
  uint16_t en_cadute;
  uint16_t en_primo;
  uint8_t en_prova;
#endif
} g0_seq_log_t;
#endif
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
/* Distanza massima del duty del canale A da quello della velocità */
#define G0_SALTO_A            (0.4F)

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

#if (G0_PROVE_MOTORI != 0)
/* Prove sui motori: stato delle misure; in memoria i primi byte di g0_seq_log sono "G0GA"
   con le misure estese, "G0G9" senza */
#if (G0_SEQ_ESTESO != 0)
#define G0_SEQ_MAGIC          (0x41473047U)
#define G0_SEQ_VBATT_PASSO    (30U)
/* EN/FAULT: bassa alla lettura, caduta nel periodo; nessuna caduta registrata */
#define G0_EN_BASSA           (0x01U)
#define G0_EN_CADUTA          (0x02U)
#define G0_EN_NESSUNA         (UINT16_MAX)
/* Caduta di prova: al campione 20, a duty zero, PA15 basso per 20 us; dal campione 25 le
   cadute contano */
#define G0_EN_PROVA_N         (20U)
#define G0_EN_PROVA_FINE      (25U)
#define G0_EN_PROVA_US        (20U)
/* Prove di partenza (dalla 6): limite del canale A portato a 0,5 */
#define G0_SEQ_PROVA_PARTENZE (6U)
#define G0_SALTO_PARTENZE     (0.5F)
#else
#define G0_SEQ_MAGIC          (0x39473047U)
#endif
/* Prove con riferimenti di velocità al posto dei duty: marcia e manovre (build_g0_ident_seq.m) */
#define G0_SEQ_PROVA_CTRL     (4U)
#define G0_SEQ_PROVA_MANOVRE  (5U)
#define G0_SEQ_VUOTA          (0U)
#define G0_SEQ_IN_CORSA       (1U)
#define G0_SEQ_COMPLETA       (2U)
#define G0_SEQ_INTERROTTA     (3U)
#if (G0_MISURA_TEMPI != 0)
/* Pausa tra due corse ripetute, in periodi di tMotor (3 s) */
#define G0_SEQ_PAUSA          (300U)
#endif
#endif
/* Collegamento con l'ESP32 su USART1 (460800 baud: una cornice da 14 byte in 0,3 ms).
   Ricezione in DMA circolare: 128 byte sono 2,8 ms di traffico continuo */
#define G0_RX_LEN             (128U)
/* Al massimo due cornici per ciclo di telemetria (20 ms) */
#define G0_TX_CORNICI         (2U)
/* Su 5 cicli (100 ms): 0x41 nei cicli 0 e 3 (in media ogni 50 ms), 0x50 nel ciclo 1 */
#define G0_TX_CICLI           (5U)
#define G0_TX_CICLO_IMU_1     (0U)
#define G0_TX_CICLO_IMU_2     (3U)
#define G0_TX_CICLO_ODO       (1U)
/* Limiti dei segnali in rover.dbc */
#define G0_LIM_V_MMS          (1000)
#define G0_LIM_ACC_MG         (16000)
#define G0_LIM_YAW_MRADS      (10000)
#define G0_LIM_THETA_MRAD     (3142)
#define G0_MMS_PER_TICK_S     (ROVER_ENCODER_M_PER_TICK * 1000.0F)
#define G0_MG_PER_MS2         (1000.0F / 9.80665F)

/* Stati di g0_comandi (build_g0_comandi.m) */
#define G0_CMD_ATTIVO         (1U)
#define G0_CMD_SCADUTO        (2U)
#define G0_CMD_ESTOP          (3U)
/* Sotto questa velocità una ruota è ferma [conteggi/s] (vel_moto in g0_pid_params.m) */
#define G0_VEL_FERMA          (50.0F)

/* 1 = guasti simulati dal debugger con g0_guasto_sim (bit G0_SIM_*), per le prove */
#ifndef G0_GUASTI_SIMULATI
#define G0_GUASTI_SIMULATI    (0)
#endif
#if (G0_GUASTI_SIMULATI != 0)
#define G0_SIM_LINEA          (0x01U) /* EN/FAULT bassa */
#define G0_SIM_ENC_R          (0x02U) /* encoder destro fermo */
#define G0_SIM_ENC_L          (0x04U) /* encoder sinistro fermo */
#define G0_SIM_TENSIONE       (0x08U) /* tensione dei motori a zero */
#define G0_SIM_IMU            (0x10U) /* IMU guasta */
/* Guasti che interrompono le prove sui motori: gli encoder solo se il guasto è vero */
#define G0_SEQ_GUASTI         (0U)
#else
#define G0_SEQ_GUASTI         (ROVER_G0_FAULT_ENC_LEFT | ROVER_G0_FAULT_ENC_RIGHT)
#endif

/* 1 = all'avvio, a motori spenti, misura i tempi di un passo del controllo delle ruote */
#ifndef G0_MISURA_CTRL
#define G0_MISURA_CTRL        (0)
#endif
#define G0_MISURA_PASSI       (400U)

#define G0_ADC_TIMEOUT_MS     (1U)
#if (G0_PROVE_MOTORI != 0)
/* Canale A modulato: duty applicato = 2 * CCR1 / periodo di TIM17 - 1 (driver) */
#define G0_PH_PERIODO         (6400.0F)
#define G0_SEQ_TOLL_DUTY      (0.005F)
#endif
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
/* Duty con segno delle ruote [-1, 1], positivo = avanti, scritto dal debugger quando non ci
   sono comandi dell'ESP32 né prove in corso; il debugger incrementa g0_duty_seq a ogni scrittura: fermo per ROVER_TIMEOUT_G0_CMD_MS (250 ms), duty a zero */
static volatile float g0_duty_r;
static volatile float g0_duty_l;
static volatile uint32_t g0_duty_seq;
/* IMU: accesso ai registri per il driver ST; letture con dati nuovi, cicli senza, errori I2C */
static stmdev_ctx_t g0_imu_ctx;
static uint32_t g0_imu_letture;
static uint32_t g0_imu_senza;
static uint32_t g0_imu_err_i2c;
#if (G0_PROVE_MOTORI != 0)
/* Prove sui motori: le pressioni di SW2 (o il debugger con g0_seq_avvia = 1..9) scelgono
   la prova; una sola corsa per accensione, le misure restano in g0_seq_log fino allo
   scarico via SWD */
static volatile uint8_t g0_seq_avvia;
#if (G0_MISURA_TEMPI != 0)
/* Corse da ripetere senza reset, scritte dal debugger; marcia e manovre si alternano */
static volatile uint8_t g0_seq_ripeti;
#endif
static volatile g0_seq_log_t g0_seq_log;
#if (G0_SEQ_ESTESO != 0)
static uint8_t g0_en_stato;
#endif
#endif
/* Collegamento con l'ESP32: tCommRx riceve e passa a tMotor l'ultimo comando e lo stop */
static uint8_t g0_rx_buf[G0_RX_LEN];
static uint16_t g0_rx_letti;
static volatile bool g0_rx_errore;
static volatile uint32_t g0_rx_errori;
static g0_link_rx_t g0_rx;
static g0_link_cmd_t g0_cmd;
static volatile bool g0_cmd_nuovo;
static volatile bool g0_estop_nuovo;
static uint32_t g0_tx_inviate;
static uint32_t g0_tx_saltate;
/* Conteggi delle ruote dall'avvio (avanti positivo), per l'odometria */
static int32_t g0_ticks_r;
static int32_t g0_ticks_l;
/* Batteria in mV: l'ADC lo legge solo tTelemetry, in media ogni 50 ms (nelle prove con le misure
   estese solo tMotor, ogni 10 ms) */
static volatile uint16_t g0_vbatt;
/* Duty e segnalazioni dell'ultimo passo del controllo delle ruote */
static g0_ruote_out_t g0_ruote_Y;
#if (G0_PID_GENERATO == 0)
static g0_ruote_t g0_ruote;
#endif
/* Durata massima della catena rampe, uniciclo e controllo delle ruote [us] */
static volatile uint16_t g0_ctrl_us;
#if (G0_GUASTI_SIMULATI != 0)
static volatile uint8_t g0_guasto_sim;
#endif
#if (G0_MISURA_TEMPI != 0)
/* Tempi per l'analisi di schedulabilità, letti via SWD (g0_tempi.h) */
#define G0_TEMPI_CATENA       (6U)  /* voce di tTelemetry dal rilascio di tImuOdo */
#define G0_TEMPI_PROVE        (8U)  /* registrazioni di prova per il costo */
#define G0_TEMPI_RX_MAX_MS    (60U) /* oltre, TIM14 può aver fatto il giro */
volatile g0_tempi_t g0_tempi;
/* Rilascio dei task a evento: istante del primo avviso non ancora servito (TIM14) */
typedef struct {
  uint16_t avviso;
  uint16_t rilascio;
  bool attesa;
  bool valido;
} g0_tempi_evento_t;
static volatile g0_tempi_evento_t g0_tempi_ev[G0_T_COUNT];
#endif
#if (G0_MISURA_CTRL != 0)
static volatile uint16_t g0_misura_max;
static volatile uint32_t g0_misura_tot;
#endif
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
#if (G0_MISURA_TEMPI != 0)
static void g0_tempi_avviso(g0_task_id_t id);
static void g0_tempi_distanza_rx(void);
static void g0_tempi_inizio(g0_task_id_t id);
static uint32_t g0_tempi_risposta(TickType_t rilascio);
static void g0_tempi_fine_tick(uint32_t voce, uint16_t t0, TickType_t rilascio);
static void g0_tempi_fine_evento(g0_task_id_t id, uint16_t t0);
static void g0_tempi_servizio(void);
static void g0_tempi_motor(TickType_t rilascio);
#if (G0_PROVE_MOTORI != 0)
static void g0_seq_ripetizione(void);
#endif
#endif
static bool g0_is_late(TickType_t release, uint32_t period_ms);
static void g0_deadline_job(g0_task_id_t id, bool late);
static void g0_report(void);
static void g0_motors_off(void);
static void g0_phase_a_stop(void);
static void g0_motor_step(void);
static void g0_fdir_passo(float v, float omega);
static void g0_ctrl_step(bool attivo, float v, float omega, uint8_t freno);
#if (G0_GUASTI_SIMULATI != 0)
static void g0_encoder_sim(void);
#endif
#if (G0_MISURA_CTRL != 0)
static void g0_misura_ctrl(void);
#endif
#if (G0_PROVE_MOTORI != 0)
static bool g0_seq_controllo(uint8_t prova);
static bool g0_seq_step(void);
static void g0_seq_registra(const ExtY_g0_motor_driver_T *y, float duty_r);
static int8_t g0_seq_satura(int16_t ticks);
#if (G0_SEQ_ESTESO != 0)
static void g0_en_leggi(void);
static bool g0_en_ferma(void);
static void g0_seq_registra_esteso(uint16_t n, float applicato);
static void g0_seq_registra_stop(const ExtY_g0_motor_driver_T *y);
#endif
static void g0_seq_led(uint8_t n);
#endif
static int32_t g0_imu_write(void *handle, uint8_t reg, uint8_t *buf, uint16_t len);
static int32_t g0_imu_read(void *handle, uint8_t reg, uint8_t *buf, uint16_t len);
static bool g0_imu_init(void);
static void g0_i2c_sblocca(void);
static void g0_imu_leggi(void);
static void g0_rx_avvia(void);
static void g0_rx_leggi(void);
static void g0_comandi_passo(void);
static void g0_odo_passo(void);
static void g0_telemetria(void);
static uint16_t g0_vbatt_mv(void);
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
  g0_iwdg_reset = ((RCC->CSR & RCC_CSR_IWDGRSTF) != 0U) ? 1U : 0U;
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
#if (G0_MISURA_TEMPI != 0)
  g0_tempi_azzera(&g0_tempi, HAL_GetTick());
#endif
  g0_imu_initialize();
#if (G0_PROVE_MOTORI != 0)
  g0_ident_seq_initialize();
  g0_seq_log.magic = G0_SEQ_MAGIC;
  g0_seq_log.max_livelli = (uint8_t)G0_SEQ_MAX_LIVELLI;
#if (G0_SEQ_ESTESO != 0)
  g0_seq_log.en_primo = G0_EN_NESSUNA;
  /* Fronte in discesa di PA15 memorizzato in FPR1: serve la linea abilitata in IMR1, mentre
     EXTI4_15_IRQn resta spento nell'NVIC (non ha un gestore) */
  EXTI->EXTICR[3] &= ~EXTI_EXTICR4_EXTI15;
  EXTI->FTSR1 |= EXTI_FTSR1_FT15;
  EXTI->FPR1 = EXTI_FPR1_FPIF15;
  EXTI->IMR1 |= EXTI_IMR1_IM15;
#endif
#endif
  g0_comandi_initialize();
  rover_braking_ramps_initialize();
  rover_unicycle_initialize();
#if (G0_PID_GENERATO != 0)
  g0_motor_ctrl_initialize();
#else
  g0_ruote_init(&g0_ruote);
#endif
  g0_fdir_initialize();
#if (G0_MISURA_CTRL != 0)
  g0_misura_ctrl();
#endif
  rover_odometry_initialize();
  g0_link_rx_init(&g0_rx);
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
  /* A evento: con il fail-silent o lo stop di emergenza, driver in standby e PWM a zero */
  (void)argument;
  for (;;)
  {
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uint16_t t0 = g0_task_begin(G0_T_SAFETY, false);
#if (G0_MISURA_TEMPI != 0)
    g0_tempi_inizio(G0_T_SAFETY);
#endif
    if (g0_fail_silent)
    {
      g0_motors_off();
      g0_safe_tick = xTaskGetTickCount();
    }
    else if (g0_estop_nuovo)
    {
      g0_motors_off();
    }
    else
    {
      /* stop già preso in carico da tMotor */
    }
    g0_busy_wait_us(t0, G0_LOAD_SAFETY_US);
    g0_task_end(G0_T_SAFETY, t0);
#if (G0_MISURA_TEMPI != 0)
    g0_tempi_fine_evento(G0_T_SAFETY, t0);
#endif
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
#if (G0_MISURA_TEMPI != 0)
    g0_tempi_motor(last);
#endif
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
#if (G0_MISURA_TEMPI != 0)
    g0_tempi_fine_tick((uint32_t)G0_T_MOTOR, t0, last);
#endif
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
  /* A evento: byte dall'ESP32. Il fermo alla scadenza dei comandi lo decide g0_comandi in tMotor */
  (void)argument;
  g0_rx_avvia();
  for (;;)
  {
    uint32_t avvisi = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(G0_COMM_TIMEOUT_MS));
    uint16_t t0 = g0_task_begin(G0_T_COMMRX, false);
#if (G0_MISURA_TEMPI != 0)
    if (avvisi != 0U)
    {
      g0_tempi_inizio(G0_T_COMMRX);
    }
#endif
    if (avvisi == 0U)
    {
      g0_comm_timeouts++;
    }
    g0_rx_leggi();
    g0_busy_wait_us(t0, G0_LOAD_COMMRX_US);
    g0_task_end(G0_T_COMMRX, t0);
#if (G0_MISURA_TEMPI != 0)
    if (avvisi != 0U)
    {
      g0_tempi_fine_evento(G0_T_COMMRX, t0);
    }
#endif
    if (g0_rx_errore || (huart1.RxState == HAL_UART_STATE_READY))
    {
      /* Un errore di linea ferma la ricezione: si riparte, al massimo una volta per tick */
      vTaskDelay(1U);
      g0_rx_avvia();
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
#if (G0_MISURA_TEMPI != 0)
    g0_tempi_inizio(G0_T_TELEM);
#endif
    if (!g0_fail_silent)
    {
      g0_telemetria();
      g0_busy_wait_us(t0, G0_LOAD_TELEM_US);
    }
    g0_task_end(G0_T_TELEM, t0);
    g0_deadline_job(G0_T_TELEM, g0_is_late(g0_odo_release, G0_PERIOD_TELEM_MS));
#if (G0_MISURA_TEMPI != 0)
    g0_tempi_fine_evento(G0_T_TELEM, t0);
    g0_tempi_fine_tick(G0_TEMPI_CATENA, t0, g0_odo_release);
#endif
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
    g0_odo_passo();
    g0_busy_wait_us(t0, G0_LOAD_IMU_ODO_US);
    g0_task_end(G0_T_IMU_ODO, t0);
    g0_deadline_job(G0_T_IMU_ODO, g0_is_late(last, G0_PERIOD_IMU_ODO_MS));
    g0_odo_release = last;
#if (G0_MISURA_TEMPI != 0)
    g0_tempi_fine_tick((uint32_t)G0_T_IMU_ODO, t0, last);
    g0_tempi_avviso(G0_T_TELEM);
#endif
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
#if (G0_MISURA_TEMPI != 0)
    g0_tempi_fine_tick((uint32_t)G0_T_DIAG, t0, last);
    g0_tempi_servizio();
#endif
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
  (void)handle;
  return (HAL_I2C_Mem_Write(&hi2c2, LSM6DSR_I2C_ADD_H, reg,
                            I2C_MEMADD_SIZE_8BIT, buf, len, G0_I2C_TIMEOUT_MS) == HAL_OK) ? 0 : -1;
}

static int32_t g0_imu_read(void *handle, uint8_t reg, uint8_t *buf, uint16_t len)
{
  (void)handle;
  return (HAL_I2C_Mem_Read(&hi2c2, LSM6DSR_I2C_ADD_H, reg,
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
  static bool g0_imu_pronta;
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
  bool scaduto;
  bool attivo;
  float v;
  float omega;
  uint8_t freno;
#if (G0_PROVE_MOTORI != 0)
  const ExtY_g0_ident_seq_T *s = &g0_ident_seq_Y;
  bool prova;
#endif

  g0_comandi_passo();
  scaduto = (g0_comandi_Y.stato == G0_CMD_SCADUTO);

  /* Velocità e rotazione dall'ESP32 o dalla prova, limitate da g0_fdir; altrimenti il
     controllo è azzerato */
  attivo = (g0_comandi_Y.stato == G0_CMD_ATTIVO);
  v = (float)g0_comandi_Y.v_rif * 0.001F;
  omega = (float)g0_comandi_Y.omega_rif * 0.001F;
  freno = g0_comandi_Y.freno_rif;
#if (G0_PROVE_MOTORI != 0)
#if (G0_SEQ_ESTESO != 0)
  g0_vbatt = g0_vbatt_mv();
  g0_en_leggi();
#endif
  prova = g0_seq_step();
  if (prova)
  {
    attivo = g0_seq_controllo(s->prova);
    if (attivo)
    {
      v = s->v_rif;
      omega = s->omega_rif;
      freno = s->freno_rif;
    }
  }
#endif
  g0_fdir_passo(v, omega);
  g0_ctrl_step(attivo && (!g0_fail_silent) && (!g0_fdir_Y.ferma), g0_fdir_Y.v_rif,
               g0_fdir_Y.omega_rif, freno);

  g0_motor_driver_U.enable = (!g0_fail_silent) && (!g0_fdir_Y.ferma) &&
                             (g0_comandi_Y.stato != G0_CMD_ESTOP);
  if (attivo)
  {
    /* Il contatore dei comandi avanza a ogni periodo: la scadenza è già in g0_comandi */
    seq_cmd++;
    g0_motor_driver_U.duty_r = g0_ruote_Y.duty_r;
    g0_motor_driver_U.duty_l = g0_ruote_Y.duty_l;
    g0_motor_driver_U.cmd_seq = seq_cmd;
  }
#if (G0_PROVE_MOTORI != 0)
  else if (prova)
  {
    seq_cmd++;
    g0_motor_driver_U.duty_r = s->duty_r;
    g0_motor_driver_U.duty_l = s->duty_l;
    g0_motor_driver_U.cmd_seq = seq_cmd;
  }
#endif
  else
  {
    g0_motor_driver_U.duty_r = scaduto ? 0.0F : g0_duty_r;
    g0_motor_driver_U.duty_l = scaduto ? 0.0F : g0_duty_l;
    g0_motor_driver_U.cmd_seq = (uint16_t)g0_duty_seq;
  }
  g0_motor_driver_U.a_modulato = (G0_CANALE_A_MODULATO != 0);
  g0_motor_driver_U.salto_a = G0_SALTO_A;
#if (G0_SEQ_ESTESO != 0)
  if (prova && (s->prova >= G0_SEQ_PROVA_PARTENZE))
  {
    g0_motor_driver_U.salto_a = G0_SALTO_PARTENZE;
  }
#endif
  g0_motor_driver_U.enc_r = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
  g0_motor_driver_U.enc_l = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
#if (G0_GUASTI_SIMULATI != 0)
  g0_encoder_sim();
#endif
  g0_motor_driver_step();

  /* In sezione critica: non si riaccendono i motori dopo il fermo di tSafety */
  taskENTER_CRITICAL();
#if (G0_MISURA_TEMPI != 0)
  uint32_t sez = SysTick->VAL;
#endif
  g0_ticks_r += g0_fdir_Y.conteggi_r;
  g0_ticks_l += g0_fdir_Y.conteggi_l;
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
#if (G0_MISURA_TEMPI != 0)
  sez = g0_tempi_cicli(sez, SysTick->VAL);
#endif
  taskEXIT_CRITICAL();
#if (G0_MISURA_TEMPI != 0)
  g0_tempi_sezione(&g0_tempi, sez);
#endif

#if (G0_PROVE_MOTORI != 0)
  if (prova)
  {
    g0_seq_registra(y, g0_motor_driver_U.duty_r);
  }
#if (G0_SEQ_ESTESO != 0)
  else
  {
    g0_seq_registra_stop(y);
  }
#endif
#endif
}

#if (G0_GUASTI_SIMULATI != 0)
/* Encoder fermi a comando; al rilascio i conteggi ripartono dal valore tenuto, senza salti */
static void g0_encoder_sim(void)
{
  static uint16_t dato_r;
  static uint16_t dato_l;
  static uint16_t scarto_r;
  static uint16_t scarto_l;

  if ((g0_guasto_sim & G0_SIM_ENC_R) != 0U)
  {
    scarto_r = (uint16_t)(g0_motor_driver_U.enc_r - dato_r);
  }
  if ((g0_guasto_sim & G0_SIM_ENC_L) != 0U)
  {
    scarto_l = (uint16_t)(g0_motor_driver_U.enc_l - dato_l);
  }
  dato_r = (uint16_t)(g0_motor_driver_U.enc_r - scarto_r);
  dato_l = (uint16_t)(g0_motor_driver_U.enc_l - scarto_l);
  g0_motor_driver_U.enc_r = dato_r;
  g0_motor_driver_U.enc_l = dato_l;
}
#endif

/* Guasti del G0 (g0_fdir) con le misure del passo precedente; v [m/s] e omega [rad/s] sono i
   riferimenti da limitare con un encoder guasto */
static void g0_fdir_passo(float v, float omega)
{
  g0_fdir_U.stby = g0_motor_driver_Y.stby;
  g0_fdir_U.linea_alta = (HAL_GPIO_ReadPin(MOT_EN_FAULT_GPIO_Port, MOT_EN_FAULT_Pin) == GPIO_PIN_SET);
  g0_fdir_U.vbatt_mv = g0_vbatt;
  g0_fdir_U.imu_guasta = g0_imu_Y.guasto;
#if (G0_GUASTI_SIMULATI != 0)
  if ((g0_guasto_sim & G0_SIM_LINEA) != 0U)
  {
    g0_fdir_U.linea_alta = false;
  }
  if ((g0_guasto_sim & G0_SIM_TENSIONE) != 0U)
  {
    g0_fdir_U.vbatt_mv = 0U;
  }
  if ((g0_guasto_sim & G0_SIM_IMU) != 0U)
  {
    g0_fdir_U.imu_guasta = true;
  }
#endif
  g0_fdir_U.gyro_z = g0_imu_Y.gyr[2];
  g0_fdir_U.vel_r = g0_motor_driver_Y.vel_r;
  g0_fdir_U.vel_l = g0_motor_driver_Y.vel_l;
  g0_fdir_U.ticks_r = g0_motor_driver_Y.ticks_r;
  g0_fdir_U.ticks_l = g0_motor_driver_Y.ticks_l;
  g0_fdir_U.w_rif_r = rover_unicycle_Y.omega_R_ref;
  g0_fdir_U.w_rif_l = rover_unicycle_Y.omega_L_ref;
  g0_fdir_U.bloccata_r = g0_ruote_Y.bloccata_r;
  g0_fdir_U.bloccata_l = g0_ruote_Y.bloccata_l;
  g0_fdir_U.v_cmd = v;
  g0_fdir_U.omega_cmd = omega;
  g0_fdir_step();
}

/* Catena di velocità: rampe, uniciclo e controllo delle due ruote, con le velocità di
   g0_fdir (misurate al passo precedente, stimate se l'encoder è guasto). Non attiva: rampe e controllo azzerati */
static void g0_ctrl_step(bool attivo, float v, float omega, uint8_t freno)
{
  uint16_t t0 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim14);
  uint16_t durata;
  g0_ruote_in_t in;

  rover_braking_ramps_U.reset_ramp = !attivo;
  rover_braking_ramps_U.v_target_ms = v;
  rover_braking_ramps_U.omega_target_rads = omega;
  rover_braking_ramps_U.brake_mode = freno;
  rover_braking_ramps_step();

  rover_unicycle_U.v_cmd = rover_braking_ramps_Y.v_ramp_ms;
  rover_unicycle_U.omega_cmd = rover_braking_ramps_Y.omega_ramp_rads;
  rover_unicycle_step();

  in.attivo = attivo;
  in.w_rif_r = rover_unicycle_Y.omega_R_ref;
  in.w_rif_l = rover_unicycle_Y.omega_L_ref;
  in.vel_r = g0_fdir_Y.vel_ruota_r;
  in.vel_l = g0_fdir_Y.vel_ruota_l;
  in.esame_r = g0_fdir_Y.esame_r;
  in.esame_l = g0_fdir_Y.esame_l;
#if (G0_PID_GENERATO != 0)
  g0_motor_ctrl_U.attivo = in.attivo;
  g0_motor_ctrl_U.w_rif_r = in.w_rif_r;
  g0_motor_ctrl_U.w_rif_l = in.w_rif_l;
  g0_motor_ctrl_U.vel_r = in.vel_r;
  g0_motor_ctrl_U.vel_l = in.vel_l;
  g0_motor_ctrl_U.esame_r = in.esame_r;
  g0_motor_ctrl_U.esame_l = in.esame_l;
  g0_motor_ctrl_step();
  g0_ruote_Y.duty_r = g0_motor_ctrl_Y.duty_r;
  g0_ruote_Y.duty_l = g0_motor_ctrl_Y.duty_l;
  g0_ruote_Y.saturo_r = g0_motor_ctrl_Y.saturo_r;
  g0_ruote_Y.saturo_l = g0_motor_ctrl_Y.saturo_l;
  g0_ruote_Y.bloccata_r = g0_motor_ctrl_Y.bloccata_r;
  g0_ruote_Y.bloccata_l = g0_motor_ctrl_Y.bloccata_l;
#else
  g0_ruote_passo(&g0_ruote, &in, &g0_ruote_Y);
#endif

  durata = (uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim14) - t0);
  if (durata > g0_ctrl_us)
  {
    g0_ctrl_us = durata;
  }
}

#if (G0_MISURA_CTRL != 0)
/* Tempi della catena prima dell'avvio dei task, con i motori spenti: curve oltre il limite,
   inversioni e velocità misurate diverse dai riferimenti, per passare da tutti i rami */
static void g0_misura_ctrl(void)
{
  uint16_t t0;
  uint16_t durata;

  for (uint32_t i = 0U; i < G0_MISURA_PASSI; i++)
  {
    float v = ((i % 200U) < 100U) ? 0.2F : -0.2F;

    g0_fdir_Y.vel_ruota_r = ((i % 40U) < 5U) ? 0.0F : (v * 4871.3F);
    g0_fdir_Y.vel_ruota_l = v * 3917.7F;
    t0 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim14);
    g0_ctrl_step(true, v, 1.7F, (uint8_t)ROVER_BRAKE_NONE);
    durata = (uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim14) - t0);
    g0_misura_tot += durata;
    if (durata > g0_misura_max)
    {
      g0_misura_max = durata;
    }
  }
  g0_fdir_Y.vel_ruota_r = 0.0F;
  g0_fdir_Y.vel_ruota_l = 0.0F;
  g0_ctrl_step(false, 0.0F, 0.0F, (uint8_t)ROVER_BRAKE_NONE);
  g0_ctrl_us = 0U;
}
#endif

#if (G0_PROVE_MOTORI != 0)
/* Vero per le prove che danno velocità al controllo delle ruote */
static bool g0_seq_controllo(uint8_t prova)
{
  return (prova == G0_SEQ_PROVA_CTRL) || (prova == G0_SEQ_PROVA_MANOVRE);
}

/* Passo delle prove sui motori: vero se in questo periodo comanda i motori.
   Ferma con il fail-silent (anche SW1), lo stop, un guasto che ferma i motori, i comandi
   dell'ESP32 scaduti o che muovono il rover; una nuova corsa solo con le misure vuote.
   LED accesi = pressioni contate, poi numero della prova; spenti se interrotta */
static bool g0_seq_step(void)
{
  const ExtY_g0_ident_seq_T *s = &g0_ident_seq_Y;
  bool vuota = (g0_seq_log.stato == G0_SEQ_VUOTA);
  /* L'ESP32 sta chiedendo di muoversi o di frenare in emergenza: ha la precedenza */
  bool guida = (g0_comandi_Y.stato == G0_CMD_ATTIVO) &&
               ((g0_comandi_Y.v_rif != 0) || (g0_comandi_Y.omega_rif != 0) ||
                (g0_comandi_Y.freno_rif == (uint8_t)ROVER_BRAKE_EMERGENCY));

  g0_ident_seq_U.sw2 = (HAL_GPIO_ReadPin(SW2_GPIO_Port, SW2_Pin) == GPIO_PIN_RESET);
  g0_ident_seq_U.abilita = vuota;
  g0_ident_seq_U.prova_dbg = vuota ? g0_seq_avvia : 0U;
  g0_ident_seq_U.ferma = g0_fail_silent || (g0_comandi_Y.stato == G0_CMD_ESTOP) ||
                         (g0_comandi_Y.stato == G0_CMD_SCADUTO) || g0_fdir_Y.ferma ||
                         ((g0_fdir_Y.guasti & G0_SEQ_GUASTI) != 0U) || guida;
  g0_ident_seq_U.pulsante_ctrl = (G0_PID_DA_SW2 != 0);
#if (G0_PID_DA_SW2 != 0)
  /* A terra serve l'E-Stop: niente corsa senza i comandi dell'ESP32 */
  g0_ident_seq_U.ferma = g0_ident_seq_U.ferma || (g0_comandi_Y.stato != G0_CMD_ATTIVO);
#endif
#if (G0_SEQ_ESTESO != 0)
  g0_ident_seq_U.ferma = g0_ident_seq_U.ferma || g0_en_ferma();
  if (g0_ident_seq_U.ferma)
  {
    /* Una richiesta del debugger non resta in attesa che il motivo rientri */
    g0_seq_avvia = 0U;
  }
#else
  if (g0_ident_seq_U.prova_dbg > G0_SEQ_PROVA_MANOVRE)
  {
    /* Partenze oltre 0,40 solo con il controllo di EN/FAULT */
    g0_ident_seq_U.prova_dbg = 0U;
  }
#endif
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
#if (G0_MISURA_TEMPI != 0)
    if (g0_seq_log.stato == G0_SEQ_COMPLETA)
    {
      g0_tempi.corse++;
    }
#endif
  }
  else
  {
    /* nessun cambio */
  }
#if (G0_MISURA_TEMPI != 0)
  g0_seq_ripetizione();
#endif

  if (g0_seq_log.stato == G0_SEQ_VUOTA)
  {
    g0_seq_led(s->pressioni);
  }
  else
  {
    uint8_t prova = g0_seq_log.prova;
#if (G0_PID_DA_SW2 != 0)
    /* I LED mostrano le pressioni: 1 marcia, 2 manovre */
    prova = g0_seq_controllo(prova) ? (uint8_t)(prova - (G0_SEQ_PROVA_CTRL - 1U)) : prova;
#endif
    g0_seq_led((g0_seq_log.stato == G0_SEQ_INTERROTTA) ? 0U : prova);
  }
  return s->registra;
}

#if (G0_MISURA_TEMPI != 0)
/* Dopo una corsa completa e una pausa svuota le misure e ne fa partire un'altra. Una corsa
   interrotta o un motivo di fermo annullano le ripetizioni */
static void g0_seq_ripetizione(void)
{
  static uint16_t pausa;
  static bool in_partenza;

  if (g0_seq_log.stato != G0_SEQ_VUOTA)
  {
    in_partenza = false;
  }
  if (in_partenza && g0_ident_seq_U.ferma)
  {
    /* Fermo prima della partenza: senza questo la corsa partirebbe quando il motivo rientra */
    in_partenza = false;
    g0_seq_avvia = 0U;
    g0_seq_log.stato = G0_SEQ_INTERROTTA;
    g0_tempi.annullate++;
  }
  if ((g0_seq_log.stato == G0_SEQ_INTERROTTA) || g0_ident_seq_U.ferma)
  {
    if (g0_seq_ripeti != 0U)
    {
      g0_tempi.annullate++;
    }
    g0_seq_ripeti = 0U;
    pausa = 0U;
  }
  else if ((g0_seq_log.stato != G0_SEQ_COMPLETA) || (g0_seq_ripeti == 0U))
  {
    pausa = 0U;
  }
  else if (pausa < G0_SEQ_PAUSA)
  {
    pausa++;
  }
  else
  {
    pausa = 0U;
    g0_seq_ripeti--;
    g0_seq_avvia = (g0_seq_log.prova == G0_SEQ_PROVA_CTRL) ? G0_SEQ_PROVA_MANOVRE : G0_SEQ_PROVA_CTRL;
    g0_seq_log.n = 0U;
    g0_seq_log.saturati = 0U;
    g0_seq_log.limitati = 0U;
    g0_seq_log.stato = G0_SEQ_VUOTA;
    in_partenza = true;
  }
}
#endif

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
    float applicato = y->mod_a ? (((2.0F * (float)y->ccr_ph_a) / G0_PH_PERIODO) - 1.0F) : 0.0F;

    g0_seq_log.ticks_r[n] = g0_seq_satura(y->ticks_r);
    g0_seq_log.ticks_l[n] = g0_seq_satura(y->ticks_l);
    g0_seq_log.duty_r[n] = (int8_t)lroundf(duty_r * 100.0F);
    g0_seq_log.duty_l[n] = (int8_t)lroundf(g0_motor_driver_U.duty_l * 100.0F);
    if (passo == 0U)
    {
      float deci = (g0_seq_controllo(s->prova) ? s->v_rif : duty_r) * 1000.0F;
      g0_seq_log.duty_deci[livello] = (int16_t)((deci >= 0.0F) ? (deci + 0.5F) : (deci - 0.5F));
    }
    if (passo == (uint16_t)(s->periodi / 2U))
    {
      g0_seq_log.vbatt_mv[livello] = g0_vbatt;
    }
    if (y->mod_a && (fabsf(applicato - duty_r) > G0_SEQ_TOLL_DUTY))
    {
      g0_seq_log.limitati++;
    }
#if (G0_SEQ_ESTESO != 0)
    g0_seq_registra_esteso(n, applicato);
#endif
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
#endif

#if (G0_SEQ_ESTESO != 0)
/* EN/FAULT dall'ultimo periodo: livello e fronte in discesa, anche più breve di 10 ms. In standby
   il driver tiene bassa la linea: conta solo durante una corsa, dopo la caduta di prova e con il
   driver attivo (uno stop di tSafety non è una caduta) */
static void g0_en_leggi(void)
{
  const uint16_t n = g0_seq_log.n;
  const bool caduta = ((EXTI->FPR1 & EXTI_FPR1_FPIF15) != 0U);
  bool bassa = (HAL_GPIO_ReadPin(MOT_EN_FAULT_GPIO_Port, MOT_EN_FAULT_Pin) == GPIO_PIN_RESET);
  const bool sveglio = (HAL_GPIO_ReadPin(MOT_STBY_RESET_GPIO_Port, MOT_STBY_RESET_Pin) == GPIO_PIN_SET);

#if (G0_GUASTI_SIMULATI != 0)
  bassa = bassa || ((g0_guasto_sim & G0_SIM_LINEA) != 0U);
#endif
  if (caduta)
  {
    /* Un fronte arrivato dopo la lettura resta per il periodo seguente */
    EXTI->FPR1 = EXTI_FPR1_FPIF15;
  }
  g0_en_stato = 0U;
  if ((g0_seq_log.stato == G0_SEQ_IN_CORSA) && sveglio)
  {
    if (n >= G0_EN_PROVA_FINE)
    {
      if (bassa)
      {
        g0_en_stato |= G0_EN_BASSA;
      }
      if (caduta)
      {
        g0_en_stato |= G0_EN_CADUTA;
      }
      if (g0_en_stato != 0U)
      {
        g0_seq_log.en_cadute++;
        if (g0_seq_log.en_primo == G0_EN_NESSUNA)
        {
          g0_seq_log.en_primo = n;
        }
      }
    }
    else if (n == (G0_EN_PROVA_N + 1U))
    {
      g0_seq_log.en_prova = caduta ? 1U : 0U;
    }
    else
    {
      /* prima e dopo la caduta di prova */
    }
  }
}

/* Vero se una prova di partenza va fermata: EN/FAULT caduta o caduta di prova non vista */
static bool g0_en_ferma(void)
{
  return (g0_seq_log.stato == G0_SEQ_IN_CORSA) && (g0_seq_log.prova >= G0_SEQ_PROVA_PARTENZE) &&
         ((g0_en_stato != 0U) || ((g0_seq_log.n > G0_EN_PROVA_N) && (g0_seq_log.en_prova == 0U)));
}

/* Misure estese del campione n; al campione della prova abbassa PA15, a duty zero */
static void g0_seq_registra_esteso(uint16_t n, float applicato)
{
  uint32_t passi = ((uint32_t)g0_vbatt + (G0_SEQ_VBATT_PASSO / 2U)) / G0_SEQ_VBATT_PASSO;

  g0_seq_log.appl_r[n] = (int8_t)lroundf(applicato * 100.0F);
  g0_seq_log.vbatt_30[n] = (uint8_t)((passi > UINT8_MAX) ? UINT8_MAX : passi);
  g0_seq_log.en[n / G0_SEQ_EN_PER_BYTE] |= (uint8_t)(g0_en_stato << (2U * (n % G0_SEQ_EN_PER_BYTE)));
  if (n == G0_EN_PROVA_N)
  {
    HAL_GPIO_WritePin(MOT_EN_FAULT_GPIO_Port, MOT_EN_FAULT_Pin, GPIO_PIN_RESET);
    g0_busy_wait_us((uint16_t)__HAL_TIM_GET_COUNTER(&htim14), G0_EN_PROVA_US);
    HAL_GPIO_WritePin(MOT_EN_FAULT_GPIO_Port, MOT_EN_FAULT_Pin, GPIO_PIN_SET);
  }
}
#endif

#if (G0_SEQ_ESTESO != 0)
/* Corsa interrotta con EN/FAULT caduta nell'ultimo periodo: registra anche quello, a duty zero */
static void g0_seq_registra_stop(const ExtY_g0_motor_driver_T *y)
{
  const uint16_t n = g0_seq_log.n;

  if ((g0_seq_log.stato == G0_SEQ_INTERROTTA) && (g0_seq_log.en_primo == n) && (n < G0_SEQ_CAMPIONI))
  {
    g0_seq_log.ticks_r[n] = g0_seq_satura(y->ticks_r);
    g0_seq_log.ticks_l[n] = g0_seq_satura(y->ticks_l);
    g0_seq_registra_esteso(n, 0.0F);
    g0_seq_log.n = (uint16_t)(n + 1U);
  }
}
#endif

/* Avvisi della ricezione: metà buffer, buffer pieno o linea libera */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  BaseType_t sveglia = pdFALSE;

  (void)Size;
  if (huart == &huart1)
  {
#if (G0_MISURA_TEMPI != 0)
    g0_tempi_avviso(G0_T_COMMRX);
    if (huart->RxEventType == HAL_UART_RXEVENT_IDLE)
    {
      g0_tempi_distanza_rx();
    }
#endif
    vTaskNotifyGiveFromISR(tCommRxHandle, &sveglia);
    portYIELD_FROM_ISR(sveglia);
  }
}

/* Errore di linea: l'HAL ha già fermato la ricezione, la riavvia tCommRx */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  BaseType_t sveglia = pdFALSE;

  if (huart == &huart1)
  {
    g0_rx_errore = true;
    g0_rx_errori++;
#if (G0_MISURA_TEMPI != 0)
    g0_tempi_avviso(G0_T_COMMRX);
#endif
    vTaskNotifyGiveFromISR(tCommRxHandle, &sveglia);
    portYIELD_FROM_ISR(sveglia);
  }
}

/* Avvia la ricezione dall'inizio del buffer, dopo aver chiuso quella precedente: un errore
   durante l'avvio può lasciare il DMA attivo e l'HAL rifiuterebbe ogni nuovo avvio. Se non riesce, tCommRx riprova */
static void g0_rx_avvia(void)
{
  (void)HAL_UART_AbortReceive(&huart1);
  g0_rx_errore = false;
  g0_rx_letti = 0U;
  g0_link_rx_riparti(&g0_rx);
  (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, g0_rx_buf, (uint16_t)G0_RX_LEN);
}

/* Elabora i byte arrivati fino alla posizione del DMA */
static void g0_rx_leggi(void)
{
  uint16_t fine = (uint16_t)((G0_RX_LEN - __HAL_DMA_GET_COUNTER(huart1.hdmarx)) % G0_RX_LEN);
  uint32_t ora_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;

  while (g0_rx_letti != fine)
  {
    g0_link_cmd_t cmd;
    g0_link_esito_t esito = g0_link_rx_byte(&g0_rx, g0_rx_buf[g0_rx_letti], ora_ms, &cmd);

    g0_rx_letti = (uint16_t)((g0_rx_letti + 1U) % G0_RX_LEN);
    if (esito == G0_LINK_RX_COMANDO)
    {
      taskENTER_CRITICAL();
      g0_cmd = cmd;
      g0_cmd_nuovo = true;
      taskEXIT_CRITICAL();
    }
    else if (esito == G0_LINK_RX_ESTOP)
    {
      g0_estop_nuovo = true;
#if (G0_MISURA_TEMPI != 0)
      /* Avviso e notifica insieme: un tick in mezzo farebbe girare prima tMotor */
      taskENTER_CRITICAL();
      g0_tempi_avviso(G0_T_SAFETY);
      (void)xTaskNotifyGive(tSafetyHandle);
      taskEXIT_CRITICAL();
#else
      (void)xTaskNotifyGive(tSafetyHandle);
#endif
    }
    else
    {
      /* cornice in corso o scartata */
    }
  }
}

/* Passo di g0_comandi con quello che è arrivato nell'ultimo periodo.
   v_rif, omega_rif e freno_rif sono i riferimenti per il controllo delle ruote */
static void g0_comandi_passo(void)
{
  taskENTER_CRITICAL();
  g0_comandi_U.cmd_nuovo = g0_cmd_nuovo;
  g0_comandi_U.v_cmd = g0_cmd.v_mms;
  g0_comandi_U.omega_cmd = g0_cmd.omega_mrads;
  g0_comandi_U.freno_cmd = g0_cmd.brake_mode;
  g0_comandi_U.estop_nuovo = g0_estop_nuovo;
  g0_comandi_U.fermo = rover_braking_ramps_Y.is_stopped &&
                       (fabsf(g0_fdir_Y.vel_ruota_r) < G0_VEL_FERMA) &&
                       (fabsf(g0_fdir_Y.vel_ruota_l) < G0_VEL_FERMA);
  g0_cmd_nuovo = false;
  g0_estop_nuovo = false;
  taskEXIT_CRITICAL();
  g0_comandi_step();
}

/* Odometria (rover_odometry) con i conteggi dall'ultimo passo */
static void g0_odo_passo(void)
{
  static int32_t prec_r;
  static int32_t prec_l;
  int32_t r;
  int32_t l;

  taskENTER_CRITICAL();
  r = g0_ticks_r;
  l = g0_ticks_l;
  taskEXIT_CRITICAL();
  rover_odometry_U.delta_ticks_R = r - prec_r;
  rover_odometry_U.delta_ticks_L = l - prec_l;
  rover_odometry_U.reset_pose = false;
  prec_r = r;
  prec_l = l;
  rover_odometry_step();
}

/* Cornici per l'ESP32: 0x40 a ogni ciclo, 0x41 e 0x50 a turno. Assi dell'IMU: y avanti, z alto */
static void g0_telemetria(void)
{
  static uint8_t g0_tx_buf[G0_TX_CORNICI * ROVER_UART_FRAME_LEN];
  static g0_link_tx_t g0_tx;
  static uint8_t ciclo;
  uint16_t len = 0U;
  uint8_t stato = ROVER_G0_STATUS_READY;
  float vel_r;
  float vel_l;
  uint8_t cmd;
  uint8_t guasti;

  taskENTER_CRITICAL();
  vel_r = g0_fdir_Y.vel_ruota_r;
  vel_l = g0_fdir_Y.vel_ruota_l;
  cmd = g0_comandi_Y.stato;
  guasti = g0_fdir_Y.guasti;
  taskEXIT_CRITICAL();

  if (cmd == G0_CMD_ATTIVO)
  {
    stato |= ROVER_G0_STATUS_CMD_OK;
  }
  else if (cmd == G0_CMD_SCADUTO)
  {
    stato |= ROVER_G0_STATUS_CMD_TIMEOUT;
  }
  else if (cmd == G0_CMD_ESTOP)
  {
    stato |= ROVER_G0_STATUS_ESTOP;
  }
  else
  {
    /* nessun comando dall'accensione */
  }

#if (G0_SEQ_ESTESO == 0)
  /* Letta anche se la linea è occupata: serve a g0_fdir */
  if ((ciclo == G0_TX_CICLO_IMU_1) || (ciclo == G0_TX_CICLO_IMU_2))
  {
    g0_vbatt = g0_vbatt_mv();
  }
#endif

  if (huart1.gState == HAL_UART_STATE_READY)
  {
    if (g0_link_tx_ruote(&g0_tx, g0_link_sat16(vel_r * G0_MMS_PER_TICK_S, G0_LIM_V_MMS),
                         g0_link_sat16(vel_l * G0_MMS_PER_TICK_S, G0_LIM_V_MMS), stato,
                         guasti, &g0_tx_buf[len]))
    {
      len += (uint16_t)ROVER_UART_FRAME_LEN;
    }
    if ((ciclo == G0_TX_CICLO_IMU_1) || (ciclo == G0_TX_CICLO_IMU_2))
    {
      if (g0_link_tx_imu(&g0_tx, g0_link_sat16(g0_imu_Y.acc[1] * G0_MG_PER_MS2, G0_LIM_ACC_MG),
                         g0_link_sat16(g0_imu_Y.gyr[2] * 1000.0F, G0_LIM_YAW_MRADS),
                         g0_vbatt, &g0_tx_buf[len]))
      {
        len += (uint16_t)ROVER_UART_FRAME_LEN;
      }
    }
    else if (ciclo == G0_TX_CICLO_ODO)
    {
      if (g0_link_tx_odo(&g0_tx, g0_link_sat16(rover_odometry_Y.x_m * 1000.0F, INT16_MAX),
                         g0_link_sat16(rover_odometry_Y.y_m * 1000.0F, INT16_MAX),
                         g0_link_sat16(rover_odometry_Y.theta_rad * 1000.0F, G0_LIM_THETA_MRAD),
                         &g0_tx_buf[len]))
      {
        len += (uint16_t)ROVER_UART_FRAME_LEN;
      }
    }
    else
    {
      /* solo 0x40 */
    }
    if (HAL_UART_Transmit_DMA(&huart1, g0_tx_buf, len) == HAL_OK)
    {
      g0_tx_inviate += (uint32_t)len / ROVER_UART_FRAME_LEN;
    }
    else
    {
      g0_tx_saltate++;
    }
  }
  else
  {
    g0_tx_saltate++;
  }
  ciclo = (uint8_t)((ciclo + 1U) % G0_TX_CICLI);
}

/* Tensione della batteria in mV: ADC1 converte PA1 e poi VREFINT; 0 se una conversione non riesce.
   L'ADC resta acceso tra due letture: il riferimento interno impiega fino a 12 us ad avviarsi */
static uint16_t g0_vbatt_mv(void)
{
  uint16_t mv = 0U;
  uint16_t pa1;
  bool ok = false;

  if (HAL_ADC_Start(&hadc1) == HAL_OK)
  {
    if (HAL_ADC_PollForConversion(&hadc1, G0_ADC_TIMEOUT_MS) == HAL_OK)
    {
      /* VREFINT parte solo dopo questa lettura (attesa automatica) */
      pa1 = (uint16_t)HAL_ADC_GetValue(&hadc1);
      if (HAL_ADC_PollForConversion(&hadc1, G0_ADC_TIMEOUT_MS) == HAL_OK)
      {
        mv = g0_vbatt_calcola(pa1, (uint16_t)HAL_ADC_GetValue(&hadc1), *VREFINT_CAL_ADDR);
        ok = true;
      }
    }
  }
  if (!ok)
  {
    (void)HAL_ADC_Stop(&hadc1);
  }
  return mv;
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

#if (G0_MISURA_TEMPI != 0)
/* Avviso a un task a evento: vale il primo non ancora servito. Per tSafety, che ha più
   mittenti, va chiamata in sezione critica */
static void g0_tempi_avviso(g0_task_id_t id)
{
  volatile g0_tempi_evento_t *e = &g0_tempi_ev[id];

  if (!e->attesa)
  {
    e->avviso = (uint16_t)__HAL_TIM_GET_COUNTER(&htim14);
    e->attesa = true;
  }
}

/* Distanza dalla fine della cornice precedente (linea libera), scartata se TIM14 può aver
   fatto il giro. Gli avvisi di metà e fine buffer non contano: cadono dentro le cornici */
static void g0_tempi_distanza_rx(void)
{
  static uint16_t prec;
  static uint32_t prec_ms;
  static bool visto;
  uint16_t ora = (uint16_t)__HAL_TIM_GET_COUNTER(&htim14);
  uint32_t ora_ms = HAL_GetTick();

  if (visto && ((ora_ms - prec_ms) < G0_TEMPI_RX_MAX_MS))
  {
    g0_tempi_rx(&g0_tempi, (uint32_t)(uint16_t)(ora - prec));
  }
  prec = ora;
  prec_ms = ora_ms;
  visto = true;
}

/* Il task a evento prende in carico l'avviso */
static void g0_tempi_inizio(g0_task_id_t id)
{
  volatile g0_tempi_evento_t *e = &g0_tempi_ev[id];

  taskENTER_CRITICAL();
  e->rilascio = e->avviso;
  e->valido = e->attesa;
  e->attesa = false;
  taskEXIT_CRITICAL();
}

/* Tempo dal tick di rilascio [us]; se il tick scatta tra le due letture si rilegge il contatore */
static uint32_t g0_tempi_risposta(TickType_t rilascio)
{
  uint32_t val;
  uint32_t tick;
  bool in_attesa;

  taskENTER_CRITICAL();
  tick = xTaskGetTickCount() - rilascio;
  val = SysTick->VAL;
  in_attesa = ((SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0U);
  if (in_attesa)
  {
    val = SysTick->VAL;
  }
  taskEXIT_CRITICAL();
  return g0_tempi_da_tick(tick, val, in_attesa);
}

/* Chiamata a interrupt mascherati, dal tick o alla ripresa dello scheduler */
void g0_tempi_al_tick(void)
{
  g0_tempi_tick(&g0_tempi, SysTick->VAL);
}

/* Ritardo di partenza di tMotor, separato se dalla partenza precedente ha girato tSafety */
static void g0_tempi_motor(TickType_t rilascio)
{
  static uint32_t prec;
  uint32_t ritardo = g0_tempi_risposta(rilascio);
  uint32_t giri = g0_time[G0_T_SAFETY].runs;

  g0_tempi_partenza(&g0_tempi, ritardo, giri != prec);
  prec = giri;
}

static void g0_tempi_fine_tick(uint32_t voce, uint16_t t0, TickType_t rilascio)
{
  uint32_t resp = g0_tempi_risposta(rilascio);
  uint16_t exec = (uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim14) - t0);

  g0_tempi_job(&g0_tempi.voce[voce], (uint32_t)exec, resp, HAL_GetTick());
}

static void g0_tempi_fine_evento(g0_task_id_t id, uint16_t t0)
{
  uint16_t ora = (uint16_t)__HAL_TIM_GET_COUNTER(&htim14);
  const volatile g0_tempi_evento_t *e = &g0_tempi_ev[id];

  if (e->valido)
  {
    g0_tempi_job(&g0_tempi.voce[id], (uint32_t)(uint16_t)(ora - t0), (uint32_t)(uint16_t)(ora - e->rilascio),
                 HAL_GetTick());
  }
  else
  {
    g0_tempi.senza_avviso++;
  }
}

/* In tDiag: costo di una registrazione, una volta, e azzeramento chiesto dal debugger */
static void g0_tempi_servizio(void)
{
  if (g0_tempi.costo == 0U)
  {
    static volatile g0_tempi_voce_t prova;
    uint32_t minimo = UINT32_MAX;

    for (uint32_t i = 0U; i < G0_TEMPI_PROVE; i++)
    {
      uint32_t inizio = SysTick->VAL;
      g0_tempi_job(&prova, 0U, g0_tempi_risposta(0U), HAL_GetTick());
      uint32_t cicli = g0_tempi_cicli(inizio, SysTick->VAL);
      if (cicli < minimo)
      {
        minimo = cicli;
      }
    }
    g0_tempi.costo = minimo;
  }
  if (g0_tempi.azzera != 0U)
  {
    g0_tempi_azzera(&g0_tempi, HAL_GetTick());
  }
  g0_tempi.adesso = HAL_GetTick();
}
#endif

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
#if (G0_MISURA_TEMPI != 0)
    g0_tempi_avviso(G0_T_SAFETY);
    (void)xTaskNotifyGive(tSafetyHandle);
#endif
  }
  taskEXIT_CRITICAL();
#if (G0_MISURA_TEMPI == 0)
  if (first)
  {
    (void)xTaskNotifyGive(tSafetyHandle);
  }
#endif
}

/* Manda una riga del riepilogo su USART2; una riga incompleta non parte */
static void g0_report_invia(const g0_testo_t *t)
{
  if (!t->troppo)
  {
    (void)HAL_UART_Transmit(&huart2, (const uint8_t *)t->buf, t->len, G0_UART_TIMEOUT_MS);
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
  g0_testo_t t;

  taskENTER_CRITICAL();
  for (uint32_t i = 0U; i < (uint32_t)G0_T_COUNT; i++)
  {
    snap[i] = g0_time[i];
    g0_time[i].per_min = UINT16_MAX;
    g0_time[i].per_max = 0U;
    g0_time[i].exec_max = 0U;
  }
  taskEXIT_CRITICAL();

  g0_testo_inizia(&t, line, (uint16_t)sizeof(line));
  g0_testo_u32(&t, "t=", xTaskGetTickCount());
  g0_testo_u32(&t, " ms timeout_rx=", g0_comm_timeouts);
  g0_testo_u32(&t, " reset_iwdg=", g0_iwdg_reset);
  g0_testo_u32(&t, " fail_silent=", g0_fail_silent ? 1U : 0U);
  g0_testo_u32(&t, " (", g0_fail_tick);
  g0_testo_u32(&t, "-", g0_safe_tick);
  g0_testo_str(&t, " ms)\r\n");
  g0_report_invia(&t);

  /* IMU: letture con dati nuovi, cicli senza, errori I2C, guasto, accelerazione [mm/s^2] e
     velocità angolare [mrad/s] */
  taskENTER_CRITICAL();
  ExtY_g0_imu_T imu = g0_imu_Y;
  uint32_t imu_n = g0_imu_letture;
  uint32_t imu_s = g0_imu_senza;
  uint32_t imu_e = g0_imu_err_i2c;
  taskEXIT_CRITICAL();
  g0_testo_inizia(&t, line, (uint16_t)sizeof(line));
  g0_testo_u32(&t, "IMU nuove=", imu_n);
  g0_testo_u32(&t, " senza=", imu_s);
  g0_testo_u32(&t, " i2c=", imu_e);
  g0_testo_u32(&t, " G=", imu.guasto ? 1U : 0U);
  g0_testo_i32(&t, " a=", (int32_t)(imu.acc[0] * 1000.0F));
  g0_testo_i32(&t, ",", (int32_t)(imu.acc[1] * 1000.0F));
  g0_testo_i32(&t, ",", (int32_t)(imu.acc[2] * 1000.0F));
  g0_testo_i32(&t, " w=", (int32_t)(imu.gyr[0] * 1000.0F));
  g0_testo_i32(&t, ",", (int32_t)(imu.gyr[1] * 1000.0F));
  g0_testo_i32(&t, ",", (int32_t)(imu.gyr[2] * 1000.0F));
  g0_testo_str(&t, "\r\n");
  g0_report_invia(&t);

  /* ESP32: stato dei comandi (0 attesa, 1 attivo, 2 scaduto, 3 stop), riferimenti, cornici
     ricevute e scartate, errori di linea, cornici trasmesse e cicli saltati */
  taskENTER_CRITICAL();
  ExtY_g0_comandi_T rif = g0_comandi_Y;
  uint16_t cmd_id = g0_cmd.id;
  g0_link_stat_t rx = g0_rx.stat;
  taskEXIT_CRITICAL();
  g0_testo_inizia(&t, line, (uint16_t)sizeof(line));
  g0_testo_u32(&t, "CMD st=", rif.stato);
  g0_testo_hex(&t, " id=", cmd_id);
  g0_testo_i32(&t, " v=", (int32_t)rif.v_rif);
  g0_testo_i32(&t, " w=", (int32_t)rif.omega_rif);
  g0_testo_u32(&t, " fr=", rif.freno_rif);
  g0_testo_u32(&t, " n=", rx.comandi);
  g0_testo_u32(&t, " stop=", rx.estop);
  g0_testo_u32(&t, " tx=", g0_tx_inviate);
  g0_testo_u32(&t, " salt=", g0_tx_saltate);
  g0_testo_str(&t, "\r\n");
  g0_report_invia(&t);
  g0_testo_inizia(&t, line, (uint16_t)sizeof(line));
  g0_testo_u32(&t, "RX crc=", rx.err_crc);
  g0_testo_u32(&t, " id=", rx.err_id);
  g0_testo_u32(&t, " seq=", rx.err_seq);
  g0_testo_u32(&t, " val=", rx.err_valore);
  g0_testo_u32(&t, " risinc=", rx.risincr);
  g0_testo_u32(&t, " linea=", g0_rx_errori);
  g0_testo_str(&t, "\r\n");
  g0_report_invia(&t);

  for (uint32_t i = 0U; i < (uint32_t)G0_T_COUNT; i++)
  {
    osThreadId_t h = *handles[i];
    g0_testo_inizia(&t, line, (uint16_t)sizeof(line));
    g0_testo_str_n(&t, osThreadGetName(h), 10U);
    g0_testo_u32(&t, " T=", (snap[i].per_max > 0U) ? snap[i].per_min : 0U);
    g0_testo_u32(&t, "-", snap[i].per_max);
    g0_testo_u32(&t, " E=", snap[i].exec_max);
    g0_testo_u32(&t, " S=", osThreadGetStackSpace(h));
    g0_testo_u32(&t, " N=", snap[i].runs);
    g0_testo_u32(&t, " M=", snap[i].misses);
    g0_testo_str(&t, "\r\n");
    g0_report_invia(&t);
  }
}
/* USER CODE END Application */

