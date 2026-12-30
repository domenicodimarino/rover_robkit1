/**
 * @file    h7_rtsa_tasks.c
 * @author  Edmondo Battipaglia (P1 - STM32H7)
 * @brief   Versione a stub degli otto task della H7 (consegna RTSA, spec. 3.2).
 *
 * Priorita' e stack sono quelli di freertos.c; periodi, deadline e carichi quelli di
 * docs/specs/h7_task_freertos.md. Il carico e' un ciclo calibrato: i tempi di esecuzione
 * sono quindi quelli impostati piu' il costo di FreeRTOS, non i WCET dei moduli veri.
 *
 * Il tempo di risposta parte dal rilascio: l'istante del tick per i task periodici, l'evento
 * del timer per quelli a interrupt, l'inizio del ciclo per supervisione e degradata.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "h7_rtsa_tasks.h"
#include "h7_rtsa_modules.h"

#if (H7_RTSA_STUB == 1)

#include <stdbool.h>
#include <stddef.h>

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "event_groups.h"
#include "main.h"
#include "semphr.h"
#include "task.h"

/* Carichi finti [us]: i WCET stimati della tabella. */
#define C_STOP_US        150U
#define C_CAN_US         150U
#define C_SENSORS_US    1200U
#define C_SUPERV_US     1500U
#define C_DEGRADED_US   1000U
#define C_TOF_US        1500U
#define C_UART_US        300U
#define C_DIAG_US        800U
#define C_COPY_US         20U   /* Parte del carico passata con il mutex preso (blocco B). */
#define C_OVERRUN_US    6000U   /* task_sensors nella fase H7_PHASE_MISS_3. */

/* Tempi in tick (1 ms). Tutti i task partono dallo stesso istante START_TICK. */
#define START_TICK       100U
#define CYCLE_TICKS       20U
#define OUTPUT_TICKS       7U   /* Consegna del comando, dall'inizio del ciclo. */
#define SLOT_TICKS         4U
#define SLOTS              5U   /* 0x020, 0x030, 0x031, 0x032, 0x033. */
#define ESTOP_TICKS       50U
#define TOF_LOST_TICKS   200U
#define UART_TICKS        22U   /* Attesa massima: un'attesa di 20 tick puo' finire prima di 20 ms. */
#define DIAG_TICKS       100U
#define MUTEX_TICKS        1U

/* Generatore: 2,003 ms e non 2 tondi, cosi' gli arrivi scorrono su tutto il ciclo. */
#define GEN_PERIOD_US   2003U
#define GEN_TOF_DIV       33U   /* 66,1 ms */
#define GEN_UART_DIV      10U   /* 20,03 ms */
#define GEN_STOP_DIV       7U   /* 14 ms: piu' dei 10 ms minimi fra due stop. */
#define GEN_IRQ_PRIO       5U   /* configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY */

#define MISS_LIMIT         3U
#define CALIB_LOOPS    50000U
#define CALIB_RUNS         8U

#define MODE_NORMAL     ((EventBits_t)0x01U)
#define MODE_DEGRADED   ((EventBits_t)0x02U)
#define MODE_STOP       ((EventBits_t)0x04U)

#define BRAKE_EMERGENCY    2U

#if (H7_ENABLE_SD_DEDICATED == 1)
#define C_SD_US          300U
#define SD_TICKS         200U
#define SD_PRIO            8U
#define SD_STACK_WORDS   768U
#endif

/* Richiesta con il suo istante. Se ne arriva un'altra prima che sia servita vale il primo. */
typedef struct
{
  uint32_t cyc;
  bool     pending;
} request_t;

typedef struct
{
  h7_rtsa_stat_id_t id;
  uint32_t          task;
  uint32_t          release_cyc;
  uint32_t          start_cyc;
  uint32_t          cpu_cyc;
} job_t;

typedef struct
{
  float    v_mps;
  float    omega_rads;
  uint32_t brake_mode;
} command_t;

volatile h7_rtsa_result_t g_h7_rtsa;

static const uint32_t DEADLINE_US[H7_STAT_COUNT] = {
  2000U, 400U, 5000U, 6000U, 7000U, 15000U, 20000U, 100000U, 200000U, 4000U
};

static TaskHandle_t       s_task[H7_RTSA_TASKS];
static EventGroupHandle_t s_mode;
static SemaphoreHandle_t  s_mutex;

static uint32_t s_cyc_per_us  = 1U;
static uint32_t s_tick0_cyc   = 0U;   /* Valore di CYCCNT al tick 0. */

/* Tempo di CPU per task: indice 0 = idle e timer, poi task_id + 1. */
static volatile uint32_t s_cpu_cyc[H7_RTSA_TASKS + 1U];
static volatile uint32_t s_switch_cyc = 0U;

static volatile request_t s_req_fault;
static volatile request_t s_req_silent;
static volatile request_t s_req_rx;
static volatile request_t s_req_estop;
static volatile request_t s_req_tof;
static volatile request_t s_req_uart;

static volatile uint32_t s_streak[H7_STAT_COUNT];
static volatile uint32_t s_alive[H7_STAT_COUNT];

static command_t         s_command;            /* Protetto da s_mutex. */
static uint32_t          s_command_seq  = 0U;  /* Protetto da s_mutex. */
static volatile uint32_t s_cycle_seq    = 0U;
static volatile uint32_t s_cycle_cyc    = 0U;
static volatile bool     s_tx_inhibit   = false;
static volatile TickType_t s_can_wake   = 0U;     /* Prossimo turno di task_can. */

/* --- Avvio ------------------------------------------------------------------------------- */

static void require(bool condition)
{
  if (!condition)
  {
    Error_Handler();
  }
}

/* Ogni task registra il proprio handle: succede al tick 0, le notifiche partono da START_TICK. */
static void task_register(h7_rtsa_stat_id_t id)
{
  s_task[id] = xTaskGetCurrentTaskHandle();
  vTaskSetTaskNumber(s_task[id], (UBaseType_t)id + 1U);
}

/* --- Tempo ------------------------------------------------------------------------------ */

static uint32_t cycles_now(void)
{
  return DWT->CYCCNT;
}

/* SysTick e CYCCNT contano lo stesso clock: basta agganciarli una volta. */
static void time_sync(void)
{
  uint32_t tick;
  uint32_t left;
  uint32_t now;
  uint32_t wrapped;

  do
  {
    taskENTER_CRITICAL();
    tick = xTaskGetTickCount();
    left = SysTick->VAL;
    now = cycles_now();
    wrapped = SCB->ICSR & SCB_ICSR_PENDSTSET_Msk;
    taskEXIT_CRITICAL();
  } while (wrapped != 0U);

  g_h7_rtsa.cyc_per_tick = SysTick->LOAD + 1U;
  s_tick0_cyc = now - (SysTick->LOAD - left) - (tick * g_h7_rtsa.cyc_per_tick);
}

static uint32_t tick_to_cycles(TickType_t tick)
{
  return s_tick0_cyc + ((uint32_t)tick * g_h7_rtsa.cyc_per_tick);
}

static bool tick_reached(TickType_t now, TickType_t when)
{
  return ((uint32_t)(now - when) < 0x80000000U);
}

/* --- Carico finto ------------------------------------------------------------------------ */

__weak void h7_rtsa_burn_loop(uint32_t loops)
{
  static volatile uint32_t s_burn_sink = 0U; /* volatile: il ciclo non va eliminato. */
  uint32_t acc = s_burn_sink;

  for (uint32_t i = 0U; i < loops; i++)
  {
    acc += (i ^ 0x55AAU);
  }
  s_burn_sink = acc;
}

static void burn_us(uint32_t us)
{
  if (g_h7_rtsa.phase != (uint32_t)H7_PHASE_DONE)
  {
    h7_rtsa_burn_loop((uint32_t)(((uint64_t)us * g_h7_rtsa.loops_per_ms) / 1000U));
  }
}

/* La corsa piu' veloce e' quella senza interruzioni e con la cache gia' piena. */
static void calibrate(void)
{
  uint32_t best = UINT32_MAX;

  for (uint32_t i = 0U; i < CALIB_RUNS; i++)
  {
    const uint32_t start = cycles_now();
    uint32_t elapsed;

    h7_rtsa_burn_loop(CALIB_LOOPS);
    elapsed = cycles_now() - start;
    if (elapsed < best)
    {
      best = elapsed;
    }
  }
  if (best == 0U)
  {
    Error_Handler(); /* CYCCNT fermo. */
  }
  else
  {
    g_h7_rtsa.loops_per_ms =
      (uint32_t)(((uint64_t)CALIB_LOOPS * s_cyc_per_us * 1000U) / best);
  }
}

/* --- Richieste --------------------------------------------------------------------------- */

static void request_set(volatile request_t *req, uint32_t cyc)
{
  if (!req->pending)
  {
    req->cyc = cyc;
    req->pending = true;
  }
}

static bool request_take(volatile request_t *req, uint32_t *cyc)
{
  bool taken;

  taskENTER_CRITICAL();
  taken = req->pending;
  *cyc = req->cyc;
  req->pending = false;
  taskEXIT_CRITICAL();
  return taken;
}

static void request_send(volatile request_t *req, h7_rtsa_stat_id_t task, uint32_t cyc)
{
  taskENTER_CRITICAL();
  request_set(req, cyc);
  taskEXIT_CRITICAL();
  (void)xTaskNotifyGive(s_task[task]);
}

/* --- Misure ------------------------------------------------------------------------------ */

void h7_rtsa_switched_in(uint32_t task_number)
{
  (void)task_number;
  s_switch_cyc = cycles_now();
}

void h7_rtsa_switched_out(uint32_t task_number)
{
  if (task_number <= H7_RTSA_TASKS)
  {
    s_cpu_cyc[task_number] += cycles_now() - s_switch_cyc;
  }
}

static uint32_t cpu_time(uint32_t task)
{
  uint32_t total;

  taskENTER_CRITICAL();
  total = s_cpu_cyc[task + 1U] + (cycles_now() - s_switch_cyc);
  taskEXIT_CRITICAL();
  return total;
}

static job_t job_begin(h7_rtsa_stat_id_t id, uint32_t release_cyc)
{
  job_t job;

  job.id = id;
  job.task = (id == H7_STAT_CAN_TX) ? (uint32_t)H7_STAT_CAN_RX : (uint32_t)id;
  job.release_cyc = release_cyc;
  job.start_cyc = cycles_now();
  job.cpu_cyc = cpu_time(job.task);
  return job;
}

/* Tre deadline mancate di fila nella catena o nel CAN: la H7 deve smettere di trasmettere. */
static bool stat_can_silence(h7_rtsa_stat_id_t id)
{
  return (id == H7_STAT_CAN_RX) || (id == H7_STAT_CAN_TX) || (id == H7_STAT_SENSORS) ||
         (id == H7_STAT_SUPERVISION) || (id == H7_STAT_DEGRADED);
}

static void job_end(const job_t *job)
{
  const uint32_t exec = cpu_time(job->task) - job->cpu_cyc;
  const uint32_t end = cycles_now();
  const uint32_t response = end - job->release_cyc;
  const uint32_t start = job->start_cyc - job->release_cyc;
  const uint32_t phase = g_h7_rtsa.phase;

  if (phase < H7_RTSA_PHASES)
  {
    volatile h7_rtsa_stat_t *const st = &g_h7_rtsa.stat[phase][job->id];

    st->runs++;
    if (exec > st->max_exec_cyc)
    {
      st->max_exec_cyc = exec;
    }
    if (response > st->max_resp_cyc)
    {
      st->max_resp_cyc = response;
    }
    if (start > st->max_start_cyc)
    {
      st->max_start_cyc = start;
    }
    s_alive[job->id] = 1U;

    if (response > (DEADLINE_US[job->id] * s_cyc_per_us))
    {
      st->misses++;
      s_streak[job->id]++;
      if ((s_streak[job->id] >= MISS_LIMIT) && stat_can_silence(job->id) && (!s_tx_inhibit))
      {
        request_send(&s_req_silent, H7_STAT_STOP, end);
      }
    }
    else
    {
      s_streak[job->id] = 0U;
    }
  }
}

/* --- Comando condiviso e trasmissione finta ---------------------------------------------- */

static bool in_stop(void)
{
  return ((xEventGroupGetBits(s_mode) & MODE_STOP) != 0U);
}

static volatile h7_rtsa_count_t *counters(void)
{
  const uint32_t phase = g_h7_rtsa.phase;

  /* A prova finita la H7 e' muta: la riga dell'ultima fase non viene piu' toccata. */
  return &g_h7_rtsa.count[(phase < H7_RTSA_PHASES) ? phase : (H7_RTSA_PHASES - 1U)];
}

static bool command_lock(void)
{
  const bool ok = (xSemaphoreTake(s_mutex, (TickType_t)MUTEX_TICKS) == pdTRUE);

  if (!ok)
  {
    counters()->mutex_errors++;
  }
  return ok;
}

/* Con lo stop attivo si scrive sempre zero, anche se il calcolo era iniziato prima. */
static void command_publish(float v_mps, uint32_t seq)
{
  if (command_lock())
  {
    const bool stopped = in_stop();

    burn_us(C_COPY_US);
    s_command.v_mps = stopped ? 0.0F : v_mps;
    s_command.omega_rads = 0.0F;
    s_command.brake_mode = stopped ? BRAKE_EMERGENCY : 0U;
    s_command_seq = seq;
    (void)xSemaphoreGive(s_mutex);
  }
}

static void send_command(command_t cmd)
{
  command_t out = cmd;

  taskENTER_CRITICAL();
  if (in_stop())
  {
    out.v_mps = 0.0F;
    out.omega_rads = 0.0F;
    out.brake_mode = BRAKE_EMERGENCY;
  }
  if (!s_tx_inhibit)
  {
    counters()->tx_020++;
    if (in_stop() && ((out.v_mps > 0.0F) || (out.brake_mode != BRAKE_EMERGENCY)))
    {
      counters()->moving_in_stop++;
    }
  }
  taskEXIT_CRITICAL();
}

static void send_sensor(void)
{
  taskENTER_CRITICAL();
  if (!s_tx_inhibit)
  {
    counters()->tx_03x++;
  }
  taskEXIT_CRITICAL();
}

static void send_estop(uint32_t request_cyc, bool first)
{
  taskENTER_CRITICAL();
  if (!s_tx_inhibit)
  {
    counters()->tx_010++;
    if (first)
    {
      counters()->estop_cyc = cycles_now() - request_cyc;
    }
  }
  taskEXIT_CRITICAL();
}

static uint32_t tx_total(uint32_t phase)
{
  return g_h7_rtsa.count[phase].tx_020 + g_h7_rtsa.count[phase].tx_03x +
         g_h7_rtsa.count[phase].tx_010;
}

/* --- Sequenza della prova ---------------------------------------------------------------- */

static void show_led(GPIO_PinState yellow, GPIO_PinState green, GPIO_PinState red)
{
  HAL_GPIO_WritePin(LED3_YELLOW_GPIO_Port, LED3_YELLOW_Pin, yellow);
  HAL_GPIO_WritePin(LED2_GREEN_GPIO_Port, LED2_GREEN_Pin, green);
  HAL_GPIO_WritePin(LED1_RED_GPIO_Port, LED1_RED_Pin, red);
}

/* Passa alla fase dopo ripartendo da H7 accesa: solo nella prova, nel firmware vero da
 * FAULT_STOP e dal silenzio si esce spegnendo. */
static void phase_next(void)
{
  taskENTER_CRITICAL();
  g_h7_rtsa.phase++;
  s_req_fault.pending = false;
  s_req_silent.pending = false;
  s_req_estop.pending = false;
  for (uint32_t i = 0U; i < H7_RTSA_STATS; i++)
  {
    s_streak[i] = 0U;
  }
  s_tx_inhibit = (g_h7_rtsa.phase == (uint32_t)H7_PHASE_DONE);
  taskEXIT_CRITICAL();

  if (g_h7_rtsa.phase == (uint32_t)H7_PHASE_DONE)
  {
    TIM7->CR1 = 0U;
  }
  else
  {
    (void)xEventGroupClearBits(s_mode, MODE_STOP);
  }
}

/* Chiamata da task_sensors all'inizio di ogni ciclo, prima della catena. */
static void sequence_step(void)
{
#if (H7_RTSA_STOP_SYNC == 1)
  static const uint32_t PHASE_CYCLES[H7_PHASE_DONE] = {50U, 50U, 1500U, 50U};
#else
  /* Durata di ogni fase in cicli da 20 ms: 30 s, 30 s, 5 s, 5 s. */
  static const uint32_t PHASE_CYCLES[H7_PHASE_DONE] = {1500U, 1500U, 250U, 250U};
#endif
  static uint32_t cycles = 0U;

  if (g_h7_rtsa.phase < H7_RTSA_PHASES)
  {
    if (cycles >= PHASE_CYCLES[g_h7_rtsa.phase])
    {
      cycles = 0U;
      phase_next();
    }
    cycles++;
  }
}

static bool stat_expected(uint32_t phase, uint32_t id)
{
  bool expected = true;

  if (id == (uint32_t)H7_STAT_STOP)
  {
    expected = (phase >= (uint32_t)H7_PHASE_FAULT_STOP);
  }
  else if (id == (uint32_t)H7_STAT_DEGRADED)
  {
    expected = (phase == (uint32_t)H7_PHASE_DEGRADED);
  }
  else if (id == (uint32_t)H7_STAT_SD)
  {
    expected = (H7_ENABLE_SD_DEDICATED == 1);
  }
  else
  {
    /* Tutti gli altri girano in ogni fase. */
  }
  return expected;
}

static uint32_t evaluate(void)
{
  const volatile h7_rtsa_count_t *const stop = &g_h7_rtsa.count[H7_PHASE_FAULT_STOP];
  const volatile h7_rtsa_count_t *const miss = &g_h7_rtsa.count[H7_PHASE_MISS_3];
  uint32_t fail = 0U;

  for (uint32_t p = 0U; p < H7_RTSA_PHASES; p++)
  {
    const bool must_meet = (p != (uint32_t)H7_PHASE_MISS_3);

    for (uint32_t i = 0U; i < H7_RTSA_STATS; i++)
    {
      if (must_meet && (g_h7_rtsa.stat[p][i].misses != 0U))
      {
        fail |= H7_FAIL_DEADLINE;
      }
      if (stat_expected(p, i) && (g_h7_rtsa.stat[p][i].runs == 0U))
      {
        fail |= H7_FAIL_NOT_RUN;
      }
    }
    if (must_meet && (g_h7_rtsa.count[p].chain_late != 0U))
    {
      fail |= H7_FAIL_CHAIN;
    }
    if (g_h7_rtsa.count[p].mutex_errors != 0U)
    {
      fail |= H7_FAIL_MUTEX;
    }
    if (must_meet && (g_h7_rtsa.count[p].inhibits != 0U))
    {
      fail |= H7_FAIL_SILENT;
    }
  }
  if ((stop->tx_010 == 0U) || (stop->tx_020 == 0U) || (stop->moving_in_stop != 0U))
  {
    fail |= H7_FAIL_STOP;
  }
  if ((miss->inhibits != 1U) || (miss->tx_after_inhibit != 0U) || (miss->tx_010 != 0U))
  {
    fail |= H7_FAIL_SILENT;
  }
  return fail;
}

/* --- Task --------------------------------------------------------------------------------- */

void task_stop_fn(void *argument)
{
  (void)argument;
  task_register(H7_STAT_STOP);
  time_sync(); /* E' il primo task a partire: gli altri usano i tempi dopo di lui. */

  for (;;)
  {
    uint32_t release = 0U;
    bool silent;
    bool fault;

    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    silent = request_take(&s_req_silent, &release);
    fault = silent ? false : request_take(&s_req_fault, &release);
    if (silent || fault)
    {
      const job_t job = job_begin(H7_STAT_STOP, release);

      if (silent && (!s_tx_inhibit))
      {
        /* Una H7 in ritardo non manda altro sul bus, neanche 0x010. */
        s_tx_inhibit = true;
        counters()->inhibits++;
        counters()->tx_after_inhibit = tx_total(g_h7_rtsa.phase);
      }
      (void)xEventGroupClearBits(s_mode, MODE_NORMAL | MODE_DEGRADED);
      (void)xEventGroupSetBits(s_mode, MODE_STOP);
      burn_us(C_STOP_US);
      if (fault)
      {
        if (command_lock())
        {
          s_command.v_mps = 0.0F;
          s_command.omega_rads = 0.0F;
          s_command.brake_mode = BRAKE_EMERGENCY;
          (void)xSemaphoreGive(s_mutex);
        }
        request_send(&s_req_estop, H7_STAT_CAN_RX, release);
      }
      job_end(&job);
    }
  }
}

/* Turno 0: a 7 ms esatti dall'inizio del ciclo parte l'ultimo comando pronto. */
static void can_send_slot(uint32_t slot, command_t *active)
{
  if (slot == 0U)
  {
    bool ready = false;

    burn_us(C_CAN_US - C_COPY_US);
    if (command_lock())
    {
      burn_us(C_COPY_US);
      *active = s_command;
      ready = (s_command_seq == s_cycle_seq);
      (void)xSemaphoreGive(s_mutex);
    }
    if ((!ready) && (g_h7_rtsa.phase < H7_RTSA_PHASES))
    {
      counters()->chain_late++;
    }
    send_command(*active);
  }
  else
  {
    burn_us(C_CAN_US);
    send_sensor();
  }
}

/* Sveglia task_can al turno, in tick assoluti. La sola attesa relativa di ulTaskNotifyTake() dura
 * un tick in piu' se il tick scatta dopo la lettura di xTaskGetTickCount(). */
void vApplicationTickHook(void)
{
  const TaskHandle_t can = s_task[H7_STAT_CAN_RX];

  if ((can != NULL) && tick_reached(xTaskGetTickCountFromISR(), s_can_wake))
  {
    vTaskNotifyGiveFromISR(can, NULL); /* Il cambio di task lo fa il gestore del tick. */
  }
}

void task_can_fn(void *argument)
{
  TickType_t next_slot = (TickType_t)START_TICK + (TickType_t)OUTPUT_TICKS;
  TickType_t next_estop = 0U;
  uint32_t slot = 0U;
  bool estop_active = false;
  command_t active = {0.0F, 0.0F, 0U};

  (void)argument;
  task_register(H7_STAT_CAN_RX);
  for (;;)
  {
    const TickType_t now = xTaskGetTickCount();
    uint32_t release = 0U;

    /* 0x010 si ripete solo in FAULT_STOP, mai da H7 zittita. */
    estop_active = estop_active && in_stop() && (!s_tx_inhibit);

    /* Prima la ricezione: con stop e 0x010 davanti supererebbe i suoi 0,4 ms. */
    if (request_take(&s_req_rx, &release))
    {
      const job_t job = job_begin(H7_STAT_CAN_RX, release);

      burn_us(C_CAN_US);
      job_end(&job);
    }
    else if (request_take(&s_req_estop, &release))
    {
      const job_t job = job_begin(H7_STAT_CAN_TX, release);

      burn_us(C_CAN_US);
      send_estop(release, true);
      estop_active = true;
      next_estop = now + (TickType_t)ESTOP_TICKS;
      job_end(&job);
    }
    else if (tick_reached(now, next_slot))
    {
      const job_t job = job_begin(H7_STAT_CAN_TX, tick_to_cycles(next_slot));

      can_send_slot(slot, &active);
      slot = (slot + 1U) % SLOTS;
      next_slot += (TickType_t)SLOT_TICKS;
      job_end(&job);
    }
    else if (estop_active && tick_reached(now, next_estop))
    {
      const job_t job = job_begin(H7_STAT_CAN_TX, tick_to_cycles(next_estop));

      burn_us(C_CAN_US);
      send_estop(release, false);
      next_estop += (TickType_t)ESTOP_TICKS;
      job_end(&job);
    }
    else
    {
      TickType_t wait = next_slot - now;

      if (estop_active && ((next_estop - now) < wait))
      {
        wait = next_estop - now;
      }
      s_can_wake = now + wait;
      (void)ulTaskNotifyTake(pdTRUE, wait); /* L'attesa a tempo resta come riserva. */
    }
  }
}

void task_sensors_fn(void *argument)
{
  TickType_t wake = 0U;

  (void)argument;
  task_register(H7_STAT_SENSORS);
  (void)xTaskDelayUntil(&wake, (TickType_t)START_TICK);
  for (uint32_t i = 0U; i < H7_RTSA_TASKS; i++)
  {
    require((s_task[i] != NULL) || (i == (uint32_t)H7_STAT_SD));
  }
  TIM7->CR1 = TIM_CR1_CEN;

  for (;;)
  {
    const uint32_t release = tick_to_cycles(wake);
    const job_t job = job_begin(H7_STAT_SENSORS, release);

    sequence_step();
    taskENTER_CRITICAL();
    s_cycle_seq++;
    s_cycle_cyc = release;
    taskEXIT_CRITICAL();

    burn_us((g_h7_rtsa.phase == (uint32_t)H7_PHASE_MISS_3) ? C_OVERRUN_US : C_SENSORS_US);
    job_end(&job);
    (void)xTaskNotifyGive(s_task[H7_STAT_SUPERVISION]);
    (void)xTaskDelayUntil(&wake, (TickType_t)CYCLE_TICKS);
  }
}

void task_supervision_fn(void *argument)
{
  (void)argument;
  task_register(H7_STAT_SUPERVISION);
  for (;;)
  {
    uint32_t seq;
    bool degraded;
    job_t job;

    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    seq = s_cycle_seq;
    job = job_begin(H7_STAT_SUPERVISION, s_cycle_cyc);
    degraded = (g_h7_rtsa.phase == (uint32_t)H7_PHASE_DEGRADED);

    if (!in_stop())
    {
      (void)xEventGroupClearBits(s_mode, degraded ? MODE_NORMAL : MODE_DEGRADED);
      (void)xEventGroupSetBits(s_mode, degraded ? MODE_DEGRADED : MODE_NORMAL);
    }
#if (H7_RTSA_REAL >= 1)
    h7_rtsa_modules_supervision(g_h7_rtsa.phase);
#else
    burn_us(C_SUPERV_US - C_COPY_US);
#endif

    if ((g_h7_rtsa.phase == (uint32_t)H7_PHASE_FAULT_STOP) && (!in_stop()))
    {
      /* task_stop ha priorita' piu' alta: qui sotto lo stop e' gia' attivo. */
      request_send(&s_req_fault, H7_STAT_STOP, cycles_now());
    }
    if (degraded && (!in_stop()))
    {
      burn_us(C_COPY_US);
      job_end(&job);
      (void)xTaskNotifyGive(s_task[H7_STAT_DEGRADED]);
    }
    else
    {
      command_publish(0.25F, seq);
      job_end(&job);
    }
  }
}

void task_degraded_fn(void *argument)
{
  (void)argument;
  task_register(H7_STAT_DEGRADED);
  for (;;)
  {
    (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    {
      const uint32_t seq = s_cycle_seq;
      const job_t job = job_begin(H7_STAT_DEGRADED, s_cycle_cyc);

      burn_us(C_DEGRADED_US - C_COPY_US);
      command_publish(0.10F, seq); /* Se nel frattempo e' arrivato lo stop scrive zero. */
      job_end(&job);
    }
  }
}

void task_tof_fn(void *argument)
{
  (void)argument;
  task_register(H7_STAT_TOF);
  for (;;)
  {
    uint32_t release = 0U;
    const uint32_t woken = ulTaskNotifyTake(pdTRUE, (TickType_t)TOF_LOST_TICKS);

    if (request_take(&s_req_tof, &release))
    {
      const job_t job = job_begin(H7_STAT_TOF, release);

#if (H7_RTSA_REAL >= 2)
      h7_rtsa_modules_tof();
#else
      burn_us(C_TOF_US);
#endif
      job_end(&job);
    }
    else if ((woken == 0U) && (g_h7_rtsa.phase < H7_RTSA_PHASES))
    {
      counters()->tof_timeouts++;
    }
    else
    {
      /* Notifica gia' servita. */
    }
  }
}

void task_uart_fn(void *argument)
{
  (void)argument;
  task_register(H7_STAT_UART);
  for (;;)
  {
    const TickType_t expiry = xTaskGetTickCount() + (TickType_t)UART_TICKS;
    const uint32_t woken = ulTaskNotifyTake(pdTRUE, (TickType_t)UART_TICKS);
    uint32_t release = 0U;
    const bool received = request_take(&s_req_uart, &release);

    if (received || (woken == 0U))
    {
      const job_t job = job_begin(H7_STAT_UART, received ? release : tick_to_cycles(expiry));

      burn_us(C_UART_US);
      job_end(&job);
    }
  }
}

/* Il watchdog si ricarica solo se la catena e task_can hanno girato, anche in STOP. */
static void watchdog_step(void)
{
  uint32_t alive = s_alive[H7_STAT_CAN_RX] & s_alive[H7_STAT_CAN_TX] &
                   s_alive[H7_STAT_SENSORS] & s_alive[H7_STAT_SUPERVISION];

  if ((xEventGroupGetBits(s_mode) & MODE_DEGRADED) != 0U)
  {
    alive &= s_alive[H7_STAT_DEGRADED];
  }
  if (alive != 0U)
  {
    for (uint32_t i = 0U; i < H7_RTSA_STATS; i++)
    {
      s_alive[i] = 0U;
    }
    counters()->wdg_refresh++;
  }
}

static void finish(void)
{
  const uint32_t last = (uint32_t)H7_PHASE_MISS_3;

  for (uint32_t i = 0U; i < H7_RTSA_TASKS; i++)
  {
    if (s_task[i] != NULL)
    {
      g_h7_rtsa.stack_free_words[i] = (uint32_t)uxTaskGetStackHighWaterMark(s_task[i]);
    }
  }
  if (g_h7_rtsa.count[last].inhibits != 0U)
  {
    /* Finora conteneva il totale al momento del silenzio. */
    g_h7_rtsa.count[last].tx_after_inhibit =
      tx_total(last) - g_h7_rtsa.count[last].tx_after_inhibit;
  }
  g_h7_rtsa.fail_mask = evaluate();
  g_h7_rtsa.done = 1U;
  show_led(GPIO_PIN_SET, (g_h7_rtsa.fail_mask == 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET,
           (g_h7_rtsa.fail_mask == 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void task_diag_fn(void *argument)
{
  TickType_t wake = 0U;

  (void)argument;
  task_register(H7_STAT_DIAG);
  show_led(GPIO_PIN_RESET, GPIO_PIN_SET, GPIO_PIN_SET); /* Giallo: prova in corso. */
  (void)xTaskDelayUntil(&wake, (TickType_t)START_TICK);

  for (;;)
  {
    if (g_h7_rtsa.phase < H7_RTSA_PHASES)
    {
      const job_t job = job_begin(H7_STAT_DIAG, tick_to_cycles(wake));

      watchdog_step();
      if (!in_stop())
      {
        burn_us(C_DIAG_US);
      }
      job_end(&job);
    }
    else if (g_h7_rtsa.done == 0U)
    {
      finish();
    }
    else
    {
      /* Prova finita: i risultati restano fermi in g_h7_rtsa. */
    }
    (void)xTaskDelayUntil(&wake, (TickType_t)DIAG_TICKS);
  }
}

#if (H7_ENABLE_SD_DEDICATED == 1)
static void task_sd_fn(void *argument)
{
  TickType_t wake = 0U;
  bool last_line_done = false;

  (void)argument;
  task_register(H7_STAT_SD);
  (void)xTaskDelayUntil(&wake, (TickType_t)START_TICK);
  for (;;)
  {
    const job_t job = job_begin(H7_STAT_SD, tick_to_cycles(wake));
    const bool stopped = in_stop();

    if ((!stopped) || (!last_line_done)) /* In STOP solo l'ultima riga. */
    {
      burn_us(C_SD_US);
    }
    last_line_done = stopped;
    job_end(&job);
    (void)xTaskDelayUntil(&wake, (TickType_t)SD_TICKS);
  }
}
#endif

/* --- Generatore degli eventi --------------------------------------------------------------- */

void TIM7_IRQHandler(void)
{
  static uint32_t fires = 0U;
  BaseType_t wake = pdFALSE;
  /* CNT riparte da 0 all'evento: tolto il ritardo d'ingresso resta l'istante vero. */
  const uint32_t release = cycles_now() - (TIM7->CNT * s_cyc_per_us);

  TIM7->SR = 0U;
  fires++;
  request_set(&s_req_rx, release);
  vTaskNotifyGiveFromISR(s_task[H7_STAT_CAN_RX], &wake);
#if (H7_RTSA_STOP_SYNC == 1)
  if ((g_h7_rtsa.phase == (uint32_t)H7_PHASE_FAULT_STOP) && ((fires % GEN_STOP_DIV) == 0U))
  {
    request_set(&s_req_fault, release);
    vTaskNotifyGiveFromISR(s_task[H7_STAT_STOP], &wake);
  }
#endif
  if ((fires % GEN_TOF_DIV) == 0U)
  {
    request_set(&s_req_tof, release);
    vTaskNotifyGiveFromISR(s_task[H7_STAT_TOF], &wake);
  }
  if ((fires % GEN_UART_DIV) == 0U)
  {
    request_set(&s_req_uart, release);
    vTaskNotifyGiveFromISR(s_task[H7_STAT_UART], &wake);
  }
  if (wake != pdFALSE)
  {
    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk; /* Come portYIELD_FROM_ISR, senza le sue costanti. */
  }
  __DSB(); /* L'azzeramento di SR deve arrivare al timer prima dell'uscita. */
  __ISB();
}

static void generator_init(void)
{
  /* APB1 e' diviso, quindi il timer va al doppio di PCLK1 (come TIM6 per la HAL). */
  const uint32_t timer_hz = 2U * HAL_RCC_GetPCLK1Freq();

  __HAL_RCC_TIM7_CLK_ENABLE();
  TIM7->PSC = (timer_hz / 1000000U) - 1U;
  TIM7->ARR = GEN_PERIOD_US - 1U;
  TIM7->EGR = TIM_EGR_UG;
  TIM7->SR = 0U;
  TIM7->DIER = TIM_DIER_UIE;
  HAL_NVIC_SetPriority(TIM7_IRQn, GEN_IRQ_PRIO, 0U);
  HAL_NVIC_EnableIRQ(TIM7_IRQn);
}

void h7_rtsa_init(void)
{
  static StaticEventGroup_t s_mode_buf;
  static StaticSemaphore_t s_mutex_buf;
#if (H7_ENABLE_SD_DEDICATED == 1)
  static StaticTask_t s_sd_tcb;
  static StackType_t s_sd_stack[SD_STACK_WORDS];
#endif

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55U;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  s_cyc_per_us = SystemCoreClock / 1000000U;
  g_h7_rtsa.magic = H7_RTSA_MAGIC;
  g_h7_rtsa.phases = H7_RTSA_PHASES;
  g_h7_rtsa.stats = H7_RTSA_STATS;
  g_h7_rtsa.cyc_per_us = s_cyc_per_us;
  for (uint32_t i = 0U; i < H7_RTSA_STATS; i++)
  {
    g_h7_rtsa.deadline_us[i] = DEADLINE_US[i];
  }
  calibrate();
#if (H7_RTSA_REAL >= 1)
  h7_rtsa_modules_init();
#endif

  s_mode = xEventGroupCreateStatic(&s_mode_buf);
  s_mutex = xSemaphoreCreateMutexStatic(&s_mutex_buf);
  require((s_mode != NULL) && (s_mutex != NULL));

#if (H7_ENABLE_SD_DEDICATED == 1)
  (void)xTaskCreateStatic(task_sd_fn, "task_sd", SD_STACK_WORDS, NULL, (UBaseType_t)SD_PRIO,
                          s_sd_stack, &s_sd_tcb);
#endif
  generator_init();
}

#endif /* H7_RTSA_STUB == 1 */
