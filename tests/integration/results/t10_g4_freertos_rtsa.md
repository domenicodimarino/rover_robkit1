# Evidenze Validazione Empirica RTSA – T10 (STM32G474RE)

**Data prova:** 10 dicembre 2026  
**Autore:** Giovanni Adinolfi (P2 – STM32G4)  
**Branch:** `g4/freertos-t10`  
**Hardware:** NUCLEO-G474RE (STM32G474RET6 Cortex-M4F @ 170 MHz, 128 KB SRAM, FreeRTOS V10.3.1 CMSIS-RTOS v2 @ `1000 Hz`, HAL timebase `TIM6`, `LPUART1` @ `115200 baud`)  
**Verifiche statiche e unit test:** `tests/unit` = **24/24 PASS** · `tests/unit/g4` = **107/107 PASS** · `cppcheck --addon=misra` su tutti i moduli `App/` = **0 violazioni** · `arm-none-eabi-gcc` (`-Wall -Wextra -Werror`) = **0 errori, 0 warning**

---

## 1. Architettura del Task Set e Politica di Schedulazione

- **Task set real-time (7 task RT + 1 runner scenari di validazione):** tutti allocati **staticamente** (`xTaskCreateStatic`, `xSemaphoreCreateMutexStatic`, `xEventGroupCreateStatic`, zero allocazioni dinamiche su heap).
- **Politica di schedulazione:** **Rate Monotonic** sui task periodici ($D_i = T_i$, priorità crescente al diminuire del periodo) + task sporadico di emergenza `task_stop` alla priorità massima assoluta (`40`).
- **Sincronizzazione, precedenze e cambi di modo:**
  - `EventGroup` cooperativo (`G4_EVT_NORMAL_BIT`, `G4_EVT_DEGRADED_BIT`, `G4_EVT_NON_STOP_BIT`, `G4_EVT_STOP_BIT`) per abilitare/disabilitare i task senza mai usare `vTaskSuspend()`.
  - `task_supervision` (`NORMAL`) e `task_degraded` (`DEGRADED_L1/L2`) sono mutualmente esclusivi e risvegliano `task_tx` tramite **Task Notification** (`xTaskNotifyGive` / `ulTaskNotifyTake`), garantendo la precedenza stretta `Supervisione/Degradata -> Trasmissione` verificata anche da contatore di sequenza (`prec_viol`).
  - `task_stop` risvegliabile sia da ISR `EXTI` pulsanti (`PB1` `BTN_ESTOP`, `PB2` `BTN_STOP`, priorità NVIC `5`) sia da software (fault o 3 deadline miss consecutivi).
  - Timestamp monotono a risoluzione `1 us` basato su `DWT->CYCCNT` con accumulatore `uint64_t` (immune al wrap-around a ~25,26 s a 170 MHz e senza mai azzerare `DWT->CYCCNT`).
  - Stub computazionali calibrati in cicli CPU (così le preemption da parte di task a priorità più alta si riflettono realisticamente nei WCRT misurati).
  - Output seriale `LPUART1` formattato senza `<stdio.h>` (conformità MISRA-C Rule 20.9 / 21.6) con righe CSV conformi a `docs/specs/log_format.md` Sez. 3.5 (`board_id = 2`).

---

## 2. Tabella WCET / WCRT Misurati su NUCLEO-G474RE (Scenari 1..4 – 0 Miss)

| Task | `task_id` | Prio | Periodo $T$ [ms] | Deadline $D$ [us] | Runs | Min [us] | Avg [us] | WCET [us] | WCRT [us] | Miss | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `task_stop` | 0 | 40 | 10 (min) | 2000 | 2 | 141 | 141 | 141 | **150** | 0 | PASS |
| `task_joy_temp` | 1 | 35 | 10 | 10000 | 716 | 336 | 336 | 337 | **337** | 0 | PASS |
| `task_supervision` | 2 | 30 | 20 | 20000 | 154 | 997 | 997 | 997 | **1030** | 0 | PASS |
| `task_degraded` | 3 | 30 | 20 | 20000 | 204 | 665 | 665 | 667 | **999** | 0 | PASS |
| `task_tx` | 4 | 25 | 20 (catena) | 20000 | 358 | 416 | 419 | 422 | **449** | 0 | PASS |
| `task_sonar` | 5 | 20 | 40 | 40000 | 179 | 375 | 377 | 380 | **1860** | 0 | PASS |
| `task_diag` | 6 | 12 | 100 | 100000 | 71 | 745 | 749 | 750 | **2618** | 0 | PASS |

- **Coerenza precedenze `Supervisione/Degradata -> Trasmissione`:** `154 + 204 = 358` esecuzioni esatte di `task_tx`, **`prec_viol = 0`**.
- **Utilizzazione CPU misurata su G4 in `NORMAL`:**
  $$U_{\text{G4,mis}} = \frac{0.141}{10} + \frac{0.337}{10} + \frac{0.997}{20} + \frac{0.422}{20} + \frac{0.380}{40} + \frac{0.750}{100} \approx \mathbf{13.57\%} \ll U_{LL}(6) = 73.48\%$$
- **Coerenza Response Time Analysis (RTA):** i WCRT crescenti con il decrescere della priorità (`337 us` → `1030 us` → `1860 us` → `2618 us`) riflettono esattamente la somma delle interferenze dei task più prioritari agli istanti critici (es. `1860 + 750 = 2610 us` ≈ `2618 us` su `task_diag`).

---

## 3. Verifica Scenari di Cambio Modo e Fault Injection

| # | Scenario | Comportamento atteso | Risultato misurato su NUCLEO-G474RE | Esito |
|---:|---|---|---|---|
| 1 | `NORMAL` (`3 s`) | 0 miss, `task_degraded = 0`, `prec_viol = 0` | `300` joy, `150` sup, `0` deg, `150` tx, `75` sonar, `30` diag · `0` miss · `prec_viol = 0` | PASS |
| 2 | `DEGRADED_L1` (H7 isolata, `3 s`) | Switch `supervision -> degraded`, `prec_viol = 0`, 0 miss | `task_supervision` fermo, `task_degraded = 150` run, `task_tx = 304` (`154+150`), `0` miss | PASS |
| 3a | `STOP` + recovery non fermo | Rifiutato | `recovery_non_fermo = RIFIUTATO` | PASS |
| 3b | Recovery da fermo con H7 isolata | Accettato, resta in `DEGRADED_L1` (Spec. Sez. 4.5) | `recovery_da_fermo = ACCETTATO`, `mode_dopo_ripresa = DEGRADED_L1` | PASS |
| 4 | E-Stop immediato | Preemption immediata, `WCRT << 2000 us` | `task_stop` WCET `141 us`, WCRT **`150 us`** (~`9 us` overhead dispatch) | PASS |
| 5 | Fault injection `3x` deadline miss | Carico extra su `task_joy_temp` (`D = 10 ms`) → `3` miss consecutivi → `STOP` + `tx_inhibited = 1` | `task_joy_temp` WCET `10259 us`, WCRT `10487 us`, `miss = 3/3` → `mode = STOP`, `reason = DEADLINE_MISS_3X`, `tx_inhibited = 1`, `task_stop` WCRT `148 us` (`0` miss) | PASS |

---

## 4. Log Seriale Completo (`LPUART1`, `115200 baud`)

```text
t_ms,board_id,task_id,release_us,start_us,finish_us,exec_us,resp_us,deadline_us,missed
# --- SCENARIO 1 - NORMAL (3s) (prec_viol=0) ---
# task_stop runs=0 min=0 avg=0 wcet=0 wcrt=0 miss=0 max_cons=0
# task_joy_temp runs=300 min=336 avg=336 wcet=337 wcrt=337 miss=0 max_cons=0
3011,2,1,3016545,3016545,3016881,336,336,10000,0
# task_supervision runs=150 min=997 avg=997 wcet=997 wcrt=1030 miss=0 max_cons=0
3012,2,2,3016871,3016904,3017901,997,1030,20000,0
# task_degraded runs=0 min=0 avg=0 wcet=0 wcrt=0 miss=0 max_cons=0
# task_tx runs=150 min=416 avg=416 wcet=417 wcrt=445 miss=0 max_cons=0
3012,2,4,3017901,3017929,3018346,417,445,20000,0
# task_sonar runs=75 min=379 avg=379 wcet=380 wcrt=1860 miss=0 max_cons=0
3013,2,5,3016882,3018362,3018742,380,1860,40000,0
# task_diag runs=30 min=745 avg=747 wcet=750 wcrt=2618 miss=0 max_cons=0
3013,2,6,3016893,3018766,3019511,745,2618,100000,0
# --- SCENARIO 2 - DEGRADED_L1 (H7 isolata, 3s) (prec_viol=0) ---
# task_stop runs=0 min=0 avg=0 wcet=0 wcrt=0 miss=0 max_cons=0
# task_joy_temp runs=608 min=336 avg=336 wcet=337 wcrt=337 miss=0 max_cons=0
6091,2,1,6096540,6096540,6096877,337,337,10000,0
# task_supervision runs=154 min=997 avg=997 wcet=997 wcrt=1030 miss=0 max_cons=0
3092,2,2,3096871,3096901,3097898,997,1027,20000,0
# task_degraded runs=150 min=665 avg=665 wcet=666 wcrt=666 miss=0 max_cons=0
6093,2,3,6098541,6098541,6099207,666,666,20000,0
# task_tx runs=304 min=416 avg=418 wcet=422 wcrt=449 miss=0 max_cons=0
6094,2,4,6099207,6099234,6099655,421,448,20000,0
# task_sonar runs=152 min=375 avg=377 wcet=380 wcrt=1860 miss=0 max_cons=0
6091,2,5,6096882,6096902,6097277,375,395,40000,0
# task_diag runs=60 min=745 avg=748 wcet=750 wcrt=2618 miss=0 max_cons=0
6012,2,6,6016893,6017302,6018052,750,1159,100000,0
# SCENARIO 3 recovery_non_fermo=RIFIUTATO recovery_da_fermo=ACCETTATO mode_dopo_ripresa=DEGRADED_L1
# --- SCENARI 1..4 - CUMULATIVO 0 MISS (prec_viol=0) ---
# task_stop runs=2 min=141 avg=141 wcet=141 wcrt=150 miss=0 max_cons=0
8187,2,0,8192533,8192542,8192683,141,150,2000,0
# task_joy_temp runs=716 min=336 avg=336 wcet=337 wcrt=337 miss=0 max_cons=0
8179,2,1,8184543,8184543,8184880,337,337,10000,0
# task_supervision runs=154 min=997 avg=997 wcet=997 wcrt=1030 miss=0 max_cons=0
3092,2,2,3096871,3096901,3097898,997,1027,20000,0
# task_degraded runs=204 min=665 avg=665 wcet=667 wcrt=999 miss=0 max_cons=0
8180,2,3,8184570,8184903,8185569,666,999,20000,0
# task_tx runs=358 min=416 avg=419 wcet=422 wcrt=449 miss=0 max_cons=0
8180,2,4,8185569,8185596,8186016,420,447,20000,0
# task_sonar runs=179 min=375 avg=377 wcet=380 wcrt=1860 miss=0 max_cons=0
8180,2,5,8184581,8186032,8186407,375,1826,40000,0
# task_diag runs=71 min=745 avg=749 wcet=750 wcrt=2618 miss=0 max_cons=0
8181,2,6,8184593,8186431,8187181,750,2588,100000,0
# SCENARIO 5 fault_3x_miss mode=STOP reason=DEADLINE_MISS_3X tx_inhibited=1
# --- REPORT FINALE CUMULATIVO (Scenari 1..5) (prec_viol=0) ---
# task_stop runs=3 min=139 avg=140 wcet=141 wcrt=150 miss=0 max_cons=0
8808,2,0,8814358,8814367,8814506,139,148,2000,0
# task_joy_temp runs=719 min=336 avg=377 wcet=10259 wcrt=10487 miss=3 max_cons=3
8808,2,1,8803865,8804095,8814352,10257,10487,10000,1
# task_supervision runs=154 min=997 avg=997 wcet=997 wcrt=1030 miss=0 max_cons=0
3092,2,2,3096871,3096901,3097898,997,1027,20000,0
# task_degraded runs=204 min=665 avg=665 wcet=667 wcrt=999 miss=0 max_cons=0
8180,2,3,8184570,8184903,8185569,666,999,20000,0
# task_tx runs=358 min=416 avg=419 wcet=422 wcrt=449 miss=0 max_cons=0
8180,2,4,8185569,8185596,8186016,420,447,20000,0
# task_sonar runs=179 min=375 avg=377 wcet=380 wcrt=1860 miss=0 max_cons=0
8180,2,5,8184581,8186032,8186407,375,1826,40000,0
# task_diag runs=71 min=745 avg=749 wcet=750 wcrt=2618 miss=0 max_cons=0
8181,2,6,8184593,8186431,8187181,750,2588,100000,0
# Suite RTSA G4 completata. Board in stato sicuro STOP.
```
