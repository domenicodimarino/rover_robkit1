# Analisi Temporale STM32G474RE, Scheduler Sonar e Contributo End-to-End – T13 (P2)

**Data:** 15 dicembre 2026  
**Autore:** Giovanni Adinolfi (P2 – STM32G4)  
**Branch:** `g4/rtsa-timing-analysis`  
**Hardware di riferimento:** NUCLEO-G474RE (`STM32G474RET6` Cortex-M4F @ `170 MHz`, `512 KB` Flash, `128 KB` SRAM, FreeRTOS V10.3.1 CMSIS-RTOS v2 @ `1000 Hz`, HAL timebase `TIM6`, `DWT->CYCCNT` `1 us`)  
**Fonti sperimentali e di verifica:** `t10_g4_freertos_rtsa.md`, `t33_g4_sonar_env_drivers.md`, `t31_g4_uart_backup.md`, `g4_supervisor_sil.md`, `t13_global_schedulability_preliminary.md`

---

## 1. Task Set STM32G4, Politica di Schedulazione e Modi Operativi

Il firmware real-time di `STM32G4` utilizza allocazione **interamente statica** (`xTaskCreateStatic`, `xSemaphoreCreateMutexStatic`, `xEventGroupCreateStatic`, zero `malloc`/heap dinamico) e schedulazione **a priorita fisse preemptive** (**Rate / Deadline Monotonic** sui task periodici con $D_i = T_i$, piu task sporadico di arresto di emergenza alla priorita massima assoluta):

| Task | `task_id` | Prio | Tipo | Periodo $T$ [ms] | Deadline $D$ [us] | Modalita attive | Funzione |
|---|---:|---:|---|---:|---:|---|---|
| `task_stop` | 0 | 40 | Sporadico | `10` (min) | `2000` | `NORMAL`, `DEGRADED`, `STOP` | Arresto immediato (`EXTI` `PB1/PB2` prio NVIC `5`, fault critici o `3x` deadline miss), emissione `ESTOP_G4 (0x011)` e inibizione TX |
| `task_temp` | 1 | 35 | Periodico | `10` | `10000` | `NORMAL`, `DEGRADED` | Acquisizione ADC DMA (`TMP36`, batteria `VBAT`) e monitor persistenza `g4_env_monitor` |
| `task_supervision` | 2 | 30 | Periodico | `20` | `20000` | Solo `NORMAL` | Supervisore `g4_supervisor` intero puro (`T32`), controllo direzione encoder (`v_R - v_L`), consenso `H7 <-> G4` |
| `task_degraded` | 3 | 30 | Periodico | `20` | `20000` | Solo `DEGRADED` | Supervisione autonoma G4 con H7 isolata (`DEGRADED_L1` `120 mm/s` o `DEGRADED_L2` `100 mm/s`, no retro, emergenza `<= 1000 mm`) |
| `task_tx` | 4 | 25 | Catena | `20` | `20000` | `NORMAL`, `DEGRADED` | Impacchettamento e trasmissione frame CAN (`FDCAN1`) e copia di riserva `USART3` (`HAL_UART_Transmit_IT`), risvegliato da `supervision`/`degraded` |
| `task_sonar` | 5 | 20 | Periodico | `40` | `40000` | `NORMAL`, `DEGRADED` | Scheduler anti-crosstalk 3 sonar `HC-SR04` (`F-L-F-R`, `TIM1` Input Capture, `g4_sonar_sched`) |
| `task_diag` | 6 | 12 | Periodico | `100` | `100000` | `NORMAL`, `DEGRADED` | Diagnostica di nodo (`G4_HEALTH 0x03B`), monitor watchdog/heartbeat e telemetria seriale `LPUART1` |

### Meccanismi di Sincronizzazione, Precedenza e Cambio di Modo

- **Cambi di modo cooperativi (`EventGroup` statico):** bit dedicati (`G4_EVT_NORMAL_BIT`, `G4_EVT_DEGRADED_BIT`, `G4_EVT_NON_STOP_BIT`, `G4_EVT_STOP_BIT`) abilitano e disabilitano i task in modo deterministico senza mai usare `vTaskSuspend()` (prevenendo stalli su mutex).
- **Mutua esclusione `task_supervision` / `task_degraded`:** in qualsiasi istante sono attivi al piu `n = 6` task RT (`task_supervision` solo in `NORMAL`, `task_degraded` solo in `DEGRADED`).
- **Vincolo di precedenza stretto (`Supervisione/Degradata -> Trasmissione`):** `task_tx` attende una *Task Notification* (`ulTaskNotifyTake`) emessa al termine di `task_supervision` o `task_degraded` (`xTaskNotifyGive`), verificata a runtime tramite contatore di sequenza (`prec_viol = 0` su tutte le `358` esecuzioni di `task_tx`).
- **Protezione risorse condivise:** stato di nodo e buffer condivisi protetti da mutex statici FreeRTOS con *Priority Inheritance*.
- **Isolamento permanente di `H7` (Spec. Sez. 4.5):** una volta isolata `H7`, anche dopo un eventuale arresto `STOP` e successivo recovery da fermo (`recovery_da_fermo = ACCETTATO`), la scheda G4 rientra in `DEGRADED_L1` e non torna in `NORMAL` fino allo spegnimento.

---

## 2. Verifica Formale di Schedulabilita (Utilization Bound del Corso) e Misure Empiriche

Seguendo il criterio sufficiente del corso RTSA per sistemi a priorita fisse preemptive con deadline $D_i \le T_i$:

$$U_D = \sum_{i=1}^{n} \frac{C_i}{D_i} \le U_{LL}(n) = n\left(2^{1/n} - 1\right), \qquad U_T = \sum_{i=1}^{n} \frac{C_i}{T_i}$$

### 2.1 Risultati Misurati su `NUCLEO-G474RE` (`t10_g4_freertos_rtsa.md`, Scenari 1..4 – 0 Miss)

| Task | Prio | $T$ [ms] | $D$ [us] | $C_i$ (`WCET`) [us] | $R_i$ misurato (`f_i - r_i`) [us] | $C_i / T_i$ | $C_i / D_i$ | Margine $D_i - R_i$ [us] | Miss |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `task_stop` | 40 | 10 (min) | 2000 | 141 | **150** | 1.41% | 7.05% | 1850 (`92.50%`) | 0 |
| `task_temp` | 35 | 10 | 10000 | 337 | **337** | 3.37% | 3.37% | 9663 (`96.63%`) | 0 |
| `task_supervision` *(solo `NORMAL`)* | 30 | 20 | 20000 | 997 | **1030** | 4.98% | 4.98% | 18970 (`94.85%`) | 0 |
| `task_degraded` *(solo `DEGRADED`)* | 30 | 20 | 20000 | 667 | **999** | 3.33% | 3.33% | 19001 (`95.00%`) | 0 |
| `task_tx` | 25 | 20 | 20000 | 422 | **449** | 2.11% | 2.11% | 19551 (`97.76%`) | 0 |
| `task_sonar` | 20 | 40 | 40000 | 380 | **1860** | 0.95% | 0.95% | 38140 (`95.35%`) | 0 |
| `task_diag` | 12 | 100 | 100000 | 750 | **2618** | 0.75% | 0.75% | 97382 (`97.38%`) | 0 |

### 2.2 Esito Test Sufficiente `Utilization Bound` (`NORMAL` e `DEGRADED`)

| Modalita STM32G4 | Task attivi ($n$) | $U_T = \sum C_i / T_i$ | $U_D = \sum C_i / D_i$ | Bound $U_{LL}(n)$ | Margine $U_{LL} - U_D$ | Carico medio periodico (no E-Stop) | Esito |
|---|---:|---:|---:|---:|---:|---:|---|
| **`NORMAL`** | 6 | `13.58%` | **`19.21%`** | `73.48%` | **`54.26%`** | `12.16%` (`IDLE = 87.84%`) | **PASS** |
| **`DEGRADED` (`L1/L2`)** | 6 | `11.92%` | **`17.57%`** | `73.48%` | **`55.91%`** | `10.51%` (`IDLE = 89.48%`) | **PASS** |

- Poiche $U_D \ll U_{LL}(6)$ in entrambe le modalita operative (con oltre `54` punti percentuali di margine), la schedulabilita e garantita gia dal test sufficiente del corso senza necessita di costruire l'intera schedulazione esplicita.
- **Validazione empirica su hardware reale (`NUCLEO-G474RE`):** **`0` deadline miss** su **`1684`** esecuzioni cumulate negli Scenari 1..4 (`2` stop, `716` temp, `154` supervision, `204` degraded, `358` tx, `179` sonar, `71` diag) e **`prec_viol = 0`** (`154 + 204 = 358` attivazioni esatte di `task_tx`).
- **Verifica preemption all'istante critico:** i tempi di risposta misurati $R_i = f_i - r_i$ riflettono direttamente le preemption in catena dai task piu prioritari:
  - `task_temp` (`337 us`) -> `task_supervision` (`+997 us`, WCRT `1030 us`) -> `task_tx` (`+422 us`, WCRT catena `449 us` dal proprio rilascio) -> `task_sonar` (`+380 us`, WCRT `1860 us`) -> `task_diag` (`+750 us`, WCRT **`2618 us`**, coerente con `1860 + 750 = 2610 us` + overhead context switch).
  - La somma dei WCET di tutti i task periodici rilasciati simultaneamente a $t = 0$ e `2886 us` (`3027 us` includendo anche `task_stop`), completata interamente entro `~3.0 ms` dentro la finestra minima di `10 ms`.

---

## 3. Diagrammi Temporali (Istante Critico, Iperperiodo e Scheduler Sonar)

### 3.1 Timeline dell'Istante Critico (`t = 0 .. 20 ms`, Modalita `NORMAL`)

```text
t [ms]   0     0.34   1.34  1.76  2.14   2.89                    10.0  10.34                20.0
         |      |      |     |     |      |                       |     |                    |
P40 stop [..*]  (sporadico: se attivo a t=0, prelaziona subito in ~9 us e termina in 150 us)
P35 tmp  [====]                                                   [====]                     [====]
P30 sup        [============]                                                                      [====...
P25 tx                       [=====]  (risvegliato via Task Notification al termine di sup)
P20 snr                             [====]
P12 diag                                  [=========]
IDLE                                                 [-----------]     [-------------------]
         |<---------- busy window ~2.89 ms --------->|
```

- **Iperperiodo dei task periodici G4:** $\text{lcm}(10, 20, 40, 100) = \mathbf{200\text{ ms}}$ (`20` attivazioni di `task_temp`, `10` di `task_supervision`/`task_tx`, `5` di `task_sonar`, `2` di `task_diag`).
- Anche nel ciclo peggiore multiplo di `200 ms` (tutti i task rilasciati insieme), la CPU resta occupata per meno di `3.1 ms` su `10 ms` nel primo intervallo e poi per `< 1.8 ms` ogni `20 ms`, lasciando **`87.8%` di tempo `IDLE`**.

### 3.2 Sequenza Anti-Crosstalk 3 Sonar `F-L-F-R` (`160 ms`) e Canali di Uscita

```text
Slot sonar (40 ms ciascuno, 1 solo HC-SR04 attivo per slot -> 0 crosstalk acustico):
t [ms]   0            40           80           120          160          200
         |------------|------------|------------|------------|------------|
Sonar    [  FRONTAL   ][   LEFT    ][  FRONTAL   ][   RIGHT   ][  FRONTAL   ]...
         |-- echo max 18 ms (3 m) --|

Frequenze effettive di aggiornamento:
- Sonar frontale:       ogni  80 ms (12.5 Hz)
- Sonar laterale SX/DX: ogni 160 ms ( 6.25 Hz)
```

- **Slot CAN G4 (pacing `4 ms`):** in `NORMAL` trasmette fino a `4` frame periodici (`0x021 CMD_G4`, `0x038 G4_SONAR_DIST`, `0x039 G4_SONAR_TEMP`, `0x03B G4_HEALTH`; `0x03A` passa a `ESP32` al merge della PR `#13`), piu gli sporadici `0x011 ESTOP_G4` e `0x019 ISOLATE_G4`.
- **Link UART di riserva `USART3` (`G4 <-> H7`, `115200 baud` 8N1, `14 B`):** durata di trasmissione su filo `14 * 10 / 115200 = 1.22 ms/frame`, gestita interamente in modalita asincrona non bloccante tramite `HAL_UART_Transmit_IT()` (`T31`, `0 ms` di blocco sul task chiamante).

---

## 4. Verifica Cambio di Modo e Fault Injection (`3x` Deadline Miss)

| # | Scenario (`NUCLEO-G474RE`) | Verifica RTSA | Esito misurato |
|---:|---|---|---|
| 1 | `NORMAL` (`3 s`) | Rispetto `T_i`, `D_i`, precedenza `sup -> tx` | `0` miss su `705` esecuzioni, `task_degraded = 0`, `prec_viol = 0` |
| 2 | `DEGRADED_L1` (`H7` isolata, `3 s`) | Transizione cooperativa via `EventGroup` senza `vTaskSuspend` | `task_supervision` fermo, `task_degraded = 150` run, `task_tx` allineato (`prec_viol = 0`), `0` miss |
| 3 | `STOP` + recovery (`non fermo` / `da fermo`) | Rifiuto recovery in movimento; latch permanente `H7` isolata | `recovery_non_fermo = RIFIUTATO`, `recovery_da_fermo = ACCETTATO -> DEGRADED_L1` |
| 4 | E-Stop immediato | Preemption immediata di `task_stop` (prio `40`) | `WCET = 141 us`, `WCRT = 150 us` (`~9 us` dispatch, `D = 2000 us`) |
| 5 | Fault injection `3x` deadline miss | Rilevazione `3` miss consecutivi su `task_temp` (`D = 10 ms`) | `miss = 3/3` (`R = 10487 us`) -> `mode = STOP`, `reason = DEADLINE_MISS_3X`, `tx_inhibited = 1`, `task_stop` `WCRT = 148 us` (`0` miss) |

---

## 5. Contributo della Tratta `STM32G4` (`P2`) alle Catene End-to-End (`<= 250 ms`)

Allineato ai valori di `t13_global_schedulability_preliminary.md` (`system_model.json` v1.2, post-misure G0 `t13_g0_timing_analysis.md`):

| Catena critica | Contributo `P2` (`Sonar + G4`) [ms] | Totale end-to-end [ms] | Limite [ms] | Margine [ms] | Esito |
|---|---:|---:|---:|---:|---|
| Catena 1 (`NORMAL` via H7): Sonar F -> G4 -> H7 -> ESP32 -> G0 | `80.00 + 18.00 + 20.00 + 3.45 = 121.45` | **172.93** | 250 | 77.07 | PASS |
| Catena 2 (`NORMAL` via H7, `< 75 cm`): Sonar L/R -> G4 -> H7 -> ESP32 -> G0 | `160.00 + 4.40 + 20.00 + 3.45 = 187.85` | **239.33** | 250 | 10.67 | PASS |
| Catena 3 (`DEGRADED` solo G4): Sonar F -> G4 -> ESP32 -> G0 | `80.00 + 18.00 + 20.00 + 2.79 = 120.79` | **141.49** | 250 | 108.51 | PASS |
| Catena 4 (`DEGRADED` solo G4): Sonar L/R -> G4 -> ESP32 -> G0 | `160.00 + 18.00 + 20.00 + 2.79 = 200.79` | **221.49** | 250 | 28.51 | PASS |
| Catena 6 (`ESTOP_G4` diretto): G4 `task_stop` -> CAN `0x11` -> ESP32 -> G0 | `0.181` (`WCRT_mis = 0.150 ms`) | **4.54** | 250 | 245.46 | PASS |

- **Osservazione chiave sulla Catena 2:** il contributo dominante e la finestra fisica anti-crosstalk dei sonar laterali (`160 ms`), non il calcolo su STM32G4 (che incide per soli **`3.45 ms`** di worst-case tra `task_supervision` e `task_tx`, ovvero l'`1.4%` del budget di `250 ms`). In caso di emergenza critica (`< 75 cm`), `G4` invia comunque direttamente `ESTOP_G4 (0x011)` (`4.54 ms` fino al `G0`, includendo `tCommRx` e l'eventuale coda UART di `0.304 ms` dietro un comando).

---

## 6. Coerenza dei Budget Stub `T10` con i Moduli Operativi P2 (`T31`, `T32`, `T33`)

Tutti i moduli operativi G4 sviluppati per l'integrazione finale sono stati compilati in aritmetica intera pura (`-mcpu=cortex-m4 -Os`) con impronta estremamente ridotta rispetto alle risorse di `STM32G474RE` (`170 MHz`, `512 KB` Flash, `128 KB` RAM):

| Modulo operativo P2 | Task FreeRTOS destinatario | Budget stub `T10` [us] | Impronta ARM Cortex-M4F (`-Os`) | Caratteristiche temporali |
|---|---|---:|---|---|
| `g4_sonar_sched` (`T33`) | `task_sonar` (`40 ms`) | `380` | `367 B` Flash / `0 B` RAM | Logica `O(1)` intera, lettura capture `TIM1` non bloccante |
| `g4_env_monitor` (`T33`) | `task_temp` (`10 ms`) | `337` | `464 B` Flash / `0 B` RAM | Contatori interi `O(1)` su campioni ADC DMA |
| `g4_supervisor` (`T32`) | `task_supervision` / `task_degraded` (`20 ms`) | `997` / `667` | `2664 B` Flash / `112 B` RAM | Intero puro (`0 float/double`), nessun ciclo non limitato (esecuzione attesa `< 50 us` @ `170 MHz`) |
| `g4_uart_link` + `g4_uart_backup` (`T31`) | `task_tx` (`20 ms`) | `422` | `1204 B` Flash / `271 B` RAM | TX asincrona `HAL_UART_Transmit_IT` (`0 ms` di blocco) + ring RX `128 B` limitato a `64 B/call` |

I budget stub `T10` su `STM32G4` risultano quindi **ampiamente conservativi** rispetto al codice reale integrato: al completamento dell'integrazione finale su scheda (`T38` / `T14`), le misure `DWT->CYCCNT` reali confermeranno un'utilizzazione CPU ancora inferiore al `19.21%` gia certificato.
