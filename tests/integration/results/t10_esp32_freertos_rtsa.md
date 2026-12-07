# Evidenze Validazione Empirica RTSA – T10 (ESP32-S3-N16R8)

**Data prova:** 7 dicembre 2026  
**Branch:** `esp32/freertos-t10`  
**Hardware:** ESP32-S3-N16R8 (16 MB Flash DIO, CPU 160 MHz, FreeRTOS `1000 Hz`, ESP-IDF v6.1.1)  
**Verifiche statiche:** `cppcheck --addon=misra --enable=all --check-level=exhaustive` = **0 violazioni** · `doxygen (WARN_AS_ERROR=YES)` = **0 warning**

---

## 1. Architettura del Task Set e Politica di Schedulazione

- **Partizionamento Dual-Core SMP:**
  - **Core 1 (`APP_CPU`)**: tutti i 5 task real-time allocati staticamente (`xTaskCreateStaticPinnedToCore`, zero `malloc`), schedulazione uniprocessore deterministica **Rate Monotonic (sui 4 task periodici, $T_i = D_i$) + task sporadico di emergenza (`task_estop`) a priorita massima (Priority-based Preemptive)**.
  - **Core 0 (`PRO_CPU`)**: `bridge_monitor` (priorita `5`, in `bridge_scenarios.c`) per l'iniezione automatica dei 5 scenari di test e il logging seriale (`ESP_LOGI` + `vTaskGetRunTimeStats`), senza interferire con Core 1.
- **Moduli firmware:** `board_io.{h,c}`, `bridge_mode.{h,c}`, `bridge_timing.{h,c}`, `bridge_tasks.{h,c}`, `bridge_scenarios.{h,c}`, `main.c`.
- **Sincronizzazione e Cambi di Modo:**
  - Mutex statico con *Priority Inheritance* (`xSemaphoreCreateMutexStatic`) sullo stato condiviso.
  - EventGroup statico (`xEventGroupCreateStatic`) per disabilitare in modo cooperativo i task non critici in `STOP` (nessun `vTaskSuspend()`).
  - Precedenze garantite tramite **Task Notifications**: `task_timeout` -> `task_degraded` (su failover H7 `150 ms`) e `task_timeout` / evento -> `task_estop` (su E-Stop, doppia avaria `200 ms` o `3` deadline miss consecutivi).

---

## 2. Tabella WCET / WCRT Misurati (Scenari 1..4 – Regime Nominale, Failover ed E-Stop)

| Task | Core | Prio | Periodo $T$ [ms] | Deadline $D$ [us] | Budget Stub [us] | Runs | Min [us] | Avg [us] | WCET [us] | WCRT [us] | Miss | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `task_estop` | 1 | 20 | 10 (min) | 2000 | 200 | 2 | 227 | 228 | 229 | 251 | 0 | PASS |
| `task_can_rx_fwd` | 1 | 18 | 4 | 4000 | 400 | 1895 | 407 | 417 | 436 | 890 | 0 | PASS |
| `task_timeout` | 1 | 15 | 10 | 10000 | 300 | 757 | 305 | 306 | 580 | 1189 | 0 | PASS |
| `task_degraded` | 1 | 12 | 20 | 20000 | 500 | 166 | 505 | 505 | 514 | 518 | 0 | PASS |
| `task_status` | 1 | 8 | 100 | 100000 | 600 | 74 | 604 | 604 | 621 | 1807 | 0 | PASS |

- **Utilizzazione osservata su Core 1:** ~`16%` in `NORMAL` (`IDLE1 = 84%`), ~`17%` in `DEGRADED` (`IDLE1 = 83%`), ampiamente sotto il bound di Liu & Layland $U_{LL}(4) \approx 75.7\%$ ($U_{LL}(5) \approx 74.3\%$).
- **Isolamento Core 0:** `IDLE0 = 95–96%`.
- **Inattivita in `NORMAL`:** `task_degraded` ha registrato `0` esecuzioni nello Scenario 1 (`NORMAL`).

---

## 3. Verifica Scenari di Cambio Modo e Fault Injection

| # | Scenario | Comportamento atteso | Risultato misurato | Esito |
|---:|---|---|---|---|
| 1 | `NORMAL` (3 s) | 0 miss, `task_degraded` = 0 run | 0 miss su tutti i task, `task_degraded` = 0 run, `IDLE1 = 84%` | PASS |
| 2 | Failover `H7 -> G4` | `NORMAL -> DEGRADED` in `150 +/- 10 ms`, attivazione `task_degraded` | Transizione in **`159 ms`**, `task_degraded` = 151 run (0 miss, WCRT `518 us`) | PASS |
| 3a | Doppia avaria `H7 + G4` | `DEGRADED -> STOP` in `~200 ms`, `motivo=DUAL_TIMEOUT` | Transizione in **`210 ms`**, `motivo=DUAL_TIMEOUT` | PASS |
| 3b | Recovery non valido (non fermo) | Rifiutato (`recovery_negati += 1`) | **RIFIUTATO** (`recovery_negati = 1`) | PASS |
| 3c | Recovery valido (fermo + operatore) | Accettato (`STOP -> NORMAL`) | **ACCETTATO** | PASS |
| 4 | CAN E-Stop diretto | Preemption immediata, `WCRT << 2000 us` | `task_estop` WCET `229 us`, WCRT **`251 us`** (~`22 us` overhead dispatch) | PASS |
| 5 | Fault injection deadline miss 3x | `+12000 us` su `task_timeout` -> 3 miss consecutivi -> `STOP` (`DEADLINE_MISS_3X`) | **`STOP` in `39 ms`**, `task_timeout` WCET `12306 us`, WCRT `17402 us`, Miss `3/3`, `task_can_rx_fwd` (prio 18) = **0 miss** | PASS |

---

## 4. Log Seriale Completo (Estratto da `idf.py monitor`)

```text
I (258) ESP32_BRIDGE: ESP32 Bridge avviato (FreeRTOS 1000 Hz) | CAN TX=4 RX=5 | UART1 TX=6 RX=7 @ 460800 baud
I (260) BRIDGE_SCENARIO: Avvio suite validazione temporale ESP32-S3 (Core 1 = RT, Core 0 = Monitor)
I (268) BRIDGE_SCENARIO: [1/5] SCENARIO NORMAL (3000 ms): H7 + G4 attivi, task_degraded inattivo
I (3277) BRIDGE_TIMING: ==================== SCENARIO 1 - NORMAL (3s) ====================
I (3277) BRIDGE_TIMING: Task            |  Tms |    D_us | Bud_us |  Runs | Min_us | Avg_us | WCET_us | WCRT_us | Miss | Cons
I (3285) BRIDGE_TIMING: task_estop      |   10 |    2000 |    200 |     0 |      0 |      0 |       0 |       0 |    0 |    0
I (3296) BRIDGE_TIMING: task_can_rx_fwd |    4 |    4000 |    400 |   752 |    419 |    420 |     436 |     436 |    0 |    0
I (3307) BRIDGE_TIMING: task_timeout    |   10 |   10000 |    300 |   300 |    305 |    306 |     313 |     597 |    0 |    0
I (3318) BRIDGE_TIMING: task_degraded   |   20 |   20000 |    500 |     0 |      0 |      0 |       0 |       0 |    0 |    0
I (3329) BRIDGE_TIMING: task_status     |  100 |  100000 |    600 |    30 |    604 |    604 |     621 |    1225 |    0 |    0
I (3341) BRIDGE_TIMING: --- FreeRTOS Run-Time Stats (% CPU) ---
task_can_rx_fwd	340851		10%
bridge_monitor 	16996		<1%
IDLE1          	2650157		84%
IDLE0          	2996025		95%
task_status    	18942		<1%
task_timeout   	101687		3%
ipc1           	20358		<1%
Tmr Svc        	94		<1%
task_estop     	30		<1%
task_degraded  	25		<1%
ipc0           	20186		<1%

I (3373) BRIDGE_SCENARIO: [2/5] SCENARIO FAILOVER H7 -> G4: blocco heartbeat H7 (atteso ~150 ms)
I (3541) BRIDGE_SCENARIO: Transizione NORMAL -> DEGRADED rilevata in 159 ms (target: 150 +/- 10 ms)
I (6541) BRIDGE_TIMING: ==================== SCENARIO 2 - DEGRADED (failover H7 -> G4) ====================
I (6541) BRIDGE_TIMING: Task            |  Tms |    D_us | Bud_us |  Runs | Min_us | Avg_us | WCET_us | WCRT_us | Miss | Cons
I (6550) BRIDGE_TIMING: task_estop      |   10 |    2000 |    200 |     0 |      0 |      0 |       0 |       0 |    0 |    0
I (6561) BRIDGE_TIMING: task_can_rx_fwd |    4 |    4000 |    400 |  1568 |    413 |    417 |     436 |     812 |    0 |    0
I (6572) BRIDGE_TIMING: task_timeout    |   10 |   10000 |    300 |   627 |    305 |    306 |     361 |     611 |    0 |    0
I (6583) BRIDGE_TIMING: task_degraded   |   20 |   20000 |    500 |   151 |    505 |    505 |     506 |     518 |    0 |    0
I (6594) BRIDGE_TIMING: task_status     |  100 |  100000 |    600 |    62 |    604 |    604 |     621 |    1231 |    0 |    0
I (6606) BRIDGE_TIMING: --- FreeRTOS Run-Time Stats (% CPU) ---
bridge_monitor 	122294		1%
IDLE1          	5348002		83%
IDLE0          	6154727		96%
task_can_rx_fwd	698883		10%
task_degraded  	81364		1%
task_status    	39724		<1%
task_timeout   	209688		3%
Tmr Svc        	94		<1%
task_estop     	30		<1%
ipc0           	20186		<1%
ipc1           	20358		<1%

I (6638) BRIDGE_SCENARIO: [3/5] SCENARIO DUAL TIMEOUT -> STOP: blocco anche G4 (atteso ~200 ms)
I (6857) BRIDGE_SCENARIO: Transizione DEGRADED -> STOP in 210 ms | motivo=DUAL_TIMEOUT
I (8357) BRIDGE_SCENARIO: Test recovery con rover NON fermo: RIFIUTATO (atteso: RIFIUTATO)
I (8857) BRIDGE_SCENARIO: Test recovery da fermo + comando operatore: ACCETTATO (atteso: ACCETTATO)
I (8857) BRIDGE_SCENARIO: [4/5] SCENARIO CAN E-STOP diretto: misura latenza preemption task_estop
I (9373) BRIDGE_SCENARIO: CAN E-Stop completato (osservato su Core 0 in 10 ms)
I (11373) BRIDGE_TIMING: ==================== SCENARI 1..4 - NOMINALE + FAILOVER + ESTOP (0 MISS) ====================
I (11373) BRIDGE_TIMING: Task            |  Tms |    D_us | Bud_us |  Runs | Min_us | Avg_us | WCET_us | WCRT_us | Miss | Cons
I (11383) BRIDGE_TIMING: task_estop      |   10 |    2000 |    200 |     2 |    227 |    228 |     229 |     251 |    0 |    0
I (11394) BRIDGE_TIMING: task_can_rx_fwd |    4 |    4000 |    400 |  1895 |    407 |    417 |     436 |     890 |    0 |    0
I (11405) BRIDGE_TIMING: task_timeout    |   10 |   10000 |    300 |   757 |    305 |    306 |     580 |    1189 |    0 |    0
I (11416) BRIDGE_TIMING: task_degraded   |   20 |   20000 |    500 |   166 |    505 |    505 |     514 |     518 |    0 |    0
I (11427) BRIDGE_TIMING: task_status     |  100 |  100000 |    600 |    74 |    604 |    604 |     621 |    1807 |    0 |    0
I (11440) BRIDGE_TIMING: --- FreeRTOS Run-Time Stats (% CPU) ---
bridge_monitor 	236047		2%
IDLE1          	9977731		88%
IDLE0          	10872977		96%
task_timeout   	253189		2%
task_status    	47383		<1%
task_can_rx_fwd	844117		7%
ipc0           	20186		<1%
task_degraded  	87736		<1%
task_estop     	535		<1%
ipc1           	20358		<1%
Tmr Svc        	94		<1%

I (11472) BRIDGE_SCENARIO: [5/5] SCENARIO DEADLINE MISS 3X: iniezione +12000 us su task_timeout (D=10 ms)
I (11521) BRIDGE_SCENARIO: Deadline miss 3x -> STOP in 39 ms | motivo=DEADLINE_MISS_3X | transizioni=7 | recovery_negati=1
I (12521) BRIDGE_TIMING: ==================== REPORT FINALE CUMULATIVO (Scenari 1..5) ====================
I (12521) BRIDGE_TIMING: Task            |  Tms |    D_us | Bud_us |  Runs | Min_us | Avg_us | WCET_us | WCRT_us | Miss | Cons
I (12530) BRIDGE_TIMING: task_estop      |   10 |    2000 |    200 |     3 |    218 |    224 |     229 |     251 |    0 |    0
I (12541) BRIDGE_TIMING: task_can_rx_fwd |    4 |    4000 |    400 |  1932 |    407 |    417 |     436 |     892 |    0 |    0
I (12552) BRIDGE_TIMING: task_timeout    |   10 |   10000 |    300 |   771 |    305 |    353 |   12306 |   17402 |    3 |    3
I (12563) BRIDGE_TIMING: task_degraded   |   20 |   20000 |    500 |   166 |    505 |    505 |     514 |     518 |    0 |    0
I (12574) BRIDGE_TIMING: task_status     |  100 |  100000 |    600 |    76 |    604 |    604 |     621 |    1833 |    0 |    0
I (12587) BRIDGE_TIMING: --- FreeRTOS Run-Time Stats (% CPU) ---
bridge_monitor 	345282		2%
IDLE1          	11080476		89%
IDLE0          	11911739		96%
task_degraded  	87736		<1%
ipc1           	20358		<1%
task_estop     	786		<1%
task_timeout   	287558		2%
task_can_rx_fwd	853082		6%
task_status    	48053		<1%
Tmr Svc        	94		<1%
ipc0           	20186		<1%

I (12619) BRIDGE_SCENARIO: Suite validazione completata. Sistema in stato sicuro STOP.
```
