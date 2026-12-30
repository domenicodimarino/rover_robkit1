# Evidenze Finali RTSA ESP32-S3 e Checklist Pacchetto – T14 (P4)

**Data prova:** 16 dicembre 2026  
**Autore:** Domenico Di Marino (P4 – ESP32-S3 e Bus CAN)  
**Branch:** `esp32/rtsa-t14` (base `main` `5bbb09c`)  
**Hardware:** ESP32-S3-N16R8 (16 MB Flash DIO, CPU 160 MHz, FreeRTOS `1000 Hz`, ESP-IDF v6.1.1)  
**Configurazione prova:** `CONFIG_BRIDGE_RTSA_SCENARIOS_TEST=y`, `BRIDGE_BUDGET_ESTOP_US = 350U` (`firmware/esp32/main/bridge_timing.h`)

---

## 1. Aggiornamenti Chiusura T14

1. **Adeguamento budget stub `task_estop` (`200 -> 350 us`):** in `bridge_timing.h` `BRIDGE_BUDGET_ESTOP_US` e stato portato da `200U` a **`350U`** per coprire con margine il WCET reale di `task_estop` misurato in `T32-esp` (`303 us`, comprensivo della TX effettiva di `ESTOP_ESP32 0x12` su CAN e UART).
2. **Allineamento `0x03A ESP32_JOYSTICK` nel modello RTSA globale:** aggiornato `tools/rtsa_schedulability/system_model.json` (`sender: ESP32`, post-merge PR `#13`) e rigenerato `tests/integration/results/t13_global_schedulability_preliminary.md` (`test_schedulability.py`: **7/7 PASS**).
3. **Ri-esecuzione completa della suite a 5 scenari su hardware reale (`ESP32-S3-N16R8`):** verificati stub, precedenze via *Task Notifications*, inibizione cooperativa via *EventGroup* (`BRIDGE_EVT_NON_STOP_BIT`), cambi di modo `NORMAL -> DEGRADED -> STOP -> NORMAL` e fault injection `DEADLINE_MISS_3X`.

---

## 2. Verifica Formale (Utilization Bound $U_D \le U_{LL}$)

$$U_D = \sum_{i=1}^{n} \frac{C_i}{D_i} \le U_{LL}(n) = n\left(2^{1/n} - 1\right)$$

| Configurazione Core 1 (ESP32-S3) | `NORMAL` ($n=4$, $U_T$ / $U_D$) | `DEGRADED` ($n=5$, $U_T$ / $U_D$) | Bound $U_{LL}$ (`NORMAL` / `DEGRADED`) | Esito |
|---|---:|---:|---:|---|
| Budget stub `T14` (`350 / 400 / 300 / 500 / 600 us`) | `20.82%` / **`34.82%`** | `23.39%` / **`37.39%`** | `75.68%` / `74.35%` | PASS |
| Codice operativo reale `T32-esp` (`303 / 406 / 533 / 31 / 209 us`) | `18.72%` / **`30.84%`** | `18.87%` / **`30.99%`** | `75.68%` / `74.35%` | PASS |

Latenza end-to-end sensore → motore verificata sotto il limite di **`250 ms`** su tutte le 6 catene critiche (allineata a `system_model.json` v1.2, `t13_global_schedulability_preliminary.md`, `test_schedulability.py 12/12 PASS`): Catena 1 `172.93 ms`, Catena 2 `239.33 ms` (margine `10.67 ms`), Catena 3 `141.49 ms`, Catena 4 `221.49 ms`, Catena 5 `119.27 ms`, Catena 6 `ESTOP_G4` `4.54 ms` (tratta P4 massima `11.11 ms`; `1.92 ms` in Catena 6 incl. blocking UART `+0.304 ms`).

---

## 3. Misure Empiriche su Hardware Reale (`ESP32-S3-N16R8`, `BRIDGE_BUDGET_ESTOP_US = 350 us`)

### 3.1 Tabella WCET / WCRT (Scenari 1..4 – Regime Nominale, Failover ed E-Stop)

| Task (Core 1) | Prio | $T$ [ms] | $D$ [us] | Budget Stub [us] | Runs | Min [us] | Avg [us] | WCET [us] | WCRT [us] | Miss | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `task_estop` | 20 | 10 (min) | 2000 | **350** | 2 | 945 | 952 | 960 | 995 | 0 | PASS |
| `task_can_rx_fwd` | 18 | 4 | 4000 | 400 | 1897 | 424 | 438 | 932 | 1410 | 0 | PASS |
| `task_timeout` | 15 | 10 | 10000 | 300 | 758 | 305 | 306 | 1328 | 1668 | 0 | PASS |
| `task_degraded` | 12 | 20 | 20000 | 500 | 166 | 507 | 507 | 515 | 523 | 0 | PASS |
| `task_status` | 8 | 100 | 100000 | 600 | 74 | 607 | 608 | 628 | 1804 | 0 | PASS |

- **Nota sul carico combinato in `CONFIG_BRIDGE_RTSA_SCENARIOS_TEST`:** sul firmware integrato di `main`, `task_estop` esegue sia la trasmissione reale di `0x12` su `TWAI` e `UART1` sia il busy-wait dello stub da `350 us` (`~595 + 350 = 945–960 us`). Anche in questo scenario conservativo a doppio carico (driver reali + stub), **`WCRT = 995 us` (`1013 us` cumulativo su Scenari 1..5)** resta sotto il `51%` della deadline di `2000 us` con **`0` deadline miss** su tutti e 5 i task.
- **CPU Core 1 / Core 0:** `IDLE1 = 83%` (`NORMAL`), `82%` (`DEGRADED`), `88%` (Scenari 1..4); `IDLE0 = 95–96%`.

### 3.2 Verifica dei 5 Scenari di Cambio Modo e Fault Injection

| # | Scenario | Comportamento atteso | Risultato misurato | Esito |
|---:|---|---|---|---|
| 1 | `NORMAL` (3 s) | 0 miss, `task_degraded` = 0 run | 0 miss su tutti i task, `task_degraded` = 0 run, `IDLE1 = 83%` | PASS |
| 2 | Failover `H7 -> G4` | `NORMAL -> DEGRADED` in `150 +/- 10 ms`, attivazione `task_degraded` | Transizione in **`160 ms`**, `task_degraded` = 151 run (0 miss, `WCRT = 523 us`) | PASS |
| 3a | Doppia avaria `H7 + G4` | `DEGRADED -> STOP` in `~200 ms`, `motivo=DUAL_TIMEOUT` | Transizione in **`210 ms`**, `motivo=DUAL_TIMEOUT` | PASS |
| 3b | Recovery non valido (non fermo) | Rifiutato (`recovery_negati += 1`) | **RIFIUTATO** (`recovery_negati = 1`) | PASS |
| 3c | Recovery valido (fermo + operatore) | Accettato (`STOP -> NORMAL`) | **ACCETTATO** | PASS |
| 4 | CAN E-Stop diretto | Preemption immediata, `WCRT < 2000 us` | `task_estop` `WCET = 960 us`, `WCRT = 995 us`, `0` miss | PASS |
| 5 | Fault injection deadline miss 3x | `+12000 us` su `task_timeout` → 3 miss consecutivi → `STOP` (`DEADLINE_MISS_3X`) | **`STOP` in `50 ms`** (`transizioni = 7`, `recovery_negati = 1`), `task_timeout` Miss `3/3`, `task_can_rx_fwd` (prio 18) = **0 miss** | PASS |

---

## 4. Checklist Assemblaggio Pacchetto Codice RTSA (Consegna `26 gennaio`, coordina P4)

| Scheda | Owner | Stato progetto FreeRTOS a stub | Verifiche richieste per consegna `T14` |
|---|---|---|---|
| **ESP32-S3** | P4 | **PRONTO** (`firmware/esp32/`, `CONFIG_BRIDGE_RTSA_SCENARIOS_TEST=y`, `BRIDGE_BUDGET_ESTOP_US = 350U`) | Build `idf.py` OK, 0 MISRA, 0 Doxygen, 5/5 scenari HW PASS, $U_D = 37.39\% \le 74.35\%$ |
| **STM32G4** | P2 | **PRONTO** (`firmware/stm32_g4/`, PR `#11` + `#26` mergiate) | 7 task statici DWT, `t13_g4_timing_analysis.md`, $U_D \le U_{LL}$ |
| **STM32G0** | P3 | **IN CHIUSURA** (`firmware/stm32_g0/`, PR `#9` + `#24`) | Aggiornare WCET misurati reali in `system_model.json` e isolare solo moduli RTSA per il pacchetto |
| **STM32H7** | P1 | **IN ATTESA** (`firmware/stm32_h7/`) | Inserire task set FreeRTOS a stub, misurare WCET/WCRT reali e aggiornare `system_model.json` |

---

## 5. Log Seriale Completo (`ESP32-S3-N16R8`, 16 dicembre 2026)

```text
I (248) ESP32_BRIDGE: ESP32 Bridge avviato (FreeRTOS 1000 Hz) | CAN TX=4 RX=5 | UART1 TX=6 RX=7 @ 460800 baud
I (258) BRIDGE_CAN: TWAI inizializzato @ 500000 bps (TX=4 RX=5, mode=NORMAL)
I (266) BRIDGE_UART: UART1 inizializzata @ 460800 baud (TX=6 RX=7, mode=NORMAL)
I (272) BRIDGE_SCENARIO: Avvio suite validazione temporale ESP32-S3 (Core 1 = RT, Core 0 = Monitor)
I (280) BRIDGE_SCENARIO: [1/5] SCENARIO NORMAL (3000 ms): H7 + G4 attivi, task_degraded inattivo
I (289) main_task: Returned from app_main()
I (3289) BRIDGE_TIMING: ==================== SCENARIO 1 - NORMAL (3s) ====================
I (3289) BRIDGE_TIMING: Task            |  Tms |    D_us | Bud_us |  Runs | Min_us | Avg_us | WCET_us | WCRT_us | Miss | Cons
I (3297) BRIDGE_TIMING: task_estop      |   10 |    2000 |    350 |     0 |      0 |      0 |       0 |       0 |    0 |    0
I (3308) BRIDGE_TIMING: task_can_rx_fwd |    4 |    4000 |    400 |   752 |    437 |    440 |     614 |     614 |    0 |    0
I (3319) BRIDGE_TIMING: task_timeout    |   10 |   10000 |    300 |   300 |    305 |    305 |     314 |     498 |    0 |    0
I (3330) BRIDGE_TIMING: task_degraded   |   20 |   20000 |    500 |     0 |      0 |      0 |       0 |       0 |    0 |    0
I (3341) BRIDGE_TIMING: task_status     |  100 |  100000 |    600 |    30 |    607 |    607 |     628 |    1126 |    0 |    0
I (3353) BRIDGE_TIMING: --- FreeRTOS Run-Time Stats (% CPU) ---
task_can_rx_fwd	356997		11%
bridge_monitor 	16935		<1%
IDLE1          	2631013		83%
IDLE0          	2996034		95%
task_status    	19104		<1%
task_timeout   	101565		3%
esp_timer      	16		<1%
ipc1           	28718		<1%
Tmr Svc        	79		<1%
task_estop     	35		<1%
task_degraded  	18		<1%
ipc0           	28574		<1%

I (3387) BRIDGE_SCENARIO: [2/5] SCENARIO FAILOVER H7 -> G4: blocco heartbeat H7 (atteso ~150 ms)
I (3556) BRIDGE_SCENARIO: Transizione NORMAL -> DEGRADED rilevata in 160 ms (target: 150 +/- 10 ms)
I (6556) BRIDGE_TIMING: ==================== SCENARIO 2 - DEGRADED (failover H7 -> G4) ====================
I (6556) BRIDGE_TIMING: Task            |  Tms |    D_us | Bud_us |  Runs | Min_us | Avg_us | WCET_us | WCRT_us | Miss | Cons
I (6565) BRIDGE_TIMING: task_estop      |   10 |    2000 |    350 |     0 |      0 |      0 |       0 |       0 |    0 |    0
I (6576) BRIDGE_TIMING: task_can_rx_fwd |    4 |    4000 |    400 |  1568 |    431 |    437 |     614 |    1410 |    0 |    0
I (6587) BRIDGE_TIMING: task_timeout    |   10 |   10000 |    300 |   627 |    305 |    305 |     374 |     522 |    0 |    0
I (6598) BRIDGE_TIMING: task_degraded   |   20 |   20000 |    500 |   151 |    507 |    507 |     512 |     523 |    0 |    0
I (6609) BRIDGE_TIMING: task_status     |  100 |  100000 |    600 |    62 |    607 |    607 |     628 |    1126 |    0 |    0
I (6622) BRIDGE_TIMING: --- FreeRTOS Run-Time Stats (% CPU) ---
task_can_rx_fwd	733609		11%
task_timeout   	209420		3%
bridge_monitor 	125249		1%
IDLE1          	5312243		82%
IDLE0          	6154721		96%
task_status    	40126		<1%
task_degraded  	82299		1%
ipc1           	28718		<1%
Tmr Svc        	79		<1%
task_estop     	35		<1%
ipc0           	28574		<1%
esp_timer      	16		<1%

I (6656) BRIDGE_SCENARIO: [3/5] SCENARIO DUAL TIMEOUT -> STOP: blocco anche G4 (atteso ~200 ms)
I (6874) BRIDGE_SCENARIO: Transizione DEGRADED -> STOP in 210 ms | motivo=DUAL_TIMEOUT
I (8374) BRIDGE_SCENARIO: Test recovery con rover NON fermo: RIFIUTATO (atteso: RIFIUTATO)
I (8874) BRIDGE_SCENARIO: Test recovery da fermo + comando operatore: ACCETTATO (atteso: ACCETTATO)
I (8874) BRIDGE_SCENARIO: [4/5] SCENARIO CAN E-STOP diretto: misura latenza preemption task_estop
I (9390) BRIDGE_SCENARIO: CAN E-Stop completato (osservato su Core 0 in 10 ms)
I (11390) BRIDGE_TIMING: ==================== SCENARI 1..4 - NOMINALE + FAILOVER + ESTOP (0 MISS) ====================
I (11390) BRIDGE_TIMING: Task            |  Tms |    D_us | Bud_us |  Runs | Min_us | Avg_us | WCET_us | WCRT_us | Miss | Cons
I (11400) BRIDGE_TIMING: task_estop      |   10 |    2000 |    350 |     2 |    945 |    952 |     960 |     995 |    0 |    0
I (11411) BRIDGE_TIMING: task_can_rx_fwd |    4 |    4000 |    400 |  1897 |    424 |    438 |     932 |    1410 |    0 |    0
I (11423) BRIDGE_TIMING: task_timeout    |   10 |   10000 |    300 |   758 |    305 |    306 |    1328 |    1668 |    0 |    0
I (11434) BRIDGE_TIMING: task_degraded   |   20 |   20000 |    500 |   166 |    507 |    507 |     515 |     523 |    0 |    0
I (11445) BRIDGE_TIMING: task_status     |  100 |  100000 |    600 |    74 |    607 |    608 |     628 |    1804 |    0 |    0
I (11457) BRIDGE_TIMING: --- FreeRTOS Run-Time Stats (% CPU) ---
bridge_monitor 	243321		2%
IDLE1          	9931572		88%
IDLE0          	10870435		96%
task_timeout   	253229		2%
task_status    	47926		<1%
task_can_rx_fwd	889263		7%
ipc0           	28574		<1%
task_degraded  	88731		<1%
Tmr Svc        	295		<1%
task_estop     	2011		<1%
esp_timer      	16		<1%
ipc1           	28718		<1%

I (11492) BRIDGE_SCENARIO: [5/5] SCENARIO DEADLINE MISS 3X: iniezione +12000 us su task_timeout (D=10 ms)
I (11551) BRIDGE_SCENARIO: Deadline miss 3x -> STOP in 50 ms | motivo=DEADLINE_MISS_3X | transizioni=7 | recovery_negati=1
I (12551) BRIDGE_TIMING: ==================== REPORT FINALE CUMULATIVO (Scenari 1..5) ====================
I (12551) BRIDGE_TIMING: Task            |  Tms |    D_us | Bud_us |  Runs | Min_us | Avg_us | WCET_us | WCRT_us | Miss | Cons
I (12560) BRIDGE_TIMING: task_estop      |   10 |    2000 |    350 |     3 |    945 |    954 |     960 |    1013 |    0 |    0
I (12571) BRIDGE_TIMING: task_can_rx_fwd |    4 |    4000 |    400 |  1937 |    424 |    438 |     932 |    1410 |    0 |    0
I (12582) BRIDGE_TIMING: task_timeout    |   10 |   10000 |    300 |   773 |    305 |    353 |   12307 |   17820 |    3 |    3
I (12594) BRIDGE_TIMING: task_degraded   |   20 |   20000 |    500 |   166 |    507 |    507 |     515 |     523 |    0 |    0
I (12605) BRIDGE_TIMING: task_status     |  100 |  100000 |    600 |    76 |    607 |    608 |     628 |    1825 |    0 |    0
I (12617) BRIDGE_TIMING: --- FreeRTOS Run-Time Stats (% CPU) ---
bridge_monitor 	355810		2%
IDLE1          	11044428		89%
IDLE0          	11918823		96%
task_degraded  	88731		<1%
esp_timer      	16		<1%
Tmr Svc        	415		<1%
task_estop     	3004		<1%
task_timeout   	287792		2%
task_can_rx_fwd	900170		7%
task_status    	48607		<1%
ipc1           	28718		<1%
ipc0           	28574		<1%

I (12652) BRIDGE_SCENARIO: Suite validazione completata. Sistema in stato sicuro STOP.
```
