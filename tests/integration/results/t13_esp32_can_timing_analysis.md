# Analisi Temporale ESP32-S3, Bus CAN e Latenza End-to-End – T13 (P4)

**Data:** 24 dicembre 2026 *(aggiornamento allineamento `system_model.json` v1.2, post-PR `#67` e `#65`)*  
**Autore:** Domenico Di Marino (P4 – ESP32-S3 e Bus CAN)  
**Branch:** `esp32/t13-align-v12` *(originariamente `esp32/rtsa-timing-analysis`)*  
**Hardware di riferimento:** ESP32-S3-N16R8 (CPU 160 MHz, FreeRTOS `1000 Hz`, ESP-IDF v6.1.1), Bus CAN `500 kbit/s`, Link UART `460800 baud` 8N1  
**Fonti sperimentali:** `esp32_arbiter_t32.md`, `t10_esp32_freertos_rtsa.md`, `esp32_can_twai_loopback.md`, `esp32_uart_g0_loopback.md`, `esp32_fault_injection_t36.md`, `t13_global_schedulability_preliminary.md`

---

## 1. Task Set ESP32-S3, Partizionamento Dual-Core e Modi Operativi

Il firmware di `ESP32-S3` separa nettamente i carichi asincroni/BLE dai task hard real-time mediante affinita statica sui due core (`xTaskCreateStaticPinnedToCore`, zero allocazioni dinamiche):

- **Core 1 (`APP_CPU` – Hard Real-Time):** ospita esclusivamente i 5 task operativi schedulati con politica **priorita fisse preemptive (Deadline / Rate Monotonic)**:
  1. `task_estop` (prio `20`, sporadico $T_{\min}=10\text{ ms}$, $D=2000\text{ us}$): ricezione `0x10/0x11`, doppia avaria `200 ms` o 3 deadline miss; trasmissione immediata `ESTOP_ESP32 (0x12)` verso CAN e UART.
  2. `task_can_rx_fwd` (prio `18`, $T=D=4000\text{ us}$): drenaggio continuo RX CAN/UART, esecuzione dell'arbitro `bridge_arbiter` (`0x20/0x21`, `0x18/0x19`) e pacing TX CAN ogni `4 ms`.
  3. `task_timeout` (prio `15`, $T=D=10000\text{ us}$): watchdog `150 ms` su `H7`, `200 ms` doppia board e `250 ms` su `G0` (`ROVER_TIMEOUT_G0_ALIVE_MS`), con ripetizione periodica `0x12` in `STOP`.
  4. `task_degraded` (prio `12`, $T=D=20000\text{ us}$): bloccato a `0%` CPU in `NORMAL`; risvegliato via *Task Notification* da `task_timeout`/`task_can_rx_fwd` al passaggio in `DEGRADED`.
  5. `task_status` (prio `8`, $T=D=100000\text{ us}$): emissione `ESP32_STATUS (0x58)` con diagnostica bitmask e contatori di sequenza/errori.
- **Core 0 (`PRO_CPU` – Non-RT / BLE / Bench):** ospita lo stack BLE Bluepad32 + BTstack (o il task di bench/monitor), mantenendo `IDLE0 = 91–96%` senza interferire con le preemption di Core 1.
- **Sincronizzazione e cambi di modo:**
  - *Task Notifications* per le precedenze strette (`task_timeout -> task_degraded` su failover `150 ms`; evento CAN / `task_timeout -> task_estop`).
  - *EventGroup* statico (`BRIDGE_EVT_NON_STOP_BIT`) per inibire in modo cooperativo i task non critici in `STOP` (nessun `vTaskSuspend()`).
  - Mutex statici con *Priority Inheritance* sullo stato condiviso e sui link CAN/UART (`s_tx_mutex -> s_link_mutex`).

---

## 2. Verifica Formale di Schedulabilita (Utilization Bound) e Misure Empiriche

Seguendo il test sufficiente trattato nel corso RTSA per sistemi a priorita fisse con deadline $D_i \le T_i$:

$$U_D = \sum_{i=1}^{n} \frac{C_i}{D_i} \le U_{LL}(n) = n\left(2^{1/n} - 1\right), \qquad U_T = \sum_{i=1}^{n} \frac{C_i}{T_i}$$

### 2.1 Risultati con Codice Operativo Reale (`T32-esp` su `ESP32-S3-N16R8`)

| Task (Core 1) | Prio | $T$ [ms] | $D$ [us] | $C_i$ reale (`WCET`) [us] | $R_i$ misurato (`f_i - r_i`) [us] | $C_i / D_i$ | Miss |
|---|---:|---:|---:|---:|---:|---:|---:|
| `task_estop` | 20 | 10 (min) | 2000 | 303 | 355 | 15.15% | 0 |
| `task_can_rx_fwd` | 18 | 4 | 4000 | 406 | 740 | 10.15% | 0 |
| `task_timeout` | 15 | 10 | 10000 | 533 | 802 | 5.33% | 0 |
| `task_degraded` *(solo `DEGRADED`)* | 12 | 20 | 20000 | 31 | 31 | 0.16% | 0 |
| `task_status` | 8 | 100 | 100000 | 209 | 836 | 0.21% | 0 |

- **Modalita `NORMAL` ($n=4$):** $U_D = \mathbf{30.84\%} \le U_{LL}(4) = \mathbf{75.68\%}$ ($U_T = 18.72\%$) → **PASS** (margine sul bound: `44.84%`).
- **Modalita `DEGRADED` ($n=5$):** $U_D = \mathbf{30.99\%} \le U_{LL}(5) = \mathbf{74.35\%}$ ($U_T = 18.87\%$) → **PASS** (margine sul bound: `43.36%`).
- **Validazione empirica su hardware (`esp32_arbiter_t32.md`):** `0` deadline miss su `787` esecuzioni totali, carico CPU medio effettivo `~5%` su Core 1 (`IDLE1 = 95%`), failover `H7 -> G4` in **`153 ms`** (target `150 +/- 10 ms`), doppia avaria in **`202 ms`**.

### 2.2 Confronto con Stub `T10` e Aggiornamento Budget per Pacchetto `T14`

| Configurazione ESP32 Core 1 | `NORMAL` ($U_T$ / $U_D$) | `DEGRADED` ($U_T$ / $U_D$) | Bound $U_{LL}$ (`NORMAL` / `DEGRADED`) | Esito |
|---|---:|---:|---:|---|
| Stub `T10` (`229/436/580/514/621 us`, `IDLE1 = 83-84%`) | `19.61%` / `28.77%` | `22.18%` / `31.34%` | `75.68%` / `74.35%` | PASS |
| Reale `T32-esp` (`303/406/533/31/209 us`, `IDLE1 = 95%`) | `18.72%` / `30.84%` | `18.87%` / `30.99%` | `75.68%` / `74.35%` | PASS |
| Budget stub proposto `T14` (`task_estop`: `200 -> 350 us`) | `20.82%` / `34.82%` | `23.39%` / `37.39%` | `75.68%` / `74.35%` | PASS |

- **Indicazione per il pacchetto `T14`:** i quattro task periodici reali eseguono sotto i rispettivi budget degli stub `T10`; solo `task_estop` reale (`303 us`, che include la TX effettiva di `0x12` su CAN e UART) supera il budget stub iniziale da `200 us`. Adeguando `BRIDGE_BUDGET_ESTOP_US` a **`350 us`** in vista della consegna `T14`, la schedulabilita formale resta ampiamente verificata ($U_D = 37.39\% \le 74.35\%$).
- **Nota sulla calibrazione di `system_model.json`:** per mantenere coerenza con il controllo di consistenza automatico dello script di gruppo (`R_RTA >= WCRT_mis`), il jitter di rilascio di `task_estop` e stato impostato a **`50 us`** (circa `2x` rispetto ai `22 us` di solo dispatch *Task Notification* misurati in `T10`), in aggiunta al blocking mutex di `50 us` (`B + J = 100 us` contro i `52 us` totali `355 - 303` osservati in `T32-esp`).

---

## 3. Diagrammi Temporali

### 3.1 Timeline Core 1 su Iperperiodo `20 ms` (Modalita `DEGRADED` + Evento E-Stop)

```text
t [ms]:  0         4         8         10        12        16        20 ms
         |---------|---------|---------|---------|---------|---------|
estop    .         .         .   [E]   .         .         .         .  (Prio 20, max 355 us)
can_fwd  [F].......[F].......[F].......[F].......[F].......          .  (Prio 18, T=4 ms, <=740 us)
timeout   [TO]..... .         .   +--[TO]        .         .         .  (Prio 15, T=10 ms, <=802 us)
degraded   [DG].... .         .   |    .         .         .         .  (Prio 12, T=20 ms, <=31 us)
status      [ST]... .         .   |    .         .         .         .  (Prio 8, ogni 100 ms, <=836 us)
IDLE1    ..........================[E]============.....................  (CPU ~5%, IDLE1 = 95%)
```

In corrispondenza di `[E]` a `t ~ 10 ms`, `task_estop` (prio `20`) interrompe immediatamente `task_timeout` (prio `15`), completa la TX `0x12` in `<= 355 us` rispetto al limite `D = 2000 us` e rilascia la CPU senza causare deadline miss sui task a periodo breve (`task_can_rx_fwd`, `T = 4 ms`).

### 3.2 Timeline Ciclo CAN `20 ms` con Pacing a `4 ms` per Board

Ogni scheda distribuisce le proprie trasmissioni periodiche nei `5` slot da `4 ms` all'interno del ciclo supervisore `20 ms`, per evitare raffiche sui 2 buffer RX di `MCP2515` (`H7`):

```text
Slot ciclo 20 ms:   [0..4 ms]     [4..8 ms]     [8..12 ms]    [12..16 ms]   [16..20 ms]
H7  (5/5 slot):     0x020 CMD_H7  0x030 TOF     0x031 ATTIT   0x032 HEAD    0x033 HEALTH
G4  (4/5 slot):     0x039 TEMP    0x021 CMD_G4  0x038 SONAR   0x03B HEALTH  (libero)
ESP32 (5/5 picco):  0x03A JOY     0x040 WHEEL   0x041 IMU*    0x050 ODOM*   0x058 STAT*
```

*(Legenda: gli slot sono relativi al ciclo locale di ciascuna scheda, non sincronizzati fra loro — su `H7` con FreeRTOS partono a `7, 11, 15, 19 e 23 ms` dall'inizio del ciclo; su `G4` l'ordine e quello di `g4_app_bridge.c:38-41`; su `ESP32` l'ordine varia in base agli arrivi BLE/UART, con `0x041` ogni `50 ms`, `0x050` e `0x058` ogni `100 ms` e `0x03A ESP32_JOYSTICK` trasmesso nativamente via Bluepad32 BLE, saturando al picco multiplo di `100 ms` i `5/5` slot da `4 ms` e motivando i buffer 1-slot introdotti in `T32-esp`.)*

---

## 4. Analisi Bus CAN `500 kbit/s` e Link UART `ESP32 <-> G0`

### 4.1 Utilizzazione e Arbitraggio su Bus CAN `500 kbit/s`

- **Durata worst-case frame CAN standard (8 byte):** `135 bit` (con massimo bit-stuffing) a `500000 bit/s` $\Rightarrow C_{\text{frame}} = \mathbf{0.270\text{ ms}}$.
- **Utilizzazione bus CAN (`19` messaggi di `rover.dbc`):**
  - Solo i `14` messaggi periodici (`20 / 50 / 100 ms`): **`15.93%`**.
  - Caso peggiore con tutti i `5` messaggi sporadici (`0x10..0x12`, `0x18..0x19`): **`20.52%`**.
- **Ritardo peggiore di arbitraggio non-preemptive per ID:** se il bus e occupato da 1 frame a priorita inferiore appena iniziato (`0.270 ms`) e tutti i frame con ID piu basso si accodano contemporaneamente, anche il messaggio a priorita minima (`0x058 ESP32_STATUS`) completa in **`5.330 ms`** (`18 * 0.270 + 0.270 + 0.200 ms`), contro `D = 100 ms`; `0x011 ESTOP_G4` completa in **`0.910 ms`** (`D = 5 ms`); `0x020 CMD_H7` in **`2.090 ms`** (`D = 20 ms`).

### 4.2 Confronto Teoria vs Misure Hardware Reali (CAN e UART)

| Tratta di comunicazione | Modello teorico | Misura su hardware reale | Evidenze |
|---|---|---|---|
| **CAN TWAI `500 kbit/s` (`ESP32-S3`)** | `0.270 ms/frame` (solo filo, 135 bit) | RTT applicativo `376–489 us` (media `409 us`, max `628 us` su `0x10`), `2000/2000` frame @ `200 frame/s`, `0` drop | `esp32_can_twai_loopback.md` |
| **Bus fisico CAN 2 nodi** | `500 kbit/s` (`0x00/0x98/0x01` su `MCP2515` 8 MHz) | `NUCLEO-G474RE <-> ESP32-S3` (`1000+` frame) e `HW-184 <-> ESP32-S3`, `0` errori | PR `#20` (`can/stm32-drivers`) |
| **UART `ESP32 <-> G0` (`460800 baud`)** | `14 B * 10 bit / 460800 = 0.304 ms/frame` | Stress test `1300/1300` frame (`0` errori) + bench live `ESP32 <-> G0` (`T36`, telemetria reale `80 fps` e fault injection, `0` errori/miss su entrambe le board) | `esp32_uart_g0_loopback.md`, `esp32_fault_injection_t36.md` |

### 4.3 Scenario Fallback Sensori `20 ms -> 40 ms` (Spec. Sez. 4.7)

Se durante lo stress test sul bus CAN a 3 nodi emergessero perdite di pacchetti su `MCP2515` (nota: per Specifiche sez. 4.7 la SD non puo condividere `SPI5` con il CAN), la specifica prevede il passaggio dei frame sensore (`0x30..0x33`, `0x38`, `0x39`, `0x3B`) da `20 ms` a `40 ms` (mantenendo a `20 ms` comandi `0x20/0x21`, joystick `0x3A` e stato ruote `0x40`):

- **Utilizzazione periodica CAN:** scende da **`15.93%`** a **`11.21%`** (`-29.6%` di traffico periodico; worst-case da `20.52%` a **`15.79%`**).
- **Vincolo sulla Catena 2 (`<= 250 ms`):** poiche il margine attuale della Catena 2 in `NORMAL` e `10.67 ms` (`239.33 ms`), l'invio a `40 ms` di `0x38 G4_SONAR_DIST` non deve introdurre una fase asincrona aggiuntiva di `20 ms`, ma essere sincronizzato immediatamente alla chiusura dello slot sonar (`40 ms`). Con `H7` viva vale quindi la Catena 2 senza vie piu veloci: per Specifiche sez. 4.5/4.7, infatti, `ESTOP_G4 (0x011)` (`Catena 6: 4.54 ms` fino al `G0`) e riservato ai guasti gravi della board che comanda e non agli ostacoli.

---

## 5. Budget Latenza End-to-End Sensore -> Motore (`<= 250 ms`)

Con i tempi reali misurati su `ESP32-S3` in `T32-esp` e i valori aggiornati di `system_model.json` v1.2 (inclusi i tempi misurati su `STM32G0` della PR `#67`; verifica incrociata in `t13_global_schedulability_preliminary.md` e `test_schedulability.py` `12/12 PASS`):

| Catena critica | Tratta P4 (`CAN + ESP32 + UART`) [ms] | Totale end-to-end [ms] | Limite [ms] | Margine [ms] | Esito |
|---|---:|---:|---:|---:|---|
| Catena 1 (`NORMAL` via H7): Sonar F → G4 → H7 → ESP32 → G0 | `3.710 + 2.090 + 5.009 + 0.304 = 11.11` | **172.93** | 250 | 77.07 | PASS |
| Catena 2 (`NORMAL` via H7, `< 75 cm`): Sonar L/R → G4 → H7 → ESP32 → G0 | `3.710 + 2.090 + 5.009 + 0.304 = 11.11` | **239.33** | 250 | 10.67 | PASS |
| Catena 3 (`DEGRADED` solo G4): Sonar F → G4 → ESP32 → G0 | `2.360 + 5.009 + 0.304 = 7.67` | **141.49** | 250 | 108.51 | PASS |
| Catena 4 (`DEGRADED` solo G4): Sonar L/R → G4 → ESP32 → G0 | `2.360 + 5.009 + 0.304 = 7.67` | **221.49** | 250 | 28.51 | PASS |
| Catena 5 (`NORMAL` via H7): ToF 8x8 / Cliff → H7 → ESP32 → G0 | `2.090 + 5.009 + 0.304 = 7.40` | **119.27** | 250 | 130.73 | PASS |
| Catena 6 (`ESTOP_G4` diretto, solo a G4 master): G4 `stop` → CAN `0x11` → ESP32 `estop` → UART → G0 | `0.910 + 0.403 + 0.304 + 0.304 = 1.92` | **4.54** | 250 | 245.46 | PASS |

L'intera catena di trasporto e arbitraggio di competenza **P4** incide nel caso peggiore (`Catena 1/2`) per **`11.11 ms`**, pari al **`4.4%`** del budget massimo ammissibile di `250 ms` (di cui `5.009 ms` su ESP32 con ciclo `4 ms`, `5.800 ms` sui due salti CAN `0x38` + `0x20` e `0.304 ms` su UART `460800 baud`). Nella `Catena 6` (`4.54 ms`), la tratta P4 (`1.92 ms`) include anche il caso peggiore di blocking UART non-preemptive dietro un frame di comando gia in trasmissione (`+0.304 ms`), seguito da ricezione e arresto misurati su `G0` (`tCommRx 2.356 ms + tSafety 0.081 ms`).
