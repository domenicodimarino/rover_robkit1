# H7 — task FreeRTOS: definizione, periodi, deadline e priorità

**Scheda:** STEVAL-ROBKIT1, STM32H725IGT6 (Cortex-M7 a 550 MHz)
**Autore:** Edmondo Battipaglia (P1, H7)
**Data:** 18/12/2026
**Stato:** proposta da confermare con il gruppo. Le durate (WCET) sono **stime**: si misurano con la versione a stub, come ha fatto la G4 (`tests/integration/results/t10_g4_freertos_rtsa.md`).
**Riferimenti:**
- Specifiche di progetto (PR #40), sez. 3.2, 4.3–4.8, 4.10;
- `tools/rtsa_schedulability/system_model.json`;
- `firmware/common/rover.dbc`;
- PR #21 (modello `H7_Rover_Controller`), #37 (CAN della H7), #17 (ToF a 3 zone).

---

## 1. Regole di base

1. **Priorità:**
   - lo stop di emergenza ha la priorità più alta di tutte (spec 4.8);
   - gli altri task seguono la **deadline** (Deadline Monotonic): deadline più corta, priorità più alta. Per i task con D = T è lo stesso ordine del Rate Monotonic usato dalla G4.
   - Scala numerica CMSIS-RTOS v2 uguale a quella della G4 e dell'analisi globale (40 = massima).
2. **Ciclo da 20 ms con precedenze** (spec 4.8): Sensori → Supervisione → (Degradata) → CAN, passandosi il turno con le *task notification*. Nessun task aspetta con `osDelay` a metà catena.
3. **Cambi di modo senza sospendere i task**: un `EventGroup` con i bit NORMAL / DEGRADED / STOP, come sulla G4. I task non abilitati saltano il loro lavoro e non vengono mai sospesi con `vTaskSuspend()`.
4. **Tutto statico**: `xTaskCreateStatic`, code, mutex ed event group statici, nessuna allocazione su heap.
5. **Un solo orologio**: tutti i task usano `xTaskGetTickCount()` (1 ms). È la stessa ora per la registrazione dei messaggi CAN e per gli ingressi del modello (correzione B1 della #37).
6. **Ogni task misura i propri tempi** con `DWT->CYCCNT`: inizio, fine e tempo di risposta.
   - 3 deadline mancate di fila in un task della catena o nel task CAN → la H7 **smette di trasmettere** per farsi escludere (spec 4.8).
7. **Codice generato mai modificato a mano**: i task chiamano solo `*_initialize` e `*_step` dei modelli.

## 2. Tabella dei task

| # | Task | Attivazione | Periodo T | Deadline D | Priorità | WCET stimato | Modi | Stack iniziale |
|---|---|---|---|---|---|---|---|---|
| 0 | `task_stop` | notifica (sporadico) | ≥ 10 ms (minimo tra due attivazioni) | 2 ms | **40** | 0,15 ms | tutti | 256 parole |
| 1 | `task_can` | interrupt INT dell'MCP2515 + ogni 4 ms (primo turno a 7 ms dall'inizio del ciclo) | 4 ms (più gli eventi di ricezione) | 0,4 ms dall'INT · 4 ms per la trasmissione | **36** | 0,15 ms per attivazione | tutti | 512 parole |
| 2 | `task_sensors` | periodico | 20 ms | 5 ms | **32** | 1,2 ms | tutti | 512 parole |
| 3 | `task_supervision` | notifica da `task_sensors` | 20 ms (catena) | 6 ms dall'inizio del ciclo | **30** | 1,5 ms | tutti | 1024 parole |
| 4 | `task_degraded` | notifica da `task_supervision` | 20 ms (catena) | 7 ms dall'inizio del ciclo | **29** | 1,0 ms | solo DEGRADED | 512 parole |
| 5 | `task_tof` | interrupt "dato pronto" del VL53L8CX | ≈ 66,7 ms (15 Hz) | 15 ms | **27** | 1,5 ms | tutti tranne STOP | 1024 parole |
| 6 | `task_uart` | ricezione UART (DMA + IDLE) + ogni 20 ms | 20 ms | 20 ms | **22** | 0,3 ms | tutti | 384 parole |
| 7 | `task_diag` | periodico | 100 ms | 100 ms | **12** | 0,8 ms | tutti (salta il lavoro in STOP) | 512 parole |
| 8 | `task_sd` | periodico | 200 ms | 200 ms | **8** | 0,3 ms (SPI tenuta ≤ 0,1 ms per volta) | tutti (in STOP solo l'ultima riga) | 768 parole |

**Fine catena**: `task_can` chiama `h7_can_set_outputs()` a un istante **fisso, 7 ms dall'inizio del ciclo** (la deadline della catena), e 0x020 esce subito. La latenza dai sensori al comando è sempre 7 ms e la trasmissione resta perfettamente periodica (sez. 4). Gli stack sono un punto di partenza: si correggono con `uxTaskGetStackHighWaterMark()` durante le prove.

## 3. I task uno per uno

### 0. `task_stop` — stop di emergenza
- **Chi lo sveglia:**
  - `task_supervision`, quando `h7_mode` passa a FAULT_STOP;
  - qualunque task della catena (o `task_can`) alla terza deadline mancata di fila.
- **Fa:**
  1. alza il bit STOP dell'`EventGroup`;
  2. mette il comando a zero con `brake_mode` = 2 (emergenza);
  3. chiede a `task_can` di mandare **subito 0x010** (`ESTOP_H7`), che salta la fila dei 4 ms (in `h7_can_link` è già così; poi viene ripetuto ogni 50 ms);
  4. per le deadline mancate alza `tx_inhibit` e la H7 tace (spec 4.8).
- **Non fa:** non ferma la trasmissione periodica. In FAULT_STOP la H7 continua a mandare 0x020 a velocità zero, altrimenti dopo 150 ms l'ESP32 passa il comando alla G4. Solo `tx_inhibit` la zittisce.
- **Deadline 2 ms**, come nell'analisi globale. Lo stop arriva sul bus entro circa 3 ms (2 ms + un messaggio CAN).

### 1. `task_can` — unico proprietario dell'MCP2515
- **Perché un solo task**: l'MCP2515 sta su SPI5 e `h7_can` (#37) è scritto per un solo chiamante di `h7_can_poll()`. Ricezione, trasmissione a turni e riavvio del chip sono già lì dentro. Due task sulla stessa periferica servirebbero un mutex in più e rischierebbero l'inversione di priorità.
- **Ricezione** (sveglia dall'interrupt INT su PB14):
  - legge i 2 buffer;
  - controlla ID, lunghezza, sequenza e CRC (`rover_msg_rx_validate`);
  - aggiorna i dati e il loro istante d'arrivo.
- **Trasmissione**: a 7 ms da ogni inizio ciclo `task_can` consegna a `h7_can_set_outputs()` l'ultimo comando pronto; 0x020 esce subito, poi 0x030, 0x031, 0x032, 0x033 a 4 ms l'uno dall'altro (già così nella #37: `set_outputs` fa ripartire il giro, `h7_can_link.c:290`). 0x010 e 0x018 saltano la fila.
- **Altro:**
  - se arriva un messaggio della G4 entro 100 ms, il modello non la dà per persa: i 100 ms li conta il modello stesso;
  - quando `g4_lost` va a 1 manda 0x018 (`ISOLATE_H7`);
  - dopo 1 s senza messaggi validi riavvia l'MCP2515.
- **Deadline 0,4 ms dall'INT**: l'MCP2515 ha 2 buffer di ricezione e un messaggio dura circa 0,22 ms. Se ne arrivano 3 attaccati, il primo va letto entro circa 0,44 ms, altrimenti il terzo si perde.
  - **È il vincolo più stretto della scheda** (sez. 6).
  - La lettura periodica ogni 4 ms serve anche da rete di sicurezza se un INT va perso.
- **Dati condivisi**: `task_supervision` legge gli ingressi con `h7_can_get_inputs()` e consegna le uscite con `h7_can_set_outputs()`, sotto un mutex breve (copia e rilascio).

### 2. `task_sensors` — sensori della H7 (Sense)
- **Legge:**
  - IMU **LSM6DSV16BX** (accelerometro e giroscopio);
  - magnetometro **LIS2MDL**, con gli assi ruotati di 180° da correggere in lettura;
  - ADC della batteria.
- **Calcola:**
  - assetto (pitch e roll) e direzione con **MotionEC** (X-CUBE-MEMS1);
  - percentuale della batteria, con filtro e tabella tensione → % da fare quando si sceglie la batteria.
- **Diagnosi** → `mag_fault`, `imu_fault`:
  - errori del bus;
  - valori bloccati o impossibili;
  - confronto con l'IMU del G0 (messaggio **0x041**, `G0_IMU_DIAG`, da aggiungere a `h7_can_link`).
- **Autotest all'accensione** (`selftest_done`): WHO_AM_I e autotest di IMU e magnetometro nei primi cicli, insieme all'esito dell'avvio del ToF (task 5). Deve finire entro i 2 s di INIT (spec 4.10).
- **Alla fine**: notifica `task_supervision`.

### 3. `task_supervision` — modello della H7 (Compute)
- **Fa**: `H7_Rover_Controller_step(&m, &u, &y)` (#21), con classificatore dei guasti, supervisore (modo e livello di velocità) e GUIDA (manuale / autonoma). Da aggiungere al modello:
  - **SICUREZZA**: reazioni della tabella 4.3 a sonar e ToF, più pitch e roll (stop in salita oltre +20°, frenata in discesa oltre −20°);
  - **Heading PID** (bussola + giroscopio).
- **Ingressi:**
  - da `task_can`: G4, ESP32, G0;
  - da `task_sensors`: guasti di IMU e magnetometro, batteria, autotest;
  - da `task_tof`: `tof_fault` e distanze.
- **Uscite:**
  - `h7_mode`, convertito in modo esplicito per il CAN (valore sconosciuto → FAULT_STOP);
  - `speed_level`, `drive_mode`;
  - in OPERATIONAL anche `v`, `ω`, `brake_mode`.
- **Consenso** (spec 4.5): confronta il proprio comando con 0x021 (`CMD_G4`) entro 0,03 m/s e 0,25 rad/s. In disaccordo vince sempre la H7, il fatto si registra soltanto (SD).
- **Alla fine:**
  - FAULT_STOP appena entrato → notifica `task_stop`;
  - DEGRADED → notifica `task_degraded`;
  - altrimenti consegna il comando a `task_can`.

### 4. `task_degraded` — guida in modalità degradata
- Gira **solo in DEGRADED**, dopo la supervisione, e calcola lui il comando al posto della parte normale (spec 4.8).
- **Regole** (spec 4.6, 4.10):
  - velocità massima 0,12 m/s (livello 1) o 0,10 m/s (livello 2);
  - niente retromarcia;
  - frenata di emergenza appena c'è un ostacolo entro 1 m;
  - in guida autonoma, dopo la frenata, ruota verso un lato libero: con i sonar laterali se la G4 è viva, altrimenti con le zone sinistra e destra del ToF.
- Lo stato DEGRADED del modello è ancora da disegnare (4.10).

### 5. `task_tof` — matrice 8×8
- **Hardware**: VL53L8CX sulla scheda immagine, su **SPI3** (PA15 NSS, PB5 MOSI, PC11 MISO, PC10 SCK). Non condivide la SPI del CAN. Il "dato pronto" arriva su uno dei GPIO del ToF (PG15 o PE14, da confermare) come EXTI.
- **Fa:** legge il frame e chiama `rover_tof_zones_step` (#17, unita), che dà le distanze F/L/R, il vuoto, gli ostacoli bassi e `tof_flags`. Pubblica il risultato per la supervisione e per i messaggi 0x030 e 0x031.
- **Tempo massimo**: se non arrivano frame per 200 ms, `tof_fault` = 1, perché il modello del ToF non può accorgersi di un sensore che smette di mandare frame.
- **Avvio**: caricamento del firmware del VL53L8CX, prima del ciclo o nei primi secondi; l'esito va nell'autotest. Da misurare quanto dura: deve stare nei 2 s di INIT.
- **Deadline 15 ms**: un frame va elaborato prima della seconda supervisione dopo il suo arrivo.

### 6. `task_uart` — UART di riserva H7 ↔ G4
- Spec 4.7: copia dei dati dei sensori sulla UART, stessi messaggi da 8 byte di `rover.dbc` in una cornice con CRC, come `g4_uart_link` sulla G4 (#19).
- **Ricezione** con DMA + IDLE: se un messaggio CAN della G4 arriva rovinato, si usa la copia.
- **Trasmissione** ogni 20 ms: copia di 0x030–0x033.
- Se la UART si guasta, il sistema continua: solo avviso.
- **Da scegliere**: quale UART della H7 usare, compatibile con i pin liberi del kit.

### 7. `task_diag` — diagnostica
- **Fa:**
  - conta le deadline mancate (le misure le fa ogni task);
  - controlla la riserva di stack;
  - legge gli errori CAN dell'MCP2515 (TEC, REC, bus-off) e i riavvii del chip.
- **Proposta**: ricaricare il **watchdog hardware (IWDG)** solo se tutti i task della catena hanno fatto un giro nell'ultimo periodo.
- **Non fa**: non conta i timeout di G4 ed ESP32, perché lo fa il modello. Contarli in due posti darebbe due decisioni diverse sullo stesso fatto.
- In STOP salta il lavoro (spec 4.8).

### 8. `task_sd` — registro su SD (opzionale)
- **Scrive** ogni 200 ms: stato, cambi di modo, disaccordi con la G4, guasti.
- **Condivisione della SPI**: la SD è un modulo esterno sulla stessa SPI5 del CAN, con un suo CS da scegliere.
  - Prende il mutex SPI5 per **al massimo 0,1 ms per volta**: invia il blocco a pezzi e non aspetta la scrittura fisica, che controlla al giro dopo.
  - Le specifiche dicono 0,3 ms, ma con 0,3 ms `task_can` non rispetterebbe i suoi 0,4 ms (sez. 6).
- In STOP scrive un'**ultima riga con la causa** e poi si ferma.
- Se il limite non regge, il registro si toglie (spec 4.7).

## 4. Il ciclo da 20 ms

```
 t (ms)  0          1,2          2,7        3,7      6    7         11        15        19   20
         │ sensors  │ supervision │ degraded │        D    D         │         │         │    │
         ├──────────┼─────────────┼──────────┤        sup  deg       │         │         │    │
 can TX:                                              0x020(7)  0x030(11) 0x031(15) 0x032(19)  0x033(23 = 3 del ciclo dopo)
                                                      └ set_outputs a istante fisso: comando di questo ciclo
 can RX: quando arriva l'INT, in qualunque momento (priorità 36)
 tof:    ogni ~67 ms, quando il sensore ha un frame (priorità 27)
 stop:   in qualunque momento (priorità 40); 0x010 esce subito, senza aspettare il turno
```

Durate indicative: sono i WCET stimati in fila, senza interruzioni. Perché un istante fisso: in `h7_can_link` un nuovo `set_outputs` **non aspetta** i messaggi del giro prima. Quelli non ancora partiti li conta come persi (`tx_missed`) e riparte. Se il comando fosse consegnato "appena pronto", la fine della catena varierebbe di qualche ms da un ciclo all'altro e 0x033 (l'ultimo, a +16 ms) potrebbe saltare. Con la consegna fissa a 7 ms i messaggi partono a 7, 11, 15, 19 e 23 ms (cioè 3 ms del ciclo dopo), sempre prima della consegna successiva (27 ms). Se la catena non finisce entro 7 ms, `task_can` rimanda l'ultimo comando valido e la deadline mancata viene contata (sez. 1, punto 6).

## 5. Interrupt

Tutti con priorità NVIC numericamente ≥ `configMAX_SYSCALL_INTERRUPT_PRIORITY` (5): possono svegliare i task. Ogni ISR fa solo la notifica.

| Interrupt | Pin / periferica | Sveglia |
|---|---|---|
| INT dell'MCP2515 | PB14 (CN1 pin 22), EXTI fronte di discesa. Il modulo è a 5 V: controllare se PB14 lo sopporta, altrimenti partitore | `task_can` |
| "Dato pronto" del ToF | PG15 o PE14 (da confermare), EXTI | `task_tof` |
| UART di riserva | DMA + IDLE | `task_uart` |
| Base dei tempi della HAL | un timer (TIM), non SysTick, che resta a FreeRTOS | — |

## 6. Analisi preliminare (sulle stime)

Response Time Analysis con blocco massimo B = 0,1 ms (SPI5 tenuta dalla SD) e jitter 0,02 ms. Per il task CAN un'attivazione equivalente ogni 2 ms, cioè circa 10 messaggi ricevuti più 5 trasmessi ogni 20 ms. I task della catena sono trattati come indipendenti, quindi il calcolo è pessimista.

| Task | P | T [ms] | D [ms] | C [ms] | R NORMAL [ms] | R DEGRADED [ms] |
|---|---:|---:|---:|---:|---:|---:|
| `task_stop` | 40 | 10 | 2 | 0,15 | 0,25 | 0,25 |
| `task_can` | 36 | 2 (equiv.) | 0,4 | 0,15 | **0,40** | **0,40** |
| `task_sensors` | 32 | 20 | 5 | 1,2 | 1,60 | 1,60 |
| `task_supervision` | 30 | 20 | 6 | 1,5 | 3,25 | 3,25 |
| `task_degraded` | 29 | 20 | 7 | 1,0 | — | 4,40 |
| `task_tof` | 27 | 66,7 | 15 | 1,5 | 4,90 | 5,90 |
| `task_uart` | 22 | 20 | 20 | 0,3 | 5,20 | 6,35 |
| `task_diag` | 12 | 100 | 100 | 0,8 | 6,15 | 7,15 |
| `task_sd` | 8 | 200 | 200 | 0,3 | 6,45 | 7,45 |

- **Utilizzo della CPU:** circa **27%** in NORMAL e **32%** in DEGRADED. Il limite di Liu-Layland per 8–9 task è circa 72%.
- **Vincolo critico: `task_can`** arriva esattamente a 0,40 ms. Il conto è B 0,1 (SD) + stop 0,15 + C 0,15. È la prima cosa da misurare. Se non regge, nell'ordine:
  1. leggere il primo buffer appena si entra nel task, prima del resto (C per il primo messaggio circa 0,06 ms);
  2. SD con pezzi più piccoli o niente SD;
  3. come dicono le specifiche, mandare i dati dei sensori ogni 40 ms invece che ogni 20 ms.
- Le catene end-to-end dell'analisi globale (`t13_global_schedulability_preliminary.md`: ToF e sonar → G0 entro 250 ms) restano valide: la H7 contribuisce con al massimo 20 ms di attesa del ciclo più 7 ms dalla lettura all'invio del comando (l'analisi globale assumeva 9,38 ms per supervisione + trasmissione).

## 7. Cambi di modo

| Modo (`h7_mode`) | Bit `EventGroup` | Task attivi | Comando trasmesso |
|---|---|---|---|
| INIT | NORMAL | tutti tranne `task_degraded`; autotest in corso | zero (fermo) |
| OPERATIONAL | NORMAL | tutti tranne `task_degraded` | da `task_supervision` |
| DEGRADED | DEGRADED | tutti; `task_degraded` calcola il comando | da `task_degraded` |
| FAULT_STOP | STOP | `task_stop`, `task_can`, `task_sensors`, `task_supervision` (il modello resta in FAULT_STOP); `task_tof` legge ma non conta; `task_diag` e `task_sd` saltano il lavoro (SD: solo l'ultima riga) | zero, `brake_mode` = 2, 0x010 ripetuto ogni 50 ms |
| `tx_inhibit` (3 deadline mancate) | STOP | come FAULT_STOP | **nessuno**: la H7 tace e l'ESP32 la esclude |

Da FAULT_STOP non si esce fino allo spegnimento. Da DEGRADED si torna a OPERATIONAL quando nessuna causa è presente da 1 s (spec 4.10, in prova).

## 8. Differenze da allineare con `system_model.json`

Il modello dei tempi del gruppo ha già una H7 stimata. Questa proposta la cambia così (da aggiornare insieme dopo l'accordo):

| `system_model.json` oggi | Proposta |
|---|---|
| nessun task CAN | **`task_can`**, priorità 36, 4 ms più gli eventi, D 0,4 ms dall'INT |
| `task_tx` (25, 20 ms) | dentro `task_can`: stesso proprietario dell'MCP2515 |
| `task_imu_mag` (30) | `task_sensors` (32), D 5 ms; aggiunge ADC, MotionEC e autotest |
| `task_supervision` (28) solo NORMAL | `task_supervision` (30), D 6 ms, in tutti i modi: il classificatore deve girare sempre; in DEGRADED il comando lo calcola `task_degraded` |
| `task_degraded` (28) | `task_degraded` (29), D 7 ms |
| `task_tof` (32, D 20 ms) | `task_tof` (27, D 15 ms): sotto la catena da 20 ms; il frame resta elaborato prima della seconda supervisione |
| nessuna UART di riserva | **`task_uart`** (22, 20 ms) |
| `task_diag` (12), `task_sd` (8) | invariati; la SD tiene la SPI al massimo 0,1 ms |
| `blocking_us` 20 | **100** (SPI5 condivisa con la SD) |

## 9. Da fare (in ordine)

1. Accordo del gruppo su questa tabella; poi aggiornare `system_model.json` e rifare l'analisi globale.
2. **Versione a stub** (consegna RTSA, spec 3.2): stessi task con carichi finti calibrati in cicli, misure con DWT, scenari NORMAL / DEGRADED / STOP / 3 deadline mancate, come `g4_rtsa_tasks.c`.
3. Hardware:
   - INT dell'MCP2515 su PB14;
   - pin del "dato pronto" del ToF;
   - UART di riserva;
   - CS della SD.
4. Modelli da completare: SICUREZZA (ostacoli e assetto), stato DEGRADED, Heading PID. In `h7_can_link`: leggere 0x041 e 0x021.
5. Sostituire gli stub con i moduli veri, uno alla volta, rimisurando ogni volta.

---

## Appendice — dalla prima stesura a questa versione

La prima stesura (Edmondo, 18/12) aveva sette task:
- `Task_EmergencyStop`, `Task_CanRx`, `Task_Sensori`, `Task_Supervisor`, `Task_ToF`, `Task_Diag`, `Task_SDLog`;
- più `Task_Degraded` e `Task_CanTx`, nominati ma non definiti.

Cambiamenti principali:
- `Task_CanRx` e `Task_CanTx` → un solo `task_can`;
- lo stop non ferma la trasmissione periodica: in FAULT_STOP 0x020 continua a velocità zero;
- la diagnostica non conta i timeout delle board, perché lo fa il modello;
- il ToF passa da priorità bassa a media;
- aggiunti `task_degraded` e `task_uart`;
- aggiunti autotest, MotionEC con Heading PID, assetto, consenso, tempo massimo del ToF, watchdog (proposta) e versione a stub.
