# Evidenze Bench Hardware Fault Injection ESP32 – T36 (ESP32-S3-N16R8)

**Data prova:** 15 dicembre 2026  
**Branch:** `esp32/fault-injection-t36`  
**Hardware:** ESP32-S3-N16R8 (porta `/dev/cu.usbmodem1401`, ESP-IDF v6.1.1)  
**Verifiche statiche e host:** `tests/unit/esp32_fault_inj` `6/6 PASS` · `tests/unit/esp32_arbiter` `46/46 PASS` · `tests/unit/esp32_can` `53/53 PASS` · `tests/unit/esp32_uart` `47/47 PASS` · `tests/unit` `24/24 PASS` · `cppcheck --addon=misra` = **0 violazioni** · `doxygen` = **0 warning**

---

## 1. Configurazione della Prova

- **Firmware sotto test:** modalità bench reale (`CONFIG_BRIDGE_FAULT_INJECTION=y` + `CONFIG_BRIDGE_FAULT_INJ_BENCH_TEST=y`) su FreeRTOS `1000 Hz`:
  - **Core 1 (hard RT):** i 5 task operativi reali (`task_estop`, `task_can_rx_fwd`, `task_timeout`, `task_degraded`, `task_status`) con arbitro `bridge_arbiter.{h,c}` e i 4 hook runtime (`CAN_RX`, `CAN_TX`, `UART_TX`, `UART_RX`) protetti da spinlock in `bridge_fault_runtime.{h,c}`.
  - **Core 0:** task `fi_bench` (priorità `5`) che genera traffico `rover.dbc` (`0x20 CMD_H7`, `0x21 CMD_G4`) su TWAI in self-test loopback (`500 kbit/s`, `TX=GPIO 4`) e attiva dinamicamente le regole di fault injection `T36`.
- **Scopo:** verificare su hardware reale che gli hook `T36` esercitino correttamente i meccanismi di sicurezza di `bridge_can_link`, `bridge_uart_link` e `bridge_arbiter` (errori CRC/seq, failover `H7 -> G4`, isolamento permanente, drop UART TX e doppia avaria `200 ms`) rispettando tutte le deadline su Core 1.

---

## 2. Risultati Osservati su Hardware Reale

### Fase 1 — Corruzione `CAN_RX` (`CRC-8`, `SEQ_DUP`, `SEQ_OLD`) (`PASS`)

- **Regole iniettate su `0x20 CMD_H7` (`remaining_count = 1` ciascuna):** `CORRUPT_CAN_CRC`, `CORRUPT_SEQ_DUP`, `CORRUPT_SEQ_OLD`.
- **Esito:** `rx_err_crc = 1`, `rx_err_seq_dup = 1`, `rx_err_seq_old = 1`, `fi_corr = 3`; l'arbitro resta in `NORMAL` con master `H7`.

### Fase 2 — Timeout `H7` via hook (`duration_ms = 220`) e isolamento permanente (`PASS`)

- **Latenza transizione `NORMAL -> DEGRADED`:** **`153 ms`** (target `150 ± 10 ms`).
- **Stato post-failover:** `active_master = 2 (G4)`. Allo scadere della finestra di `220 ms`, i frame `0x20 CMD_H7` riprendono ad arrivare e vengono scartati dall'arbitro (`ign_iso = 9`), confermando l'isolamento permanente.

### Fase 3 — Drop selettivo `UART_TX` verso `G0` (`PASS`)

- **Regola iniettata:** `POINT_UART_TX + TARGET_ANY + ACT_DROP` con `remaining_count = 3`.
- **Esito:** su `5` comandi `0x21 CMD_G4` inoltrati dall'arbitro (`fwd_delta = 5`), **`3`** vengono bloccati dall'hook (`fi_drop = 3`) e **`2`** trasmessi su `UART_NUM_1` (`uart_delta = 2`).

### Fase 4 — Doppia avaria via hook (`200 ms`) e ripetizione `ESTOP_ESP32` (`PASS`)

- **Latenza transizione `DEGRADED -> STOP`:** **`202 ms`** (`reason = DUAL_TIMEOUT`).
- **Ripetizione `ESTOP_ESP32 (0x12)` in `STOP`:** **`5` frame** trasmessi su UART in `300 ms`, **`FI_BENCH = PASS`**.

| Task | Periodo [ms] | Deadline [us] | Runs | Min [us] | Avg [us] | WCET [us] | WCRT [us] | Deadline Miss |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `task_estop` | sporadico | `2000` | `6` | `287` | `347` | `419` | **`476`** | `0` |
| `task_can_rx_fwd` | `4` | `4000` | `342` | `26` | `83` | `449` | **`449`** | `0` |
| `task_timeout` | `10` | `10000` | `107` | `16` | `36` | `640` | **`640`** | `0` |
| `task_degraded` | `20` | `20000` | `28` | `21` | `29` | `34` | **`39`** | `0` |
| `task_status` | `100` | `100000` | `13` | `132` | `185` | `215` | **`215`** | `0` |

---

## 3. Estratto Log Seriale di Verifica

```text
I (244) ESP32_BRIDGE: ESP32 Bridge avviato (FreeRTOS 1000 Hz) | CAN TX=4 RX=5 | UART1 TX=6 RX=7 @ 460800 baud
I (255) BRIDGE_CAN: TWAI inizializzato @ 500000 bps (TX=4 RX=4, mode=LOOPBACK)
I (262) BRIDGE_UART: UART1 inizializzata @ 460800 baud (TX=6 RX=7, mode=NORMAL)
I (268) FI_BENCH: Avvio bench fault injection T36 (TWAI loopback reale + UART TX)
I (655) FI_BENCH: [1/4] CAN_RX CORRUPT: crc=1 dup=1 old=1 fi_corr=3
I (1055) FI_BENCH: [2/4] H7 TIMEOUT HOOK: lat=153 ms master=2 ign_iso=9
I (1155) FI_BENCH: [3/4] UART_TX DROP: fi_drop=3 uart_delta=2 fwd_delta=5
I (1639) FI_BENCH: [4/4] DUAL TIMEOUT HOOK: lat=202 ms repeat_uart=5 | FI_BENCH=PASS
I (1639) BRIDGE_TIMING: ==================== BENCH FAULT INJECTION T36 ====================
I (1655) BRIDGE_TIMING: task_estop      |   10 |    2000 |    200 |     6 |    287 |    347 |     419 |     476 |    0 |    0
I (1666) BRIDGE_TIMING: task_can_rx_fwd |    4 |    4000 |    400 |   342 |     26 |     83 |     449 |     449 |    0 |    0
I (1677) BRIDGE_TIMING: task_timeout    |   10 |   10000 |    300 |   107 |     16 |     36 |     640 |     640 |    0 |    0
I (1688) BRIDGE_TIMING: task_degraded   |   20 |   20000 |    500 |    28 |     21 |     29 |      34 |      39 |    0 |    0
I (1699) BRIDGE_TIMING: task_status     |  100 |  100000 |    600 |    13 |    132 |    185 |     215 |     215 |    0 |    0
```

---

## 4. Estensione Live Bidirezionale `ESP32-S3 <-> STM32G0` (24 dicembre 2026)

- **Branch:** `esp32/uart-live-g0`
- **Hardware:** `ESP32-S3-N16R8` (`/dev/cu.usbmodem101`, ESP-IDF v6.1.1) collegato via `UART1` reale (`GPIO 6 TX -> J1-4 / PB7`, `GPIO 7 RX <- J1-5 / PB6`, `GND <-> J1-10/11/12`, `460800 baud 8N1`) a `STEVAL-ROBKIT1-2` (`STM32G071CB`, alimentazione `3,3 V` da `STLINK-V3PWR`, motori spenti, log `tDiag` su `USART2` `/dev/cu.usbmodem11402 @ 115200 baud`).
- **Firmware caricato sui due nodi:**
  - `ESP32-S3`: branch `esp32/uart-live-g0` (`CONFIG_BRIDGE_FAULT_INJECTION=y` + `CONFIG_BRIDGE_FAULT_INJ_G0_LIVE_TEST=y`, TWAI loopback + `UART1` reale bidirezionale con telemetria G0 `0x40`/`0x41`/`0x50` a `80 frame/s`).
  - `STM32G0`: branch `g0/gradini` (PR `#62`), commit **`f664cdf`**, compilato con `-DG0_PROVE_MOTORI=1` (motori disalimentati e sequenza prove inattiva; task `tCommRx`, `tTelemetry` e `tDiag` identici a `main` post-PR `#56`).
- **Verifiche statiche e host:** `esp32_fault_inj` `6/6 PASS` · `esp32_uart` `56/56 PASS` · `esp32_arbiter` `48/48 PASS` · `esp32_can` `53/53 PASS` · `esp32` `25/25 PASS` · `cppcheck --addon=misra` = **0 violazioni** · `doxygen` strict = **0 warning**.
- **Ambito di copertura rispetto a `g0_uart_link_esp32.md` sez. 6:** questa prova chiude su hardware reale la sola parte delle **cornici corrotte** (`UART_CRC`, `CAN_CRC`) e dello **scarto di singole sequenze duplicate/vecchie** (`SEQ_DUP`, `SEQ_OLD`). Il caso del **comando congelato** (stessa cornice e stessa sequenza ripetute in modo continuo per `> 250 ms` finché il G0 scade in `st=2` e vi resta fino al primo comando nuovo) **non** è esercitato da questo bench e resta validato solo nei test host (`tests/unit/g0_uart`).

### 4.1 Risultati Incrociati `ESP32-S3` <-> `STM32G0` (Run 2 e Run 3 `PASS` + nota Run 1)

> **Criterio di verifica:** il verdetto automatico `FI_G0_LIVE=PASS` stampato sul log seriale controlla solo le asserzioni lato `ESP32-S3`; le risposte del `STM32G0` (`CMD st/id/v/fr/stop`, `RX crc/seq/linea`, `M=0`) sono state verificate manualmente sui log sincronizzati di `USART2`.
>
> **Nota sulla Run 1:** la Run 1 ha mostrato esattamente lo stesso comportamento hardware delle Run 2 e 3 su entrambe le schede (`rx_ok=101`, `fi_corr=4` -> G0 `RX crc +2 / seq +2`, blackout `1200 ms` `st=2 -> st=1`, `UART_RX` loss `fi_rx_drop=560 B`, `to_ev=1`, `err_ucrc=0`, failover `151 ms` `ign_iso=49`, dual timeout `201 ms`, `estop_tx_1200ms=24`, G0 `st=3`, `rx_ok_tot=671` con `0` errori e `0` deadline miss su entrambi i nodi), ma aveva stampato `FI_G0_LIVE=FAIL` per un bug nell'asserzione iniziale del bench (controllava `BRIDGE_ARB_FAULT_G0_TIMEOUT != 0` *dopo* il recovery anziché durante la perdita, mentre `bridge_arbiter_update_g0_liveness()` azzera correttamente il bit al recovery). Dopo la correzione dell'asserzione e della misura di `lat` da `last_rx_ok_ms`, sono state eseguite le **Run 2 e Run 3** riportate in tabella (entrambe `FI_G0_LIVE=PASS`).

| Fase | Guasto iniettato (`ESP32`) | Misura lato `ESP32-S3` (Run 2 / Run 3) | Risposta osservata su `STM32G0` (`USART2`) | Esito |
|---|---|---|---|---|
| **1/5 Warm-up** | Nessuno (`0x20` + `0x21` @ `50 Hz`, `1200 ms`) | `g0_alive=1`, `rx_ok=101` (`w=63 i=25..26 o=12..13`), `uart_tx=60` | Uscita pulita da `STOP`, `CMD st=1 id=20 v=150 w=0 fr=0`, `0` errori | **PASS** |
| **2/5 Corruzioni `UART_TX`** | 1× `CORRUPT_UART_CRC`, 1× `CORRUPT_CAN_CRC`, 1× `CORRUPT_SEQ_DUP`, 1× `CORRUPT_SEQ_OLD` su `0x20` | `fi_corr=4`, `g0_alive=1`, `mode=NORMAL` | **Esattamente `RX crc +2`, `RX seq +2`**, `id=0`, `val=0`, `risinc=0`, `linea=0`; stato resta `st=1` | **PASS** |
| **3/5 Blackout `UART_TX`** | `POINT_UART_TX` + `ACT_DROP` per `1200 ms` (`> 250 ms`), poi ripresa | `fi_drop=58`, `tx_rec=60`, `g0_alive=1`, `mode=NORMAL` | Durante blackout: `CMD st=2 id=20 v=0 w=0 fr=1` (`timeout_rx` incrementato); alla ripresa: ritorno pulito a `st=1 id=20 v=150 fr=0`, `0` errori RX | **PASS** |
| **4/5 Perdita `UART_RX`** | `inject_g0_uart_loss(500 ms)` (`> 250 ms`), poi ripresa | `lat=253 / 252 ms` (target `250 ms`), `flag=1` -> `0` al recovery, `to_ev=1`, `fi_rx_drop=560 B` (`40` frame), `rec=23 / 20 ms`, `rx_rec=51`, `err_ucrc=0` | G0 continua a trasmettere `80 fps` e ricevere `0x20` (`st=1`), `0` errori | **PASS** |
| **5/5 Failover + Dual Stop** | `inject_h7_timeout(220 ms)` -> `inject_dual_timeout()` | `h7_lat=157 / 158 ms`, `ign_iso=49`, `dual_lat=209 / 202 ms`, `estop_tx_1200ms=24` (`20 Hz`), **`FI_G0_LIVE=PASS`** | Handover senza scadenza `id=20 v=150` -> `id=21 v=110` (`st=1`); poi `CMD st=3 v=0 w=0 fr=2` con `20 stop/s` e `tSafety` attivo (`E=9..14 us`) | **PASS** |

- **Totale telemetria reale `G0 -> ESP32` per run:** `rx_ok = 670..672` frame (`0x40`: `419..420`, `0x41`: `167..168`, `0x50`: `84`), **`err_ucrc=0`, `err_mcrc=0`, `dup=0`, `old=0`, `resync=0`, `qdrop=0`**.

### 4.2 Metriche Temporali Sotto Traffico Bidirezionale Reale (`80 fps` G0)

| Nodo / Task | Periodo [ms] | Deadline [us] | WCET max [us] | WCRT max [us] | Deadline Miss |
|---|---:|---:|---:|---:|---:|
| `ESP32 / task_estop` | sporadico (`50 ms` repeat) | `2000` | `680` | **`735`** | `0` |
| `ESP32 / task_can_rx_fwd` | `4` | `4000` | `813` | **`813`** | `0` |
| `ESP32 / task_timeout` | `10` | `10000` | `915` | **`1165`** | `0` |
| `ESP32 / task_degraded` | `20` | `20000` | `104` | **`204`** | `0` |
| `ESP32 / task_status` | `100` | `100000` | `325` | **`803`** | `0` |
| `G0 / tSafety, tMotor, tCommRx, tTelemetry, tImuOdo, tDiag` | `10..100` | — | `tCommRx 369`, `tTelemetry 367`, `tImuOdo 969` | — | **`0` (`M=0`)** |

- **CPU idle `ESP32-S3`:** `IDLE1 = 92%`, `IDLE0 = 95%`. **Stack libero minimo `G0`:** `tSafety S = 376` byte.
- **Nota sul confronto con `tools/rtsa_schedulability/system_model.json`:** i WCET misurati su `ESP32` in questa prova (`task_estop 680 us`, `task_can_rx_fwd 813 us`, `task_timeout 915 us`) sono superiori ai valori `MEASURED_T32_REAL` in `system_model.json` (`303 / 406 / 533 us`) perché includono l'overhead del banco di test (`CONFIG_BRIDGE_FAULT_INJECTION=y` con i 4 hook runtime protetti da spinlock + re-iniezione in loopback TWAI della telemetria G0 reale a `80 fps` + logging su Core 0). Anche inserendo questi WCET di banco nel modello di schedulabilità il sistema resta interamente schedulabile (`0` deadline miss); il firmware operativo mantiene `CONFIG_BRIDGE_FAULT_INJECTION=n` (`0` overhead dagli hook).

### 4.3 Estratto Log Sincronizzato (`Run 2`, `ESP32-S3` + `STM32G0`)

```text
[ 1.167s] [G0   ] CMD st=1 id=20 v=150 w=0 fr=0 n=31475 stop=2869 tx=62714 salt=0
[ 1.171s] [G0   ] RX crc=2 id=0 seq=2 val=0 risinc=0 linea=0
[ 1.381s] [ESP32] I (1544) FI_G0_LIVE: [1/5] WARMUP LIVE: g0_alive=1 rx_ok=101 (w=63 i=25 o=13) uart_tx=60
[ 2.167s] [G0   ] CMD st=1 id=20 v=150 w=0 fr=0 n=31519 stop=2869 tx=62794 salt=0
[ 2.171s] [G0   ] RX crc=4 id=0 seq=4 val=0 risinc=0 linea=0
[ 2.729s] [ESP32] I (2892) FI_G0_LIVE: [2/5] UART_TX CORRUPT -> G0: fi_corr=4 uart_tx=125 g0_alive=1 (atteso su G0: crc+2 seq+2)
[ 3.167s] [G0   ] CMD st=2 id=20 v=0 w=0 fr=1 n=31546 stop=2869 tx=62874 salt=0
[ 4.167s] [G0   ] CMD st=1 id=20 v=150 w=0 fr=0 n=31557 stop=2869 tx=62954 salt=0
[ 5.229s] [ESP32] I (5392) FI_G0_LIVE: [3/5] UART_TX BLACKOUT (1200 ms): fi_drop=58 tx_blk=2 tx_rec=60 g0_alive=1
[ 6.361s] [ESP32] I (6524) FI_G0_LIVE: [4/5] UART_RX G0 LOSS (500 ms): lat=253 ms rec=23 ms flag=1 to_ev=1 fi_rx_drop=560 rx_rec=51 err_ucrc=0
[ 7.167s] [G0   ] CMD st=1 id=21 v=110 w=0 fr=0 n=31695 stop=2869 tx=63194 salt=0
[ 8.167s] [G0   ] CMD st=3 id=21 v=0 w=0 fr=2 n=31716 stop=2877 tx=63274 salt=0
[ 8.999s] [ESP32] I (9162) FI_G0_LIVE: [5/5] FAILOVER+ESTOP LIVE: h7_lat=157 ms ign_iso=49 dual_lat=209 ms estop_tx_1200ms=24 | FI_G0_LIVE=PASS
[ 9.009s] [ESP32] I (9162) FI_G0_LIVE: UART SUMMARY: tx=319 rx_ok=670 (w=419 i=167 o=84) err_ucrc=0 err_mcrc=0 dup=0 old=0 resync=0 qdrop=0
```

A fine sessione è stato riflashato su `ESP32-S3` il firmware operativo pulito di `main` (`CONFIG_BRIDGE_FAULT_INJECTION=n`).
