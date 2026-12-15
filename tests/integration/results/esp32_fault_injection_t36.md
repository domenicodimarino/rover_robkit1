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
