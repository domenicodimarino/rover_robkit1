# Evidenze Bench Hardware Arbitro ESP32 – T32-esp (ESP32-S3-N16R8)

**Data prova:** 14 dicembre 2026  
**Branch:** `esp32/arbiter-t32`  
**Hardware:** ESP32-S3-N16R8 (porta `/dev/cu.usbmodem5CF90061861`, ESP-IDF v6.1.1)  
**Verifiche statiche e host:** `tests/unit` `24/24 PASS` · `tests/unit/esp32_can` `53/53 PASS` · `tests/unit/esp32_uart` `47/47 PASS` · `tests/unit/esp32_arbiter` `46/46 PASS` · `tests/unit/sil_kinematics` `10/10 + 250/250 PASS` · `cppcheck --addon=misra` = **0 violazioni** · `doxygen` = **0 warning**

---

## 1. Configurazione della Prova

- **Firmware sotto test:** modalità bench reale (`CONFIG_BRIDGE_ARBITER_BENCH_TEST=y`) su FreeRTOS `1000 Hz`:
  - **Core 1 (hard RT):** i 5 task operativi reali (`task_estop`, `task_can_rx_fwd`, `task_timeout`, `task_degraded`, `task_status`) con arbitro `bridge_arbiter.{h,c}`, nessun carico stub finto.
  - **Core 0:** task `arbiter_bench` (priorità `5`) che inietta traffico `rover.dbc` (`0x20 CMD_H7`, `0x21 CMD_G4`) tramite il controller TWAI reale in self-test loopback (`500 kbit/s`, `TX=GPIO 4`) mentre `UART_NUM_1` trasmette in modalità `NORMAL` (`460800 baud`, `GPIO 6`).
- **Scopo:** validare su hardware reale il forwarding esclusivo `CAN -> UART`, il failover `H7 -> G4` (`150 ± 10 ms`), la persistenza dell'isolamento permanente dopo riavvio di H7, la doppia avaria (`200 ms`), la ripetizione di `ESTOP_ESP32 (0x12)` ogni `50 ms` verso G0/CAN, `ESP32_STATUS (0x58)` ogni `100 ms` e il rispetto di tutte le deadline (inclusa `task_estop <= 2000 us` sotto carico reale).

---

## 2. Risultati Osservati su Hardware Reale

### Fase 1 — Funzionamento `NORMAL` (`1000 ms`, `PASS`)

- **Traffico iniettato (`20 ms`):** `50` frame `0x20 CMD_H7` e `50` frame `0x21 CMD_G4`.
- **Esito arbitro:** `mode = 1 (NORMAL)`, `active_master = 1 (H7)`, `fwd_h7 = 50`, `fwd_g4 = 0`, `g4_stby = 50`, `uart_tx = 50` (inoltrato esclusivamente `0x20`).

### Fase 2 — Failover `H7 -> G4` e isolamento permanente (`PASS`)

- **Latenza transizione `NORMAL -> DEGRADED`:** **`153 ms`** (target `150 ± 10 ms`).
- **Stato post-failover:** `active_master = 2 (G4)`, `isolated_mask = 0x01 (ROVER_ISOLATED_H7_BIT)`, `fwd_g4 = 23`.
- **Prova rientro/riavvio H7:** iniettato un frame `0x20 CMD_H7` valido dopo l'isolamento -> scartato senza riattivare H7 (`ign_iso = 1`).

### Fase 3 — Doppia avaria (`200 ms`) e ripetizione `ESTOP_ESP32` (`PASS`)

- **Latenza transizione `DEGRADED -> STOP`:** **`202 ms`** (`reason = DUAL_TIMEOUT`).
- **Ripetizione `ESTOP_ESP32 (0x12)` in `STOP`:** **`6` frame** trasmessi su UART in `300 ms` (periodo `50 ms`, 5× più rapido del watchdog G0 da `250 ms`).

### Fase 4 — Statistiche CAN e profiling temporale su Core 1 (`PASS`)

- **Statistiche TWAI:** `tx = 160` (inclusi `ESP32_STATUS 0x58` e `ESTOP_ESP32 0x12`), `rx_ok = 159`, **`drops = 0`**, **`BENCH = PASS`**.

| Task | Periodo [ms] | Deadline [us] | Runs | Min [us] | Avg [us] | WCET [us] | WCRT [us] | Deadline Miss |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `task_estop` | sporadico | `2000` | `7` | `242` | `258` | `303` | **`355`** | `0` |
| `task_can_rx_fwd` | `4` | `4000` | `538` | `27` | `74` | `406` | **`740`** | `0` |
| `task_timeout` | `10` | `10000` | `185` | `17` | `27` | `533` | **`802`** | `0` |
| `task_degraded` | `20` | `20000` | `36` | `3` | `15` | `31` | **`31`** | `0` |
| `task_status` | `100` | `100000` | `21` | `116` | `164` | `209` | **`836`** | `0` |

Carico CPU FreeRTOS osservato: `IDLE1 = 95%`, `IDLE0 = 91%`, `task_can_rx_fwd = 2%`, `arbiter_bench = 1%`, tutti gli altri task RT `< 1%`.

---

## 3. Estratto Log Seriale di Verifica

```text
I (268) ESP32_BRIDGE: ESP32 Bridge avviato (FreeRTOS 1000 Hz) | CAN TX=4 RX=5 | UART1 TX=6 RX=7 @ 460800 baud
I (270) BRIDGE_CAN: TWAI inizializzato @ 500000 bps (TX=4 RX=4, mode=LOOPBACK)
I (277) BRIDGE_UART: UART1 inizializzata @ 460800 baud (TX=6 RX=7, mode=NORMAL)
I (284) ARB_BENCH: Avvio bench arbitro T32-esp (TWAI loopback reale + UART TX)
I (1290) ARB_BENCH: [1/4] NORMAL: mode=1 master=1 fwd_h7=50 fwd_g4=0 g4_stby=50 uart_tx=50
I (1930) ARB_BENCH: [2/4] FAILOVER: lat=153 ms master=2 iso=0x01 fwd_g4=23 ign_iso=1
I (2435) ARB_BENCH: [3/4] DUAL STOP: lat=202 ms reason=DUAL_TIMEOUT repeat_uart_300ms=6
I (2435) ARB_BENCH: [4/4] STATS CAN: tx=160 rx_ok=159 drops=0 | BENCH=PASS
I (2438) BRIDGE_TIMING: ==================== BENCH ARBITRO REALE T32-ESP ====================
I (2457) BRIDGE_TIMING: task_estop      |   10 |    2000 |    200 |     7 |    242 |    258 |     303 |     355 |    0 |    0
I (2468) BRIDGE_TIMING: task_can_rx_fwd |    4 |    4000 |    400 |   538 |     27 |     74 |     406 |     740 |    0 |    0
I (2479) BRIDGE_TIMING: task_timeout    |   10 |   10000 |    300 |   185 |     17 |     27 |     533 |     802 |    0 |    0
I (2490) BRIDGE_TIMING: task_degraded   |   20 |   20000 |    500 |    36 |      3 |     15 |      31 |      31 |    0 |    0
I (2501) BRIDGE_TIMING: task_status     |  100 |  100000 |    600 |    21 |    116 |    164 |     209 |     836 |    0 |    0
```
