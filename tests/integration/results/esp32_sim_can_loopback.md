# Evidenze Test Loopback CAN `esp32_sim` – T06 (ESP32-S3-N16R8)

**Data prova:** 7 dicembre 2026  
**Branch:** `esp32/sim-t06`  
**Hardware:** ESP32-S3-N16R8 (port `/dev/cu.usbmodem5CF90061861`, ESP-IDF v6.1.1)  
**Verifiche statiche:** `cppcheck --addon=misra` = **0 violazioni** · `doxygen` = **0 warning**

---

## 1. Configurazione della Prova

- **Driver TWAI:** nuova API ESP-IDF v6.1.1 (`esp_twai.h` / `esp_twai_onchip.h`, `twai_new_node_onchip`, `twai_node_register_event_callbacks`, `twai_node_enable`, `twai_node_transmit`, `twai_node_receive_from_isr`).
- **Bitrate e Modalita:** `500 kbit/s` (`ROVER_CAN_BITRATE_BPS`), DLC `8 byte`, modalita self-test loopback senza transceiver fisico (`SIM_TWAI_LOOPBACK = 1U`, `enable_self_test = 1`, `enable_loopback = 1`, `cfg.io_cfg.rx = SIM_PIN_CAN_TX = GPIO_NUM_4` via GPIO matrix per evitare stato `bus off` su pin RX flottante).
- **Task FreeRTOS:** `sim_rx_task` (priorita `6`, coda ISR -> task da `32` frame) e `sim_tx_task` (priorita `5`, ciclo `20 ms`, pacing `4 ms`, durata scenario `3000 ms`).

---

## 2. Scenari Verificati

| # | Scenario | Comportamento trasmesso | Verifica RX (`rover_msg_rx_validate`) | Esito |
|---:|---|---|---|---|
| 1 | `SIM_SCEN_NOMINAL` | `CMD_H7`, `CMD_G4` (200 mm/s) + sensori `H7_TOF_DIST`, `G4_SONAR_DIST` | Frame decodificati correttamente, `seq_err = 0`, `crc_err = 0` | PASS |
| 2 | `SIM_SCEN_H7_FAIL` | Silenzio H7, attiva solo G4 degradata (`120 mm/s`) | Nessun errore di sequenza/CRC sui frame G4 | PASS |
| 3 | `SIM_SCEN_G4_FAIL` | Silenzio G4, attiva solo H7 degradata (`120 mm/s`) | Nessun errore di sequenza/CRC sui frame H7 | PASS |
| 4 | `SIM_SCEN_DUAL_FAIL` | Silenzio totale sul bus (`3 s`) | Nessun frame spurio ricevuto | PASS |
| 5 | `SIM_SCEN_ESTOP_CRC` | `ESTOP_H7` valido + `CMD_H7` con bit flip CRC (`SIM_CRC_FLIP_MASK = 0x01`) | `ESTOP_H7` accettato, `CMD_H7` corrotto rilevato (`crc_err` incrementato) e scartato | PASS |

---

## 3. Risultati Osservati su Hardware Reale

- **Throughput sostenuto in loopback:** `200 frame/s` (`4` frame ogni ciclo da `20 ms` con pacing `4 ms`) senza drop lato ISR/TWAI.
- **Integrita di sequenza e CRC-8:** `seq_err = 0`; tutti i frame nominali decodificati tramite codec `cantools` (`rover_cmd_h7_unpack`, `rover_cmd_g4_unpack`) e i frame corrotti nello Scenario 5 scartati correttamente da `rover_msg_rx_validate()`.

---

## 4. Allineamento Contratto `rover.dbc` v1.7 e Compatibilità H7/G4 (`19` ID, `T30`/`T38` — 24–26 dicembre 2026)

- **Branch:** `esp32/sim-align-dbc` (PR `#66`) + `esp32/sim-h7-compat`
- **Hardware:** `ESP32-S3-N16R8` (`/dev/cu.usbmodem101`, ESP-IDF v6.1.1, `CONFIG_SIM_TWAI_MODE_LOOPBACK=y` + `CONFIG_SIM_PROFILE_SCENARIOS=y`).
- **Verifiche statiche e host:** `tests/unit/esp32_sim` **`93/93 PASS`** (copertura esclusioni su tutte e 4 le board H7/G4/ESP32/G0, verifica `0x40`/`0x3A` in `DISAGREE`, `0x39 sonar_health == 0x07` e perdita multipla consecutiva `seq_gaps`) · cross-check host `sim_protocol.c` vs **`h7_can_link` + `H7_Rover_Controller`** (`NOMINAL` **`197/197 OPERATIONAL`**, `sonar_ok=197/197`; `G4_FAIL` **`145–146/150 DEGRADED`** dopo `NOMINAL` per i 4–5 cicli del timeout G4 da `100 ms` / **`149/150 DEGRADED`** da avvio pulito, `0` `FAULT_STOP`; `FAULT_INJ` su `0x38` `crc=2/seq=3`) e vs **`g4_app_bridge` + `g4_supervisor`** (**`398/398` cicli `NORMAL @ 180 mm/s`**, `0` timeout, `0` fault IMU) · `cppcheck --addon=misra` (`sim_protocol.c`) = **0 violazioni** · `doxygen` strict = **0 warning** · build ESP-IDF `esp32_can_sim.bin` (`0` errori/warning sui profili `LOOPBACK`, `NORMAL + EXCLUDE_REAL_H7 + SCEN_SELECT_NOMINAL` e `LISTEN_ONLY + MONITOR`).
- **Novità principali:**
  - Configurazione via `Kconfig.projbuild`: scelta `TWAI` (`LOOPBACK` / `NORMAL` / `LISTEN_ONLY` per sniffer passivo `T30`), profilo (`SCENARIOS` `T38` / `MONITOR` passivo `T30` con report finale a `600 s`), **selezione ciclica o scenario fisso** (`SIM_SCENARIO_SELECT`) ed **esclusione selettiva degli ID di schede reali** (`SIM_EXCLUDE_REAL_H7/G4/ESP32/G0`) in `NORMAL + SCENARIOS`.
  - Modulo puro C `sim_protocol.{h,c}` con copertura e validazione indipendente di **tutti e 19 gli ID** di `rover.dbc`, `0x31 imu_status = 0` (OK per `g4_app_bridge`), cadenza nominale `20 ms` (`0x20`, `0x40`), `40 ms` (`0x21`, `0x30`, `0x31`, `0x3A`) e `80 ms` (`0x38`, `0x39` in rotazione a 12 cicli — tutti `< ROVER_TIMEOUT_BOARD_MS = 100 ms`), `0x40`/`0x3A` mantenuti attivi in `H7_FAIL`/`G4_FAIL`/`DISAGREE`, iniezione errori `FAULT_INJ` su `0x20` e `0x38`, contatore salti di sequenza `seq_gaps` per `T30`, auto-resync dopo `3` `SEQ_OLD` consecutivi, `fail_retry_cnt = -1` in `NORMAL` con guardia `sim_twai_tx_idle()` (ferma il generatore finché una cornice è in volo senza ACK, evitando accumulo in coda, duplicati e salti `seq > 127` all'accensione ritardata della scheda reale), monitoraggio `bus-off`/`error-passive`/`rx_drop` e allocazione FreeRTOS statica.
  - **Nota sui limiti di `seq_gaps` per `T30`:** il contatore rileva correttamente perdite singole, multiple e il wrap `255 -> 0`; tuttavia, se una scheda reale viene riavviata mentre l'ultimo `seq` osservato è compreso tra `129` e `254`, il primo frame con `seq = 0` ha distanza in avanti `< 128` e produce fino a `126` perdite fittizie per ID (mentre `>= 127` perdite consecutive sullo stesso ID vengono classificate come `SEQ_OLD` e non incrementano `seq_gaps`). Nella prova `T30` (10 min continuativi senza riavvii) il contatore resta esatto.

### 4.1 Scenari Verificati su Hardware Reale (ciclo completo `18 s`, `19/19` ID)

| # | Scenario | Comportamento emesso | Verifica RX live su `ESP32-S3` | Esito |
|---:|---|---|---|---|
| 0 | `SIM_SCEN_NOMINAL` | `CMD_H7`/`CMD_G4` (`180 mm/s`) + rotazione 12 cicli di tutti i 12 ID ausiliari (`0x38`/`0x39` ogni `80 ms`, `0x30`/`0x31`/`0x3A` ogni `40 ms`, `0x40` ogni `20 ms`) | `alive[H7=1 G4=1 ESP=1 G0=1]`, `H7_v=180 G4_v=180 dis=0`, `batt=6000 mV`, `0` errori, `gap=0` | **PASS** |
| 1 | `SIM_SCEN_H7_FAIL` | `ISOLATE_G4 (0x19 -> H7)` + `CMD_G4` (`120 mm/s`), `0x38`/`0x39`/`0x3B` + `0x40`/`0x3A` attivi | `alive[H7=0 G4=1 ESP=1 G0=1]`, `G4_v=120`, `0` errori | **PASS** |
| 2 | `SIM_SCEN_G4_FAIL` | `ISOLATE_H7 (0x18 -> G4)` + `CMD_H7` (`120 mm/s`), `0x30`/`0x31`/`0x33` + `0x40`/`0x3A` attivi | `alive[H7=1 G4=0 ESP=1 G0=1]`, `H7_v=120`, `0` errori | **PASS** |
| 3 | `SIM_SCEN_DISAGREE` | `CMD_H7` (`180 mm/s`) vs `CMD_G4` (`100 mm/s`, `|dv|=80 > 30 mm/s`) + `0x40`/`0x3A`/`0x38`/`0x39`/`0x30` | `alive[H7=1 G4=1 ESP=1 G0=1]`, `dis=1` rilevato immediatamente, `0` errori | **PASS** |
| 4 | `SIM_SCEN_DUAL_FAIL` | Silenzio totale H7 + G4 (`3 s`) | `alive[H7=0 G4=0 ESP=0 G0=0]`, `dis=0`, `0` frame spuri | **PASS** |
| 5 | `SIM_SCEN_FAULT_INJ` | `ESTOP_H7/G4/ESP32` (`0x10..0x12`) + corruzioni `CRC`, `SEQ_DUP`, `SEQ_OLD` su `CMD_H7 (0x20)` e `G4_SONAR_DIST (0x38)` | `crc=100`, `dup=100`, `old=98` (`50/50/49` su `0x20` e `50/50/49` su `0x38`), `gap=0`; ripresa pulita in `NOMINAL` | **PASS** |

### 4.2 Estratto Report Loopback Hardware (`t = 18001 ms`, 26 dicembre 2026)

```text
I (243) ESP32_SIM: ESP32 CAN Simulator avviato | 500000 bps | TX=4 RX=5 | twai=LOOPBACK | profile=SCENARIOS | IDs=19
I (253) ESP32_SIM: --- Scenario 0: NOMINAL (19 ID, H7+G4 180 mm/s, 4xAA 6000 mV) (excl=0x00) ---
I (18254) ESP32_SIM: ==================== CAN REPORT (t=18001 ms) ====================
I (18257) ESP32_SIM:   0x10 ESTOP_H7       | ok=  150 crc=  0 dup=  0 old=  0 gap=  0
I (18265) ESP32_SIM:   0x11 ESTOP_G4       | ok=    1 crc=  0 dup=  0 old=  0 gap=  0
I (18272) ESP32_SIM:   0x12 ESTOP_ESP32    | ok=    1 crc=  0 dup=  0 old=  0 gap=  0
I (18280) ESP32_SIM:   0x18 ISOLATE_H7     | ok=    1 crc=  0 dup=  0 old=  0 gap=  0
I (18287) ESP32_SIM:   0x19 ISOLATE_G4     | ok=    1 crc=  0 dup=  0 old=  0 gap=  0
I (18295) ESP32_SIM:   0x20 CMD_H7         | ok=  451 crc= 50 dup= 50 old= 49 gap=  0
I (18302) ESP32_SIM:   0x21 CMD_G4         | ok=  375 crc=  0 dup=  0 old=  0 gap=  0
I (18310) ESP32_SIM:   0x30 H7_TOF_DIST    | ok=  225 crc=  0 dup=  0 old=  0 gap=  0
I (18317) ESP32_SIM:   0x31 H7_ATTITUDE    | ok=  150 crc=  0 dup=  0 old=  0 gap=  0
I (18325) ESP32_SIM:   0x32 H7_HEADING     | ok=   13 crc=  0 dup=  0 old=  0 gap=  0
I (18333) ESP32_SIM:   0x33 H7_HEALTH      | ok=   88 crc=  0 dup=  0 old=  0 gap=  0
I (18340) ESP32_SIM:   0x38 G4_SONAR_DIST  | ok=  188 crc= 50 dup= 50 old= 49 gap=  0
I (18348) ESP32_SIM:   0x39 G4_SONAR_TEMP  | ok=  188 crc=  0 dup=  0 old=  0 gap=  0
I (18355) ESP32_SIM:   0x3A ESP32_JOY      | ok=  300 crc=  0 dup=  0 old=  0 gap=  0
I (18363) ESP32_SIM:   0x3B G4_HEALTH      | ok=   87 crc=  0 dup=  0 old=  0 gap=  0
I (18370) ESP32_SIM:   0x40 G0_WHEEL       | ok=  600 crc=  0 dup=  0 old=  0 gap=  0
I (18378) ESP32_SIM:   0x41 G0_IMU_DIAG    | ok=   12 crc=  0 dup=  0 old=  0 gap=  0
I (18385) ESP32_SIM:   0x50 G0_ODOMETRY    | ok=   12 crc=  0 dup=  0 old=  0 gap=  0
I (18393) ESP32_SIM:   0x58 ESP32_STATUS   | ok=   12 crc=  0 dup=  0 old=  0 gap=  0
I (18401) ESP32_SIM: TOTALS: ids=19/19 ok=2855 crc=100 dup=100 old=98 gap=0 resync=0 unk=0 dlc=0 drop=0 boff=0 epas=0 | batt H7=6000mV G4=6000mV
```

A fine prova è stato ripristinato su `ESP32-S3` il firmware operativo `firmware/esp32`.
