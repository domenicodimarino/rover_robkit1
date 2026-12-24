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

## 4. Allineamento Contratto `rover.dbc` v1.7 (19 ID, `T30`/`T38` — 24 dicembre 2026)

- **Branch:** `esp32/sim-align-dbc`
- **Hardware:** `ESP32-S3-N16R8` (`/dev/cu.usbmodem101`, ESP-IDF v6.1.1, `CONFIG_SIM_TWAI_MODE_LOOPBACK=y` + `CONFIG_SIM_PROFILE_SCENARIOS=y`).
- **Verifiche statiche e host:** `tests/unit/esp32_sim` **`69/69 PASS`** · cross-check host `sim_protocol.c` vs `g4_app_bridge` + `g4_supervisor` (**`400/400` cicli `NORMAL @ 180 mm/s`**, `0` timeout joystick/ToF/G0, `0` fault IMU) · `cppcheck --addon=misra` (`sim_protocol.c`) = **0 violazioni** · `doxygen` strict = **0 warning** · build ESP-IDF `esp32_can_sim.bin` (`0` errori/warning su entrambi i profili `SCENARIOS` e `LISTEN_ONLY + MONITOR`).
- **Novità principali:**
  - Configurazione via `Kconfig.projbuild`: scelta `TWAI` (`LOOPBACK` / `NORMAL` / `LISTEN_ONLY` per sniffer passivo `T30`) e profilo (`SCENARIOS` `T38` / `MONITOR` passivo `T30` con report finale a `600 s`, inclusa avvertenza di scollegare le board reali emulate in `NORMAL + SCENARIOS`).
  - Modulo puro C `sim_protocol.{h,c}` con copertura e validazione indipendente di **tutti e 19 gli ID** di `rover.dbc`, `0x31 imu_status = 0` (OK per `g4_app_bridge`), cadenza nominale `20 ms` (`0x20`, `0x40`) e `40 ms` (`0x21`, `0x30`, `0x31`, `0x3A`, tutti `< ROVER_TIMEOUT_BOARD_MS = 100 ms`), auto-resync dopo `3` `SEQ_OLD` consecutivi (riavvio veloce), aggiornamento di `dis` su silenzio, monitoraggio `bus-off`/`error-passive`/`rx_drop` e allocazione FreeRTOS statica.

### 4.1 Scenari Verificati su Hardware Reale (ciclo completo `18 s`, `19/19` ID)

| # | Scenario | Comportamento emesso | Verifica RX live su `ESP32-S3` | Esito |
|---:|---|---|---|---|
| 0 | `SIM_SCEN_NOMINAL` | `CMD_H7`/`CMD_G4` (`180 mm/s`) + rotazione 12 ID ausiliari (`0x30..0x33`, `0x38..0x3B`, `0x40..0x41`, `0x50`, `0x58`) | `alive[H7=1 G4=1 ESP=1 G0=1]`, `H7_v=180 G4_v=180 dis=0`, `batt=6000 mV`, `0` errori | **PASS** |
| 1 | `SIM_SCEN_H7_FAIL` | `ISOLATE_G4 (0x19 -> H7)` + `CMD_G4` (`120 mm/s`), `0x38`, `0x3B` | `alive[H7=0 G4=1]`, `G4_v=120`, `0` errori | **PASS** |
| 2 | `SIM_SCEN_G4_FAIL` | `ISOLATE_H7 (0x18 -> G4)` + `CMD_H7` (`120 mm/s`), `0x30`, `0x33` | `alive[H7=1 G4=0]`, `H7_v=120`, `0` errori | **PASS** |
| 3 | `SIM_SCEN_DISAGREE` | `CMD_H7` (`180 mm/s`) vs `CMD_G4` (`100 mm/s`, `|dv|=80 > 30 mm/s`) | `dis=1` rilevato immediatamente, `0` errori | **PASS** |
| 4 | `SIM_SCEN_DUAL_FAIL` | Silenzio totale H7 + G4 (`3 s`) | `alive[H7=0 G4=0]`, `0` frame spuri | **PASS** |
| 5 | `SIM_SCEN_FAULT_INJ` | `ESTOP_H7/G4/ESP32` (`0x10..0x12`) + corruzioni `CRC`, `SEQ_DUP`, `SEQ_OLD` su `CMD_H7` | `crc=50`, `dup=50`, `old=49` rilevati; al ritorno in `NOMINAL` ripresa pulita con `0` errori aggiuntivi | **PASS** |

### 4.2 Estratto Report Loopback Hardware (`t = 18001 ms`)

```text
I (243) ESP32_SIM: ESP32 CAN Simulator avviato | 500000 bps | TX=4 RX=5 | twai=LOOPBACK | profile=SCENARIOS | IDs=19
I (18254) ESP32_SIM: ==================== CAN REPORT (t=18001 ms) ====================
I (18257) ESP32_SIM:   0x10 ESTOP_H7       | ok=  150 crc=  0 dup=  0 old=  0
I (18264) ESP32_SIM:   0x11 ESTOP_G4       | ok=    1 crc=  0 dup=  0 old=  0
I (18271) ESP32_SIM:   0x12 ESTOP_ESP32    | ok=    1 crc=  0 dup=  0 old=  0
I (18278) ESP32_SIM:   0x18 ISOLATE_H7     | ok=    1 crc=  0 dup=  0 old=  0
I (18284) ESP32_SIM:   0x19 ISOLATE_G4     | ok=    1 crc=  0 dup=  0 old=  0
I (18291) ESP32_SIM:   0x20 CMD_H7         | ok=  451 crc= 50 dup= 50 old= 49
I (18298) ESP32_SIM:   0x21 CMD_G4         | ok=  450 crc=  0 dup=  0 old=  0
I (18305) ESP32_SIM:   0x30 H7_TOF_DIST    | ok=  325 crc=  0 dup=  0 old=  0
I (18312) ESP32_SIM:   0x31 H7_ATTITUDE    | ok=   25 crc=  0 dup=  0 old=  0
I (18319) ESP32_SIM:   0x32 H7_HEADING     | ok=   25 crc=  0 dup=  0 old=  0
I (18326) ESP32_SIM:   0x33 H7_HEALTH      | ok=  175 crc=  0 dup=  0 old=  0
I (18332) ESP32_SIM:   0x38 G4_SONAR_DIST  | ok=  325 crc=  0 dup=  0 old=  0
I (18339) ESP32_SIM:   0x39 G4_SONAR_TEMP  | ok=   25 crc=  0 dup=  0 old=  0
I (18346) ESP32_SIM:   0x3A ESP32_JOY      | ok=   25 crc=  0 dup=  0 old=  0
I (18353) ESP32_SIM:   0x3B G4_HEALTH      | ok=  175 crc=  0 dup=  0 old=  0
I (18360) ESP32_SIM:   0x40 G0_WHEEL       | ok=   25 crc=  0 dup=  0 old=  0
I (18367) ESP32_SIM:   0x41 G0_IMU_DIAG    | ok=   25 crc=  0 dup=  0 old=  0
I (18374) ESP32_SIM:   0x50 G0_ODOMETRY    | ok=   25 crc=  0 dup=  0 old=  0
I (18380) ESP32_SIM:   0x58 ESP32_STATUS   | ok=   25 crc=  0 dup=  0 old=  0
I (18387) ESP32_SIM: TOTALS: ids=19/19 ok=2255 crc=50 dup=50 old=49 unk=0 dlc=0 drop=0 boff=0 epas=0 | batt H7=6000mV G4=6000mV
```

A fine prova è stato ripristinato su `ESP32-S3` il firmware operativo `firmware/esp32`.
