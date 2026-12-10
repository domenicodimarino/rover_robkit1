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
