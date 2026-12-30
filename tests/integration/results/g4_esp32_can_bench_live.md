# Report Prova Hardware CAN Live STM32G4 <-> ESP32-S3 (3 Sonar + Temp Interna)

- **Data prova:** 30 dicembre 2026
- **Autori prova:** P2 (Giovanni Adinolfi, STM32G4) e P4 (Domenico Di Marino, ESP32-S3 / CAN)
- **Firmware G4:** `main` (`7efb3e5`, `G4_RTSA_STUB_MODE=0`, 7 task FreeRTOS statici, `g4_supervisor` Embedded Coder, sensore temperatura interno `ADC1_IN16` calibrato `TS_CAL1`/`TS_CAL2`, supporto `ROVER_H7_FAULT_MAG`)
- **Bitrate bus CAN:** `500 kbit/s` (modalita `NORMAL` con ACK fisico su filo)

---

## 1. Setup Hardware al Banco

- **STM32G4 (`NUCLEO-G474RE`):**
  - `FDCAN1` su `PA12` (`FDCAN1_TX`, `CN10` pin 12) e `PA11` (`FDCAN1_RX`, `CN10` pin 14, pin 5 V-tolerant), clock `170 MHz`, `500 kbit/s`.
  - 3 sonar `HC-SR04` collegati su `TIM1` Input Capture (`PA8`/`PB4` Front, `PA9`/`PB5` Left, `PA10`/`PB6` Right).
  - Sensore temperatura interno MCU (`ADC1_IN16`, `640.5` cicli, `VREF+` ST-LINK misurata `3.286 V`).
  - Ingresso batteria `PC1` (`ADC1_IN7`) collegato al banco tramite ponticello diretto `3.3 V -> PC1` (in assenza del pacco `4x AA` e del partitore `33 kOhm / 10 kOhm`).
- **ESP32-S3-N16R8:**
  - `TWAI` a `500 kbit/s` (`TX = GPIO4` diretto verso `CTX`, `RX = GPIO5` da `CRX` tramite partitore resistivo `1 kOhm / 2.2 kOhm`).
- **Bus CAN fisico:**
  - `2x WCMCU-2551` (`MCP2551`) alimentati a `5 V` dalla Nucleo G4, `GND` comune su breadboard, resistenza di terminazione `120 Ohm` tra `CANH` e `CANL`.

---

## 2. Prova A — Link CAN Reale con Bridge Operativo `firmware/esp32` (Reazione `0x12 ESTOP_ESP32`)

Con il firmware operativo `firmware/esp32` attivo sull'ESP32-S3 (senza H7 e G0 sul bus, quindi con emissione di `0x12 ESTOP_ESP32` da parte dell'arbitro), e stato verificato il collegamento fisico bidirezionale e la gestione immediata dell'E-Stop remoto da parte della G4 (lettura diretta registri `FDCAN1` e RAM `s_bridge` via OpenOCD):

| Metrica (STM32G4) | Valore Osservato | Esito |
| :--- | :--- | :--- |
| Registri `FDCAN1` (`ECR` / `PSR`) | `TEC = 0`, `REC = 0`, `LEC = 0` (`NO_ERROR`), `bus_off = 0` | PASS |
| Frame TX G4 (`tx_frames`) | `13.493` (`tx_err_invalid = 0`, `tx_hw_busy = 0`) | PASS |
| Frame RX validati da ESP32 (`rx_frames_ok`) | `5.190` (`esp32_alive = 1`) | PASS |
| Errori RX CAN (`crc`, `seq_dup`, `seq_old`, `drop`) | `0`, `0`, `0`, `0` | PASS |
| Gestione `0x12 ESTOP_ESP32` | Ingresso immediato in `ROVER_MODE_STOP` (`G4_STOP_CAN_ESTOP`, `fault_code = 1`, nessun eco `0x11`) | PASS |
| Sensori locali G4 | `sonar_valid_mask = 7` (3/3 sani), `temp_deci_c = 259` (`25.9 C`), `batt_pct = 100%` | PASS |

---

## 3. Prova B — Ciclo Chiuso `NORMAL` (~6 min) e Frenata Sonar Live (`esp32_sim`)

Con `firmware/esp32_sim` configurato in `SIM_TWAI_MODE_NORMAL`, `SIM_PROFILE_SCENARIOS`, `SIM_EXCLUDE_REAL_G4 = y` (emulazione H7, G0 e joypad sul bus fisico con esclusione degli ID G4):

### 3.1 Stabilita del bus CAN e telemetria G4 (~6 min continui)

| Metrica | Valore Osservato | Esito |
| :--- | :--- | :--- |
| Stato supervisore G4 | Stabile in `mode = NORMAL`, `fc = 0`, `h7 = 1`, `iso = 0` | PASS |
| Sensori G4 a regime | `sonar_h = 7`, `t_dc = 27-28 C`, `batt = 100%` | PASS |
| Frame RX validati in ~6 min continui | **`> 74.300`** sui 4 ID periodici G4 (`0x21`, `0x38`, `0x39`, `0x3B`) | PASS |
| Errori su entrambe le schede (`CRC`, `dup`, `drop`, `Bus-Off`) | **`0`, `0`, `0`, `0`** | PASS |

### 3.2 Reazione ostacolo sonar verificata dal vivo su `0x21 CMD_G4`

| Condizione fisica al banco | Letture sonar (`0x38`) | Comando emesso da G4 (`0x21 CMD_G4`) | Esito |
| :--- | :--- | :--- | :--- |
| Campo libero | `F = 1453 mm`, `L = 1424 mm`, `R = 1429 mm` | `v = 180 mm/s`, `w = 0`, `brk = 0` | PASS |
| Mano davanti ai sensori | `L = 59 -> 23 mm`, `R = 36 -> 5 mm` | `v = 0 mm/s`, `brk = 2` (frenata di emergenza) | PASS |
| Rimozione ostacolo | Campo libero ripristinato | Ripartenza immediata a `v = 180 mm/s`, `brk = 0` | PASS |

---

## 4. Note Operative Emerse al Banco

1. **Interazione `sudden_pending` / `is_stopped` con `0x40 G0_WHEEL_STATE`:**
   - Inizialmente `esp32_sim` trasmetteva `0x40` con velocita ruote fissa a `180 mm/s`: quando allo start scattava un ostacolo improvviso (`sudden_pending`), la G4 manteneva correttamente `brk = 2` in attesa dell'arresto effettivo delle ruote (`is_stopped`, Spec. v1.7). Riflettendo in `0x40` la velocita comandata (`v_ruote = CMD_G4.v`), la G4 si e sbloccata regolarmente e ha eseguito guida, frenata di emergenza e ripartenza in modo coerente.
2. **Mappatura fisica dei 3 sonar (`F` / `L` / `R`) sul supporto:**
   - Coprendo davanti ai supporti si sono mossi i canali `L` e `R` mentre `F` restava intorno a `1450 mm`: verificare la corrispondenza fisica dei 3 connettori `TRIG/ECHO` (`Front = PB4/PA8`, `Left = PB5/PA9`, `Right = PB6/PA10`) al montaggio definitivo sul telaio del rover.
3. **Tensione `0x3B G4_HEALTH.batt_mv` al banco:**
   - La lettura `14190 mV` su `0x3B` e attesa in configurazione da banco perche `PC1` era collegato direttamente al rail `3.3 V` (`3300 mV * (33 kOhm + 10 kOhm) / 10 kOhm = 14190 mV`, saturato a `batt_pct = 100%`). Con il partitore fisico `33 kOhm / 10 kOhm` collegato al pacco `4x AA` (`6.0 V`) la lettura nominale e `~6000 mV`.
