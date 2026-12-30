# Report Prova Hardware CAN Live STM32G4 <-> ESP32-S3 (3 Sonar + Temp Interna)

- **Data prova:** 30 dicembre 2026
- **Autori prova:** P2 (Giovanni Adinolfi, STM32G4) e P4 (Domenico Di Marino, ESP32-S3 / CAN)
- **Firmware G4:** `main` al commit `7efb3e5` (`G4_RTSA_STUB_MODE=0`, 7 task FreeRTOS statici, `g4_supervisor` Embedded Coder, sensore temperatura interno `ADC1_IN16` calibrato `TS_CAL1`/`TS_CAL2`, supporto `ROVER_H7_FAULT_MAG`)
- **Firmware ESP32-S3:**
  - **Prova A (`firmware/esp32` operativo):** compilato da `main` al commit `128ddb6` (ultimo commit su `firmware/esp32`: `a029224` / PR `#65`, prima delle PR `#72` e `#83`). *(A fine sessione, dopo la Prova B, sulla scheda e stato ripristinato `firmware/esp32` dalla PR `#83` `907403f`.)*
  - **Prova B (`firmware/esp32_sim`):** compilato da `main` al commit `8781ab3` (ultimo commit su `firmware/esp32_sim`: `b6a7aae` / PR `#73`, sorgenti identici a `main` `7efb3e5`):
    - **Sez. 3.1 (~6 min continui):** stock da `8781ab3` con configurazione Kconfig `SIM_TWAI_MODE_NORMAL=y`, `SIM_PROFILE_SCENARIOS=y`, `SIM_EXCLUDE_REAL_G4=y`, `SIM_SCEN_SELECT_NOMINAL=y` (scenario fisso `NOMINAL`, non ciclico).
    - **Sez. 3.2 (frenata sonar live):** stessa base `8781ab3` e stessa configurazione Kconfig, ma con una **patch temporanea locale al banco** (non presente nel repository, poi revertita) che rifletteva in `0x40 G0_WHEEL_STATE` la velocita comandata (`v_wheel = CMD_G4.v`) e stampava i frame `0x38`/`0x21`. Su `main` (`firmware/esp32_sim/main/sim_protocol.c:348-349`), `0x40` trasmette velocita fissa `180 mm/s`.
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

Con `firmware/esp32` (`main` `128ddb6`, ultimo commit `a029224` / PR `#65`) attivo sull'ESP32-S3 senza H7 e G0 sul bus (emissione di `0x12 ESTOP_ESP32` da parte dell'arbitro), e stato verificato il collegamento fisico bidirezionale e la gestione immediata dell'E-Stop remoto da parte della G4 (lettura diretta registri `FDCAN1` e RAM `s_bridge` via OpenOCD):

| Metrica (STM32G4) | Valore Osservato | Esito |
| :--- | :--- | :--- |
| Registri `FDCAN1` (`ECR` / `PSR`) | `TEC = 0`, `REC = 0`, `LEC = 0` (`NO_ERROR`), `bus_off = 0` | PASS |
| Frame TX G4 (`tx_frames`) | `13.493` (`tx_err_invalid = 0`, `tx_hw_busy = 0`) | PASS |
| Frame RX validati da ESP32 (`rx_frames_ok`) | `5.190` (`esp32_alive = 1`) | PASS |
| Errori RX CAN (`crc`, `seq_dup`, `seq_old`, `drop`) | `0`, `0`, `0`, `0` | PASS |
| Gestione `0x12 ESTOP_ESP32` | Ingresso immediato in `ROVER_MODE_STOP` (`G4_STOP_CAN_ESTOP`, `fault_code = 1`, nessun eco `0x11`) | PASS |
| Sensori locali G4 | `sonar_valid_mask = 7` (3/3 sani), `temp_deci_c = 259` (`25.9 C`), `batt_pct = 100%` | PASS |

---

## 3. Prova B — Ciclo Chiuso `NORMAL` (~6 min) e Frenata Sonar Laterali (`esp32_sim`)

### 3.1 Stabilita del bus CAN e telemetria G4 (~6 min continui, `esp32_sim` stock da `8781ab3`)

Configurazione Kconfig esatta: `SIM_TWAI_MODE_NORMAL=y`, `SIM_PROFILE_SCENARIOS=y`, `SIM_EXCLUDE_REAL_G4=y`, `SIM_SCEN_SELECT_NOMINAL=y` (scenario fisso `NOMINAL`: H7 simulata sempre attiva, da cui `h7 = 1` continuo per tutta la durata).

| Metrica | Valore Osservato | Esito |
| :--- | :--- | :--- |
| Stato supervisore G4 | Stabile in `mode = NORMAL`, `fc = 0`, `h7 = 1`, `iso = 0` | PASS |
| Sensori G4 a regime | `sonar_h = 7`, `t_dc = 27-28 C`, `batt = 100%` | PASS |
| Frame RX validati in ~6 min continui | **`> 74.300`** sui 4 ID periodici G4 (`0x21`, `0x38`, `0x39`, `0x3B`) | PASS |
| Errori su entrambe le schede (`CRC`, `dup`, `drop`, `Bus-Off`) | **`0`, `0`, `0`, `0`** | PASS |

### 3.2 Reazione ostacolo sui canali sonar laterali (`L`/`R`) su `0x21 CMD_G4` (con patch locale `0x40`)

Eseguita sulla stessa base `8781ab3` (`SIM_SCEN_SELECT_NOMINAL=y`) con una patch temporanea locale su `esp32_sim` (non nel repository, vedi Nota 1) che rifletteva `v_wheel = CMD_G4.v` in `0x40 G0_WHEEL_STATE` e loggava `0x38`/`0x21`.

| Condizione fisica al banco | Letture sonar (`0x38`) | Comando emesso da G4 (`0x21 CMD_G4`) | Esito |
| :--- | :--- | :--- | :--- |
| Campo libero | `F = 1453 mm`, `L = 1424 mm`, `R = 1429 mm` | `v = 180 mm/s`, `w = 0`, `brk = 0` | PASS |
| Mano davanti ai supporti (attivati **solo i canali laterali `L` e `R`**; `F` invariato a `~1450 mm`) | `F ~ 1450 mm`, `L = 59 -> 23 mm`, `R = 36 -> 5 mm` | `v = 0 mm/s`, `brk = 2` (frenata di emergenza) | PASS (canali `L`/`R`) |
| Rimozione ostacolo | Campo libero ripristinato | Ripartenza immediata a `v = 180 mm/s`, `brk = 0` | PASS |

**Limite della prova 3.2:** la frenata e stata verificata sui canali **laterali (`L` e `R`)**; il canale **frontale (`F`)** non e stato coperto in frenata durante questa sessione e va verificato espressamente (vedi Nota 2).

---

## 4. Note Operative e Azioni Aperte prima del Montaggio

1. **Riproducibilita di `esp32_sim` su `0x40 G0_WHEEL_STATE`:**
   - Su `main` (`8781ab3`, `firmware/esp32_sim/main/sim_protocol.c:348-349`), `esp32_sim` invia in `0x40` velocita ruote fissa a `180 mm/s`: se allo start scatta un ostacolo improvviso (`sudden_pending`), la G4 mantiene correttamente `brk = 2` in attesa dell'arresto ruote (`is_stopped`, Spec. v1.7).
   - Nella Sez. 3.2 la riflessione `v_wheel = CMD_G4.v` su `0x40` e stata applicata con una patch locale temporanea al banco (poi revertita). Per rendere la Sez. 3.2 ripetibile direttamente da `main` senza patch locali, occorrera aggiungerla come opzione dedicata in una futura PR su `firmware/esp32_sim`.
2. **Verifica mappatura fisica e frenata del canale frontale (`F`) prima del montaggio sul telaio:**
   - Nella Sez. 3.2, coprendo davanti ai supporti si sono mossi solo i canali `L` e `R` mentre `F` restava a `~1450 mm` (possibile connettore `TRIG`/`ECHO` scambiato tra frontale e un laterale, oppure posizione della mano sul supporto).
   - **Azione aperta:** prima del montaggio definitivo sul telaio del rover, verificare singolarmente ciascuno dei 3 sensori (`Front = PB4/PA8`, `Left = PB5/PA9`, `Right = PB6/PA10`) e ripetere la prova di frenata coprendo direttamente il canale frontale `F`.
3. **Tensione `0x3B G4_HEALTH.batt_mv` al banco:**
   - La lettura `14190 mV` su `0x3B` e attesa in configurazione da banco perche `PC1` era collegato direttamente al rail `3.3 V` (`3300 mV * (33 kOhm + 10 kOhm) / 10 kOhm = 14190 mV`, saturato a `batt_pct = 100%`). Con il partitore fisico `33 kOhm / 10 kOhm` collegato al pacco `4x AA` (`6.0 V`) la lettura nominale e `~6000 mV`.
