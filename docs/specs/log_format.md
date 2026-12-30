---
title: "Specifica del Formato dei Dati Registrati (T06)"
subtitle: "Progetto Mini Rover — STEVAL-ROBKIT1"
author: "Giovanni Adinolfi (P2 - STM32G4) — Gruppo Mini Rover"
date: "2026-12-10"
version: "1.1"
---

# Specifica del Formato dei Dati Registrati (T06)

## 1. Scopo e Ambito

Questo documento definisce il formato standard dei file di log condivisi dal gruppo durante le fasi di acquisizione sperimentale, simulazione offline in MATLAB/Simulink, confronto tra i supervisori ridondati (`H7` vs `G4`) e validazione finale sul rover fisico.

Tutti i log registrati dalle quattro schede (`H7`, `G4`, `G0`, `ESP32`) o dagli script PC devono rispettare le convenzioni qui riportate per garantire interoperabilità immediata tra i compiti `T21`, `T22-acq`, `T24`, `T26`, `T33`, `T34`, `T37` e `T38`.

---

## 2. Convenzioni Generali

### 2.1 Formato File e Codifica

* **Formato:** CSV (`Comma-Separated Values`), codifica **UTF-8** senza BOM, terminatore di riga **LF** (`\n`).
* **Separatore di campo:** virgola (`,`).
* **Separatore decimale:** punto (`.`), solo ove siano presenti grandezze in virgola mobile (es. log H7/G0). Nei log prodotti da `G4` si privilegiano **interi scalati** (`mm`, `mV`, `dC`, `mm/s`) coerenti con `rover_params.h`.
* **Intestazione:**
  * Le righe iniziali opzionali di metadati iniziano con `#` (es. `# board=G4`, `# date=2026-12-14`, `# test=sonar_3m_30x30`, `# fw_commit=ff6b6c2`).
  * La prima riga non commentata contiene **obbligatoriamente** i nomi esatti delle colonne.
* **Valori mancanti o non validi:** campo numerico sentinella esplicito documentato per ciascun sensore (es. `65535` per misura distanza non valida / timeout, `0` per flag assente), evitando stringhe `NaN` nei file generati da microcontrollore.

### 2.2 Convenzione Nomi File e Cartelle

```text
<YYYYMMDD>_<HHMM>_<board>_<tipo>_<descrizione>.csv
```

* `<board>`: `h7`, `g4`, `g0`, `esp32`, `sys` (log combinato di integrazione).
* `<tipo>`: `motor`, `tof`, `sonar`, `adc`, `can`, `ctrl`, `rtsa`.
* **Esempi:**
  * `20261221_1030_g0_motor_step_openloop_6v.csv`
  * `20261222_1415_h7_tof_ostacolo_15cm_cliff_25cm.csv`
  * `20261215_1100_g4_sonar_pannello_30x30_300cm.csv`
  * `20270201_1600_sys_ctrl_confronto_h7_g4.csv`

I risultati ufficiali delle prove vanno salvati in `tests/integration/results/` suddivisi per tappa (`edc/`, `rtsa/`, `esd/`).

### 2.3 Riferimento Temporale

* Prima colonna obbligatoria in tutti i file: **`t_ms`** (`uint32`), millisecondi monotoni dall'avvio della scheda (tick FreeRTOS / `HAL_GetTick()`).
* Per le misure ad alta risoluzione temporale (es. WCET in `RTSA`), è prevista la colonna aggiuntiva **`t_us`** (`uint32`), microsecondi da contatore `DWT->CYCCNT` o timer `1 MHz`.

---

## 3. Schemi CSV Standard per Tipo di Acquisizione

### 3.1 Identificazione Motori ed Encoder (`motor` — P3/P4, `T22-acq`)

Utilizzato per le prove a gradino open-loop sul pavimento e la taratura del PID a `10 ms` su STM32G0.

```csv
t_ms,pwm_l_pct,pwm_r_pct,enc_l_ticks,enc_r_ticks,vel_l_mms,vel_r_mms,v_batt_mv
```

| Colonna | Tipo | Unità / Dominio | Descrizione |
| :--- | :--- | :--- | :--- |
| `t_ms` | `uint32` | `ms` | Timestamp monotono (campionamento nominale `10 ms`) |
| `pwm_l_pct` | `int16` | `-1000..1000` | Comando duty-cycle motore sinistro (decimi di %, segno = verso) |
| `pwm_r_pct` | `int16` | `-1000..1000` | Comando duty-cycle motore destro (decimi di %, segno = verso) |
| `enc_l_ticks` | `int32` | `tick` | Contatore cumulativo (o delta) encoder sinistro |
| `enc_r_ticks` | `int32` | `tick` | Contatore cumulativo (o delta) encoder destro |
| `vel_l_mms` | `int16` | `mm/s` | Velocità lineare stimata ruota sinistra |
| `vel_r_mms` | `int16` | `mm/s` | Velocità lineare stimata ruota destra |
| `v_batt_mv` | `uint16` | `mV` | Tensione batteria/rail motori durante la prova |

---

### 3.2 Sequenze Reali ToF 8x8 (`tof` — P1 -> P2, `T21` / `T24`)

Utilizzato da P1 (H7, `VL53L8CX` a ~`15 Hz`) per registrare le matrici reali `8x8` su cui P2 sviluppa e valida offline in Simulink la logica 3 zone (Front col `2..5`, Left col `0..1`, Right col `6..7`, arresto `15 cm`, cliff `25 cm`).

```csv
t_ms,frame_id,valid_mask_lo,valid_mask_hi,z00,z01,...,z63
```

| Colonna | Tipo | Unità / Dominio | Descrizione |
| :--- | :--- | :--- | :--- |
| `t_ms` | `uint32` | `ms` | Timestamp di acquisizione del frame |
| `frame_id` | `uint32` | contatore | Numero progressivo frame ToF |
| `valid_mask_lo` | `uint32` | bitmask | Bit `0..31`: validità celle `z00..z31` (`1` = target valido) |
| `valid_mask_hi` | `uint32` | bitmask | Bit `0..31`: validità celle `z32..z63` (`1` = target valido) |
| `z00..z63` | `uint16` | `mm` | Distanze delle 64 zone in ordine row-major: `idx = riga * 8 + colonna` (`riga 0` in alto, `colonna 0` a sinistra). Valore `65535` = misura non valida. |

---

### 3.3 Sensori Perimetrali e Interfaccia Utente G4 (`sonar` — P2, `T33`)

Utilizzato per la validazione al banco dei 3 sonar (`30x30 cm` a `3 m`), la verifica dell'assenza di crosstalk nello schema `F-L-F-R` (`40 ms/slot`) e i test su ostacoli in movimento (`1,5–3,0 m`), joystick, temperatura e batteria.

```csv
t_ms,slot_id,dist_f_mm,dist_l_mm,dist_r_mm,joy_x_raw,joy_y_raw,btn_mask,temp_dc,batt_mv
```

| Colonna | Tipo | Unità / Dominio | Descrizione |
| :--- | :--- | :--- | :--- |
| `t_ms` | `uint32` | `ms` | Timestamp di campionamento |
| `slot_id` | `uint8` | `0..3` | Slot schedulazione sonar (`0=F`, `1=L`, `2=F`, `3=R`) |
| `dist_f_mm` | `uint16` | `mm` | Distanza sonar frontale (`0..4000`, `65535` = timeout) |
| `dist_l_mm` | `uint16` | `mm` | Distanza sonar sinistro `-45 deg` (`0..4000`, `65535` = timeout) |
| `dist_r_mm` | `uint16` | `mm` | Distanza sonar destro `+45 deg` (`0..4000`, `65535` = timeout) |
| `joy_x_raw` | `uint16` | `0..4095` | Lettura ADC1_IN1 (sterzata) |
| `joy_y_raw` | `uint16` | `0..4095` | Lettura ADC1_IN2 (avanzamento) |
| `btn_mask` | `uint8` | bitmask | Bit 0: `BTN_ESTOP`, Bit 1: `BTN_STOP` (`1` = premuto) |
| `temp_dc` | `int16` | `0.1 degC` | Temperatura interna MCU STM32G474 (`ADC1_IN16`, es. `245` = `24.5 degC`) |
| `batt_mv` | `uint16` | `mV` | Tensione pacco batteria stimata da `ADC1_IN7` |

---

### 3.4 Telemetria Sistema e Confronto H7 vs G4 (`ctrl` — P1/P2/P3/P4, `T34` / `T37` / `T38`)

Formato unificato per il logging di sistema, il test di confronto `H7` vs `G4` sugli stessi dati registrati (`T37`) e le prove di fault injection (`T38`).

```csv
t_ms,board_id,sys_mode,fault_flags,cmd_v_mms,cmd_w_mrads,dist_f_mm,dist_l_mm,dist_r_mm,tof_min_mm,pitch_deg10,heading_deg10,vel_l_mms,vel_r_mms,temp_dc,batt_mv,can_seq
```

| Colonna | Tipo | Unità / Dominio | Descrizione |
| :--- | :--- | :--- | :--- |
| `t_ms` | `uint32` | `ms` | Timestamp di sistema |
| `board_id` | `uint8` | enum | `0=NONE`, `1=H7`, `2=G4`, `3=ESP32`, `4=G0` (`rover_board_id_t`) |
| `sys_mode` | `uint8` | enum | `0=INIT`, `1=NORMAL`, `2=DEGRADED_L1`, `3=DEGRADED_L2`, `4=STOP` (`rover_op_mode_t`) |
| `fault_flags` | `uint32` | bitmask | Bit 0..8 mappati ai Guasti `1..9` del Catalogo Malfunzionamenti |
| `cmd_v_mms` | `int16` | `mm/s` | Velocità lineare comandata |
| `cmd_w_mrads` | `int16` | `mrad/s` | Velocità angolare comandata |
| `dist_f_mm`, `dist_l_mm`, `dist_r_mm` | `uint16` | `mm` | Distanze dai 3 sonar |
| `tof_min_mm` | `uint16` | `mm` | Distanza minima valida ToF settore frontale (`65535` = N/D) |
| `pitch_deg10` | `int16` | `0.1 deg` | Angolo di beccheggio stimato da IMU (`+200` = `+20.0 deg`) |
| `heading_deg10` | `int16` | `0.1 deg` | Orientamento stimato (`0..3599`) |
| `vel_l_mms`, `vel_r_mms` | `int16` | `mm/s` | Velocità ruote misurate dagli encoder |
| `temp_dc` | `int16` | `0.1 degC` | Temperatura interna MCU STM32G474 (`ADC1_IN16`) |
| `batt_mv` | `uint16` | `mV` | Tensione batteria |
| `can_seq` | `uint8` | `0..255` | Contatore sequenza frame CAN associato |

---

### 3.5 Misure Temporali e WCET (`rtsa` — Tutti, `T13` / `T14`)

Utilizzato per raccogliere le misure empiriche di tempo di esecuzione (WCET), jitter e latenza end-to-end su tutte e quattro le schede per lo script di analisi di schedulabilità globale.

```csv
t_ms,board_id,task_id,release_us,start_us,finish_us,exec_us,resp_us,deadline_us,missed
```

| Colonna | Tipo | Unità / Dominio | Descrizione |
| :--- | :--- | :--- | :--- |
| `t_ms` | `uint32` | `ms` | Timestamp di registrazione campione |
| `board_id` | `uint8` | enum | `0=NONE`, `1=H7`, `2=G4`, `3=ESP32`, `4=G0` (`rover_board_id_t`) |
| `task_id` | `uint8` | enum | Identificativo numerico del task (tabella in Documento RTSA) |
| `release_us` | `uint32` | `us` | Istante nominale di rilascio |
| `start_us` | `uint32` | `us` | Istante effettivo di inizio esecuzione |
| `finish_us` | `uint32` | `us` | Istante di completamento |
| `exec_us` | `uint32` | `us` | Tempo netto di CPU (`C_i` osservato) |
| `resp_us` | `uint32` | `us` | Tempo di risposta `finish_us - release_us` (`R_i`) |
| `deadline_us` | `uint32` | `us` | Deadline relativa del task (`D_i`) |
| `missed` | `uint8` | `0..1` | `1` se `resp_us > deadline_us`, altrimenti `0` |

---

## 4. Importazione Rapida in MATLAB

Tutti i file definiti in questo documento possono essere importati direttamente in MATLAB/Simulink senza pre-elaborazione manuale:

```matlab
opts = detectImportOptions('20261215_1100_g4_sonar_pannello_30x30_300cm.csv', ...
                           'CommentStyle', '#');
T = readtable('20261215_1100_g4_sonar_pannello_30x30_300cm.csv', opts);
```
