# Analisi Preliminare di Schedulabilita Globale RTSA (T13)

**Progetto:** Mini Rover STEVAL-ROBKIT1  
**Autore:** Giovanni Adinolfi (P2 - STM32G4); task set H7: Edmondo Battipaglia (P1 - STM32H7); task set G0: Alessandro Scandone (P3 - STM32G0)  
**Data:** 2026-12-24  
**Strumento:** `tools/rtsa_schedulability/analyze_schedulability.py` (modello `system_model.json`)

---

## 1. Riepilogo Globale delle 4 Board

| Board | MCU | Origine WCET | Modalita | $U_T = \sum C_i/T_i$ | $U_D = \sum C_i/D_i$ | Bound $U_{LL}$ | Test $U_D$ | RTA | Esito |
|---|---|---|---|---:|---:|---:|---|---|---|
| `STM32H7` | STM32H725 (Cortex-M7 @ 520 MHz) | `ESTIMATED` | `NORMAL` | 27.20% | 106.45% | 72.41% | CHECK | PASS | PASS |
| `STM32H7` | STM32H725 (Cortex-M7 @ 520 MHz) | `ESTIMATED` | `DEGRADED` | 32.20% | 120.74% | 72.05% | CHECK | PASS | PASS |
| `STM32G4` | STM32G474RE (Cortex-M4F @ 170 MHz) | `MEASURED_T10_STUB` | `NORMAL` | 13.58% | 19.21% | 73.48% | PASS | PASS | PASS |
| `STM32G4` | STM32G474RE (Cortex-M4F @ 170 MHz) | `MEASURED_T10_STUB` | `DEGRADED` | 11.92% | 17.57% | 73.48% | PASS | PASS | PASS |
| `ESP32` | ESP32-S3 Core 1 (Xtensa LX7 @ 160 MHz) | `MEASURED_T32_REAL` | `NORMAL` | 18.72% | 30.84% | 75.68% | PASS | PASS | PASS |
| `ESP32` | ESP32-S3 Core 1 (Xtensa LX7 @ 160 MHz) | `MEASURED_T32_REAL` | `DEGRADED` | 18.87% | 30.99% | 74.35% | PASS | PASS | PASS |
| `STM32G0` | STM32G071 (Cortex-M0+ @ 64 MHz, soft-float) | `MEASURED` | `NORMAL` | 92.04% | 93.16% | 72.86% | CHECK | PASS | PASS |

`CHECK` nel test $U_D$: il criterio e solo sufficiente e, superato il bound, non conclude. Decide la RTA esatta. Succede dove le deadline sono molto piu corte dei periodi (H7) o dove un task a bassa priorita occupa a lungo la CPU (tDiag del G0, stampa bloccante su seriale).

---

## 2. Dettaglio Response Time Analysis (RTA) per Board

### STM32H7 – Modalita `NORMAL` (`ESTIMATED`)

| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $J$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `task_stop` | 40 | 10.0 | 2000 | 150 | 20 | 190 | N/D | 1810 | PASS |
| `task_can` | 36 | 2.0 | 400 | 150 | 20 | 340 | N/D | 60 | PASS |
| `task_sensors` | 32 | 20.0 | 5000 | 1200 | 20 | 1540 | N/D | 3460 | PASS |
| `task_supervision` | 30 | 20.0 | 6000 | 1500 | 20 | 3190 | N/D | 2810 | PASS |
| `task_tof` | 27 | 66.7 | 15000 | 1500 | 20 | 4840 | N/D | 10160 | PASS |
| `task_uart` | 22 | 20.0 | 20000 | 300 | 20 | 5140 | N/D | 14860 | PASS |
| `task_diag` | 12 | 100.0 | 100000 | 800 | 20 | 5940 | N/D | 94060 | PASS |
| `task_sd` | 8 | 200.0 | 200000 | 300 | 20 | 6370 | N/D | 193630 | PASS |

### STM32H7 – Modalita `DEGRADED` (`ESTIMATED`)

| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $J$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `task_stop` | 40 | 10.0 | 2000 | 150 | 20 | 190 | N/D | 1810 | PASS |
| `task_can` | 36 | 2.0 | 400 | 150 | 20 | 340 | N/D | 60 | PASS |
| `task_sensors` | 32 | 20.0 | 5000 | 1200 | 20 | 1540 | N/D | 3460 | PASS |
| `task_supervision` | 30 | 20.0 | 6000 | 1500 | 20 | 3190 | N/D | 2810 | PASS |
| `task_degraded` | 29 | 20.0 | 7000 | 1000 | 20 | 4340 | N/D | 2660 | PASS |
| `task_tof` | 27 | 66.7 | 15000 | 1500 | 20 | 5840 | N/D | 9160 | PASS |
| `task_uart` | 22 | 20.0 | 20000 | 300 | 20 | 6290 | N/D | 13710 | PASS |
| `task_diag` | 12 | 100.0 | 100000 | 800 | 20 | 7090 | N/D | 92910 | PASS |
| `task_sd` | 8 | 200.0 | 200000 | 300 | 20 | 7370 | N/D | 192630 | PASS |

### STM32G4 – Modalita `NORMAL` (`MEASURED_T10_STUB`)

| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $J$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `task_stop` | 40 | 10.0 | 2000 | 141 | 20 | 181 | 150 | 1819 | PASS |
| `task_temp` | 35 | 10.0 | 10000 | 337 | 20 | 518 | 337 | 9482 | PASS |
| `task_supervision` | 30 | 20.0 | 20000 | 997 | 20 | 1515 | 1030 | 18485 | PASS |
| `task_tx` | 25 | 20.0 | 20000 | 422 | 20 | 1937 | 449 | 18063 | PASS |
| `task_sonar` | 20 | 40.0 | 40000 | 380 | 20 | 2317 | 1860 | 37683 | PASS |
| `task_diag` | 12 | 100.0 | 100000 | 750 | 20 | 3047 | 2618 | 96953 | PASS |

### STM32G4 – Modalita `DEGRADED` (`MEASURED_T10_STUB`)

| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $J$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `task_stop` | 40 | 10.0 | 2000 | 141 | 20 | 181 | 150 | 1819 | PASS |
| `task_temp` | 35 | 10.0 | 10000 | 337 | 20 | 518 | 337 | 9482 | PASS |
| `task_degraded` | 30 | 20.0 | 20000 | 667 | 20 | 1185 | 999 | 18815 | PASS |
| `task_tx` | 25 | 20.0 | 20000 | 422 | 20 | 1607 | 449 | 18393 | PASS |
| `task_sonar` | 20 | 40.0 | 40000 | 380 | 20 | 1987 | 1860 | 38013 | PASS |
| `task_diag` | 12 | 100.0 | 100000 | 750 | 20 | 2717 | 2618 | 97283 | PASS |

### ESP32 – Modalita `NORMAL` (`MEASURED_T32_REAL`)

| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $J$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `task_estop` | 20 | 10.0 | 2000 | 303 | 50 | 403 | 355 | 1597 | PASS |
| `task_can_rx_fwd` | 18 | 4.0 | 4000 | 406 | 250 | 1009 | 740 | 2991 | PASS |
| `task_timeout` | 15 | 10.0 | 10000 | 533 | 250 | 1542 | 802 | 8458 | PASS |
| `task_status` | 8 | 100.0 | 100000 | 209 | 250 | 1701 | 836 | 98299 | PASS |

### ESP32 – Modalita `DEGRADED` (`MEASURED_T32_REAL`)

| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $J$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `task_estop` | 20 | 10.0 | 2000 | 303 | 50 | 403 | 355 | 1597 | PASS |
| `task_can_rx_fwd` | 18 | 4.0 | 4000 | 406 | 250 | 1009 | 740 | 2991 | PASS |
| `task_timeout` | 15 | 10.0 | 10000 | 533 | 250 | 1542 | 802 | 8458 | PASS |
| `task_degraded` | 12 | 20.0 | 20000 | 31 | 250 | 1573 | 31 | 18427 | PASS |
| `task_status` | 8 | 100.0 | 100000 | 209 | 250 | 1732 | 836 | 98268 | PASS |

### STM32G0 – Modalita `NORMAL` (`MEASURED`)

| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $J$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `TIM17_IRQ` | 56 | 0.8 | 800 | 5 | 30 | 53 | N/D | 747 | PASS |
| `tSafety` | 48 | 10.0 | 2000 | 28 | 30 | 81 | 43 | 1919 | PASS |
| `tMotor` | 40 | 10.0 | 10000 | 584 | 30 | 665 | 599 | 9335 | PASS |
| `tCommRx` | 32 | 15.0 | 15000 | 1682 | 30 | 2356 | 855 | 12644 | PASS |
| `tTelemetry` | 31 | 20.0 | 20000 | 714 | 7058 | 10102 | 4644 | 9898 | PASS |
| `tImuOdo` | 24 | 20.0 | 20000 | 3960 | 30 | 7057 | 4259 | 12943 | PASS |
| `tDiag` | 8 | 100.0 | 100000 | 50762 | 30 | 92590 | 52050 | 7410 | PASS |

---

## 3. Analisi del Bus CAN 500 kbit/s (`firmware/common/rover.dbc`)

- **Bitrate:** `500000 bit/s` · **Lunghezza peggiore (con bit stuffing):** `135 bit` (`0.270 ms/frame`)
- **Utilizzazione bus (solo frame periodici):** **15.93%**
- **Utilizzazione bus (worst-case inclusi sporadici E-Stop/Isolate):** **20.52%**
- **Esito globale CAN RTA (Tindell / Davis 2007):** **PASS**

| ID | Messaggio | Mittente | Tipo | $T$ [ms] | $D$ [ms] | $R_{CAN}$ [ms] | Esito |
|---|---|---|---|---:|---:|---:|---|
| `0x010` | `ESTOP_H7` | `H7` | Sporadico | 20.0 | 5.0 | 0.640 | PASS |
| `0x011` | `ESTOP_G4` | `G4` | Sporadico | 20.0 | 5.0 | 0.910 | PASS |
| `0x012` | `ESTOP_ESP32` | `ESP32` | Sporadico | 20.0 | 5.0 | 1.180 | PASS |
| `0x018` | `ISOLATE_H7` | `H7` | Sporadico | 100.0 | 10.0 | 1.550 | PASS |
| `0x019` | `ISOLATE_G4` | `G4` | Sporadico | 100.0 | 10.0 | 1.820 | PASS |
| `0x020` | `CMD_H7` | `H7` | Periodico | 20.0 | 20.0 | 2.090 | PASS |
| `0x021` | `CMD_G4` | `G4` | Periodico | 20.0 | 20.0 | 2.360 | PASS |
| `0x030` | `H7_TOF_DIST` | `H7` | Periodico | 20.0 | 20.0 | 2.630 | PASS |
| `0x031` | `H7_ATTITUDE_TOF` | `H7` | Periodico | 20.0 | 20.0 | 2.900 | PASS |
| `0x032` | `H7_HEADING_IMU` | `H7` | Periodico | 20.0 | 20.0 | 3.170 | PASS |
| `0x033` | `H7_HEALTH` | `H7` | Periodico | 20.0 | 20.0 | 3.440 | PASS |
| `0x038` | `G4_SONAR_DIST` | `G4` | Periodico | 20.0 | 20.0 | 3.710 | PASS |
| `0x039` | `G4_SONAR_TEMP` | `G4` | Periodico | 20.0 | 20.0 | 3.980 | PASS |
| `0x03A` | `ESP32_JOYSTICK` | `ESP32` | Periodico | 20.0 | 20.0 | 4.250 | PASS |
| `0x03B` | `G4_HEALTH` | `G4` | Periodico | 20.0 | 20.0 | 4.520 | PASS |
| `0x040` | `G0_WHEEL_STATE` | `ESP32` | Periodico | 20.0 | 20.0 | 4.790 | PASS |
| `0x041` | `G0_IMU_DIAG` | `ESP32` | Periodico | 50.0 | 50.0 | 5.060 | PASS |
| `0x050` | `G0_ODOMETRY` | `ESP32` | Periodico | 100.0 | 100.0 | 5.330 | PASS |
| `0x058` | `ESP32_STATUS` | `ESP32` | Periodico | 100.0 | 100.0 | 5.330 | PASS |

---

## 4. Analisi Latenza End-to-End Sensore -> Motore (Vincolo <= 250 ms)

| Catena Critica | Latenza Totale [ms] | Limite [ms] | Margine [ms] | Esito |
|---|---:|---:|---:|---|
| Catena 1 (NORMAL via H7): Sonar frontale -> G4 -> CAN G4_SONAR_DIST -> H7 -> CAN CMD_H7 -> ESP32 -> UART -> G0 PID | **172.93** | 250 | 77.07 | PASS |
| Catena 2 (NORMAL via H7, emergenza <75cm): Sonar laterale +/-45 deg -> G4 -> CAN G4_SONAR_DIST -> H7 -> CAN CMD_H7 -> ESP32 -> UART -> G0 PID | **239.33** | 250 | 10.67 | PASS |
| Catena 3 (DEGRADED solo G4): Sonar frontale -> G4 -> CAN CMD_G4 -> ESP32 -> UART -> G0 PID | **141.49** | 250 | 108.51 | PASS |
| Catena 4 (DEGRADED solo G4): Sonar laterale +/-45 deg -> G4 -> CAN CMD_G4 -> ESP32 -> UART -> G0 PID | **221.49** | 250 | 28.51 | PASS |
| Catena 5 (NORMAL via H7): ToF 8x8 / Cliff -> H7 -> CAN CMD_H7 -> ESP32 -> UART -> G0 PID | **119.27** | 250 | 130.73 | PASS |
| Catena 6 (E-Stop diretto, solo a G4 master): Pulsante/Emergenza G4 -> CAN ESTOP_G4 -> ESP32 E-Stop -> UART -> G0 Safety | **4.54** | 250 | 245.46 | PASS |

### Scomposizione contributi end-to-end

- **Catena 1 (NORMAL via H7): Sonar frontale -> G4 -> CAN G4_SONAR_DIST -> H7 -> CAN CMD_H7 -> ESP32 -> UART -> G0 PID** (`172.93 ms`):
  - `attesa_slot_sonar_frontale (2x40ms)`: `80.000 ms`
  - `volo_eco_sonar_3m`: `18.000 ms`
  - `attesa_periodo_G4_sup`: `20.000 ms`
  - `WCRT_G4_sup_plus_tx`: `3.452 ms`
  - `WCRT_CAN_G4_SONAR_DIST_0x038`: `3.710 ms`
  - `attesa_periodo_H7_sup`: `20.000 ms`
  - `H7_consegna_a_istante_fisso_plus_WCRT_can`: `7.340 ms`
  - `WCRT_CAN_CMD_H7_0x020`: `2.090 ms`
  - `ESP32_pacing_plus_WCRT_fwd`: `5.009 ms`
  - `UART_ESP32_G0_14B`: `0.304 ms`
  - `WCRT_G0_tCommRx`: `2.356 ms`
  - `G0_periodo_plus_WCRT_pid`: `10.665 ms`
- **Catena 2 (NORMAL via H7, emergenza <75cm): Sonar laterale +/-45 deg -> G4 -> CAN G4_SONAR_DIST -> H7 -> CAN CMD_H7 -> ESP32 -> UART -> G0 PID** (`239.33 ms`):
  - `attesa_slot_sonar_laterale (4x40ms)`: `160.000 ms`
  - `volo_eco_sonar_75cm`: `4.400 ms`
  - `attesa_periodo_G4_sup`: `20.000 ms`
  - `WCRT_G4_sup_plus_tx`: `3.452 ms`
  - `WCRT_CAN_G4_SONAR_DIST_0x038`: `3.710 ms`
  - `attesa_periodo_H7_sup`: `20.000 ms`
  - `H7_consegna_a_istante_fisso_plus_WCRT_can`: `7.340 ms`
  - `WCRT_CAN_CMD_H7_0x020`: `2.090 ms`
  - `ESP32_pacing_plus_WCRT_fwd`: `5.009 ms`
  - `UART_ESP32_G0_14B`: `0.304 ms`
  - `WCRT_G0_tCommRx`: `2.356 ms`
  - `G0_periodo_plus_WCRT_pid`: `10.665 ms`
- **Catena 3 (DEGRADED solo G4): Sonar frontale -> G4 -> CAN CMD_G4 -> ESP32 -> UART -> G0 PID** (`141.49 ms`):
  - `attesa_slot_sonar_frontale (2x40ms)`: `80.000 ms`
  - `volo_eco_sonar_3m`: `18.000 ms`
  - `attesa_periodo_G4_deg`: `20.000 ms`
  - `WCRT_G4_deg_plus_tx`: `2.792 ms`
  - `WCRT_CAN_CMD_G4_0x021`: `2.360 ms`
  - `ESP32_pacing_plus_WCRT_fwd`: `5.009 ms`
  - `UART_ESP32_G0_14B`: `0.304 ms`
  - `WCRT_G0_tCommRx`: `2.356 ms`
  - `G0_periodo_plus_WCRT_pid`: `10.665 ms`
- **Catena 4 (DEGRADED solo G4): Sonar laterale +/-45 deg -> G4 -> CAN CMD_G4 -> ESP32 -> UART -> G0 PID** (`221.49 ms`):
  - `attesa_slot_sonar_laterale (4x40ms)`: `160.000 ms`
  - `volo_eco_sonar_3m`: `18.000 ms`
  - `attesa_periodo_G4_deg`: `20.000 ms`
  - `WCRT_G4_deg_plus_tx`: `2.792 ms`
  - `WCRT_CAN_CMD_G4_0x021`: `2.360 ms`
  - `ESP32_pacing_plus_WCRT_fwd`: `5.009 ms`
  - `UART_ESP32_G0_14B`: `0.304 ms`
  - `WCRT_G0_tCommRx`: `2.356 ms`
  - `G0_periodo_plus_WCRT_pid`: `10.665 ms`
- **Catena 5 (NORMAL via H7): ToF 8x8 / Cliff -> H7 -> CAN CMD_H7 -> ESP32 -> UART -> G0 PID** (`119.27 ms`):
  - `periodo_ToF_15Hz`: `66.670 ms`
  - `WCRT_H7_tof`: `4.840 ms`
  - `attesa_periodo_H7_sup`: `20.000 ms`
  - `H7_consegna_a_istante_fisso_plus_WCRT_can`: `7.340 ms`
  - `WCRT_CAN_CMD_H7_0x020`: `2.090 ms`
  - `ESP32_pacing_plus_WCRT_fwd`: `5.009 ms`
  - `UART_ESP32_G0_14B`: `0.304 ms`
  - `WCRT_G0_tCommRx`: `2.356 ms`
  - `G0_periodo_plus_WCRT_pid`: `10.665 ms`
- **Catena 6 (E-Stop diretto, solo a G4 master): Pulsante/Emergenza G4 -> CAN ESTOP_G4 -> ESP32 E-Stop -> UART -> G0 Safety** (`4.54 ms`):
  - `WCRT_G4_task_stop`: `0.181 ms`
  - `WCRT_CAN_ESTOP_G4_0x011`: `0.910 ms`
  - `WCRT_ESP32_task_estop`: `0.403 ms`
  - `UART_ESP32_G0_14B`: `0.304 ms`
  - `UART_stop_dietro_un_comando`: `0.304 ms`
  - `WCRT_G0_tCommRx`: `2.356 ms`
  - `WCRT_G0_tSafety`: `0.081 ms`

**Nota sulla Catena 2 (Sonar laterale in `NORMAL` via `H7`):** per un ostacolo critico/improvviso entro `75 cm` il tempo di volo dell'eco e `4.4 ms` e la catena rispetta il vincolo (`<= 250 ms`); inoltre, in caso di emergenza, `G4` emette direttamente `ESTOP_G4 (0x011)` senza attendere il ciclo di `H7` (Spec. Sez. 4.5), riducendo ulteriormente il ritardo di arresto. A `3 m` (tracking ostacolo in movimento `1.5-3 m`) il tempo di volo sale a `18 ms` (~`+13.6 ms`), senza vincolo di arresto immediato.
