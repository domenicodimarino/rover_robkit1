# Analisi Preliminare di Schedulabilita Globale RTSA (T13)

**Progetto:** Mini Rover STEVAL-ROBKIT1  
**Autore:** Giovanni Adinolfi (P2 - STM32G4)  
**Data:** 2026-12-10  
**Strumento:** `tools/rtsa_schedulability/analyze_schedulability.py` (modello `system_model.json`)

---

## 1. Riepilogo Globale delle 4 Board

| Board | MCU | Origine WCET | Modalita | Utilizzazione $U$ | Bound $U_{LL}$ | RTA | Esito |
|---|---|---|---|---:|---:|---|---|
| `STM32H7` | STM32H725 (Cortex-M7 @ 550 MHz) | `ESTIMATED` | `NORMAL` | 21.20% | 72.86% | PASS | PASS |
| `STM32H7` | STM32H725 (Cortex-M7 @ 550 MHz) | `ESTIMATED` | `DEGRADED` | 18.70% | 72.86% | PASS | PASS |
| `STM32G4` | STM32G474RE (Cortex-M4F @ 170 MHz) | `MEASURED_T10_STUB` | `NORMAL` | 13.58% | 73.48% | PASS | PASS |
| `STM32G4` | STM32G474RE (Cortex-M4F @ 170 MHz) | `MEASURED_T10_STUB` | `DEGRADED` | 11.92% | 73.48% | PASS | PASS |
| `ESP32` | ESP32-S3 Core 1 (Xtensa LX7 @ 160 MHz) | `MEASURED_T10_STUB` | `NORMAL` | 19.61% | 75.68% | PASS | PASS |
| `ESP32` | ESP32-S3 Core 1 (Xtensa LX7 @ 160 MHz) | `MEASURED_T10_STUB` | `DEGRADED` | 22.18% | 74.35% | PASS | PASS |
| `STM32G0` | STM32G071 (Cortex-M0+ @ 64 MHz, soft-float) | `ESTIMATED` | `NORMAL` | 36.50% | 75.68% | PASS | PASS |

---

## 2. Dettaglio Response Time Analysis (RTA) per Board

### STM32H7 – Modalita `NORMAL` (`ESTIMATED`)

| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `task_stop` | 40 | 10.0 | 2000 | 150 | 170 | N/D | 1830 | PASS |
| `task_tof` | 32 | 66.7 | 20000 | 1500 | 1670 | N/D | 18330 | PASS |
| `task_imu_mag` | 30 | 20.0 | 20000 | 1200 | 2870 | N/D | 17130 | PASS |
| `task_supervision` | 28 | 20.0 | 20000 | 1500 | 4370 | N/D | 15630 | PASS |
| `task_tx` | 25 | 20.0 | 20000 | 600 | 4970 | N/D | 15030 | PASS |
| `task_diag` | 12 | 100.0 | 100000 | 800 | 5770 | N/D | 94230 | PASS |
| `task_sd` | 8 | 200.0 | 200000 | 300 | 6050 | N/D | 193950 | PASS |

### STM32H7 – Modalita `DEGRADED` (`ESTIMATED`)

| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `task_stop` | 40 | 10.0 | 2000 | 150 | 170 | N/D | 1830 | PASS |
| `task_tof` | 32 | 66.7 | 20000 | 1500 | 1670 | N/D | 18330 | PASS |
| `task_imu_mag` | 30 | 20.0 | 20000 | 1200 | 2870 | N/D | 17130 | PASS |
| `task_degraded` | 28 | 20.0 | 20000 | 1000 | 3870 | N/D | 16130 | PASS |
| `task_tx` | 25 | 20.0 | 20000 | 600 | 4470 | N/D | 15530 | PASS |
| `task_diag` | 12 | 100.0 | 100000 | 800 | 5270 | N/D | 94730 | PASS |
| `task_sd` | 8 | 200.0 | 200000 | 300 | 5550 | N/D | 194450 | PASS |

### STM32G4 – Modalita `NORMAL` (`MEASURED_T10_STUB`)

| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `task_stop` | 40 | 10.0 | 2000 | 141 | 161 | 150 | 1839 | PASS |
| `task_joy_temp` | 35 | 10.0 | 10000 | 337 | 498 | 337 | 9502 | PASS |
| `task_supervision` | 30 | 20.0 | 20000 | 997 | 1495 | 1030 | 18505 | PASS |
| `task_tx` | 25 | 20.0 | 20000 | 422 | 1917 | 449 | 18083 | PASS |
| `task_sonar` | 20 | 40.0 | 40000 | 380 | 2297 | 1860 | 37703 | PASS |
| `task_diag` | 12 | 100.0 | 100000 | 750 | 3027 | 2618 | 96973 | PASS |

### STM32G4 – Modalita `DEGRADED` (`MEASURED_T10_STUB`)

| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `task_stop` | 40 | 10.0 | 2000 | 141 | 161 | 150 | 1839 | PASS |
| `task_joy_temp` | 35 | 10.0 | 10000 | 337 | 498 | 337 | 9502 | PASS |
| `task_degraded` | 30 | 20.0 | 20000 | 667 | 1165 | 999 | 18835 | PASS |
| `task_tx` | 25 | 20.0 | 20000 | 422 | 1587 | 449 | 18413 | PASS |
| `task_sonar` | 20 | 40.0 | 40000 | 380 | 1967 | 1860 | 38033 | PASS |
| `task_diag` | 12 | 100.0 | 100000 | 750 | 2697 | 2618 | 97303 | PASS |

### ESP32 – Modalita `NORMAL` (`MEASURED_T10_STUB`)

| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `task_estop` | 20 | 10.0 | 2000 | 229 | 254 | 251 | 1746 | PASS |
| `task_can_rx_fwd` | 18 | 4.0 | 4000 | 436 | 690 | 890 | 3310 | PASS |
| `task_timeout` | 15 | 10.0 | 10000 | 580 | 1270 | 1189 | 8730 | PASS |
| `task_status` | 8 | 100.0 | 100000 | 621 | 1866 | 1807 | 98134 | PASS |

### ESP32 – Modalita `DEGRADED` (`MEASURED_T10_STUB`)

| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `task_estop` | 20 | 10.0 | 2000 | 229 | 254 | 251 | 1746 | PASS |
| `task_can_rx_fwd` | 18 | 4.0 | 4000 | 436 | 690 | 890 | 3310 | PASS |
| `task_timeout` | 15 | 10.0 | 10000 | 580 | 1270 | 1189 | 8730 | PASS |
| `task_degraded` | 12 | 20.0 | 20000 | 514 | 1784 | 518 | 18216 | PASS |
| `task_status` | 8 | 100.0 | 100000 | 621 | 2380 | 1807 | 97620 | PASS |

### STM32G0 – Modalita `NORMAL` (`ESTIMATED`)

| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `task_safety` | 40 | 10.0 | 2000 | 200 | 230 | N/D | 1770 | PASS |
| `task_pid_ramps` | 35 | 10.0 | 10000 | 1800 | 2030 | N/D | 7970 | PASS |
| `task_imu_odom` | 25 | 20.0 | 20000 | 2500 | 4530 | N/D | 15470 | PASS |
| `task_telemetry` | 20 | 20.0 | 20000 | 800 | 5300 | N/D | 14700 | PASS |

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
| `0x03A` | `G4_JOYSTICK` | `G4` | Periodico | 20.0 | 20.0 | 4.250 | PASS |
| `0x03B` | `G4_HEALTH` | `G4` | Periodico | 20.0 | 20.0 | 4.520 | PASS |
| `0x040` | `G0_WHEEL_STATE` | `ESP32` | Periodico | 20.0 | 20.0 | 4.790 | PASS |
| `0x041` | `G0_IMU_DIAG` | `ESP32` | Periodico | 50.0 | 50.0 | 5.060 | PASS |
| `0x050` | `G0_ODOMETRY` | `ESP32` | Periodico | 100.0 | 100.0 | 5.330 | PASS |
| `0x058` | `ESP32_STATUS` | `ESP32` | Periodico | 100.0 | 100.0 | 5.330 | PASS |

---

## 4. Analisi Latenza End-to-End Sensore -> Motore (Vincolo <= 250 ms)

| Catena Critica | Latenza Totale [ms] | Limite [ms] | Margine [ms] | Esito |
|---|---:|---:|---:|---|
| Catena 1: Sonar frontale (F-L-F-R) -> G4 -> CAN CMD_G4 -> ESP32 -> UART -> G0 PID | **140.80** | 250 | 109.20 | PASS |
| Catena 2: Sonar laterale +/-45 deg (F-L-F-R) -> G4 -> CAN CMD_G4 -> ESP32 -> UART -> G0 PID | **220.80** | 250 | 29.20 | PASS |
| Catena 3: ToF 8x8 / Cliff -> H7 -> CAN CMD_H7 -> ESP32 -> UART -> G0 PID | **116.79** | 250 | 133.21 | PASS |
| Catena 4: E-Stop locale G4 (PB1) -> CAN ESTOP_G4 -> ESP32 E-Stop -> UART -> G0 Safety | **1.86** | 250 | 248.14 | PASS |

### Scomposizione contributi end-to-end

- **Catena 1: Sonar frontale (F-L-F-R) -> G4 -> CAN CMD_G4 -> ESP32 -> UART -> G0 PID** (`140.80 ms`):
  - `attesa_slot_sonar_frontale (2x40ms)`: `80.000 ms`
  - `volo_eco_sonar_3m`: `18.000 ms`
  - `attesa_periodo_G4_sup`: `20.000 ms`
  - `WCRT_G4_sup_plus_tx`: `3.412 ms`
  - `WCRT_CAN_CMD_G4`: `2.360 ms`
  - `ESP32_pacing_plus_WCRT_fwd`: `4.690 ms`
  - `UART_ESP32_G0_14B`: `0.304 ms`
  - `G0_periodo_plus_WCRT_pid`: `12.030 ms`
- **Catena 2: Sonar laterale +/-45 deg (F-L-F-R) -> G4 -> CAN CMD_G4 -> ESP32 -> UART -> G0 PID** (`220.80 ms`):
  - `attesa_slot_sonar_laterale (4x40ms)`: `160.000 ms`
  - `volo_eco_sonar_3m`: `18.000 ms`
  - `attesa_periodo_G4_sup`: `20.000 ms`
  - `WCRT_G4_sup_plus_tx`: `3.412 ms`
  - `WCRT_CAN_CMD_G4`: `2.360 ms`
  - `ESP32_pacing_plus_WCRT_fwd`: `4.690 ms`
  - `UART_ESP32_G0_14B`: `0.304 ms`
  - `G0_periodo_plus_WCRT_pid`: `12.030 ms`
- **Catena 3: ToF 8x8 / Cliff -> H7 -> CAN CMD_H7 -> ESP32 -> UART -> G0 PID** (`116.79 ms`):
  - `periodo_ToF_15Hz`: `66.670 ms`
  - `WCRT_H7_tof`: `1.670 ms`
  - `attesa_periodo_H7_sup`: `20.000 ms`
  - `WCRT_H7_sup_plus_tx`: `9.340 ms`
  - `WCRT_CAN_CMD_H7`: `2.090 ms`
  - `ESP32_pacing_plus_WCRT_fwd`: `4.690 ms`
  - `UART_ESP32_G0_14B`: `0.304 ms`
  - `G0_periodo_plus_WCRT_pid`: `12.030 ms`
- **Catena 4: E-Stop locale G4 (PB1) -> CAN ESTOP_G4 -> ESP32 E-Stop -> UART -> G0 Safety** (`1.86 ms`):
  - `WCRT_G4_task_stop`: `0.161 ms`
  - `WCRT_CAN_ESTOP_G4`: `0.910 ms`
  - `WCRT_ESP32_task_estop`: `0.254 ms`
  - `UART_ESP32_G0_14B`: `0.304 ms`
  - `WCRT_G0_task_safety`: `0.230 ms`
