# Evidenze Driver STM32G4 e Loopback Hardware FDCAN1 – T33 (NUCLEO-G474RE)

**Autore:** Giovanni Adinolfi (P2 – STM32G4)  
**Data prova:** 14 dicembre 2026  
**Branch:** `g4/drivers-t33`  
**Hardware:** NUCLEO-G474RE (STM32G474RET6 Cortex-M4F @ `170 MHz`, `FDCAN1` @ `500 kbit/s`, `LPUART1` @ `115200 baud`, porta `/dev/cu.usbmodem1103`)  
**Verifiche statiche e host:** `tests/unit` `24/24 PASS` · `tests/unit/g4` `175/175 PASS` · `cppcheck --addon=misra` su tutti i 6 moduli puri `App/Src/` = **0 violazioni** · `arm-none-eabi-gcc` (`-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Os -Wall -Wextra -Werror`) = **0 warning, 0 errori**

---

## 1. Moduli Implementati in `firmware/stm32_g4/App/`

1. **`g4_can_link.{h,c}` (logica pura CAN, 0 dipendenze HAL/RTOS):**
   - Filtro ID `NORMAL` (TX G4: `0x11`, `0x19`, `0x21`, `0x38..0x3B`; RX da H7/ESP32/G0: `0x10`, `0x12`, `0x18`, `0x20`, `0x30..0x33`, `0x40`, `0x41`, `0x50`, `0x58`) e `LOOPBACK` (tutti i 19 ID di `rover.dbc`).
   - Pacing TX minimo `4 ms` (`ROVER_CAN_PACING_MS`) con separazione `prepare_tx()` / `record_tx()` e bypass immediato per E-Stop (`0x10..0x12`).
   - 19 canali `rover_seq_rx_t` indipendenti, finalizzazione TX (`seq` + `CRC-8`) e watchdog heartbeat per `H7` (`100 ms`) ed `ESP32`.
2. **`g4_can.{h,c}` (driver HAL `FDCAN1`):**
   - Bit timing verificato su silicio: `PCLK1 = 170 MHz`, `NominalPrescaler = 17`, `TS1 = 16`, `TS2 = 3`, `SJW = 3` (`20 TQ`, sample point `85%`, bitrate esatto **`500.000 bit/s`**).
   - Filtro hardware standard `0x010..0x058` verso `RX FIFO 0` con rifiuto hardware di frame extended e remote (`FDCAN_REJECT`, `FDCAN_REJECT_REMOTE`).
   - Callback ISR `HAL_FDCAN_RxFifo0Callback()` con ring buffer statico lock-free da `32` frame, bus-off recovery (`HAL_FDCAN_ErrorStatusCallback()`), trasmissione atomica (nessuna race condition sul pacing `4 ms`) e suite opzionale `#ifdef G4_CAN_LOOPBACK_TEST` (disabilitata di default nel firmware nominale).
   - **Footprint oggetto (`arm-none-eabi-size`, `-Os`, modalità normale):** `.text = 944 B` Flash, `.data = 0 B`, `.bss = 529 B` RAM.
3. **`g4_sonar_sched.{h,c}` (scheduler 3 sonar `F-L-F-R`, 0 dipendenze HAL/RTOS):**
   - Sequenza anti-crosstalk ciclica `Front -> Left -> Front -> Right` (`40 ms/slot`), clamping a `4000 mm`, rilevamento ostacoli improvvisi (`< 700 mm` o calo `>= 300 mm` con sospensione durante rotazione sul posto, Spec. Sez. 4.3), diagnostica guasto dopo `5` timeout consecutivi e calcolo `sonar_age_ms` saturato a `255 ms`.
4. **`g4_env_monitor.{h,c}` (monitoraggio analogico intero `TMP36` / batteria / joystick):**
   - Soglie e timer di persistenza da `rover_params.h` e Spec. Sez. 4.1 / 4.6: temperatura `>= 45.0 C` per `3 s` (`WARN`, isteresi `3.0 C`), `>= 55.0 C` per `5 s` (`CRIT` latched -> STOP); batteria `<= 25%` per `2 s` (`WARN`, isteresi `300 mV`), `<= 10%` per `2 s` (`CRIT` latched -> STOP); guasto joystick (`< 100` o `> 3995` LSB) per `>= 100 ms` -> STOP.

---

## 2. Risultati Prova Hardware su NUCLEO-G474RE (`FDCAN_MODE_INTERNAL_LOOPBACK`)

Compilazione con `-DG4_CAN_LOOPBACK_TEST`, flash via `STM32_Programmer_CLI` (SWD, verifica 100%) e cattura seriale `LPUART1` @ `115200 baud`.

### Fase 1 — Round-trip 14 ID `rover.dbc` @ `500 kbit/s` (`14/14 PASS`)

| ID CAN (hex) | ID (dec) | Messaggio | RTT misurato [us] | Esito |
|---|---:|---|---:|---|
| `0x010` | 16 | `ESTOP_H7` | `266` | PASS |
| `0x011` | 17 | `ESTOP_G4` | `262` | PASS |
| `0x012` | 18 | `ESTOP_ESP32` | `260` | PASS |
| `0x018` | 24 | `ISOLATE_H7` | `263` | PASS |
| `0x019` | 25 | `ISOLATE_G4` | `260` | PASS |
| `0x020` | 32 | `CMD_H7` | `263` | PASS |
| `0x021` | 33 | `CMD_G4` | `261` | PASS |
| `0x030` | 48 | `H7_TOF_DIST` | `262` | PASS |
| `0x038` | 56 | `G4_SONAR_DIST` | `259` | PASS |
| `0x039` | 57 | `G4_SONAR_TEMP` | `259` | PASS |
| `0x03B` | 59 | `G4_HEALTH` | `260` | PASS |
| `0x040` | 64 | `G0_WHEEL_STATE` | `262` | PASS |
| `0x050` | 80 | `G0_ODOMETRY` | `260` | PASS |
| `0x058` | 88 | `ESP32_STATUS` | `259` | PASS |

### Fase 2 — Stress `500` frame @ `500 kbit/s` (`PASS`)

- **Frame trasmessi e verificati bit-a-bit:** `500/500 matched`, `0` errori CRC, `0` seq duplicati/vecchi, `0` drop in coda RX ISR.
- **RTT misurato via `DWT->CYCCNT` @ `170 MHz`:** `min = 253 us`, `avg = 259 us`, `max = 281 us`.
- **Verifica fisica del bitrate:** un frame CAN 2.0A (ID 11 bit, `DLC = 8` byte) dura `111..130` bit con bit-stuffing, cioè `222..260 us` a `500 kbit/s`. Il valore medio misurato di `259 us` conferma il bitrate nominale esatto e un overhead software ISR + CRC/seq inferiore a `~20 us`.

### Fase 3 — Pacing `4 ms`, Bypass `ESTOP_G4` e Fault Injection (`PASS`)

- Richiesta TX a `+2 ms` dall'invio precedente: rinviata (`tx_pacing_deferred = 1`).
- Invio immediato `ESTOP_G4 (0x11)` a `+2 ms`: bypass riuscito e ricevuto in loopback.
- Iniezione su frame hardware FDCAN1 di `CRC-8` corrotto (`rx_err_crc = 1`), `seq` duplicato (`rx_err_seq_dup = 1`), `seq` vecchio (`rx_err_seq_old = 1`) e successivo recovery valido (`seq = 11`): tutto rilevato e gestito correttamente.

---

## 3. Estratto Log Seriale Reale (`LPUART1`, `/dev/cu.usbmodem1103`)

```text
=== AVVIO SUITE LOOPBACK INTERNO FDCAN1 STM32G474RE (500 kbit/s) ===
[FASE 1/3] Round-trip 14 ID CAN @ 500 kbit/s:
  ID=16 rtt_us=266
  ID=17 rtt_us=262
  ID=18 rtt_us=260
  ID=24 rtt_us=263
  ID=25 rtt_us=260
  ID=32 rtt_us=263
  ID=33 rtt_us=261
  ID=48 rtt_us=262
  ID=56 rtt_us=259
  ID=57 rtt_us=259
  ID=59 rtt_us=260
  ID=64 rtt_us=262
  ID=80 rtt_us=260
  ID=88 rtt_us=259
[FASE 2/3] Stress 500 frame: matched=500 rtt_min=253 avg=259 max=281 us
[FASE 3/3] Pacing/Bypass/Fault: defer=1 crc=1 dup=1 old=1
=== RIEPILOGO LOOPBACK FDCAN1 G4: ESITO=PASS ===
```
