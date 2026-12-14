# Evidenze Test Loopback UART `ESP32 <-> G0` – T31 (ESP32-S3-N16R8)

**Data prova:** 11 dicembre 2026  
**Branch:** `esp32/uart-g0`  
**Hardware:** ESP32-S3-N16R8 (porta `/dev/cu.usbmodem1401`, ESP-IDF v6.1.1)  
**Verifiche statiche e host:** `tests/unit` `24/24 PASS` · `tests/unit/esp32_uart` `38/38 PASS` · `cppcheck --addon=misra` = **0 violazioni** · `doxygen` = **0 warning**

---

## 1. Configurazione della Prova

- **Periferica e pinout:** `UART_NUM_1`, `GPIO 6` (TX) collegato fisicamente con ponticello Dupont a `GPIO 7` (RX), **`460800 baud` 8N1**, `UART_HW_FLOWCTRL_DISABLE`, buffer ring TX/RX da `256` byte.
- **Protocollo:** cornice UART da `14` byte (`0xAA 0x55 | ID_LO | ID_HI | DLC | DATA[0..7] | UART_CRC8`) implementata in `rover_msg.c` + filtro direzioni e validazione `seq`/`CRC-8` per singolo canale in `bridge_uart_link.{h,c}`.
- **Driver RTOS:** `bridge_uart.{h,c}` con allocazione **100% statica** (`s_tx_mutex`, `s_link_mutex`, coda RX `s_rx_queue` da `16` frame) e flag `CONFIG_BRIDGE_UART_LOOPBACK_TEST=y` su **Core 0** (`uart_loopback`, priorita `5`), mentre i 5 task real-time girano isolati su **Core 1**.

---

## 2. Risultati Osservati su Hardware Reale

### Fase 1 — Round-trip fisico 8 ID (`8/8 PASS`)

| ID CAN | Messaggio | Esito | RTT misurato |
|---|---|---|---|
| `0x10` | `ESTOP_H7` | `OK` | `860 us` |
| `0x11` | `ESTOP_G4` | `OK` | `673 us` |
| `0x12` | `ESTOP_ESP32` | `OK` | `698 us` |
| `0x20` | `CMD_H7` | `OK` | `701 us` |
| `0x21` | `CMD_G4` | `OK` | `735 us` |
| `0x40` | `G0_WHEEL_STATE` | `OK` | `687 us` |
| `0x41` | `G0_IMU_DIAG` | `OK` | `719 us` |
| `0x50` | `G0_ODOMETRY` | `OK` | `714 us` |

### Fase 2 — Stress `10 s` ai rate reali (`130 frame/s`, `PASS`)

- **Traffico generato e verificato:** `0x20` (`20 ms`, `500` frame), `0x40` (`20 ms`, `500` frame), `0x41` (`50 ms`, `200` frame), `0x50` (`100 ms`, `100` frame).
- **Esito frame:** `TX = 1300`, `RX_ok = 1300`, `matched = 1300` (`wheel = 500`, `imu = 200`, `odo = 100`).
- **Errori / drop:** `uart_crc = 0`, `id = 0`, `msg_crc = 0`, `seq_dup = 0`, `seq_old = 0`, `queue_dropped = 0`.
- **RTT fisico misurato:** `min = 622 us`, `avg = 646 us`, `max = 746 us`.

**Stato dei task Real-Time su Core 1 durante i `10 s` di stress:**

| Task | Periodo [ms] | Deadline [us] | Runs | WCET [us] | WCRT [us] | Deadline Miss |
|---|---:|---:|---:|---:|---:|---:|
| `task_can_rx_fwd` | `4` | `4000` | `2523` | `441` | `441` | `0` |
| `task_timeout` | `10` | `10000` | `1009` | `313` | `416` | `0` |
| `task_status` | `100` | `100000` | `100` | `636` | `1001` | `0` |
| `task_estop` | sporadico | `2000` | `0` | `0` | `0` | `0` |
| `task_degraded` | `20` | `20000` | `0` | `0` | `0` | `0` |

Carico CPU FreeRTOS osservato: `IDLE1 = 84%`, `IDLE0 = 89%`, `task_can_rx_fwd = 11%`, `uart_loopback = 9%`, `task_timeout = 3%`, `task_status < 1%`.

### Fase 3 — Fault injection fisica sul filo (`PASS`)

1. Frame valido iniziale (`seq = 10`) -> `OK`.
2. Iniezione rumore spurio (`0x55 0xAA 0xAA`) -> riallineamento corretto.
3. Frame con byte `CRC-8` UART corrotto -> rilevato (`rx_err_uart_crc = 1`).
4. Frame con `seq` duplicato (`seq = 10`) -> rilevato (`rx_err_seq_dup = 1`).
5. Frame con `seq` vecchio (`seq = 9`) -> rilevato (`rx_err_seq_old = 1`).
6. Frame valido successivo (`seq = 11`) -> `recovery = OK` (`rx_ok = 2`).

---

## 3. Estratto Log Seriale di Verifica

```text
I (240) ESP32_BRIDGE: ESP32 Bridge avviato (FreeRTOS 1000 Hz) | CAN TX=4 RX=5 | UART1 TX=6 RX=7 @ 460800 baud
I (251) BRIDGE_UART: UART1 inizializzata @ 460800 baud (TX=6 RX=7, mode=LOOPBACK)
I (257) BRIDGE_UART_LB: === AVVIO SUITE LOOPBACK HARDWARE UART ESP32-S3 (GPIO 6 <-> GPIO 7) ===
...
I (10344) BRIDGE_UART_LB:   Stress TX=1300 RX_ok=1300 matched=1300 | RTT min/avg/max = 622/646/746 us
I (10344) BRIDGE_UART_LB:   Contatori G0: wheel=500 imu=200 odo=100 | err(uart=0 id=0 crc=0 dup=0 old=0 drop=0)
...
I (10502) BRIDGE_UART_LB:   Fault injection: baseline=OK recovery=OK | rx_ok=2 uart_crc=1 seq_dup=1 seq_old=1
I (10503) BRIDGE_UART_LB: === RIEPILOGO LOOPBACK UART: F1=PASS | F2=PASS | F3=PASS | ESITO=PASS ===
```
