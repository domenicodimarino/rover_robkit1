# Report Test Hardware: Loopback CAN TWAI ESP32-S3

- Data: 2026-12-13
- Branch: `esp32/can-twai`
- Autore: P4 (ESP32-S3-N16R8 e bus CAN)
- Target: ESP32-S3-N16R8 (`esp32_bridge`, ESP-IDF v6.1.1, porta `/dev/cu.usbmodem5CF90061861`)
- Configurazione prova: `CONFIG_BRIDGE_CAN_LOOPBACK_TEST=y` (self-test loopback interno TWAI @ 500 kbit/s, TX=4 / RX=4 in modalità `TWAI_MODE_NO_ACK` con self-reception)

## 1. Configurazione della Prova

La suite di integrazione su hardware reale verifica il driver TWAI (`bridge_can.c`) e il layer di collegamento CAN (`bridge_can_link.c`) direttamente su chip ESP32-S3-N16R8 a 500 kbit/s mentre i task real-time di Core 1 continuano a girare sotto FreeRTOS 1000 Hz:

1. Fase 1: round-trip di tutti i 12 CAN ID previsti per ESP32 (`0x10`, `0x11`, `0x12`, `0x18`, `0x19`, `0x20`, `0x21`, `0x3A`, `0x40`, `0x41`, `0x50`, `0x58`).
2. Fase 2: stress test continuo per 10 s a 200 frame/s (4 frame per ciclo da 20 ms), misurando RTT lato applicativo e verificando il profilo temporale dei task Core 1 (`BRIDGE_TIMING` e CPU run-time stats).
3. Fase 3: verifica del pacing minimo a 4 ms (`defer`), bypass immediato per E-Stop (`0x12`) e fault injection su errori CRC-8 e contatori di sequenza (`dup` / `old`) con successivo recovery.

## 2. Risultati Osservati su Hardware Reale

### Fase 1: Round-trip 12 ID CAN (500 kbit/s)

| CAN ID | Esito | RTT (us) | Sequenza |
| :--- | :--- | :---: | :---: |
| `0x10` | OK | 628 | `seq=0` |
| `0x11` | OK | 434 | `seq=0` |
| `0x12` | OK | 436 | `seq=0` |
| `0x18` | OK | 415 | `seq=0` |
| `0x19` | OK | 430 | `seq=0` |
| `0x20` | OK | 415 | `seq=0` |
| `0x21` | OK | 445 | `seq=0` |
| `0x3A` | OK | 428 | `seq=0` |
| `0x40` | OK | 413 | `seq=0` |
| `0x41` | OK | 397 | `seq=0` |
| `0x50` | OK | 445 | `seq=0` |
| `0x58` | OK | 409 | `seq=0` |

Esito Fase 1: `12/12 PASS`.

### Fase 2: Stress Test 10 s (200 frame/s) e Timing Core 1

| Metrica Stress TWAI | Valore Osservato |
| :--- | :---: |
| Frame TX | 2000 |
| Frame RX validi (`RX_ok`) | 2000 |
| Match payload/seq (`matched`) | 2000 |
| RTT min / avg / max | 376 / 409 / 489 us |
| Errori / eventi (`defer`, `crc`, `dup`, `old`, `drop`, `bus_off`) | tutti 0 |

Profilo temporale Core 1 durante i 10 s di stress (`BRIDGE_TIMING`):

| Task | T (ms) | Deadline (us) | Budget (us) | Runs | Min (us) | Avg (us) | WCET (us) | WCRT (us) | Miss | Cons |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `task_estop` | 10 | 2000 | 200 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `task_can_rx_fwd` | 4 | 4000 | 400 | 2529 | 418 | 422 | 442 | 888 | 0 | 0 |
| `task_timeout` | 10 | 10000 | 300 | 1011 | 305 | 305 | 313 | 1183 | 0 | 0 |
| `task_degraded` | 20 | 20000 | 500 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `task_status` | 100 | 100000 | 600 | 101 | 609 | 610 | 631 | 1766 | 0 | 0 |

Utilizzo CPU FreeRTOS Run-Time Stats: `IDLE1` 83%, `IDLE0` 89%, `task_can_rx_fwd` 11%, `can_loopback` 8%, `task_timeout` 3%, `task_status`, `ipc1`, `ipc0`, `Tmr Svc`, `task_estop`, `task_degraded` < 1%. Zero deadline miss.

Esito Fase 2: `PASS`.

### Fase 3: Pacing 4 ms, Bypass E-Stop e Fault Injection

| Controllo | Risultato |
| :--- | :--- |
| Pacing minimo 4 ms (`defer`) | OK |
| Bypass immediato E-Stop (`0x12`) | OK |
| Baseline e recovery dopo fault injection | OK |
| Contatori errore attesi (`crc`, `dup`, `old`) | `crc=1`, `dup=1`, `old=1` |

Esito Fase 3: `PASS`.

Esito complessivo suite hardware: `F1=PASS | F2=PASS | F3=PASS | ESITO=PASS`.

## 3. Estratto Log Seriale di Verifica

```text
I (264) ESP32_BRIDGE: ESP32 Bridge avviato (FreeRTOS 1000 Hz) | CAN TX=4 RX=5 | UART1 TX=6 RX=7 @ 460800 baud
I (266) BRIDGE_CAN: TWAI inizializzato @ 500000 bps (TX=4 RX=4, mode=LOOPBACK)
I (273) BRIDGE_CAN_LB: === AVVIO SUITE LOOPBACK HARDWARE CAN TWAI ESP32-S3 (500 kbit/s) ===
I (300) BRIDGE_CAN_LB: [FASE 1/3] Round-trip TWAI 12 ID @ 500 kbit/s (self-test loopback)
I (300) BRIDGE_CAN_LB:   ID 0x10 -> OK (RTT = 628 us, seq=0)
...
I (361) BRIDGE_CAN_LB:   ID 0x58 -> OK (RTT = 409 us, seq=0)
I (386) BRIDGE_CAN_LB: [FASE 2/3] Stress 10 s @ 500 kbit/s (200 frame/s, 4 frame/ciclo da 20 ms)
I (10386) BRIDGE_CAN_LB:   Stress TX=2000 RX_ok=2000 matched=2000 | RTT min/avg/max = 376/409/489 us
I (10386) BRIDGE_CAN_LB:   Errori/Pacing: defer=0 crc=0 dup=0 old=0 drop=0 bus_off=0
I (10521) BRIDGE_CAN_LB: [FASE 3/3] Pacing 4 ms, bypass E-Stop 0x12 e fault injection CRC/seq su TWAI
I (10547) BRIDGE_CAN_LB:   Pacing defer=OK | Estop bypass=OK | baseline=OK | recovery=OK | err(crc=1 dup=1 old=1)
I (10547) BRIDGE_CAN_LB: === RIEPILOGO LOOPBACK CAN: F1=PASS | F2=PASS | F3=PASS | ESITO=PASS ===
```
