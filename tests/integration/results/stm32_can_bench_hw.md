# Report Test Hardware CAN STM32G4 (FDCAN1) e HW-184 (MCP2515)

- Data: 2026-12-14
- Branch: `can/stm32-drivers`
- Autore: P4 (ESP32-S3-N16R8 e Bus CAN)
- Bitrate bus CAN: `500 kbit/s` (modalita `NORMAL` con ACK reale su filo)

## 1. Prova Hardware Reale `STM32G474RE (FDCAN1) <-> ESP32-S3 (TWAI)`

### Setup hardware

- **STM32G4 (`NUCLEO-G474RE`):** `FDCAN1` su `PA11` (`FDCAN1_RX`, pin `FT_u` 5 V tolerant, `CN10` pin 14) e `PA12` (`FDCAN1_TX`, `CN10` pin 12), clock `170 MHz` (`Prescaler=17`, `TS1=16`, `TS2=3`, `SJW=3`, 20 TQ = `500 kbit/s`), firmware di banco basato su `g4_can.c`, `g4_can_link.c`, `Core/Src/fdcan.c` e `rover_msg.c`.
- **ESP32-S3-N16R8:** `TWAI` in modalita `NORMAL` (`TX=GPIO4`, `RX=GPIO5` tramite partitore `1 kΩ / 2 kΩ`, `500 kbit/s`, FreeRTOS `1000 Hz`).
- **Transceiver e bus:** `2x WCMCU-2551` (`MCP2551`, `5 V` dalla Nucleo G4, `GND` comune), terminazione `100 Ω` su `CANH/CANL`.

### Risultati osservati (acquisizione simultanea `/dev/cu.usbmodem1303` e `/dev/cu.usbmodem5CF90061861`)

| Nodo | Metrica | Valore Osservato |
| :--- | :--- | :--- |
| ESP32-S3 (`TWAI`) | Frame TX inviati (`0x40, 0x41, 0x50, 0x58` @ 20 ms) | `1000` (in `~5 s`) |
| ESP32-S3 (`TWAI`) | Frame RX validati da G4 (`RX_G4_ok`) | `1003` (`0x21=249`, `0x38=251`, `0x39=251`, `0x3B=250`, `0x11=2`) |
| ESP32-S3 (`TWAI`) | Errori link / controller | `crc=0`, `dup=0`, `old=0`, `TEC=0`, `REC=0`, `bus_err=0` |
| STM32G4 (`FDCAN1`) | Frame TX / RX a regime (tra `t=1s` e `t=5s`) | `TX: 6115 -> 7112`, `RX_ok: 6095 -> 7091` |
| STM32G4 (`FDCAN1`) | Pacing 4 ms (`defer`) e TX FIFO (`busy`) | `defer: 14 -> 16`, `busy=71` costante a regime (accumulati durante il reset ESP32) |
| STM32G4 (`FDCAN1`) | Errori link / IRQ / Bus-Off / Liveness | `crc=0`, `dup=0`, `old=0`, `id=0`, `drop=0`, `bo=0`, `ESP32_alive=1`, `isr_cb == RX_ok` (`7091 == 7091`) |

Estratto log seriale simultaneo:

```text
[G4]    [G4_CAN] TX=6115 defer=14 busy=71 | RX_ok=6095 (err crc=0 dup=0 old=0 id=0 drop=0 bo=0) | ESP32_alive=1 isr_cb=6095
[ESP32] [ESP32_CAN] TX=200  | RX_G4_ok=202  (0x21=49  0x38=51  0x39=51  0x3B=51  0x11=0) | err(crc=0 dup=0 old=0) | TWAI(TEC=0 REC=0 bus_err=0)
...
[ESP32] [ESP32_CAN] TX=1000 | RX_G4_ok=1003 (0x21=249 0x38=251 0x39=251 0x3B=250 0x11=2) | err(crc=0 dup=0 old=0) | TWAI(TEC=0 REC=0 bus_err=0)
[G4]    [G4_CAN] TX=7112 defer=16 busy=71 | RX_ok=7091 (err crc=0 dup=0 old=0 id=0 drop=0 bo=0) | ESP32_alive=1 isr_cb=7091
```

---

## 2. Prova Silicio Reale `HW-184 (MCP2515 @ 8 MHz) <-> ESP32-S3 (TWAI + WCMCU-2551)`

### Setup hardware

- **`HW-184` (`MCP2515` + `TJA1050`):** quarzo marcato `JWT 8.000` (`8 MHz`), jumper `J1` chiuso (`120 Ω`), alimentazione `5 V`, bus SPI `1 MHz` Mode 0 (`CS=GPIO10`, `SI=GPIO11`, `SCK=GPIO12`, `SO -> partitore 1 kΩ / 2 kΩ -> GPIO13`), bit timing `CNF1=0x00`, `CNF2=0x98`, `CNF3=0x01` (8 TQ, sample point 75% a `500 kbit/s`).
- **ESP32-S3 (`TWAI` + `WCMCU-2551`):** modalità `NORMAL` con ACK reale su `GPIO4/GPIO5` (`500 kbit/s`).

### Risultati osservati (`/dev/cu.usbmodem5CF90061861`)

| Controllo | Risultato |
| :--- | :--- |
| Check 1 — Reset e lettura/scrittura registri SPI | `PASS (CANSTAT=0x80, CNF1/2/3=0x00/0x98/0x01 @ 8MHz/500kbps)` |
| Check 2 — Loopback interno `MCP2515` | `PASS (ID=0x222, RXB0)` |
| Check 3 — Scambio bidirezionale + rollover `RXB0 -> RXB1` (Round 0/1/2) | `PASS: TWAI->MCP=5/5 MCP->TWAI=5/5 Rollover=OK | TWAI(TEC=0 REC=0 err=0) MCP(TEC=0 REC=0 EFLG=0x00)` |

---

## 3. Nota di Integrazione e Parametri `.ioc` per P2 (G4) e P1 (H7)

### STM32G4 (P2 — Giovanni)

1. `stm32_g4.ioc` e `Core/Src/fdcan.c` sono già configurati correttamente (`500 kbit/s`, `StdFiltersNbr=8`, `FDCAN1_IT0_IRQn` attiva).
2. In STM32CubeIDE, aggiungere o collegare `firmware/common/src/rover_msg.c` nel build del progetto `stm32_g4` (`g4_can.c` e `g4_can_link.c` sono già sotto `App/Src/`).
3. Nei task FreeRTOS:
   - Inizializzare con `g4_can_init(&hfdcan1, G4_CAN_MODE_NORMAL, cb_isr)` dopo `MX_FDCAN1_Init()`.
   - Trasmettere rispettando il pacing 4 ms con `g4_can_send_payload(id, payload6, now_ms)`.
   - Svuotare il ring buffer ISR con `while (g4_can_poll_rx(&rx, now_ms, &st))` e richiamare periodicamente `g4_can_service()` per eventuale recovery da Bus-Off.

### STM32H7 (P1) — Parametri per `.ioc` e cablaggio

1. **Periferica `SPI5` in `stm32_h7.ioc`:**
   - Mode: `Full-Duplex Master`, `Hardware NSS Signal: Disable` (Chip Select software su GPIO Output inizialmente `HIGH`).
   - Frame Format: `Motorola`, Data Size: `8 Bits`, First Bit: `MSB First`.
   - Clock Polarity / Phase: **`CPOL = Low`, `CPHA = 1 Edge`** (SPI Mode 0).
   - Baud Rate: prescaler fino a **`<= 8 Mbit/s`** (il modulo `HW-184` supporta fino a 10 MHz SPI).
2. **Interrupt `INT` dell'`HW-184`:**
   - Pin GPIO configurato come `GPIO_EXTI` su **Falling Edge** (`INT` è attivo basso sull'MCP2515).
   - Dentro `HAL_GPIO_EXTI_Callback(pin)` richiamare `h7_can_exti_isr_handler()` (O(1), nessuna SPI dentro l'ISR).
3. **Adattamento livelli `5 V -> 3.3 V`:**
   - I pin `SO` e `INT` dell'`HW-184` lavorano a `5 V`; se i pin scelti su STM32H725 non sono `FT`, inserire partitore `1 kΩ / 2 kΩ` o level shifter verso H7.
   - Quarzo dell'`HW-184` verificato fisicamente: **`MCP2515_OSC_8MHZ`** (`JWT 8.000`).
4. **Condivisione `SPI5` con microSD (`<= 0,3 ms`) e attivazione driver:**
   - Appena `SPI5` viene abilitata in CubeMX (`HAL_SPI_MODULE_ENABLED` attivo in `stm32h7xx_hal_conf.h`), `h7_can_init_hal_spi(...)` in `h7_can.h/.c` si abilita automaticamente.
   - Passare `spi_lock` / `spi_unlock` (mutex FreeRTOS su `SPI5`) e assicurarsi che `firmware/common/src/rover_msg.c` sia incluso nel build `stm32_h7`.
   - In task RX chiamare `h7_can_service_rx(now_ms, rx_cb, ctx)` quando `h7_can_has_pending_irq()` (o al tick periodico).
