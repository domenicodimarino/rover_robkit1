# Report Test Hardware CAN STM32G4 (FDCAN1) e HW-184 (MCP2515)

- Data: 2026-12-14 (aggiornato post-review PR `#20`: 2026-12-16)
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
- **ESP32-S3 (`TWAI` + `WCMCU-2551`):** modalita `NORMAL` con ACK reale su `GPIO4/GPIO5` (`500 kbit/s`).

### Risultati osservati (`/dev/cu.usbmodem5CF90061861`)

| Controllo | Risultato |
| :--- | :--- |
| Check 1 — Reset e lettura/scrittura registri SPI | `PASS (CANSTAT=0x80, CNF1/2/3=0x00/0x98/0x01 @ 8MHz/500kbps)` |
| Check 2 — Loopback interno `MCP2515` | `PASS (ID=0x222, RXB0)` |
| Check 3 — Scambio bidirezionale + rollover `RXB0 -> RXB1` (Round 0/1/2) | `PASS: TWAI->MCP=5/5 MCP->TWAI=5/5 Rollover=OK | TWAI(TEC=0 REC=0 err=0) MCP(TEC=0 REC=0 EFLG=0x00)` |

---

## 3. Nota di Integrazione e Parametri `.ioc` per P2 (G4) e P1 (H7)

### STM32G4 (P2 — Giovanni)

1. `stm32_g4.ioc` e `Core/Src/fdcan.c` sono gia configurati correttamente (`500 kbit/s`, `StdFiltersNbr=8`, `FDCAN1_IT0_IRQn` attiva).
2. In STM32CubeIDE, aggiungere `firmware/common/cantools` agli include path e `firmware/common/src/rover_msg.c` al build del progetto `stm32_g4` (`g4_can.c` e `g4_can_link.c` sono gia sotto `App/Src/`).
3. **Dispatcher callback HAL (allineato a PR `#19` `g4_uart_backup.h`):** `g4_can.c` non definisce callback HAL globali; nel gestore centrale di progetto inoltrare:
   - `HAL_FDCAN_RxFifo0Callback(hfdcan, RxFifo0ITs)` -> `g4_can_on_rx_fifo0_callback(hfdcan, RxFifo0ITs)`
   - `HAL_FDCAN_ErrorStatusCallback(hfdcan, ErrorStatusITs)` -> `g4_can_on_error_status_callback(hfdcan, ErrorStatusITs)`
4. Nei task FreeRTOS:
   - Inizializzare con `g4_can_init(&hfdcan1, G4_CAN_MODE_NORMAL, cb_isr)` dopo `MX_FDCAN1_Init()`.
   - Trasmettere gli ID di competenza G4 (`0x11, 0x19, 0x21, 0x38, 0x39, 0x3B`; `0x3A` e ora `ESP32_JOYSTICK` ricevuto in RX) con `g4_can_send_payload(id, payload6, now_ms)`.
   - Svuotare il ring buffer ISR con `while (g4_can_poll_rx(&rx, now_ms, &st))` e richiamare periodicamente `g4_can_service()` per eventuale recovery da Bus-Off.

### STM32H7 (P1 — Edmondo) — Strato Hardware `mcp2515` e Parametri `.ioc`

1. **Divisione H7/G4 (diversita Sez. 4.5):** `firmware/stm32_h7/App/{Inc,Src}/mcp2515.{h,c}` fornisce il solo driver hardware neutro del controller `MCP2515`; il layer applicativo/link CAN lato H7 resta di competenza P1 per preservare l'indipendenza rispetto a `g4_can_link.c`.
2. **Periferica `SPI5` in `stm32_h7.ioc`:**
   - Mode: `Full-Duplex Master`, `Hardware NSS Signal: Disable` (Chip Select software su GPIO Output inizialmente `HIGH`).
   - Frame Format: `Motorola`, Data Size: `8 Bits`, First Bit: `MSB First`.
   - Clock Polarity / Phase: **`CPOL = Low`, `CPHA = 1 Edge`** (SPI Mode 0).
   - Baud Rate: prescaler fino a **`<= 8 Mbit/s`** (il modulo `HW-184` supporta fino a 10 MHz SPI).
3. **Lock atomico `SPI5` (condivisione microSD `<= 0,3 ms`):**
   - `mcp2515_send_frame()` mantiene `ops.spi_lock` sull'intera sequenza `READ_STATUS -> priorita -> LOAD_TXBn -> RTS` (21 byte SPI complessivi: `< 50 us` a `4..8 MHz`, `~170 us` a `1 MHz`).
4. **Recovery non bloccante da Bus-Off:**
   - `mcp2515_init()` va invocata solo al boot prima dello scheduler (`delay_ms` = `2 ms` reset + poll modo).
   - A runtime usare l'auto-recovery hardware ISO 11898-1 oppure la FSM non bloccante `mcp2515_recover_start(dev, now_ms)` / `mcp2515_recover_step(dev, now_ms)` (zero `HAL_Delay` nei task RT).
5. **Interrupt `INT` e adattamento livelli `5 V <-> 3,3 V` (`HW-184`):**
   - Pin `INT` configurato come `GPIO_EXTI` su **Falling Edge** (`INT` attivo basso su MCP2515; nessuna SPI in ISR).
   - Quarzo reale dell'`HW-184`: **`MCP2515_OSC_8MHZ`** (`JWT 8.000`).
   - Il modulo `HW-184` disponibile in lab (`MCP2515 + TJA1050`) lavora a `5 V`; lato H7 (`3,3 V`) prevedere adattamento livelli (`1 kΩ / 2 kΩ` su `SO`/`INT` o level shifter bidirezionale `3,3 V <-> 5 V` su `SPI5` + `INT`, oppure transceiver CAN nativo `3,3 V` se disponibile in lab).
