# Evidenze Driver UART di Riserva G4 <-> H7 – T31 (STM32G474RE / USART3)

**Autore:** Giovanni Adinolfi (P2 – STM32G4)  
**Data prova:** 14 dicembre 2026  
**Branch:** `g4/uart-backup-t31`  
**Hardware target:** NUCLEO-G474RE (`USART3`: `PC10` TX / `PC11` RX @ `115200 baud`, 8N1, `USART3_IRQn` priorita NVIC `5`)  
**Verifiche statiche e host:** `tests/unit` `24/24 PASS` · `tests/unit/g4_uart` `50/50 PASS` · `cppcheck --addon=misra --enable=all --check-level=exhaustive` = **0 violazioni** · `arm-none-eabi-gcc` (`-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Os -Wall -Wextra -Werror`) = **0 warning, 0 errori**

---

## 1. Architettura della UART di Riserva (`Spec. Sez. 4.7`)

Come definito nelle Specifiche di progetto Sez. 4.7, la UART diretta tra **STM32G4** e **STM32H7** trasporta una copia dei frame sensoriali e di stato nella stessa cornice da `14 byte` di `rover_msg.c` (`0xAA 0x55 | ID_LO | ID_HI | DLC | DATA[0..7] | UART_CRC8`):
- Se un frame CAN arriva corrotto (errore `CRC-8`) o manca, la board puo utilizzare la copia ricevuta sulla UART di riserva (`g4_uart_link_select_source()`).
- Se si guasta il cavo o la periferica UART di riserva, il sistema continua regolarmente sul bus CAN primario (errori `ORE`/`FE`/`NE` gestiti con auto-riarmo RX senza bloccare i task FreeRTOS).

### Moduli aggiunti in `firmware/stm32_g4/App/`
1. **`g4_uart_link.{h,c}` (logica pura C99, 0 dipendenze HAL/RTOS):**
   - Filtro ID direzionale: in `NORMAL`, TX ammette i 7 ID di G4 (`0x11`, `0x19`, `0x21`, `0x38..0x3B`), RX ammette i 7 ID di H7 (`0x10`, `0x18`, `0x20`, `0x30..0x33`); in `LOOPBACK` apre tutti i 14 ID per il test con ponticello fisico `PC10 <-> PC11`.
   - Incapsulamento trasparente tramite `rover_uart_encode()` senza alterare `seq` e `CRC-8` del frame CAN originale.
   - 14 contesti `rover_seq_rx_t` indipendenti, watchdog liveness `g4_uart_link_is_h7_alive()` e logica di selezione sorgente `g4_uart_link_select_source()` con contatore `fallback_used_count`.
2. **`g4_uart_backup.{h,c}` (driver HAL `USART3` non bloccante):**
   - **Nessuna callback HAL globale proprietaria:** il modulo espone `g4_uart_backup_on_rx_cplt()`, `g4_uart_backup_on_tx_cplt()` e `g4_uart_backup_on_error()`, richiamabili dal dispatcher UART centrale (`huart->Instance == USART3`) senza collisioni con `LPUART1` o altre UART.
   - **TX asincrona non bloccante (`HAL_UART_Transmit_IT`):** usa buffer statico da `14 byte` e flag `s_tx_busy`, eliminando qualsiasi attesa bloccante nei task FreeRTOS; `tx_frames` viene incrementato solo in `g4_uart_backup_on_tx_cplt()`.
   - **RX interrupt-driven su ring buffer statico da `128 byte`** con auto-recovery da errori di linea (`ORE`/`NE`/`FE`).
   - **Contratto sicuro di `g4_uart_backup_poll_rx()`:** se `out_buf != NULL`, si ferma non appena `accepted == max_out` lasciando i byte residui nel ring buffer ISR per la chiamata successiva (nessun frame scartato, valore ritornato sempre `<= max_out`).

---

## 2. Risultati Verifica Host, MISRA-C e Cross-Compilazione ARM Cortex-M4F

### 2.1 Unit test host e MISRA (`make -C tests/unit/g4_uart clean test misra`)

```text
Risultato unit test g4_uart: 50/50 PASS, 0 FAIL
```

Copertura verificata:
- Protezione puntatori `NULL` e rifiuto `DLC != 8`.
- Matrice completa dei `14` ID `G4 <-> H7` in modalita `NORMAL` e `LOOPBACK`.
- Round-trip trasparente `0x30 H7_TOF_DIST` con risincronizzazione dopo rumore (`0x00 0xAA 0xAA`) e wrap sequence counter `254 -> 255 -> 0 -> 1`.
- Rilevazione esatta di tutti i 5 errori RX (`rx_err_uart_crc`, `rx_err_id`, `rx_err_msg_crc`, `rx_err_seq_dup`, `rx_err_seq_old`) e recovery sul frame successivo.
- Watchdog liveness H7 al bordo esatto (`+99 ms` vivo, `+100 ms` scaduto) e selezione priorita `CAN_PRIMARY` vs `UART_BACKUP` con incremento `fallback_used_count`.
- Drenaggio con `max_out = 1` su stream multi-frame: estrazione sicura del 1o frame lasciando intatto il 2o per la chiamata successiva senza perdite.
- **`cppcheck --addon=misra --std=c99 --enable=all --check-level=exhaustive`:** **0 violazioni**.

### 2.2 Footprint ARM Cortex-M4F (`arm-none-eabi-gcc -Os -Wall -Wextra -Werror`)

| Modulo oggetto | `.text` (Flash) | `.data` (RAM) | `.bss` (RAM) | Warning / Errori |
|---|---:|---:|---:|---|
| `g4_uart_link.o` | `584 B` | `0 B` | `0 B` | `0 / 0` |
| `g4_uart_backup.o` | `620 B` | `0 B` | `271 B` | `0 / 0` |
| **Totale `T31`** | **`1204 B`** | **`0 B`** | **`271 B`** | **`0 / 0`** |

*(Nota per prova fisica su banco in laboratorio: collegare un ponticello Dupont tra `PC10` e `PC11` sulla NUCLEO-G474RE in `G4_UART_MODE_LOOPBACK`, oppure collegare in incrocio `G4 PC10 TX -> H7 RX` e `G4 PC11 RX <- H7 TX` + `GND` comune in modalita `G4_UART_MODE_NORMAL`.)*
