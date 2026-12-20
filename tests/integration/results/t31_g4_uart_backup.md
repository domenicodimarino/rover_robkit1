# Evidenze Driver UART di Riserva G4 <-> H7 – T31 (STM32G474RE / USART3)

**Autore:** Giovanni Adinolfi (P2 – STM32G4)  
**Data prova:** 15 dicembre 2026  
**Branch:** `g4/uart-backup-t31` (allineato a `origin/main`)  
**Hardware target:** NUCLEO-G474RE (`USART3`: `PC10` TX / `PC11` RX @ `115200 baud`, 8N1, `USART3_IRQn` priorita NVIC `5`)  
**Verifiche statiche e host:** `tests/unit` `24/24 PASS` · `tests/unit/g4_uart` `50/50` (`g4_uart_link`) + `27/27` (`g4_uart_backup` driver-level) = **`77/77 PASS`** · `cppcheck --addon=misra --enable=all --check-level=exhaustive` su `g4_uart_link.c` e `g4_uart_backup.c` = **0 violazioni** · `arm-none-eabi-gcc` (`-Os -Wall -Wextra -Werror`) = **0 warning, 0 errori**

---

## 1. Architettura della UART di Riserva (`Spec. Sez. 4.7`)

Come definito nelle Specifiche di progetto Sez. 4.7, la UART diretta tra **STM32G4** e **STM32H7** trasporta una copia dei frame sensoriali e di stato nella stessa cornice da `14 byte` di `rover_msg.c` (`0xAA 0x55 | ID_LO | ID_HI | DLC | DATA[0..7] | UART_CRC8`):
- Se un frame CAN arriva corrotto (errore `CRC-8`) o manca, la board utilizza la copia ricevuta sulla UART di riserva (`g4_uart_link_select_source()`).
- Se si guasta il cavo o la periferica UART di riserva, il sistema continua regolarmente sul bus CAN primario (errori `ORE`/`FE`/`NE` gestiti con auto-riarmo RX senza bloccare i task FreeRTOS e senza interrompere una TX IT in corso).

### Moduli aggiunti in `firmware/stm32_g4/App/`
1. **`g4_uart_link.{h,c}` (logica pura C99, 0 dipendenze HAL/RTOS):**
   - Filtro ID direzionale: in `NORMAL`, TX ammette gli ID di G4 (`0x11`, `0x19`, `0x21`, `0x38..0x3B`), RX ammette i 7 ID di H7 (`0x10`, `0x18`, `0x20`, `0x30..0x33`); in `LOOPBACK` apre tutti i 14 ID per il test con ponticello fisico `PC10 <-> PC11`.
   - Incapsulamento trasparente tramite `rover_uart_encode()` senza alterare `seq` e `CRC-8` del frame CAN originale.
   - 14 contesti `rover_seq_rx_t` indipendenti, watchdog liveness `g4_uart_link_is_h7_alive()` e selezione sorgente `g4_uart_link_select_source()` con contatore `fallback_used_count`.
2. **`g4_uart_backup.{h,c}` (driver HAL `USART3` non bloccante — baseline minima per modulo + test):**
   - **Nessuna callback HAL globale proprietaria:** espone `g4_uart_backup_on_rx_cplt()`, `g4_uart_backup_on_tx_cplt()` e `g4_uart_backup_on_error()`, pronte per il dispatcher UART centrale (`huart->Instance == USART3`).
   - **TX asincrona non bloccante (`HAL_UART_Transmit_IT`):** buffer statico da `14 byte` e flag `s_tx_busy` (0 ms di blocco sui task RTOS); `tx_frames` incrementato in `on_tx_cplt()`.
   - **Protezione `s_tx_busy` in `g4_uart_backup_on_error()`:** azzera `s_tx_busy` solo se `huart3.gState == HAL_UART_STATE_READY`, evitando di corrompere una TX IT attiva in caso di errore solo RX (`ORE`/`NE`/`FE`).
   - **RX interrupt-driven su ring buffer statico da `128 byte`** (configurazione minima accettabile non bloccante; eventuale passaggio a RX DMA+IDLE tracciato in Sez. 3).
   - **Contratto sicuro di `g4_uart_backup_poll_rx()`:** se `max_out == 0` con `out_buf != NULL` non consuma byte; raggiunto `accepted == max_out`, arresta la lettura lasciando i byte residui intatti nel ring buffer ISR per la chiamata successiva.

---

## 2. Risultati Verifica Host, MISRA-C e Cross-Compilazione ARM Cortex-M4F

### 2.1 Unit test host e MISRA (`make -C tests/unit/g4_uart clean test misra`)

```text
Risultato unit test g4_uart: 50/50 PASS, 0 FAIL
Risultato unit test g4_uart_backup: 27/27 PASS, 0 FAIL
```

Copertura verificata:
- **`test_g4_uart_link.c` (`50/50 PASS`):** puntatori `NULL`, `DLC != 8`, matrice 14 ID `NORMAL`/`LOOPBACK`, round-trip `0x30 H7_TOF_DIST` con resync e wrap `seq`, tutti i 5 errori RX + recovery, liveness H7 (`+99 ms` / `+100 ms`), priorita `CAN_PRIMARY` vs `UART_BACKUP` con `fallback_used_count`.
- **`test_g4_uart_backup.c` (`27/27 PASS`, test driver-level diretto su `g4_uart_backup.c` con stub HAL `hal_stub/`):**
  - `g4_uart_backup_poll_rx()` con `max_out = 0` su 3 frame in coda nel ring ISR (ritorna `0`, 0 byte consumati);
  - `g4_uart_backup_poll_rx()` con `max_out = 1` su 3 frame in coda (1a -> frame 1, 2a -> frame 2, 3a `max_out = 2` -> frame 3, 4a -> `0`, valore ritornato sempre `<= max_out`);
  - `g4_uart_backup_send_frame()` non bloccante (`HAL_UART_Transmit_IT`, rifiuto se `s_tx_busy`, sblocco e `tx_frames++` in `on_tx_cplt()`);
  - `g4_uart_backup_on_error()` durante TX attiva (`HAL_UART_STATE_BUSY_TX`): pulisce `ORE/NE/FE`, incrementa `rx_hw_errors` e preserva `s_tx_busy == true`.
- **`cppcheck --addon=misra --std=c99 --enable=all --check-level=exhaustive` su `g4_uart_link.c` e `g4_uart_backup.c`:** **0 violazioni**.

### 2.2 Cross-compilazione e Footprint ARM Cortex-M4F (riproducibile)

Toolchain: GNU Tools for STM32 `14.3.rel1` (`arm-none-eabi-gcc`). Comando eseguito dalla root del repository:

```bash
arm-none-eabi-gcc -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb \
  -std=c99 -Os -Wall -Wextra -Werror -DUSE_HAL_DRIVER -DSTM32G474xx \
  -Ifirmware/common/inc -Ifirmware/common/cantools \
  -Ifirmware/stm32_g4/App/Inc -Ifirmware/stm32_g4/Core/Inc \
  -Ifirmware/stm32_g4/Drivers/STM32G4xx_HAL_Driver/Inc \
  -Ifirmware/stm32_g4/Drivers/STM32G4xx_HAL_Driver/Inc/Legacy \
  -Ifirmware/stm32_g4/Drivers/CMSIS/Device/ST/STM32G4xx/Include \
  -Ifirmware/stm32_g4/Drivers/CMSIS/Include \
  -c firmware/stm32_g4/App/Src/g4_uart_link.c -o /tmp/g4_uart_link.o

arm-none-eabi-gcc -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb \
  -std=c99 -Os -Wall -Wextra -Werror -DUSE_HAL_DRIVER -DSTM32G474xx \
  -Ifirmware/common/inc -Ifirmware/common/cantools \
  -Ifirmware/stm32_g4/App/Inc -Ifirmware/stm32_g4/Core/Inc \
  -Ifirmware/stm32_g4/Drivers/STM32G4xx_HAL_Driver/Inc \
  -Ifirmware/stm32_g4/Drivers/STM32G4xx_HAL_Driver/Inc/Legacy \
  -Ifirmware/stm32_g4/Drivers/CMSIS/Device/ST/STM32G4xx/Include \
  -Ifirmware/stm32_g4/Drivers/CMSIS/Include \
  -c firmware/stm32_g4/App/Src/g4_uart_backup.c -o /tmp/g4_uart_backup.o

arm-none-eabi-size /tmp/g4_uart_link.o /tmp/g4_uart_backup.o
```

| Modulo oggetto | `.text` (Flash) | `.data` (RAM) | `.bss` (RAM) | Warning / Errori |
|---|---:|---:|---:|---|
| `g4_uart_link.o` | `584 B` | `0 B` | `0 B` | `0 / 0` |
| `g4_uart_backup.o` | `636 B` | `0 B` | `271 B` | `0 / 0` |
| **Totale `T31`** | **`1220 B`** | **`0 B`** | **`271 B`** | **`0 / 0`** |

---

## 3. Scope di Questa PR e TODO Tracciati per l'Integrazione Finale (`T38`)

Questa PR consegna il modulo `T31` validato in isolamento (logica pura + driver `USART3` non bloccante + test host/MISRA/ARM). I seguenti punti restano esplicitamente tracciati per la PR di integrazione firmware `STM32G4` (`T38`, dopo il merge di `#13`, `#20`, `#23`):

1. **Dispatcher UART centrale & collegamento RTOS (`T38`):** aggiungere in `Core/Src/` il dispatcher `HAL_UART_RxCpltCallback` / `TxCpltCallback` / `ErrorCallback` che instrada `huart->Instance == USART3` verso `g4_uart_backup_on_*()`, e collegare `g4_uart_backup_init()`, `send_frame()` e `poll_rx()` nei task FreeRTOS (`task_tx` / `task_supervision`).
2. **Benchmark A/B RX su hardware (`TODO` post-integrazione):** la configurazione attuale (RX byte-IRQ + TX `HAL_UART_Transmit_IT`) e la baseline minima non bloccante; in `T38` verra valutato il confronto con RX DMA circolare + IDLE su `NUCLEO-G474RE` (insieme a `taskENTER_CRITICAL()` per le sezioni critiche chiamate da task FreeRTOS).
3. ~~**Allineamento `0x3A` post-merge PR `#13`:**~~ completato — `0x3A` (`ESP32_JOYSTICK`) rimosso dagli ID TX/RX di `g4_uart_link` (`G4_UART_MAX_CHANNELS = 13`, `6 TX + 7 RX`).
