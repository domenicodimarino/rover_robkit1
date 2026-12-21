# Evidenze Build, Flash e Boot ESP32-S3 – T05

**Data prova:** 7 dicembre 2026  
**Branch:** `esp32/setup-t05`  
**Hardware:** ESP32-S3-N16R8 (porta `/dev/cu.usbmodem5CF90061861`, ESP-IDF v6.1.1)  
**Verifiche statiche:** `cppcheck --addon=misra` = **0 violazioni** · `doxygen` = **0 warning**

---

## 1. Configurazione Verificata (`sdkconfig.defaults`)

- `CONFIG_IDF_TARGET="esp32s3"`
- `CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y` (16 MB Flash DIO)
- `CONFIG_FREERTOS_HZ=1000` (tick `1 ms` per pacing CAN `4 ms` e timeout `150/200 ms`)
- `CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS=y`
- `CONFIG_ESP_TASK_WDT_EN=y`, `CONFIG_ESP_TASK_WDT_TIMEOUT_S=5`

---

## 2. Pinout Hardware Fissato (`firmware/esp32/main/board_pins.h`)

*(Esclusi `GPIO 26–37` riservati alla Octal PSRAM di `ESP32-S3-N16R8`.)*

| Funzione | Pin ESP32-S3 | Note |
|---|---|---|
| CAN TWAI TX / RX | `GPIO 4` / `GPIO 5` | Verso transceiver `SN65HVD230` (`500 kbit/s`) |
| UART1 verso G0 `USART1` | `GPIO 6` / `GPIO 7` | `460800 baud`, 8N1 |
| Sonda WCET (opzionale) | `GPIO 8` | Profiling temporale |
| LED RGB stato | `GPIO 48` (WS2812 on-board, default) / `GPIO 9, 10, 11` (fallback discreto) | WS2812 via RMT su S3; fallback attivo alto (`BOARD_LED_ACTIVE_HIGH = 1U`) |

---

## 3. Risultati su Hardware Reale

- `idf.py build`: compilazione pulita per target `esp32s3` senza errori ne warning sui file applicativi.
- `idf.py -p /dev/cu.usbmodem5CF90061861 flash monitor`: flash completato correttamente; log di avvio `ESP32_BRIDGE` attivo su seriale con conferma `FreeRTOS 1000 Hz`, pin CAN/UART configurati e LED RGB acceso in stato `INIT` (blu, WS2812 su `GPIO 48` con `CONFIG_BRIDGE_LED_WS2812=y`).
