# Codice C Auto-Generato – Codec CAN `rover.dbc`

- **File sorgente:** `firmware/common/rover.dbc` (19 messaggi CAN a `500 kbit/s`, `DLC = 8 byte`)
- **Strumento:** `cantools` versione `45.3.1`
- **Comando di rigenerazione:**
  ```bash
  cantools generate_c_source --no-floating-point-numbers --database-name rover -o firmware/common/cantools firmware/common/rover.dbc
  ```
- **Configurazione:** solo aritmetica intera (`--no-floating-point-numbers`), nessuna modifica manuale rispetto all'output generato.
- **Data generazione:** `2026-12-10 16:27:26`
- **File generati:** `rover.c`, `rover.h`
- **Note:** frame `0x3A` (`BO_ 58`) aggiornato da `G4_JOYSTICK` a `ESP32_JOYSTICK` (mittente `ESP32`, destinatari `H7,G4`).

**ATTENZIONE:** non modificare manualmente i file `.c`/`.h` in questa cartella. Aggiornare `firmware/common/rover.dbc` e rigenerare tramite il comando sopra indicato.
