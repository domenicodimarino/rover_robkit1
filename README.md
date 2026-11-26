# Mini Rover — STEVAL-ROBKIT1

Progetto di sistema di controllo e supervisione distribuito e ridondato per Mini Rover basato su **STEVAL-ROBKIT1**, **STM32G4** ed **ESP32**.

## Architettura Hardware

| Cartella | Scheda / MCU | Ruolo |
| :--- | :--- | :--- |
| `firmware/stm32_h7` | STEVAL-ROBKIT1-1 (`STM32H725IGT6`) | Supervisore/controllore prioritario, magnetometro, ToF (opt.), SD (opt.), CAN |
| `firmware/stm32_g4` | `NUCLEO-G474RE` (`STM32G474RET6`) | Supervisore/controllore ridondato, 3x sonar, temperatura, joystick, CAN |
| `firmware/stm32_g0` | STEVAL-ROBKIT1-2 (`STM32G071CBT6`) | Controllo motori, encoder, accelerometro/giroscopio, UART verso ESP32 |
| `firmware/esp32` | ESP32 (ESP-IDF) | Bridge UART ↔ CAN per STM32G0 |
| `firmware/common` | Header condivisi | Protocollo CAN, stato globale, codici errore |

## Struttura del Repository

- `firmware/` — Progetti STM32CubeIDE/CubeMX (`stm32_h7`, `stm32_g4`, `stm32_g0`), progetto ESP-IDF (`esp32`) e header comuni (`common/`)
- `models/` — Modelli MATLAB/Simulink/Stateflow + Embedded Coder (`matlab_stateflow/`) e diagrammi UML (`uml/`)
- `tests/` — Test di unità (`unit/`) e di integrazione (`integration/`)
- `hardware/` — Schemi Fritzing (`fritzing/`) e foto/video del cablaggio (`wiring_media/`)
- `docs/` — Specifiche (`specs/`), manuali (`manuals/`) e documentazione Doxygen (`doxygen/`)
- `media/` — Video e prove di funzionamento (`demo/`)

## Setup Rapido

### STM32 (STM32CubeIDE + STM32CubeMX)
1. Aprire **STM32CubeIDE** con un workspace **esterno** al repository.
2. Importare i progetti con **File → Import → General → Existing Projects into Workspace** selezionando `firmware/`.
3. **Non** spuntare *"Copy projects into workspace"*.
4. Compilare con **Project → Build All**.

### ESP32 (ESP-IDF v6.1.1)
1. Aprire `firmware/esp32` in VS Code con l'estensione ESP-IDF (oppure attivare l'ambiente ESP-IDF da terminale).
2. Impostare il target (`idf.py set-target <chip>`) e compilare (`idf.py build`).

### Documentazione Doxygen
```bash
doxygen Doxyfile
```
L'output HTML viene generato in `docs/doxygen/html/`.

## Licenza

Questo progetto è distribuito sotto licenza **GNU GPLv3** (vedere [LICENSE](LICENSE)).  
Tutti i file sorgente del team devono includere l'header di licenza GPLv3; i file generati da MATLAB Embedded Coder vanno collocati in `EmbeddedCoder/` e annotati esplicitamente.
