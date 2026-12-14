# Validazione SIL - Supervisore STM32G4 e Controllo Direzione Encoder (T32)

- **Task**: `T32` (Settimana 5 - ESD / Diversita Livello 2 su STM32G4)
- **Responsabile**: Giovanni Adinolfi (`P2` - `STM32G4`)
- **Modello Simulink / Stateflow**: `models/matlab_stateflow/g4_supervisor/g4_supervisor.slx`
- **Codice Embedded Coder C**: `firmware/stm32_g4/EmbeddedCoder/g4_supervisor/g4_supervisor.{c,h}`
- **Test SIL**: `tests/unit/sil_g4_supervisor/test_g4_supervisor_sil.c`

## 1. Diversita di Livello 2 rispetto a STM32H7 (Spec. Sez. 4.5)

Il supervisore STM32G4 implementa le stesse specifiche funzionali e gli stessi contratti esterni (`fsm_state` allineato a `H7Mode`, `drive_mode` allineato a `DriveMode`, `op_mode` allineato a `rover_op_mode_t`, segnali `0x3A` `ESP32_JOYSTICK`) con progettazione indipendente rispetto a H7:

| Dimensione | STM32H7 (P1) | STM32G4 (P2 - questo modulo) |
|---|---|---|
| Stateflow | Architettura indipendente H7 | Grafico Stateflow gerarchico (`Stateflow.Chart`, `ActionLanguage = C`) con superstato `DEGRADED {DEGRADED_L1, DEGRADED_L2}` |
| Aritmetica | Virgola mobile `float` / `double` | **Intero puro** (`PurelyIntegerCode = on`, `int16`/`int32`/`uint8`/`uint16`, **0 `float`, 0 `double`**) |
| Controllo direzione | Magnetometro / bussola | **Differenza velocita encoder** (`v_right_mms - v_left_mms`, carreggiata `ROVER_WHEEL_BASE_MM = 135 mm`, PI intero con deadband `+/-40 mrad/s` a tenuta bias integrale e anti-windup `+/-400 mrad/s`) |
| Embedded Coder | `Reusable function` (rientrante) | **`Nonreusable function`** (dati statici globali), compilazione `-Os` |
| Target MCU | ARM Cortex-M7 (`-O2`) | ARM Cortex-M4F (`-mcpu=cortex-m4`, `-Os`) |

## 2. Architettura del Modello (`Ts = 20 ms`, `50 Hz`)

1. **`g4_fault_classifier`**: monitor guasti e isteresi in intero puro allineati a H7 (PR #21): attesa avvio `2 s` per `selftest_ok`, `H7` ed `ESP32` (`init_done`), filtro heartbeat `100 ms` (`5` cicli) per `H7` ed `ESP32` con latch permanente in `PERSA`, temperatura `>= 45 C / 3 s` con isteresi rientro `<= 40 C / 3 s` e critica `>= 55 C / 5 s`, batteria `<= 25% / 2 s` con isteresi rientro `>= 30% / 2 s` e critica `<= 10% / 2 s`, isteresi recupero `DEGRADED -> OPERATIONAL` `1 s`, conteggio sensori guasti, rover cieco speculare a H7 abilitato solo dopo l'avvio (`init_done == 1 && sonar_F KO && (ToF KO || h7_isolated)`), latch permanente isolamento H7 e latch causa radice `fault_code` in `FAULT_STOP`.
2. **`g4_mode_chart`**: grafico Stateflow gerarchico (`INIT`, `OPERATIONAL`, `DEGRADED {DEGRADED_L1, DEGRADED_L2}`, `FAULT_STOP` terminale).
3. **`g4_motion_controller`**: gestione `MANUAL <-> AUTONOMOUS` (`CLICK_AUTO` + perdita joypad senza E-Stop), emergenze ToF `<= 150 mm` / cliff / pitch `> +/-20 deg`, ostacoli statici (`1000 mm` dolce / blocco da fermo, `750 mm` emergenza), ostacolo improvviso (`< 700 mm` emergenza + rotazione verso lato libero `> 1000 mm`), ostacolo in movimento (`1500..3000 mm` su 2 sonar in `8..100` cicli -> sterzata verso primo sonar senza fermarsi), rotazione `180 deg` (`CLICK_180` o stick indietro da fermo), retromarcia diretta (`REV_COMBO` max `-100 mm/s`), controllo direzione encoder-based (`L = 135 mm`, tenuta bias integrale in deadband), e verifica consenso `H7 <-> G4` eseguita sempre in `OPERATIONAL` inclusi i rami di frenata ostacolo/ToF (esclusa solo la rotazione `180 deg`): 3 cicli consecutivi con `|dv| > 30 mm/s` o `|dw| > 250 mrad/s` o mismatch `op_mode` -> isolamento H7 + `FAULT_STOP`.

## 3. Scenari di Validazione Simulink (`8/8 PASS`)

Eseguiti con `models/matlab_stateflow/g4_supervisor/run_g4_supervisor_simulations.m`:

| Scenario | Caso verificato | Esito |
|---|---|---|
| 1 | Boot `INIT -> OPERATIONAL` (con `sonar_valid_mask = 0` e `tof_flags = 0` in `INIT`: nessun falso `rover_blind`) + deriva ruota destra (`L = 135 mm`) -> `w_cmd = +235 mrad/s` e tenuta bias integrale in deadband (`+360 mrad/s`) | PASS |
| 2 | Ostacolo statico frontale (`950 mm` -> `SMOOTH`, `720 mm` -> `EMERGENCY`, rimosso -> ripresa `250 mm/s`) | PASS |
| 3 | Ostacolo improvviso `< 700 mm` (`600 mm`) -> `EMERGENCY` fino a fermo -> rotazione SX (`+1200 mrad/s`) fino a fronte libero | PASS |
| 4 | Ostacolo in movimento (`2200 mm` su SX, poi `2100 mm` su F dopo 20 cicli) -> sterzata SX `+800 mrad/s` mantenendo `v = 200 mm/s` | PASS |
| 5 | `CLICK_180` da fermo -> rotazione `180 deg` (`80` cicli a `+2000 mrad/s`); `REV_COMBO` -> `-100 mm/s` | PASS |
| 6 | `CLICK_AUTO` (`MANUAL <-> AUTONOMOUS`), `joy_health = 0` -> `AUTONOMOUS` senza E-Stop, emergenze ToF `120 mm`, cliff bit 3, pitch `23 deg` | PASS |
| 7 | Glitch `h7_alive = 0` (`40 ms < 100 ms`) ignorato; `h7_alive = 0` (`>= 100 ms`) -> `DEGRADED_L1` (`120 mm/s`, no retro, emergenza `<= 1000 mm`, H7 isolata permanente); guasto encoder -> `DEGRADED_L2` (`100 mm/s`) + rientro `OPERATIONAL` dopo 1 s | PASS |
| 8 | `FAULT_STOP` terminali: Temp `56 C` (3 s -> `DEGRADED`, 5 s -> `FAULT_STOP`), Batt `8%` (2 s), disaccordo H7 3 cicli in marcia e durante frenata ostacolo `900 mm` / ToF `120 mm` (`fault_code = 8`, `h7_isolated = 1`), `estop_hw`, isteresi batt `25%/30%` e rover cieco con H7 isolata (`fault_code = 6`) | PASS |

### Diagrammi e Grafici Esportati

- `models/matlab_stateflow/g4_supervisor/figures/diagram_g4_supervisor.png` (schema Simulink top-level)
- `models/matlab_stateflow/g4_supervisor/figures/diagram_stateflow_chart.png` (grafico Stateflow gerarchico)
- `models/matlab_stateflow/g4_supervisor/figures/fig1_obstacles_and_encoder_dir.png` (Scenari 1-3)
- `models/matlab_stateflow/g4_supervisor/figures/fig2_moving_reverse_autonomous.png` (Scenari 4-6)
- `models/matlab_stateflow/g4_supervisor/figures/fig3_degraded_h7_isolation_and_faults.png` (Scenari 7-8)

## 4. Verifica SIL, MISRA-C:2012 e Compilazione Target ARM Cortex-M4F

| Controllo | Comando | Risultato |
|---|---|---|
| Verifica intero puro | Controllo `run_g4_supervisor_codegen.m` su `g4_supervisor.c` | **0 `float`, 0 `double`** |
| Test SIL host (bit-exact) | `make -C tests/unit/sil_g4_supervisor clean test` | **260/260 PASS** (errore `0` su tutte le 11 uscite, 4 episodi) |
| Analisi MISRA-C:2012 | `make -C tests/unit/sil_g4_supervisor CPPCHECK=/opt/homebrew/bin/cppcheck misra` | **0 violazioni** (`cppcheck --addon=misra --enable=all --check-level=exhaustive`) |
| Cross-compilazione Cortex-M4F | `arm-none-eabi-gcc -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -std=c99 -Os -Wall -Wextra -Werror -c g4_supervisor.c` | **0 warning**; `text = 2664 B`, `data = 0 B`, `bss = 112 B` |
| Regressione repo | `make -C tests/unit test` e `make -C tests/unit/g4 test` | **24/24 PASS** (`common`), **107/107 PASS** (`g4`) |
