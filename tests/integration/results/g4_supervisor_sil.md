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
| Stateflow | Architettura indipendente H7 (gerarchica, `after()`/`duration()`) | Grafico Stateflow **flat a un solo livello** (`Stateflow.Chart`, `ActionLanguage = C`, 5 stati `INIT`, `OPERATIONAL`, `DEGRADED_L1`, `DEGRADED_L2`, `FAULT_STOP`, zero sottostati, zero `after()`/`duration()`, contatori espliciti in `g4_fault_classifier`) |
| Aritmetica | Virgola mobile `float` / `double` | **Intero puro** (`PurelyIntegerCode = on`, `int16`/`int32`/`uint8`/`uint16`, **0 `float`, 0 `double`**) |
| Controllo direzione | Magnetometro / bussola | **Differenza velocita encoder** (`v_right_mms - v_left_mms`, carreggiata `ROVER_WHEEL_BASE_MM = 135 mm`, PI intero con deadband `+/-40 mrad/s` a tenuta bias integrale e anti-windup `+/-400 mrad/s`) |
| Embedded Coder | `Reusable function` (rientrante) | **`Nonreusable function`** (dati statici globali), compilazione `-Os` |
| Target MCU | ARM Cortex-M7 (`-O2`) | ARM Cortex-M4F (`-mcpu=cortex-m4`, `-Os`) |

## 2. Architettura del Modello (`Ts = 20 ms`, `50 Hz`)

1. **`g4_fault_classifier`**: monitor guasti e isteresi in intero puro allineati a H7 (PR #21) e Spec. Sez. 4.5 / 4.6 / 4.10: attesa avvio `2 s` per `selftest_ok`, `H7` ed `ESP32` (`init_done`), filtro heartbeat `100 ms` (`5` cicli) per `H7` ed `ESP32` con latch permanente in `PERSA`, temperatura `>= 45 C / 3 s` con isteresi rientro `<= 40 C / 3 s` e critica `>= 55 C / 5 s`, batteria `<= 25% / 2 s` con isteresi rientro `>= 30% / 2 s` e critica `<= 10%` **per `2 s` (`100` cicli, azzerati se `> 10%`, Spec. Sez. 4.6/4.10 allineata a H7)**, isteresi recupero `DEGRADED -> OPERATIONAL` `1 s`, conteggio totale guasti non gravi (`non_grave_cnt`: sonar F/L/R contati come **1 guasto unico** su entrambe le schede + ToF/IMU/encoder/temp + batteria bassa + temperatura alta + H7 isolata + autotest scaduto, `>= 3 -> FAULT_STOP`), **entrambi gli encoder guasti (`sensor_fault_mask 0x60` o `g0_fault_flags 0x0C`) -> guasto grave `FAULT_STOP` (`fault_code = 5`, Spec. v1.4 Sez. 4.6)**, classificazione **`DEGRADED_L2` per `non_grave_cnt >= 2` (qualsiasi coppia di guasti non gravi eterogenei), guasto encoder singolo o guasto ToF singolo (`sensor_fault_mask` bit 3 o `tof_flags` bit 5 = `0x20`)** (Spec. Sez. 4.6), rover cieco speculare a H7 abilitato solo dopo l'avvio (`init_done == 1 && qualsiasi sonar KO && (ToF guasto confermato [sensor_fault_mask bit3 o tof_flags bit5=0x20, NON singolo frame bit0=0] || h7_isolated)`), latch permanente isolamento H7 attivato **esclusivamente su perdita heartbeat 100 ms** (Spec. Sez. 4.5) e latch causa radice `fault_code` in `FAULT_STOP`. Nota integrazione firmware: quando H7 e isolata, il wrapper firmware non deve marcare come guasti in `sensor_fault_mask` anche i sensori residenti su H7 (IMU/bussola) per evitare l'accumulo spurio verso `non_grave_cnt >= 3`.
2. **`g4_mode_chart`**: grafico Stateflow **flat a un solo livello** (`INIT`, `OPERATIONAL`, `DEGRADED_L1`, `DEGRADED_L2`, `FAULT_STOP` terminale), senza sottostati e senza operatori temporali impliciti (`after()`/`duration()`), con contatori espliciti.
3. **`g4_motion_controller`**: gestione `MANUAL <-> AUTONOMOUS` (`CLICK_AUTO` + boot in `MANUAL` finche `joy_health == 1` almeno una volta tramite `joy_ever_seen`, passaggio ad `AUTONOMOUS` senza E-Stop solo su perdita joypad successiva; in `MANUAL` levetta e click sono usati **solo con `joy_health == 1`**), emergenze ToF `<= 150 mm` / cliff / pitch `> +/-20 deg`, ostacoli statici (`1000 mm` dolce / blocco da fermo, `750 mm` emergenza per `v_ref >= 0` oppure se il rover sta ancora avanzando `v_L + v_R > 30 mm/s`), ostacolo improvviso (`< 700 mm` emergenza + rotazione verso lato libero `> 1000 mm`, a parita di distanza sceglie **destra** come da Spec. Sez. 4.3; in `OPERATIONAL MANUAL` la retromarcia `v_ref < 0` consente il disimpegno all'indietro solo quando il rover non sta piu avanzando `v_L + v_R <= 30 mm/s`), guida in `DEGRADED` (`MANUAL`: frena in emergenza se in avanzamento `v_L + v_R > 60 mm/s` o senza sterzo, da fermo/in rotazione sul posto — anche con ruote asimmetriche — blocca `v > 0` lasciando ruotare sul posto; `AUTONOMOUS`: frenata di emergenza `<= 1000 mm` + rotazione verso lato libero con priorita al lato con sonar sano `> 1000 mm` rispetto al fallback ToF — che per soglia T24 `OBS_LEFT`/`OBS_RIGHT` garantisce spazio libero `> 150 mm` — e ripartenza a fronte libero, Spec. Sez. 4.6), ostacolo in movimento (`1500..3000 mm` su 2 sonar in `8..100` cicli -> sterzata verso primo sonar senza fermarsi), rotazione `180 deg` (**solo `CLICK_180`** da fermo in `MANUAL` con `joy_health == 1`, ignorato in `AUTONOMOUS` come da Spec. Sez. 4.1/4.4), retromarcia diretta con sola levetta indietro (max `-100 mm/s` in `OPERATIONAL`, vietata in `DEGRADED`, Spec. Sez. 4.4), controllo direzione encoder-based (`L = 135 mm`, tenuta bias integrale in deadband), e monitor consenso `H7 <-> G4` attivo in `OPERATIONAL` e `DEGRADED` (inclusi i rami di frenata ostacolo/ToF, esclusa solo la rotazione `180 deg`) con confronto omogeneo `h7_mode` (`H7Mode 0..3`) vs `fsm_state` (`0..3`): conforme a Spec. Sez. 4.5, finche H7 e vivo vince sempre H7 e il disaccordo (`|dv| > 30 mm/s`, `|dw| > 250 mrad/s` o `h7_mode != fsm_state`) viene **solo contato/loggato** in `h7_disagree_cnt` senza fermare il rover ne isolare H7.

## 3. Scenari di Validazione Simulink (`8/8 PASS`)

Eseguiti con `models/matlab_stateflow/g4_supervisor/run_g4_supervisor_simulations.m`:

| Scenario | Caso verificato | Esito |
|---|---|---|
| 1 | Boot `INIT -> OPERATIONAL` (con `sonar_valid_mask = 0` e `tof_flags = 0` in `INIT`: nessun falso `rover_blind`) + deriva ruota destra (`L = 135 mm`) -> `w_cmd = +235 mrad/s` e tenuta bias integrale in deadband (`+360 mrad/s`) | PASS |
| 2 | Ostacolo statico frontale (`950 mm` -> `SMOOTH`, `720 mm` -> `EMERGENCY`, rimosso -> ripresa `250 mm/s`) | PASS |
| 3 | Ostacolo improvviso `< 700 mm` (`600 mm`) -> `EMERGENCY` fino a fermo -> rotazione SX (`+1200 mrad/s`) fino a fronte libero; a parita di spazio laterale (`1800 == 1800 mm`) sceglie **DESTRA (`-1200 mrad/s`)** (Spec. Sez. 4.3) | PASS |
| 4 | Ostacolo in movimento (`2200 mm` su SX, poi `2100 mm` su F dopo 20 cicli) -> sterzata SX `+800 mrad/s` mantenendo `v = 200 mm/s` | PASS |
| 5 | `CLICK_180` da fermo -> rotazione `180 deg` (`80` cicli a `+2000 mrad/s`); sola levetta indietro (senza combo, Spec. Sez. 4.4) -> retromarcia `-100 mm/s` | PASS |
| 6 | Boot senza joypad (`joy_health = 0` -> resta `MANUAL` e ignora levetta + `CLICK_180`), `CLICK_AUTO` (`MANUAL <-> AUTONOMOUS`), `CLICK_180` ignorato in `AUTONOMOUS` (Spec. Sez. 4.1), perdita joypad post-connessione -> `AUTONOMOUS` senza E-Stop, emergenze ToF `120 mm`, cliff bit 3, pitch `23 deg` | PASS |
| 7 | Glitch `h7_alive = 0` (`40 ms < 100 ms`) ignorato; `h7_alive = 0` (`>= 100 ms`) -> `DEGRADED_L1` (`120 mm/s`, no retro, emergenza `<= 1000 mm`, H7 isolata permanente); guasto encoder -> `DEGRADED_L2` (`100 mm/s`) + rientro `OPERATIONAL` dopo 1 s; **ToF singolo (`sensor_fault_mask` bit 3 o `tof_flags` bit 5 `0x20`) -> `DEGRADED_L2`**; **batt bassa + temp alta -> `DEGRADED_L2`**; **2 sonar guasti = 1 guasto unico (`DEGRADED_L1`)**; **`AUTONOMOUS DEGRADED`**: frenata `<= 1000 mm`, rotazione lato libero (parita DX + priorita sonar SX sano su fallback ToF DX) e ripartenza; **regressioni PR #43 / v1.4**: sonar KO + 3 cicli `tof_flags = 0x00` resta `DEGRADED_L1` (`NO rover_blind`), retromarcia `OPERATIONAL MANUAL` con ostacolo `650/740 mm` frena in emergenza finche `v_L + v_R > 30 mm/s` poi arretra a `-100 mm/s`, rotazione sul posto `DEGRADED MANUAL` anche asimmetrica (`-50/+90`, somma `40 <= 60`), **doppio encoder guasto -> `FAULT_STOP` (`fc=5`)** | PASS |
| 8 | `FAULT_STOP` terminali e consenso diagnostico: Temp `56 C` (3 s -> `DEGRADED`, 5 s -> `FAULT_STOP`), Batt `8%` (**`1.98 s` / 99 cicli NO stop + reset, `2.00 s` / 100 cicli -> `FAULT_STOP` esatto, `fault_code = 3`**), **3 guasti non gravi eterogenei (IMU + H7 isolata + batt bassa -> `FAULT_STOP`, `fault_code = 7`)**, `estop_hw`, isteresi batt `25%/30%`, **rover cieco con H7 isolata + sonar laterale SX KO (`fault_code = 6`)**, e disaccordo H7 su velocita / `h7_mode != fsm_state` / frenata ostacolo `900 mm` / ToF `120 mm` contato in `h7_disagree_cnt` senza isolare H7 ne attivare `FAULT_STOP` | PASS |

### Diagrammi e Grafici Esportati

- `models/matlab_stateflow/g4_supervisor/figures/diagram_g4_supervisor.png` (schema Simulink top-level)
- `models/matlab_stateflow/g4_supervisor/figures/diagram_stateflow_chart.png` (grafico Stateflow flat a un solo livello)
- `models/matlab_stateflow/g4_supervisor/figures/fig1_obstacles_and_encoder_dir.png` (Scenari 1-3)
- `models/matlab_stateflow/g4_supervisor/figures/fig2_moving_reverse_autonomous.png` (Scenari 4-6)
- `models/matlab_stateflow/g4_supervisor/figures/fig3_degraded_h7_isolation_and_faults.png` (Scenari 7-8)

## 4. Verifica SIL, MISRA-C:2012 e Compilazione Target ARM Cortex-M4F

| Controllo | Comando | Risultato |
|---|---|---|
| Verifica intero puro | Controllo `run_g4_supervisor_codegen.m` su `g4_supervisor.c` | **0 `float`, 0 `double`, 0 `real_T`** |
| Test SIL host (bit-exact) | `make -C tests/unit/sil_g4_supervisor clean test` | **810/810 PASS** (errore `0` su tutte le 11 uscite, 9 episodi: boot/parita DX, retromarcia levetta senza combo, `AUTONOMOUS DEGRADED` rotazione/ripartenza, `batt <= 10%` `1.98/2.00 s`, multi-sonar=1 + 3 guasti, `rover_blind` su sonar SX, priorita sonar sano su fallback ToF, regressioni review PR #43, rifiniture v1.4: retro bloccata in avanzamento + rotazione asimmetrica `DEGRADED MANUAL` + `tof_flags` bit 5 standalone + doppio encoder grave) |
| Analisi MISRA-C:2012 (test harness SIL) | `make -C tests/unit/sil_g4_supervisor CPPCHECK=/opt/homebrew/bin/cppcheck misra` | **0 violazioni** su `test_g4_supervisor_sil.c` + header (`cppcheck --addon=misra --enable=all --check-level=exhaustive`, convenzione allineata a `sil_kinematics` e `sil_g0_filtro`; codice auto-generato Embedded Coder verificato con `-Wall -Wextra -Werror`) |
| Cross-compilazione Cortex-M4F | `arm-none-eabi-gcc -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -std=c99 -Os -Wall -Wextra -Werror -Wdouble-promotion -c g4_supervisor.c` | **0 warning**; `text = 3200 B`, `data = 0 B`, `bss = 112 B` |
| Regressione repo | `make -C tests/unit test`, `make -C tests/unit/g4 test` | **30/30 PASS** (`common`), **154/154 + 78/78 + 436/436 PASS** (`g4`) |
