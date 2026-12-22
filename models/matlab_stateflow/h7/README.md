# Modello H7 - supervisore

Modello Simulink/Stateflow della scheda STM32H7 (MATLAB R2025b, passo fisso 0,02 s).
Per aprirlo, aggiungere questa cartella al path (servono le enum `H7Mode.m` e `DriveMode.m`).
Riferimento: specifiche di progetto, sez. 4.1, 4.6 e 4.10 (`docs/specs/Specifiche_di_progetto.md`).

## Contenuto

| File | Descrizione |
|---|---|
| `H7_Rover_Controller.slx` | Modello: classificatore guasti, supervisore, guida manuale/autonoma |
| `H7Mode.m` | Enum modalità: `INIT` 0, `OPERATIONAL` 1, `DEGRADED` 2, `FAULT_STOP` 3 |
| `DriveMode.m` | Enum guida: `MANUAL`, `AUTONOMOUS` |
| `H7_Rover_Controller_Harness_Test_HarnessInputs.mat` | Ingressi dell'harness `H7_Rover_Controller_Harness_Test` |
| `h7_codegen_config.m` | Impostazioni di Embedded Coder (già salvate nel modello) |
| `run_h7_codegen.m` | Genera il codice C in `firmware/stm32_h7/EmbeddedCoder/H7_Rover_Controller/` |
| `run_h7_simulations.m` | Prove ripetibili: simula i casi principali e confronta con i valori attesi |

## Struttura

- **ClassificatoreGuasti**: chart `G4`, `ESP32`, `Autotest`, `Batteria`, `Temperatura` e funzione `Regole`.
  Produce `grave_fault`, `minor_fault`, `init_done`, `g4_lost`, `n_sensor_faults`, `limite_l2`.
- **H7Supervisor**: `INIT` -> `OPERATIONAL` / `DEGRADED` / `FAULT_STOP` (terminale).
  - INIT termina con avvio concluso o dopo 2 s.
  - DEGRADED -> OPERATIONAL dopo 1 s senza cause: scelta **in prova** (specifiche sez. 4.6 e 4.10).
- **LivelloVelocita**: `h7_mode`, `limite_l2` -> `speed_level` (0 = 0,25 m/s, 1 = 0,12 m/s, 2 = 0,10 m/s,
  3 = fermo in INIT e FAULT_STOP). Livello 2 in DEGRADED con due guasti non gravi di qualunque tipo,
  oppure con ToF o encoder guasti (specifiche sez. 4.6).
- **Guida**: `MANUAL` <-> `AUTONOMOUS` (fronte di salita del doppio click, perdita joypad).
  - All'avvio resta in `MANUAL` finché il joypad non si è collegato almeno una volta.
  - Joypad perso dopo il primo collegamento -> `AUTONOMOUS`; quando torna resta in `AUTONOMOUS` (sez. 4.1).
  - In FAULT_STOP `drive_mode` resta bloccata all'ultimo valore.

### Cause di DEGRADED (guasto non grave)
- sensore guasto (ToF, magnetometro, IMU, encoder);
- sonar guasto segnalato dalla G4 (valutato dopo il suo primo messaggio);
- batteria <= 25% per 2 s (torna ok >= 30% per 2 s);
- temperatura >= 45 °C per 3 s (torna ok <= 40 °C per 3 s);
- G4 silenziosa;
- autotest non concluso entro 2 s (se finisce più tardi, la causa sparisce).

### Cause di FAULT_STOP (guasto grave)
- batteria <= 10% per 2 s;
- temperatura >= 55 °C per 5 s;
- ESP32 silenziosa;
- guasto motore o driver;
- rover cieco (ToF guasto e sonar G4 non disponibili o G4 persa, valutato dopo il primo messaggio della G4);
- 3 o più guasti non gravi insieme (sensori, sonar, batteria bassa, temperatura alta, G4 persa, autotest).

## Ingressi (in ordine)

`tof_fault`, `mag_fault`, `imu_fault`, `enc_fault`, `motor_fault`, `driver_fault`,
`g4_msg_valid`, `g4_sonar_ok`, `esp_msg_valid`, `batt_pct` (uint8), `temp_c` (single),
`selftest_done`, `double_click`, `joypad_ok`.

Valori nominali per un avvio senza guasti:
- `g4_msg_valid`, `g4_sonar_ok`, `esp_msg_valid`, `selftest_done`, `joypad_ok` = 1;
- `batt_pct` = 100, `temp_c` = 25;
- tutti gli altri ingressi = 0.

## Modo sul CAN

`h7_mode` ha gli stessi numeri di `fsm_state` della G4 e va nel campo `fsm_state` di `CMD_H7`.
Il campo `op_mode` (`rover_op_mode_t`: INIT 0, NORMAL 1, DEGRADED_L1 2, DEGRADED_L2 3, STOP 4)
lo ricava il firmware da `h7_mode` e `speed_level` (specifiche sez. 4.10).

## Codice generato

```matlab
run_h7_codegen
```

Embedded Coder (`ert.tlc`), ARM Cortex-M, C99, `single`, interfaccia **rientrante**
(`Reusable function`, ingressi e uscite come strutture). Per la diversità rispetto alla G4
(sez. 4.5), la G4 usa invece `Nonreusable function` e solo interi.
Lo script controlla che nel codice non ci siano `double` e che `H7_Rover_Controller_step`
riceva la struttura del modello.

## MISRA C:2012

Il codice si controlla con `cppcheck` e il suo addon MISRA (copre una parte delle regole):

```
cppcheck --addon=misra --enable=style --suppress=missingIncludeSystem --std=c99 -I. H7_Rover_Controller.c
```

Con `CastingMode = Standards` e `ParenthesesLevel = Maximum` restano due segnalazioni, in deroga:

| Regola | Dove | Motivo |
|---|---|---|
| 8.7 | `H7_Rover_Controller_step`, `H7_Rover_Controller_initialize` | sono l'interfaccia del modello, chiamata dal firmware in un altro file; l'analisi del solo file generato non lo vede |

## Prove

```matlab
run_h7_simulations
```

64 controlli su 26 casi: avvio, G4/ESP32 mute o mai viste, batteria e temperatura
(tempi di degrado, stop e recupero), autotest in ritardo, doppio click, joypad mai collegato
o perso, guida bloccata in FAULT_STOP, ToF a intermittenza, rover cieco, tre guasti non gravi,
motore/driver guasti, sonar guasto, livello di velocità 2.

## Stato

Fatti: classificatore dei guasti, supervisore, guida manuale/autonoma, prove in simulazione,
codice generato e compilato per Cortex-M7.

Da fare:
- stati OPERATIONAL (ostacoli, comandi manuali, guida autonoma), DEGRADED (con il livello 2) e FAULT_STOP;
- prova SIL del codice generato e prove sulla scheda.
