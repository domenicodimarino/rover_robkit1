# Modello H7 - supervisore

Modello Simulink/Stateflow della scheda STM32H7 (MATLAB R2025b, passo fisso 0,02 s).
Per aprirlo, aggiungere questa cartella al path (servono le enum `H7Mode.m` e `DriveMode.m`).

## Contenuto

| File | Descrizione |
|---|---|
| `H7_Rover_Controller.slx` | Modello: classificatore guasti, supervisore, guida manuale/autonoma |
| `H7Mode.m` | Enum modalità: `INIT`, `OPERATIONAL`, `DEGRADED`, `FAULT_STOP` |
| `DriveMode.m` | Enum guida: `MANUAL`, `AUTONOMOUS` |
| `H7_Rover_Controller_Harness_Test_HarnessInputs.mat` | Ingressi dell'harness `H7_Rover_Controller_Harness_Test` |

## Struttura

- **ClassificatoreGuasti**: chart `G4`, `ESP32`, `Autotest`, `Batteria`, `Temperatura` e funzione `Regole`.
  Produce `grave_fault`, `minor_fault`, `init_done`, `g4_lost`, `n_sensor_faults`.
- **H7Supervisor**: `INIT` -> `OPERATIONAL` / `DEGRADED` / `FAULT_STOP` (terminale).
  - INIT termina con avvio concluso o dopo 2 s.
  - DEGRADED -> OPERATIONAL dopo 1 s senza cause.
- **LivelloVelocita**: `h7_mode` -> `speed_level` (0 = 0,25 m/s, 1 = 0,12 m/s, 2 = 0,10 m/s, 3 = fermo in INIT e FAULT_STOP).
- **Guida**: `MANUAL` <-> `AUTONOMOUS` (fronte di salita del doppio click, perdita joypad).
  - All'avvio resta in `MANUAL` finché il joypad non si è collegato almeno una volta.
  - In FAULT_STOP `drive_mode` resta bloccata all'ultimo valore.

### Cause di DEGRADED (guasto non grave)
- sensore guasto (ToF, magnetometro, IMU, encoder);
- sonar guasto segnalato dalla G4 (valutato dopo il suo primo messaggio);
- batteria <= 25% per 2 s;
- temperatura >= 45 °C per 3 s;
- G4 silenziosa;
- autotest non concluso entro 2 s (se finisce più tardi, la causa sparisce).

### Cause di FAULT_STOP (guasto grave)
- batteria <= 10% per 2 s;
- temperatura >= 55 °C per 5 s;
- ESP32 silenziosa;
- guasto motore o driver;
- rover cieco (ToF guasto e sonar G4 non disponibile, valutato dopo il primo messaggio della G4);
- 3 o più guasti non gravi insieme (sensori, sonar, batteria bassa, temperatura alta, G4 persa, autotest).

## Ingressi (in ordine)

`tof_fault`, `mag_fault`, `imu_fault`, `enc_fault`, `motor_fault`, `driver_fault`,
`g4_msg_valid`, `g4_sonar_ok`, `esp_msg_valid`, `batt_pct` (uint8), `temp_c` (single),
`selftest_done`, `double_click`, `joypad_ok`.

Valori nominali per un avvio senza guasti:
- `g4_msg_valid`, `g4_sonar_ok`, `esp_msg_valid`, `selftest_done`, `joypad_ok` = 1;
- `batt_pct` = 100, `temp_c` = 25;
- tutti gli altri ingressi = 0.

## Stato

Il supervisore è completo e testato. Restano da modellare gli stati:
- OPERATIONAL (ostacoli, comandi manuali, guida autonoma);
- DEGRADED;
- FAULT_STOP.
