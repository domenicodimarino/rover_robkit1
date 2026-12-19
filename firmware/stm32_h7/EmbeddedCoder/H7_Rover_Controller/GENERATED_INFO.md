# Codice generato - H7_Rover_Controller

Generato con Embedded Coder: **non modificare a mano**, rigenerare con `models/matlab_stateflow/h7/run_h7_codegen.m`.

- Modello: `models/matlab_stateflow/h7/H7_Rover_Controller.slx`
- Configurazione: `models/matlab_stateflow/h7/h7_codegen_config.m`
- MATLAB / Simulink: 25.2.0.2998904 (R2025b)
- Target: `ert.tlc`, `ARM Compatible->ARM Cortex-M`, C99
- Interfaccia: `Reusable function` (rientrante), ingressi e uscite come strutture
- Numeri: `single`, nessun `double`, niente inf/NaN
- Passo fisso: 20 ms (task supervisore)
- Diversita' rispetto alla G4 (specifiche sez. 4.5): la G4 usa `Nonreusable function` e solo interi

## Uso

```c
static RT_MODEL_H7_Rover_Controller_T mdl_m;
static DW_H7_Rover_Controller_T mdl_dw;
static ExtU_H7_Rover_Controller_T mdl_u;
static ExtY_H7_Rover_Controller_T mdl_y;

mdl_m.dwork = &mdl_dw;
H7_Rover_Controller_initialize(&mdl_m, &mdl_u, &mdl_y);  /* una volta */
H7_Rover_Controller_step(&mdl_m, &mdl_u, &mdl_y);        /* ogni 20 ms */
```

Firma generata: `H7_Rover_Controller_step(RT_MODEL_H7_Rover_Controller_T *const H7_Rover_Controller_M, ExtU_H7_Rover_Controller_T *H7_Rover_Controller_U, ExtY_H7_Rover_Controller_T *H7_Rover_Controller_Y)`.

`h7_mode` (enum `H7Mode`) ha gli stessi numeri di `fsm_state` della G4 (INIT 0, OPERATIONAL 1, DEGRADED 2, FAULT_STOP 3); `op_mode` per il CAN si ricava da `h7_mode` e `speed_level` (specifiche sez. 4.10).

## File

- `H7_Rover_Controller.c`
- `H7_Rover_Controller.h`
- `H7_Rover_Controller_private.h`
- `H7_Rover_Controller_types.h`
- `rtmodel.h`
- `rtwtypes.h`
