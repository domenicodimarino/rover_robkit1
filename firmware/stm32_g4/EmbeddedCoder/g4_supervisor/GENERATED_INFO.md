# Codice Generato Embedded Coder - g4_supervisor (T32)

- **Modello sorgente**: `models/matlab_stateflow/g4_supervisor/g4_supervisor.slx`
- **Script di build**: `models/matlab_stateflow/g4_supervisor/build_g4_supervisor.m`
- **Script di codegen**: `models/matlab_stateflow/g4_supervisor/run_g4_supervisor_codegen.m`
- **MATLAB / Simulink**: 25.2.0.3360999 (R2025b) Update 7
- **Target**: `ert.tlc`, `ARM Compatible->ARM Cortex-M`, C99, `-Os`
- **Packaging**: `Nonreusable function` (dati statici, diversita Livello 2 rispetto a H7)
- **Aritmetica**: `PurelyIntegerCode = on` (zero `float`, zero `double`)
- **Stateflow**: grafico flat a un solo livello (`INIT`, `OPERATIONAL`, `DEGRADED_L1`, `DEGRADED_L2`, `FAULT_STOP`), zero `after()`/`duration()`, contatori espliciti
- **Passo fisso**: `20 ms` (`50 Hz`, `ROVER_PERIOD_SUPERVISOR_MS`)

## File generati

- `g4_supervisor.c`
- `g4_supervisor.h`
- `g4_supervisor_private.h`
- `g4_supervisor_types.h`
- `rtmodel.h`
- `rtwtypes.h`

*Non modificare manualmente questi file: rigenerare eseguendo `run_g4_supervisor_codegen.m`.*
