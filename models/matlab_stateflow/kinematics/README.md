# Cinematica Uniciclo e Odometria Midpoint (STM32G0)

- `rover_kinematics_params.m`: parametri geometrici e temporali condivisi (`r`, `b`, `1092 tick/giro`, `Ts = 10 ms` / `20 ms`).
- `build_kinematics_models.m`: costruisce e salva `rover_unicycle.slx` e `rover_odometry.slx`.
- `run_kinematics_codegen.m`: genera il codice C Embedded Coder in `firmware/stm32_g0/EmbeddedCoder/rover_unicycle/` e `firmware/stm32_g0/EmbeddedCoder/rover_odometry/` ed esporta `tests/unit/sil_kinematics/sil_vectors.h`.
- `run_kinematics_simulations.m`: esegue le simulazioni del rover (confronto Midpoint vs Eulero, rotazione sul posto, ruota bloccata) e salva i grafici in `figures/`.

## MISRA C:2012

Entrambi i modelli usano `ert.tlc`, `C99 (ISO)`, `DataTypeReplacement = CDataTypesFixedWidth`, `CastingMode = Standards`, `ParenthesesLevel = Maximum`, aritmetica `single` (niente `double`) e `SupportNonFinite = off`.

Controllo con `cppcheck` e addon MISRA (copre il sottoinsieme delle regole verificate dal tool), dalla cartella di ciascun modello generato:

```bash
cppcheck --addon=misra --enable=style --suppress=missingIncludeSystem --std=c99 -I. rover_unicycle.c
cppcheck --addon=misra --enable=style --suppress=missingIncludeSystem --std=c99 -I. rover_odometry.c
```

Nessuna segnalazione sulle regole *mandatory* e *required*.

### Deroghe

| Regola | Categoria | File | Quante | Motivo |
|---|---|---|---:|---|
| 8.7 | advisory | `rover_unicycle.c` | 4 | Interfaccia pubblica del modello (`rover_unicycle_M`, `rover_unicycle_step`, `rover_unicycle_initialize`, `rover_unicycle_terminate`), dichiarata `extern` nell'header generato, che il firmware G0 chiamerà quando i task saranno collegati; `cppcheck` analizza un file alla volta. |
| 8.7 | advisory | `rover_odometry.c` | 4 | Interfaccia pubblica del modello (`rover_odometry_M`, `rover_odometry_step`, `rover_odometry_initialize`, `rover_odometry_terminate`), dichiarata `extern` nell'header generato e già chiamata dal firmware G0 in `tImuOdo` (su `main` dalla PR `#56`); `cppcheck` analizza un file alla volta. |
