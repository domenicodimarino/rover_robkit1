# Codice generato del G0 (Embedded Coder)

Ogni cartella contiene il codice C generato da un modello in `models/matlab_stateflow/g0/` e il file `GENERATED_INFO.md` con strumento, versione e configurazione. Il codice non si modifica a mano: si cambia il modello e si rigenera con `run_g0_codegen.m` (tutti i modelli) o `run_g0_codegen('<modello>')` (uno solo).

| Cartella | Modello | Uso |
|---|---|---|
| `g0_motor_driver/` | `g0_motor_driver.slx` | tMotor (10 ms) |
| `g0_comandi/` | `g0_comandi.slx` | tMotor (10 ms), prima di `g0_motor_driver` |
| `g0_motor_ctrl/` | `g0_motor_ctrl.slx` | tMotor (10 ms), dopo `rover_braking_ramps` e `rover_unicycle` e prima di `g0_motor_driver` |
| `g0_fdir/` | `g0_fdir.slx` | tMotor (10 ms), dopo `g0_comandi` e prima di `rover_braking_ramps` |
| `g0_imu/` | `g0_imu.slx` | tImuOdo (20 ms) |
| `g0_ident_seq/` | `g0_ident_seq.slx` | tMotor (10 ms), solo durante le prove sui motori |
| `g0_deadline_check/` | `g0_deadline_check.slx` | rientrante, un'istanza per task periodico, a ogni job |
| `g0_filtro_test/` | `g0_filtro_test.slx` | solo prova SIL della catena di generazione, non chiamato dal firmware |

`rover_braking_ramps/`, `rover_odometry/` e `rover_unicycle/` vengono da modelli comuni e questo file non li riguarda.

## MISRA C:2012

Impostazioni comuni in `g0_codegen_config.m`: `CastingMode = Standards`, `ParenthesesLevel = Maximum`, tipi a larghezza fissa, `single` al posto di `double`, niente non finiti.

Controllo, nella cartella di ogni modello:

```
cppcheck --addon=misra --enable=style --suppress=missingIncludeSystem --std=c99 -I. <modello>.c
```

Nessuna segnalazione sulle regole mandatory e required.

### Deroghe

| Regola | Categoria | File | Motivo |
|---|---|---|---|
| 8.7 | advisory | `g0_motor_driver.c`, `g0_imu.c`, `g0_comandi.c`, `g0_deadline_check.c`, `g0_filtro_test.c`, `g0_ident_seq.c`, `g0_motor_ctrl.c`, `g0_fdir.c` | `<modello>_initialize()`, `<modello>_step()`, gli ingressi `<modello>_U` e il puntatore `<modello>_M` sono l'interfaccia del modello, dichiarata `extern` nel `.h` generato: funzioni e ingressi li usano `app_freertos.c` e le prove SIL (`g0_filtro_test` solo la prova SIL). In `g0_deadline_check.c`, rientrante, la segnalazione riguarda solo le due funzioni. Il puntatore `<modello>_M` fa parte dell'interfaccia standard di Embedded Coder e non si toglie dalla configurazione. cppcheck analizza un file alla volta e non vede gli usi negli altri file. |

### Deroghe in `app_freertos.c` per le prove sui motori

Codice scritto a mano, compilato solo con `G0_PROVE_MOTORI` a 1 (`tools/g0_ident/README.md`). Con il flag a 0, quello di norma, le quattro 11.4 e la 8.9 di `g0_seq_avvia` non ci sono.

| Regola | Categoria | Dove | Motivo |
|---|---|---|---|
| 11.4 | advisory | `g0_seq_step()` (SW2), `g0_seq_led()` (LED1, LED2, LED3) | `GPIOx` del CMSIS è l'indirizzo del registro convertito in puntatore: non c'è un altro modo di accedere alle periferiche con la libreria ST. |
| 8.9 | advisory | `g0_seq_avvia` | la scrive il debugger, che la cerca per nome nel file `.elf`: resta a livello di file. |
| 8.9 | advisory | `g0_vbatt` (solo con il flag a 0) | con le prove attive la leggono due funzioni; spostarla cambierebbe il codice tra le due compilazioni. |

Con il flag a 0 cppcheck segnala anche la 2.5 sulle nove macro `G0_SEQ_*` e `G0_PH_PERIODO`: sono dentro `#if` esclusi, quindi non sono definite (falso positivo).
