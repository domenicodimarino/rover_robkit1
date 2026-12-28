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

### Segnalazioni ammesse in `app_freertos.c`

Il controllo si lancia con `make -C tests/unit/g0_app misra`: analizza il file con i flag normali, con prove, guasti simulati e misure dei tempi, con le prove e le misure estese, con le prove del controllo da SW2 e con il PID generato. Fallisce se trova una segnalazione che non è in queste tabelle. Negli header di `App/Inc` e `common/inc` ammette solo 2.3, 2.4 e 2.5 (advisory): macro e tipi usati solo da altri file. Gli header generati non sono controllati.

Codice scritto a mano, solo regole advisory:

| Regola | Dove | Motivo |
|---|---|---|
| 11.4 | porte `*_GPIO_Port`, `TIM1`, `TIM17`, `RCC`, `SysTick`, `SCB`, `EXTI` | il CMSIS definisce le periferiche come indirizzi convertiti in puntatore: con la libreria ST non c'è un altro modo di accedere ai registri. |
| 8.9 | `g0_duty_r`, `g0_duty_l`, `g0_duty_seq`, `g0_ctrl_us`, `g0_seq_avvia`, `g0_seq_ripeti`, `g0_misura_max`, `g0_misura_tot` | le legge o le scrive il debugger, che le cerca per nome nel file `.elf`: restano a livello di file. |
| 8.7 | `g0_assert_failed`, `g0_tempi_al_tick`, funzioni chiamate dall'HAL e da FreeRTOS | sono usate da altri file, cppcheck ne analizza uno alla volta. |

Macro delle librerie ST e FreeRTOS e codice generato da CubeMX, esclusi dalla regola del progetto:

| Regola | Dove |
|---|---|
| 11.4 | `__HAL_RCC_CLEAR_RESET_FLAGS`, `__HAL_RCC_DBGMCU_CLK_ENABLE`, `__HAL_DBGMCU_FREEZE_*` |
| 13.4 | `__HAL_TIM_SET_COMPARE` |
| 7.2 | `portYIELD_FROM_ISR` |
| 14.4 | `portYIELD_FROM_ISR`, `__HAL_RCC_DBGMCU_CLK_ENABLE` |
| 8.4, 8.7 | handle e attributi dei task, `MX_FREERTOS_Init` |

Falsi positivi di cppcheck:

| Regola | Dove | Perché |
|---|---|---|
| 17.3 | `taskDISABLE_INTERRUPTS()` | è un'istruzione assembly, non una funzione senza dichiarazione. |
| 7.3 | `gpio.Pull` | il nome del campo è scambiato per una costante con suffisso `l`. |
| 2.5 | `G0_SEQ_*`, `G0_EN_*`, `G0_SALTO_PARTENZE`, `G0_PID_DA_SW2`, `G0_SIM_*`, `G0_TEMPI_*`, `G0_PH_PERIODO`, `G0_MISURA_PASSI` | macro usate solo dentro `#if` esclusi. |
