# Evidenze Validazione Rampe di Accelerazione, Frenata Dolce ed Emergenza + SIL (T26 – STM32G0)

**Autore:** Giovanni Adinolfi (P2 – STM32G4, consegna T26 per STM32G0)  
**Data prova:** 11 dicembre 2026  
**Branch:** `models/braking-ramps-t26`  
**Strumenti:** MATLAB R2025b (25.2 Update 7) + Simulink + Embedded Coder (`ert.tlc`, `ARM Cortex-M`, `C99`, `single`, `CDataTypesFixedWidth`) · `cc` C99 (`-Wall -Wextra -Werror`) · `arm-none-eabi-gcc` (`-mcpu=cortex-m0plus -mthumb -Os -Wall -Wextra -Werror`) · `cppcheck --addon=misra`

---

## 1. Modello Simulink e Codice C Auto-Generato

- **Modello:** `models/matlab_stateflow/braking_ramps/rover_braking_ramps.slx` (`Ts = 0.010 s`, frequenza `100 Hz`, allineata al task di controllo motore su STM32G071).
- **Ingressi (`ExtU_rover_braking_ramps_T`):**
  - `v_target_ms` (`float`): velocità lineare richiesta [m/s], saturata in $[-0.25, +0.25]$ m/s (`ROVER_V_MAX_MS`).
  - `omega_target_rads` (`float`): velocità angolare richiesta [rad/s], saturata in $[-2.0, +2.0]$ rad/s (`ROVER_OMEGA_MAX_RADS`).
  - `brake_mode` (`uint8_t`): `0` = normale (`ROVER_BRAKE_NONE`), `1` = frenata dolce (`ROVER_BRAKE_SMOOTH`, ostacolo frontale/ToF $< 1.00$ m), `2` = frenata di emergenza (`ROVER_BRAKE_EMERGENCY`, ostacolo laterale $< 0.75$ m o E-Stop). Valori $\ge 2$ sono trattati in modo fail-safe come emergenza.
  - `reset_ramp` (`bool`): se `true`, azzera immediatamente gli stati `delay_v_DSTATE` e `delay_w_DSTATE` a `0.0F` nel passo corrente (es. ripartenza da STOP o E-Stop hard).
- **Uscite (`ExtY_rover_braking_ramps_T`):**
  - `v_ramp_ms` (`float`): velocità lineare limitata in slew-rate [m/s] da inviare a `rover_unicycle`.
  - `omega_ramp_rads` (`float`): velocità angolare limitata in slew-rate [rad/s].
  - `is_stopped` (`bool`): `true` quando $|v_{\text{ramp}}| \le 0.001$ m/s e $|\omega_{\text{ramp}}| \le 0.01$ rad/s (utilizzabile per la verifica di veicolo fermo prima del recovery).
- **Parametri (da `rover_braking_params.m`, allineati a `rover_params.h`):**

| Parametro | Valore | Passo discreto per ciclo ($T_s = 10\text{ ms}$) | Riferimento |
|---|---:|---:|---|
| $v_{\max}$ | `0.25 m/s` | — | `ROVER_V_MAX_MS` |
| $\omega_{\max}$ | `2.00 rad/s` | — | `ROVER_OMEGA_MAX_RADS` |
| $a_{\text{acc}}$ (normale) | `0.50 m/s^2` | $\Delta v_{\text{acc}} = 0.0050\text{ m/s}$ | `ROVER_ACCEL_RAMP_MS2` |
| $a_{\text{smooth}}$ (frenata dolce) | `0.35 m/s^2` | $\Delta v_{\text{smooth}} = 0.0035\text{ m/s}$ | `ROVER_BRAKE_SMOOTH_MS2` |
| $a_{\text{emerg}}$ (frenata emergenza) | `1.00 m/s^2` | $\Delta v_{\text{emerg}} = 0.0100\text{ m/s}$ | `ROVER_BRAKE_EMERG_MS2` |
| $\alpha_{\text{norm}} / \alpha_{\text{smooth}} / \alpha_{\text{emerg}}$ | `4.0 / 3.0 / 8.0 rad/s^2` | `0.04 / 0.03 / 0.08 rad/s` | Spec. T26 |

- **Codice C generato:** `firmware/stm32_g0/EmbeddedCoder/rover_braking_ramps/` (`rover_braking_ramps.c`, `.h`, `_private.h`, `_types.h`, `rtmodel.h`, `rtwtypes.h`, `GENERATED_INFO.md`).
- **Proprietà del codice generato:** solo aritmetica `float` (32 bit), zero `double`, zero divisioni a runtime, zero allocazione dinamica, tipi fissi C99 (`<stdint.h>`, `<stdbool.h>`), complessità **O(1)** (WCET strettamente deterministico).

---

## 2. Validazione Simulazioni Simulink (4 Scenari)

Comando: `run_braking_simulations()` in MATLAB R2025b (`models/matlab_stateflow/braking_ramps/`).

| Scenario | Profilo | Tempo misurato [s] | Distanza rampa $s_{\text{ramp}}$ [m] | Analitico $v_0^2/(2a)$ [m] | Errore vs analitico | Distanza residua da ostacolo (con latenza E2E T13) | Esito |
|---|---|---:|---:|---:|---:|---:|---|
| 1. Accelerazione normale | $0 \to 0.25\text{ m/s}$ a $0.50\text{ m/s}^2$ | `0.490` | — | — | $|a|_{\max} = 0.500\text{ m/s}^2$ | — | PASS |
| 2. Frenata dolce da 1.00 m | $0.25 \to 0\text{ m/s}$ a $0.35\text{ m/s}^2$ | `0.720` | `0.0893` | `0.0893` | `0.00%` | **`0.867 m` (`86.7 cm`)** (con $L_{E2E} = 174\text{ ms}$) | PASS |
| 3. Frenata emergenza da 0.75 m | $0.25 \to 0\text{ m/s}$ a $1.00\text{ m/s}^2$ | `0.250` | `0.0312` | `0.0312` | `0.00%` | **`0.675 m` (`67.5 cm`)** (con $L_{E2E} = 174\text{ ms}$) | PASS |
| 4. Saturazione, inversione e `reset_ramp` | $v_{\text{tgt}} = +0.80 \to -0.10 \to +0.15\text{ m/s}$, $\omega_{\text{tgt}} = +5.0 \to -1.5 \to 0\text{ rad/s}$, reset a $t = 1.50\text{ s}$ | — | — | — | `max_v = 0.250`, `max_w = 2.000`, `reset_ok = 1` | — | PASS |

### Verifica margine di arresto di sicurezza (con catena RTSA T13)

Nel caso peggiore di velocità iniziale $v_0 = 0.25\text{ m/s}$ e latenza end-to-end dal sensore al motore $L_{E2E}$ ricavata dall'analisi globale `T13` (`tests/integration/results/t13_global_schedulability_preliminary.md`):

- **Ostacolo frontale a $d_0 = 1.00\text{ m}$ (catena NORMAL via H7, $L_{E2E} = 173.96\text{ ms}$):**
  - Spazio percorso durante la latenza: $s_{\text{lat}} = v_0 \cdot L_{E2E} = 0.25 \times 0.17396 = 0.0435\text{ m}$ (`4.35 cm`).
  - Spazio di frenata dolce ($0.35\text{ m/s}^2$): $s_{\text{ramp}} = 0.0893\text{ m}$ (`8.93 cm`).
  - **Spazio totale di arresto:** $s_{\text{tot}} = 0.1328\text{ m}$ (`13.3 cm`) $\ll 1.00\text{ m}$ (margine residuo **`86.7 cm`**).
- **Ostacolo laterale a $d_0 = 0.75\text{ m}$ (catena NORMAL laterale peggiore, $L_{E2E} = 240.36\text{ ms}$):**
  - Spazio percorso durante la latenza: $s_{\text{lat}} = 0.25 \times 0.24036 = 0.0601\text{ m}$ (`6.01 cm`).
  - Spazio di frenata emergenza ($1.00\text{ m/s}^2$): $s_{\text{ramp}} = 0.0312\text{ m}$ (`3.12 cm`).
  - **Spazio totale di arresto:** $s_{\text{tot}} = 0.0913\text{ m}$ (`9.1 cm`) $\ll 0.75\text{ m}$ (margine residuo **`65.9 cm`**; con `174 ms` il margine è `67.5 cm`).

Grafici salvati in `models/matlab_stateflow/braking_ramps/figures/`:
- `diagram_rover_braking_ramps.png`
- `fig1_accel_smooth_emerg.png`
- `fig2_stopping_distance_1m.png`
- `fig3_omega_inversion_reset.png`

---

## 3. Verifica Software-in-the-Loop (SIL), MISRA-C e Cross-Compilazione STM32G0

### 3.1 Test SIL (300 campioni, 3.0 s a 100 Hz)

Comando: `make -C tests/unit/sil_braking_ramps clean test misra`

```text
[SIL] rover_braking_ramps : 300/300 PASS | max_abs_err = 0.000e+00 (tol = 1.0e-05)
[SIL] ESITO GLOBALE: PASS (codice C generato equivalente a Simulink)
```

Il profilo SIL di 300 campioni copre consecutivamente: accelerazione con saturazione in ingresso (`0.60 m/s`, `3.0 rad/s`), frenata dolce fino a `is_stopped = true`, ripartenza con sterzata negativa, frenata di emergenza fino a `is_stopped = true`, retromarcia, impulso sincrono `reset_ramp` e ripresa post-reset.

### 3.2 Analisi Statica MISRA-C:2012 (`cppcheck --addon=misra`)

- `tests/unit/sil_braking_ramps/test_braking_sil.c` + `sil_vectors.h` (`--enable=all --check-level=exhaustive --error-exitcode=1`): **0 violazioni**.
- Header generati (`rover_braking_ramps.h`, `rover_braking_ramps_types.h`, `rtwtypes.h`): **0 violazioni** grazie a `DataTypeReplacement=CDataTypesFixedWidth` e `SupportComplex=off`.

### 3.3 Cross-Compilazione ARM Cortex-M0+ (STM32G071) e Footprint

Comando: `arm-none-eabi-gcc -mcpu=cortex-m0plus -mthumb -std=c99 -Wall -Wextra -Werror -Os -c rover_braking_ramps.c`

- **Compilazione:** **0 warning, 0 errori**.
- **Footprint oggetto (`arm-none-eabi-size`):**
  - `.text` (Flash): **`340 B`**
  - `.data` (RAM inizializzata): **`0 B`**
  - `.bss` (RAM stati + I/O): **`36 B`**

### 3.4 Regressione Suite Esistenti

- `make -C tests/unit clean test`: **24/24 PASS**.
- `make -C tests/unit/g4 clean test`: **107/107 PASS**.
