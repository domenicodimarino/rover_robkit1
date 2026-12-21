# Evidenze Validazione Cinematica Uniciclo, Odometria Midpoint e SIL (STM32G0)

**Data prova:** 16 dicembre 2026  
**Branch:** `common/encoder-1092-ticks` (aggiornamento di `models/unicycle-odometry` post-conferma kit G0)  
**Strumenti:** MATLAB R2025b + Simulink + Embedded Coder (`ert.tlc`, `ARM Cortex-M`, `C99`, `single`) · `gcc` C99 (`-Wall -Wextra -Werror`) · `cppcheck --addon=misra` · `doxygen`

---

## 1. Modelli Simulink e Codice Generato

- **`models/matlab_stateflow/kinematics/rover_unicycle.slx`** (`Ts = 0.01 s`, `10 ms` per task PID G0):
  - Cinematica inversa con saturazione separata sugli ingressi (`|v| <= 0.25 m/s`, `|omega| <= 2.0 rad/s`): `(v_cmd, omega_cmd) -> (omega_R_ref, omega_L_ref, v_R_ref, v_L_ref)`. Nota: al massimo simultaneo di entrambi gli ingressi la ruota esterna raggiunge `0.385 m/s` (`~11.85 rad/s`); l'eventuale saturazione/scaling sulle velocità di ruota verrà valutata dopo la misura reale di $\omega_{\max}$ in `T22-acq`.
  - Cinematica diretta: `(omega_R_meas, omega_L_meas) -> (v_meas, omega_meas)`.
  - Codice C generato in `firmware/stm32_g0/EmbeddedCoder/rover_unicycle/` (solo `float`, zero `double`, zero divisioni a runtime).
- **`models/matlab_stateflow/kinematics/rover_odometry.slx`** (`Ts = 0.02 s`, `20 ms` per task odometria G0):
  - Integrazione Midpoint da tick encoder `int32` (`1092 tick/giro` confermati empiricamente su kit G0 in `g0_encoder_impulsi_giro.md`: `3 impulsi/giro motore x 4 fronti x riduttore ~1:91` dedotto, mentre `UM3457` riporta `1:45` teorico; $K_{\text{enc}} = 0.00018700\text{ m/tick}$ allineato tra modello e `ROVER_ENCODER_M_PER_TICK` in `rover_params.h`, con parametri `r_R`, `r_L` separati per calibrazione UMBmark).
  - Normalizzazione angolo `normalize_angle` in $[-\pi, \pi)$ a complessita costante **O(1)** (zero loop, WCET deterministico) + `reset_pose` (comportamento intenzionale: quando `reset_pose == true`, la posa in uscita viene forzata a `(0, 0, 0)` scartando gli eventuali tick encoder di quel singolo ciclo di reset).
  - Codice C generato in `firmware/stm32_g0/EmbeddedCoder/rover_odometry/` (`cosf`/`sinf`, solo `float`).

---

## 2. Validazione Simulazione 2WD (4 Casi Limite + Reset, Encoder Quantizzati 1092 tick/giro)

| Scenario | $v$ [m/s] | $\omega$ [rad/s] | $\omega_R$ [rad/s] | $\omega_L$ [rad/s] | Err. pos. max [mm] | Err. $\theta$ max [deg] | Esito |
|---|---:|---:|---:|---:|---:|---:|---|
| 1. Rettilineo ($R_{ICR} \to \infty$) | 0.25 | 0.00 | 7.69 | 7.69 | 0.09 | 0.000 | PASS |
| 2. Rotazione sul posto ($R_{ICR} = 0$, wrap $\pm\pi$) | 0.00 | 2.00 | 4.15 | -4.15 | 0.00 | 0.079 | PASS |
| 3. Arco di cerchio ($R_{ICR} = 0.50\text{ m}$) | 0.20 | 0.40 | 6.98 | 5.32 | 0.13 | 0.077 | PASS |
| 4. Ruota SX bloccata ($R_{ICR} = b/2 = 67.5\text{ mm}$) | 0.135 | 2.00 | 8.31 | 0.00 | 0.05 | 0.040 | PASS |
| 5. Impulso `reset_pose` a $t = 2.0\text{ s}$ | 0.20 | 0.40 | 6.98 | 5.32 | 0.21 | 0.106 | PASS |

*(L'errore residuo sub-millimetrico corrisponde alla sola quantizzazione fisica dell'encoder di quadratura: `1 tick = 0.187 mm`.)*

---

## 3. Confronto Eulero Semplice vs Midpoint (Arco 90 deg, $R = 0.50\text{ m}$, $v = 0.25\text{ m/s}$)

| Passo $\Delta t$ | Errore finale Eulero Semplice [mm] | Errore finale Midpoint [mm] | Fattore di miglioramento |
|---:|---:|---:|---:|
| `20 ms` (G0 reale) | 3.534 | **0.0029** | **1200x** |
| `50 ms` | 8.857 | **0.0185** | **480x** |
| `200 ms` | 35.873 | **0.2990** | **120x** |

Grafici salvati in `models/matlab_stateflow/kinematics/figures/`:
- `diagram_rover_unicycle.png`, `diagram_rover_odometry.png`, `diagram_normalize_angle.png`
- `fig1_casi_limite_2wd.png`, `fig2_euler_vs_midpoint.png`, `fig3_quantizzazione_e_reset.png`

---

## 4. Verifica Software-in-the-Loop (SIL) del Codice C Generato

Comando: `make -C tests/unit/sil_kinematics clean test misra`

```text
[SIL] rover_unicycle : 10/10 PASS | max_abs_err = 0.000e+00 (tol = 1.0e-05)
[SIL] rover_odometry : 250/250 PASS | max_abs_err = 1.490e-08 (tol = 1.0e-05)
[SIL] ESITO GLOBALE: PASS (codice C generato equivalente a Simulink)
```

- **Compilazione C99 (`-Wall -Wextra -Werror`)** su codice generato + harness SIL: **0 warning, 0 errori**.
- **MISRA-C:2012 (`cppcheck --addon=misra --enable=all --check-level=exhaustive`)** su `test_kinematics_sil.c`: **0 violazioni**.
- **Doxygen (`WARN_AS_ERROR = YES`)** su `test_kinematics_sil.c`: **0 warning**.
