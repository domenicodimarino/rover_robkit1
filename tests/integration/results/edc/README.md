# Risultati Sperimentali Motori a Terra (`T22-acq`)

**Data acquisizione:** `2026-12-23`  
**Autore:** Domenico Di Marino (P4)  
**Firmware G0 usato:** PR `#62` (`g0/gradini`, commit `f664cdf`) compilato con `-DG0_PROVE_MOTORI=1` (sequenza autonoma Stateflow `g0_ident_seq`)  
**Tool di scarico e analisi:** `tools/g0_ident/dump_seq.py` (SWD `HOTPLUG` tramite `STLINK-V3PWR`) · `tools/motor_id/identify.py` · `tools/g0_ident/zona_morta.py`

---

## 1. Configurazione sperimentale

- **Meccanica:** rover completo assemblato su telaio stampato v2.0, ruote a terra su pavimento piano.
- **Alimentazione motori (`VBAT` su `J1`):** pacco `5xAA NiMH` (`6,40 V` misurati a vuoto al multimetro).
- **Alimentazione logica (`3V3` su `J1-2`):** `ESP32-S3` alimentata da powerbank (`V_target` letta dallo ST-LINK `~3,08 V`).
- **Campionamento:** `Ts = 10 ms` esatti (`1950/1950` campioni per ciascuna corsa, `saturati = 0`, `limitati_canale_a = 0` su gradini/zona morta e `9` nella corsa velocità a `duty 0,90`).

> **Nota sulla lettura `v_batt_mv`:** l'ADC del G0 converte assumendo `VDDA = 3,30 V`; con `V_target ~ 3,08 V` la tensione riportata nei CSV (`6510–6908 mV`) corrisponde a una `VBAT` reale sotto carico di circa `6,08–6,45 V`.

---

## 2. File archiviati

| File | Contenuto |
|---|---|
| `20261223_1626_g0_motor_step_openloop.csv` | Corsa 1: gradini incrementali avanti/indietro (`40% -> 60% -> 80% -> 60% -> 40%`, 1950 campioni) |
| `20261223_1632_g0_motor_zona_morta.csv` | Corsa 2: scansione zona morta avvio/arresto avanti e indietro (1950 campioni) |
| `20261223_1639_g0_motor_velocita.csv` | Corsa 3: gradini fino a `duty ±90%` per verifica `v_max` a terra (1950 campioni) |
| `motor_id_report.md` | Report identificazione `G(s) = K / (tau * s + 1)` generato da `tools/motor_id/identify.py` |
| `motor_id_report.json` | Dati strutturati dell'identificazione (stessi parametri di `motor_id_report.md`) |
| `plot_motor_id.m` | Script MATLAB generato da `tools/motor_id/identify.py` per i grafici EDC |

---

## 3. Sintesi risultati

| Grandezza | Ruota Sinistra (L) | Ruota Destra (R) | Unità | Fonte |
|---|---:|---:|---|---|
| Guadagno differenziale `K` (gradini incrementali) | `9,60` | `9,08` | `rad/(s·u)` | `identify.py` (3900 campioni, `Delta K = 5,62%`) |
| Costante di tempo `tau_63` / `tau_fit (L=0)` | `63,7` / `96,9` | `71,0` / `101,8` | `ms` | `identify.py` (`Delta tau_63 = 10,91%`) |
| Tempo morto equivalente `L_fopdt` | `1` | `4` | `ms` | `identify.py` (`tau_fopdt = 95,9 / 97,5 ms`) |
| Zona morta avvio / arresto (avanti) | `0,30` / `0,25` | `0,30` / `0,25` | `duty` | `zona_morta.py` su Corsa 2 |
| Zona morta avvio / arresto (indietro) | `0,20` / `0,20` | `0,25` / `0,20` | `duty` | `zona_morta.py` su Corsa 2 |
| Velocità lineare massima a terra (`duty = +0,90`) | `0,218` | `0,219` | `m/s` | Corsa 3 (`1168 / 1170 tick/s`) |
| Velocità lineare massima a terra (`duty = -0,90`) | `0,226` | `0,226` | `m/s` | Corsa 3 (`1210 / 1210 tick/s`) |

**Nota su `ROVER_V_MAX_MS`:** a terra con `5xAA NiMH` cariche e `duty = 0,90` la velocità massima si attesta a `0,218–0,226 m/s` (inferiore al target iniziale `0,25 m/s`). Il dato conferma l'opportunità di convergere in gruppo su `ROVER_V_MAX_MS = 0,18 m/s` (`duty ~ 0,75–0,78`) per lasciare margine al PID al calare della tensione batteria.

---

## 4. Riproducibilità

Dalla radice del repository:

```bash
python3 -m tools.motor_id.identify \
  tests/integration/results/edc/20261223_1626_g0_motor_step_openloop.csv \
  tests/integration/results/edc/20261223_1639_g0_motor_velocita.csv \
  --omega-source encoder \
  --md-out tests/integration/results/edc/motor_id_report.md \
  --json-out tests/integration/results/edc/motor_id_report.json \
  --matlab-out tests/integration/results/edc/plot_motor_id.m

python3 -m unittest discover -s tools/motor_id/tests -v
```
