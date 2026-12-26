# Risultati Sperimentali Motori a Terra (`T22-acq`)

**Data acquisizione:** `2026-12-23`  
**Autore:** Domenico Di Marino (P4)  
**Firmware G0 usato:** PR `#62` (`g0/gradini`, commit `f664cdf`) compilato con `-DG0_PROVE_MOTORI=1` (sequenza autonoma Stateflow `g0_ident_seq`)  
**Tool di scarico e analisi:** `tools/g0_ident/dump_seq.py` (SWD `HOTPLUG` tramite `STLINK-V3PWR`) · `tools/motor_id/identify.py` · `tools/g0_ident/zona_morta.py`

---

## 1. Configurazione sperimentale

- **Meccanica:** telaio stampato v2.0 con `STM32G0`, motori, encoder, batteria e `ESP32-S3` + powerbank, ruote a terra su pavimento piano. **Nota massa:** **massa in prova circa `900 g`, senza `STM32H7` e `STM32G4`**.
- **Alimentazione motori (`VBAT` su `J1`):**
  - **Serie `5xAA NiMH` (cariche):** `6,40 V` misurati a vuoto al multimetro (`20261223_1626..1639_*`), calo sotto carico `~0,2 V`.
  - **Serie `4xAA` alcaline (parzialmente scariche):** `5,62 V` a vuoto misurati esternamente al pacco e `5,55 V` sulla breadboard a fine prove (`20261223_g0_motor_4aa_*`, derivate da `D_vel2`, `D_gr2`, `D_zm2`, `D_zm3`), calo sotto carico `~0,9–1,0 V` (ipotesi: resistenza interna delle alcaline e/o caduta su contatti e cavi, non separatamente misurati).
- **Alimentazione logica (`3V3` su `J1-2`):** `ESP32-S3` alimentata da powerbank (`V_target` letta dallo ST-LINK `~3,08 V`).
- **Campionamento:** `Ts = 10 ms` esatti (`1950/1950` campioni per ciascuna corsa, `saturati = 0`). Conteggio `limitati_canale_a`: `0` su gradini/zona morta `5xAA` e `9` su velocità `5xAA`; `45` su gradini `4xAA`, `365` su velocità `4xAA`, `0` su zona morta `4xAA`.

> **Nota sulla lettura `v_batt_mv`:** l'ADC del G0 converte assumendo `VDDA = 3,30 V`; con `V_target ~ 3,08 V` le letture ADC nei CSV vanno scalate di un fattore `3,08 / 3,30 ~ 0,933` (es. `6510–6908 mV` ADC su `5xAA` corrispondono a `~6,08–6,45 V` reali; `4816–5884 mV` ADC su `4xAA` corrispondono a `~4,50–5,49 V` reali).

---

## 2. File archiviati

| File | Pacco | Contenuto |
|---|---|---|
| `20261223_1626_g0_motor_step_openloop.csv` | `5xAA NiMH` | Gradini incrementali avanti/indietro (`40% -> 60% -> 80% -> 60% -> 40%`, 1950 campioni) |
| `20261223_1632_g0_motor_zona_morta.csv` | `5xAA NiMH` | Scansione zona morta avvio/arresto avanti e indietro (1950 campioni) |
| `20261223_1639_g0_motor_velocita.csv` | `5xAA NiMH` | Gradini fino a `duty ±90%` per verifica `v_max` a terra (1950 campioni) |
| `20261223_g0_motor_4aa_velocita.csv` | `4xAA` alc. | Corsa velocità a terra (`D_vel2`, `duty ±90%`, 1950 campioni, `limitati = 365`) |
| `20261223_g0_motor_4aa_step_openloop.csv` | `4xAA` alc. | Corsa gradini a terra (`D_gr2`, 1950 campioni, `limitati = 45`) |
| `20261223_g0_motor_4aa_zona_morta_1.csv` | `4xAA` alc. | Corsa zona morta 1 (`D_zm2`, 1950 campioni) |
| `20261223_g0_motor_4aa_zona_morta_2.csv` | `4xAA` alc. | Corsa zona morta 2 (`D_zm3`, 1950 campioni) |
| `motor_id_report.md` | `5xAA NiMH` | Report identificazione `G(s) = K / (tau * s + 1)` generato da `tools/motor_id/identify.py` |
| `motor_id_report.json` | `5xAA NiMH` | Dati strutturati dell'identificazione (stessi parametri di `motor_id_report.md`) |
| `plot_motor_id.m` | `5xAA NiMH` | Script MATLAB generato da `tools/motor_id/identify.py` per i grafici EDC |

> **Nota su date e nomi file dei 4 CSV `4xAA`:** le prove `D_vel2/gr2/zm2/zm3` sono state acquisite a terra il **`2026-12-23`** (come da prefisso nel nome file), ma decodificate dai dump `.bin` il **`2026-12-24`**: per questo l'intestazione dei 4 CSV riporta `# date=2026-12-24` e i nomi file non includono l'orario `HHMM` (`log_format.md`, sez. 2.2). I file CSV sono lasciati invariati per mantenere la corrispondenza esatta con i dump decodificati.

---

## 3. Sintesi risultati

### 3.1 Serie `5xAA NiMH` (`6,40 V` a vuoto, `~6,08–6,45 V` sotto carico)

| Grandezza | Ruota Sinistra (L) | Ruota Destra (R) | Unità | Fonte |
|---|---:|---:|---|---|
| Guadagno differenziale `K` (gradini incrementali) | `9,60` | `9,08` | `rad/(s·u)` | `identify.py` (`Delta K = 5,62%`) |
| `tau_63` (media / mediana) | `63,7` / `68,9` | `71,0` / `66,2` | `ms` | `identify.py` (`18` gradini) |
| `tau_fit (L=0)` **mediana** *(consigliata)* | **`76,6`** | **`87,5`** | `ms` | Mediana sui `18` gradini |
| `tau_fit (L=0)` media (tutti / solo `R² >= 0`) | `96,9` / **`73,2`** | `101,8` / `101,8` | `ms` | Escluso gradino `#17` SX (`R² = -0,24`) |
| Tempo morto equivalente `L_fopdt` | `1` | `4` | `ms` | `identify.py` |
| Zona morta avvio / arresto (avanti) | `0,30` / `0,25` | `0,30` / `0,25` | `duty` | `zona_morta.py` su Corsa 2 |
| Zona morta avvio / arresto (indietro) | `0,20` / `0,20` | `0,25` / `0,20` | `duty` | `zona_morta.py` su Corsa 2 |
| Velocità lineare massima a terra (`duty = +0,90`) | `0,219` | `0,218` | `m/s` | Corsa 3, seconda metà plateau (`1,5 s`, `1173 / 1166 tick/s`; ultimi `300 ms`: `0,219 / 0,219 m/s`) |
| Velocità lineare massima a terra (`duty = -0,90`) | `0,230` | `0,226` | `m/s` | Corsa 3, seconda metà plateau (`1,5 s`, `1230 / 1208 tick/s`; ultimi `300 ms`: **`0,241 / 0,220 m/s`**) |

**Note sui gradini anomali (`5xAA`):**
- **Sinistra (`#17`, `-0,70 -> -0,90` nella corsa velocità):** il fit si ferma al limite superiore della ricerca (`tau_fit = 0,500 s`, `R² = -0,24`). Escludendo questo singolo gradino non riuscito, la media sinistra di `tau_fit` scende da `96,9 ms` a **`73,2 ms`** (in linea con la mediana di `76,6 ms`).
- **Destra (`#9` e `#10` nei gradini):** al ritorno `-0,80 -> -0,60` la ruota destra scende a **`107 mm/s`** (`-3,30 rad/s`) contro **`158 mm/s`** (`-4,85 rad/s`) della sinistra; quel gradino (`tau_fit = 167,6 ms`) e il successivo (`-0,60 -> -0,40`, `tau_fit = 280,9 ms`) alzano la media di destra a `101,8 ms` rispetto alla mediana di **`87,5 ms`**.

### 3.2 Confronto con serie `4xAA` alcaline (`5,62 V` pacco esterno / `5,55 V` su breadboard a fine prove)

| Grandezza (`4xAA` alcaline) | Ruota Sinistra (L) | Ruota Destra (R) | Unità | Fonte |
|---|---:|---:|---|---|
| Tensione `v_batt_mv` letta da ADC (`D_vel2`) | `4816 – 5884` (`~4,50 – 5,49 V` reali) | — | `mV` | Calo `~1,07 V` ADC (`~0,9–1,0 V` reali) |
| Velocità a terra `duty = +0,90` (`D_vel2`) | `0,151` (`810 tick/s`) | `0,153` (`821 tick/s`) | `m/s` | Seconda metà plateau (`1,5 s`), `v_batt_adc ~ 4935 mV` (`~4,61 V` reali) |
| Velocità a terra `duty = -0,90` (`D_vel2`) | `0,138` (`739 tick/s`) | `0,128` (`687 tick/s`) *(limitata)* | `m/s` | Seconda metà plateau (`1,5 s`), `v_batt_adc ~ 4818 mV`; **destra limitata sul canale A su `299/300` campioni del livello** (duty medio effettivo `~0,81` negli ultimi `300 ms`, `0,135 / 0,120 m/s` negli ultimi `300 ms`; ne risente anche `K` destro su quel gradino) |
| Guadagno differenziale `K` (`D_gr2 + D_vel2`) | `6,24` | `6,93` | `rad/(s·u)` | `identify.py` (`tau_63 = 58,0 / 83,2 ms`) |
| Zona morta avvio / arresto avanti (`D_zm2` / `D_zm3`) | `0,35/0,25` · `0,30/0,30` | `0,30/0,30` · `0,35/0,30` | `duty` | `zona_morta.py` |
| Zona morta avvio / arresto indietro (`D_zm2` / `D_zm3`) | `0,40/0,30` · `0,40/0,40` | `0,35/0,30` · `0,30/0,40` | `duty` | `zona_morta.py` |

**Stato decisione `ROVER_V_MAX_MS` (aperto):** a terra con `5xAA NiMH` (`6,40 V` a vuoto) il rover raggiunge `0,218–0,230 m/s` a `duty 0,90` (inferiore al target iniziale `0,25 m/s`), ma con il pacco `4xAA` alcaline usato in `D_vel2` si ferma a **`0,151–0,153 m/s`** in avanti a causa del calo di `~0,9 V` sotto carico. La scelta definitiva di `ROVER_V_MAX_MS` resta quindi **non confermata** finché la corsa di velocità a terra non viene ripetuta con `4xAA` alcaline nuove/cariche e protette da fusibile (e con la massa completa a bordo).

---

## 4. Riproducibilità

Dalla radice del repository:

```bash
python3 -m tools.motor_id.identify \
  tests/integration/results/edc/20261223_1626_g0_motor_step_openloop.csv \
  tests/integration/results/edc/20261223_1639_g0_motor_velocita.csv \
  --omega-source encoder \
  --md-out /tmp/motor_id_check.md
diff -u tests/integration/results/edc/motor_id_report.md /tmp/motor_id_check.md

python3 -m tools.motor_id.identify \
  tests/integration/results/edc/20261223_g0_motor_4aa_step_openloop.csv \
  tests/integration/results/edc/20261223_g0_motor_4aa_velocita.csv \
  --omega-source encoder

python3 -m unittest discover -s tools/motor_id/tests -v
```
