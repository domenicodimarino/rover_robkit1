# Evidenze Validazione Percezione ToF 8x8 a 3 Zone + Cliff e SIL (T24 – STM32H7)

**Autore:** Giovanni Adinolfi (P2 – STM32G4, consegna T24 per STM32H7)  
**Data prova:** 14 dicembre 2026  
**Branch:** `models/tof-3zones-t24`  
**Strumenti:** MATLAB R2025b (25.2 Update 7) + Simulink + Embedded Coder (`ert.tlc`, `ARM Cortex-M`, `C99`, `Reusable function`, `CDataTypesFixedWidth`) · `cc` C99 (`-Wall -Wextra -Werror`) · `arm-none-eabi-gcc` (`-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -O2 -Wall -Wextra -Werror`) · `cppcheck --addon=misra`

---

## 1. Modello Simulink e Codice C Auto-Generato per STM32H7

- **Modello:** `models/matlab_stateflow/tof_zones/rover_tof_zones.slx` (`Ts = 0.067 s`, ~`15 Hz`, allineato alla frequenza della matrice `8x8` del sensore `VL53L8CX`).
- **Partizione spaziale della matrice `8x8` (row-major `idx = row * 8 + col`, conforme a `docs/specs/log_format.md` Sez. 3.2):**
  - **Zona Left:** righe `0..5`, colonne `0..1` (`12` celle).
  - **Zona Front:** righe `0..5`, colonne `2..5` (`24` celle).
  - **Zona Right:** righe `0..5`, colonne `6..7` (`12` celle).
  - **Fascia Pavimento / Cliff:** righe `6..7`, colonne `2..5` (`8` celle frontali basse).
- **Robustezza spaziale anti-speckle (senza ritardo di frame):**
  - Per ogni zona ostacolo (`Left`, `Front`, `Right`) la distanza stimata e il **2o minimo valido** (`order-statistic k=2`, con fallback al 1o minimo se e valida 1 sola cella, `4000 mm` se 0 valide): respinge qualsiasi singolo pixel spurio mantenendo reazione immediata al primo frame (`67 ms`, senza aggiungere latenza alla catena E2E di `117.16 ms` da `T13`).
  - Per il **cliff (vuoto/scalino > 250 mm)**: richiede almeno `4` celle su `8` della fascia pavimento con distanza `> 250 mm` (`ROVER_TOF_CLIFF_MM`) oppure prive di ritorno valido (`!valid_bit` o `65535`).
  - Per il **guasto sensore (`TOF_FLAG_SENSOR_FAULT`)**: attivo se il numero totale di celle valide su tutta la matrice `8x8` scende sotto `4` (es. lente ostruita o blocco I2C), con attivazione fail-safe di `EMERGENCY_STOP`.
- **Ingressi (`log_format.md` Sez. 3.2):**
  - `z_mm[64]` (`uint16_t[64]`): distanze in `mm` (`65535` = non valida).
  - `valid_mask_lo`, `valid_mask_hi` (`uint32_t`): bitmask validita celle `z00..z31` e `z32..z63`.
- **Uscite (pronte per `H7_TOF_DIST 0x030` e `H7_ATTITUDE_TOF 0x031` in `rover.dbc`):**
  - `tof_front_mm`, `tof_left_mm`, `tof_right_mm`, `tof_cliff_max_mm` (`uint16_t`, `[0..4000] mm`).
  - `tof_flags` (`uint8_t`): bit 0 `STOP_FRONT (<=150 mm)`, bit 1 `OBS_LEFT (<=150 mm)`, bit 2 `OBS_RIGHT (<=150 mm)`, bit 3 `CLIFF (>250 mm)`, bit 4 `SENSOR_FAULT`.
  - `tof_action` (`uint8_t`): `0 = CLEAR`, `1 = TURN_LEFT`, `2 = TURN_RIGHT`, `3 = EMERGENCY_STOP`.
  - `tof_brake_mode` (`uint8_t`): allineato a `rover_brake_mode_t` (`0 = ROVER_BRAKE_NONE`, `2 = ROVER_BRAKE_EMERGENCY`).
- **Codice C generato:** `firmware/stm32_h7/EmbeddedCoder/rover_tof_zones/` (`rover_tof_zones.c`, `.h`, `_private.h`, `_types.h`, `rt_defines.h`, `rtmodel.h`, `rtwtypes.h`, `GENERATED_INFO.md`).
- **Proprieta del codice:** funzione **100% rientrante** (`CodeInterfacePackaging=Reusable function`, conforme a Specifiche Sez. 4.5 per STM32H7), aritmetica intera pura (`uint8_t`/`uint16_t`/`uint32_t`), zero `float`/`double`, zero divisioni, complessita deterministica **O(64) = O(1)**.

---

## 2. Validazione Simulazioni Simulink su 5 Sequenze CSV (`log_format.md` Sez. 3.2)

Comando: `run_tof_simulations()` in MATLAB R2025b (`models/matlab_stateflow/tof_zones/`).
Le 5 sequenze sintetiche in `models/matlab_stateflow/tof_zones/sample_logs/` rispettano il formato esatto dei log che verranno registrati su STM32H7 (`T21`). Per rivalidare sui log reali H7 e sufficiente invocare `run_tof_simulations('/percorso/log_reali_T21')`.

| Sequenza CSV | Frame | Scenario testato | Risultato misurato | Esito |
|---|---:|---|---|---|
| `tof_seq1_clear_corridor.csv` | 30 | Corridoio libero + 1 pixel spurio Front (`90 mm`) + 1 pixel spurio pavimento (`320 mm`) | `front_min = 1400 mm`, `max_flags = 0x00` (0 falsi allarmi) | PASS |
| `tof_seq2_front_obstacle_15cm.csv` | 40 | Avvicinamento frontale `900 -> 110 mm`, Left libera (`1600 mm`), Right occupata (`320 mm`) | Trigger a frame `33` (`d_front = 132 mm <= 150 mm`), `action = TURN_LEFT (1)`, `brake = EMERGENCY (2)` | PASS |
| `tof_seq3_lateral_and_blocked.csv` | 45 | Solo Left (`<=150 mm`) -> Front+Left bloccati (Right libera) -> tutti e 3 bloccati | Frame 1..15: `CLEAR` + `OBS_LEFT`; 16..30: `TURN_RIGHT (2)`; 31..45: `EMERGENCY_STOP (3)` | PASS |
| `tof_seq4_cliff_step_25cm.csv` | 35 | Pavimento piano (`170 mm`) -> scalino (`480 mm`) -> vuoto profondo (`65535`, `valid=0`) | Pre: `flags = 0x00`; scalino e vuoto: `flags = 0x08 (CLIFF)`, `action = EMERGENCY_STOP (3)`, `brake = EMERGENCY (2)` | PASS |
| `tof_seq5_sensor_fault_recovery.csv` | 30 | Frame validi -> lente ostruita / perdita dati (`valid_mask = 0`) -> ripresa | Pre: `0x00`; fault: `0x10 (SENSOR_FAULT)` + `EMERGENCY_STOP (3)`; recovery: `0x00` + `CLEAR (0)` | PASS |

Grafici salvati in `models/matlab_stateflow/tof_zones/figures/`:
- `diagram_rover_tof_zones.png`
- `fig1_tof_8x8_heatmaps.png`
- `fig2_tof_front_15cm.png`
- `fig3_tof_cliff_and_fault.png`

---

## 3. Verifica Software-in-the-Loop (SIL), MISRA-C e Cross-Compilazione STM32H7

### 3.1 Test SIL (180 frame, 1260 controlli esatti su 7 uscite)

Comando: `make -C tests/unit/sil_tof_zones clean test misra`

```text
[SIL] rover_tof_zones : 180/180 PASS (bit-exact su 7 uscite)
[SIL] ESITO GLOBALE: PASS (codice C rientrante equivalente a Simulink)
```

### 3.2 Analisi Statica MISRA-C:2012 (`cppcheck --addon=misra`)

- `tests/unit/sil_tof_zones/test_tof_sil.c`, `sil_vectors.h` e `rover_tof_zones.h` (`--enable=all --check-level=exhaustive --error-exitcode=1`): **0 violazioni** (esclusa la sola regola `2.5` su macro di libreria non usate in `rt_defines.h` auto-generato da Simulink).

### 3.3 Cross-Compilazione ARM Cortex-M7 (STM32H725, `-O2`) e Footprint

Comando: `arm-none-eabi-gcc -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -std=c99 -Wall -Wextra -Werror -O2 -c rover_tof_zones.c`

- **Compilazione:** **0 warning, 0 errori**.
- **Footprint oggetto (`arm-none-eabi-size`):**
  - `.text` (Flash): **`1024 B`** (`1.0 KB`)
  - `.data` (RAM inizializzata): **`0 B`**
  - `.bss` (RAM statica): **`0 B`** (funzione 100% rientrante senza stato globale)

### 3.4 Regressione Suite Esistenti

- `make -C tests/unit clean test`: **24/24 PASS**.
- `make -C tests/unit/g4 clean test`: **107/107 PASS**.
