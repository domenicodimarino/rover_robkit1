# Evidenze Validazione Percezione ToF 8x8 a 3 Zone + Cliff e SIL (T24 – STM32H7)

**Autore:** Giovanni Adinolfi (P2 – STM32G4, consegna T24 per STM32H7)  
**Data prova:** 18 dicembre 2026  
**Branch:** `models/tof-3zones-t24`  
**Strumenti:** MATLAB R2025b (25.2 Update 7) + Simulink + Embedded Coder (`ert.tlc`, `ARM Cortex-M`, `C99`, `Reusable function`, `CDataTypesFixedWidth`) · `cc` C99 (`-Wall -Wextra -Werror`) · `arm-none-eabi-gcc` (`-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -O2 -Wall -Wextra -Werror`) · `cppcheck --addon=misra`

---

## 1. Modello Simulink e Codice C Auto-Generato per STM32H7

- **Modello:** `models/matlab_stateflow/tof_zones/rover_tof_zones.slx` (`Ts = 0.067 s`, ~`15 Hz`, allineato alla frequenza della matrice `8x8` del sensore `VL53L8CX`). Tutti i parametri sono letti centralmente da `models/matlab_stateflow/tof_zones/rover_tof_params.m`.
- **Partizione spaziale della matrice `8x8` (row-major `idx = row * 8 + col`, conforme a `docs/specs/log_format.md` Sez. 3.2):**
  - **Zona Left:** righe `0..5`, colonne `0..1` (`12` celle).
  - **Zona Front:** righe `0..5`, colonne `2..5` (`24` celle).
  - **Zona Right:** righe `0..5`, colonne `6..7` (`12` celle).
  - **Fascia bassa (righe `6..7`):** controllata sia per **ostacoli bassi** (`<= 150 mm`, soglia `tof_low_obs_mm` tarabile su log reali H7, fusa in `Left`/`Front`/`Right` se confermata da `>= 2` celle anti-speckle, senza falsi positivi sul pavimento nominale a `170–175 mm`), sia per **vuoto/scalino (cliff)** su colonne `2..5` (`8` celle frontali basse, `> 250 mm` o assenza ritorno).
- **Robustezza spaziale e temporale:**
  - **Anti-speckle senza ritardo:** per ogni zona ostacolo (`Left`, `Front`, `Right`) la distanza stimata e il **2o minimo valido** (`order-statistic k=2`, con fallback al 1o minimo se e valida 1 sola cella, `4000 mm` se 0 valide): respinge qualsiasi singolo pixel spurio mantenendo reazione immediata al primo frame (`67 ms`).
  - **Ostacoli a contatto (`< 10 mm`):** le celle con distanza `< 10 mm` non vengono scartate, purche il bit `valid_mask` sia `1` e il valore sia diverso dalla sentinella `65535`.
  - **Scelta lato libero sicura e ripetibile:** quando `STOP_FRONT` e attivo, un settore laterale e considerato libero se ha distanza `> 150 mm` (suggerimento di direzione locale ToF) **e** almeno `1` cella valida (`left_cnt > 0` o `right_cnt > 0`); una zona con `0` celle valide riporta comunque il valore di default `4000 mm` su CAN (`H7_TOF_DIST` range `[0..4000]`) ma non viene mai scelta come lato libero. A parita di spazio libero (`tof_left_mm == tof_right_mm`), viene scelta **destra** (`ACT_TURN_RIGHT`, Spec. Sez. 4.3). Se entrambi i lati sono bloccati o privi di celle valide, l'azione e `EMERGENCY_STOP`.
  - **Cliff (vuoto/scalino > 250 mm, anche con `< 4` celle valide totali):** richiede almeno `4` celle su `8` della fascia pavimento (righe `6..7`, colonne `2..5`) con distanza `> 250 mm` (`ROVER_TOF_CLIFF_MM`) oppure prive di ritorno valido (`!valid_bit` o `65535`). Anche su un bordo tavolo con spazio aperto davanti (`< 4` celle valide totali sull'intera matrice e nessun ritorno valido sul pavimento), il modulo segnala immediatamente `CLIFF` (`bit 3`) + `EMERGENCY_STOP` gia dal primo frame.
  - **Diagnosi guasto ToF (Specifiche Sez. 4.6) e gestione frame transitori:**
    - Frame considerato invalido se il totale delle celle valide su `64` scende sotto `4`.
    - **Primi 2 frame invalidi consecutivi (`consec_invalid = 1, 2`):** se esiste gia un'uscita valida precedente, il modulo ripete l'ultima uscita valida mantenendo `bit 0 (VALID) = 1` (evitando falsi `FAULT_STOP` codice 6 su G4 in caso di glitch singolo con sonar frontale guasto), e applica la **stessa condizione** `cliff_det = (cliff_votes >= 4)` dei frame validi alzando subito `0x09 (VALID|CLIFF)` + `EMERGENCY_STOP` se la fascia pavimento e senza ritorno.
    - **Dal 3o frame invalido consecutivo** (`fault_consec_frames = 3`): se la fascia pavimento e priva di ritorno (`cliff_det` vero, es. bordo tavolo continuo con `< 4` celle valide), emette **`0x28` (`FAULT|CLIFF`) + `EMERGENCY_STOP`** mantenendo fermo il rover finche il ToF non torna a vedere; se il guasto e dovuto a **valori bloccati** (`stuck_max_frames = 15` frame bit-identici consecutivi, ~`1 s @ 15 Hz`), emette **`0x20` (`FAULT`, `bit 0 = 0`, `bit 5 = 1`)** con `tof_action = CLEAR`, `tof_brake_mode = NONE` demandando `DEGRADED_L2` a H7.
    - **Recovery:** dopo un guasto confermato (`0x20`), e sufficiente **1 frame valido** (`total_valid >= 4` e diverso dal frame precedente se era bloccato) per azzerare i contatori di guasto e tornare immediatamente a `bit 0 (VALID) = 1` (`0x01`).
- **Ingressi (`log_format.md` Sez. 3.2):**
  - `z_mm[64]` (`uint16_t[64]`): distanze in `mm` (`65535` = non valida).
  - `valid_mask_lo`, `valid_mask_hi` (`uint32_t`): bitmask validita celle `z00..z31` e `z32..z63` (shift mascherato `idx0 & 31` per evitare UB C su `idx0 >= 32`).
- **Uscite (pronte per `H7_TOF_DIST 0x030` e `H7_ATTITUDE_TOF 0x031` in `rover.dbc`):**
  - `tof_front_mm`, `tof_left_mm`, `tof_right_mm`, `tof_cliff_max_mm` (`uint16_t`, `[0..4000] mm`).
  - `tof_flags` (`uint8_t`, allineato a `g4_supervisor` e H7 — `0x00` = ToF non affidabile):
    - Bit 0 (`0x01`): `TOF_FLAG_VALID` (ToF funzionante e frame valido)
    - Bit 1 (`0x02`): `TOF_FLAG_OBS_LEFT` (`<= 150 mm`)
    - Bit 2 (`0x04`): `TOF_FLAG_OBS_RIGHT` (`<= 150 mm`)
    - Bit 3 (`0x08`): `TOF_FLAG_CLIFF` (`> 250 mm` / vuoto)
    - Bit 4 (`0x10`): `TOF_FLAG_STOP_FRONT` (`<= 150 mm`, inclusi ostacoli bassi righe `6..7`)
    - Bit 5 (`0x20`): `TOF_FLAG_SENSOR_FAULT` (guasto confermato: `>= 3` frame invalidi consecutivi o `>= 15` frame bloccati)
  - `tof_action` (`uint8_t`): `0 = CLEAR`, `1 = TURN_LEFT`, `2 = TURN_RIGHT`, `3 = EMERGENCY_STOP`.
  - `tof_brake_mode` (`uint8_t`): allineato a `rover_brake_mode_t` (`0 = ROVER_BRAKE_NONE`, `2 = ROVER_BRAKE_EMERGENCY`).
- **Codice C generato:** `firmware/stm32_h7/EmbeddedCoder/rover_tof_zones/` (`rover_tof_zones.c`, `.h`, `_private.h`, `_types.h`, `rt_defines.h`, `rtmodel.h`, `rtwtypes.h`, `GENERATED_INFO.md`).
- **Proprieta del codice:** funzione **100% rientrante** (`CodeInterfacePackaging=Reusable function`, conforme a Specifiche Sez. 4.5 per STM32H7; stato persistente incapsulato in `DW_rover_tof_zones_T` passato tramite `RT_MODEL.dwork`), aritmetica intera pura (`uint8_t`/`uint16_t`/`uint32_t`), zero `float`/`double`, zero divisioni, complessita deterministica **O(64) = O(1)**.

---

## 2. Validazione Simulazioni Simulink su 6 Sequenze CSV (`log_format.md` Sez. 3.2)

Comando: `run_tof_simulations()` in MATLAB R2025b (`models/matlab_stateflow/tof_zones/`).
Le 6 sequenze sintetiche in `models/matlab_stateflow/tof_zones/sample_logs/` rispettano il formato esatto dei log che verranno registrati su STM32H7 (`T21`). Per rivalidare sui log reali H7 e sufficiente invocare `run_tof_simulations('/percorso/log_reali_T21')`.

| Sequenza CSV | Frame | Scenario testato | Risultato misurato | Esito |
|---|---:|---|---|---|
| `tof_seq1_clear_corridor.csv` | 30 | Corridoio libero + 1 pixel spurio Front (`90 mm`) + 1 pixel spurio pavimento (`320 mm`) | `front_min = 1400 mm`, `flags = 0x01 (VALID)` (0 falsi allarmi) | PASS |
| `tof_seq2_front_obstacle_15cm.csv` | 40 | Avvicinamento frontale `900 -> 110 mm`, Left libera (`1600 mm`), Right occupata (`320 mm`) | Trigger a frame `33` (`d_front = 133 mm <= 150 mm`), `flags = 0x11`, `action = TURN_LEFT (1)`, `brake = EMERGENCY (2)` | PASS |
| `tof_seq3_lateral_and_blocked.csv` | 45 | Solo Left (`<=150 mm`) -> Front+Left bloccati (Right libera) -> tutti e 3 bloccati | Frame 1..15: `CLEAR` + `VALID\|OBS_LEFT`; 16..30: `TURN_RIGHT (2)`; 31..45: `EMERGENCY_STOP (3)` | PASS |
| `tof_seq4_cliff_step_25cm.csv` | 35 | Pavimento piano (`170 mm`) -> scalino (`480 mm`) -> vuoto profondo (`65535`, `valid=0`) | Pre: `flags = 0x01`; scalino e vuoto: `flags = 0x09 (VALID\|CLIFF)`, `action = EMERGENCY_STOP (3)`, `brake = EMERGENCY (2)` | PASS |
| `tof_seq5_sensor_fault_recovery.csv` | 60 | 2 frame vuoti isolati (`valid_mask=0`) -> 9 frame vuoti consecutivi -> recovery -> 20 frame identici (`stuck >= 15`) -> recovery | Vuoti 1..2: `0x09 (VALID\|CLIFF)` + `EMERGENCY_STOP` (bit 0 tenuto); vuoti 3..9: `0x28 (FAULT\|CLIFF)` + `EMERGENCY_STOP`; stuck: `0x20 (FAULT)` + `CLEAR`/`NONE` (decide H7); recovery in 1 frame: `0x01` | PASS |
| `tof_seq6_low_contact_and_empty_side.csv` | 50 | 1 pixel basso ignorato -> ostacolo basso `100 mm` su righe `6..7` -> contatto `5 mm` (`< 10 mm`) -> Left con `0` celle valide -> parita Left==Right (`1200 mm`) -> bordo tavolo 6 frame `< 4` celle valide -> recovery | Basso: `front = 102 mm` + `TURN_LEFT`; contatto: `front = 6 mm` + `TURN_LEFT`; Left vuoto: `EMERGENCY_STOP (3)`; parita: `TURN_RIGHT (2)`; bordo 6 frame: f1..2 `0x09`, f3..6 `0x28` (sempre `EMERGENCY_STOP`), recovery `0x01` | PASS |

Grafici salvati in `models/matlab_stateflow/tof_zones/figures/`:
- `diagram_rover_tof_zones.png`
- `fig1_tof_8x8_heatmaps.png`
- `fig2_tof_front_15cm.png`
- `fig3_tof_cliff_and_fault.png`

---

## 3. Verifica Software-in-the-Loop (SIL), MISRA-C e Cross-Compilazione STM32H7

### 3.1 Test SIL (260 frame, 1820 controlli esatti su 7 uscite)

Comando: `make -C tests/unit/sil_tof_zones clean test misra`

```text
[SIL] rover_tof_zones : 260/260 PASS (bit-exact su 7 uscite)
[SIL] ESITO GLOBALE: PASS (codice C rientrante equivalente a Simulink)
```

### 3.2 Analisi Statica MISRA-C:2012 (`cppcheck --addon=misra`)

- **Ambito MISRA:** l'analisi `cppcheck --addon=misra --enable=all --check-level=exhaustive --error-exitcode=1` copre il solo harness di test `tests/unit/sil_tof_zones/test_tof_sil.c` (e gli header inclusi `sil_vectors.h`, `rover_tof_zones.h`): **0 violazioni** (con soppressione documentata della regola `2.5` su macro di libreria non usate in `rt_defines.h` auto-generato da Simulink e `8.9` sul vettore `k_sil_tof` in `sil_vectors.h`).
- **Codice auto-generato ERT (`rover_tof_zones.c`):** compilato con `-std=c99 -Wall -Wextra -Werror` sia su host (`cc`) sia per target STM32H7 (`arm-none-eabi-gcc`) con **0 warning**, **0 errori** e verifica automatica di assenza di tipi `float`/`double`/`real_T`.

### 3.3 Cross-Compilazione ARM Cortex-M7 (STM32H725, `-O2`) e Footprint

Comando: `arm-none-eabi-gcc -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -std=c99 -Wall -Wextra -Werror -O2 -c rover_tof_zones.c`

- **Compilazione:** **0 warning, 0 errori**.
- **Footprint oggetto (`arm-none-eabi-size`):**
  - `.text` (Flash): **`1548 B`** (`1.51 KB`)
  - `.data` (RAM inizializzata): **`0 B`**
  - `.bss` (RAM statica globale): **`0 B`** (funzione 100% rientrante senza stato globale; compilata anche con `-Wdouble-promotion -Wconversion` a **0 warning**)

### 3.4 Regressione Suite Esistenti

- `make -C tests/unit test`: **30/30 PASS**.
- `make -C tests/unit/g4 test`: **154/154** (`test_g4_host`) + **78/78** (`test_sr04`) PASS.
- `make -C tests/unit/sil_g4_supervisor test`: **610/610 PASS**.
