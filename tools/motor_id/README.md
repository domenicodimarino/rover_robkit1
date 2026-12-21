# Strumenti Acquisizione e Identificazione Motori (`T22-acq`)

Pacchetto Python >= 3.9 (stdlib pura, `pyserial` opzionale solo per la porta seriale reale) per acquisire da `STM32G0` le risposte al gradino open-loop e stimare la funzione di trasferimento del primo ordine:

$$G(s) = \frac{\Omega(s)}{U(s)} = \frac{K}{\tau s + 1}$$

Allineato a:
- `docs/specs/log_format.md` (Sez. 2 e Sez. 3.1, schema CSV `motor`);
- `2v2-controllo_pid_motori_dettagliato_esame_robkit.pdf` (Sez. 1.4 e Sez. 2).

## Struttura del pacchetto

- `common.py` — Costanti fisiche del kit (`r = 32.5 mm`, `1092 tick/giro`), validazione domini interi e I/O CSV UTF-8 senza BOM / LF.
- `acquire.py` — Acquisizione da seriale (`--port`), file grezzo (`--input-file`) o `stdin` (`--stdin`), filtraggio righe di boot/malformate, salvataggio conforme a `log_format.md`.
- `identify.py` — Rilevamento automatico dei gradini sia da riposo (`0 -> u`) sia incrementali tra plateau (`u0 -> u1` in salita e discesa, es. `50% -> 80% -> 50%`, con variazione minima `|Δu| >= 5%`), stima di `K = Δω/Δu` e `tau` (metodo al `63.2%` + fit esponenziale `L=0` + FOPDT con tempo morto `L`), rilevamento segno invertito (`--invert-left` / `--invert-right`), diagnostica qualità e generazione script MATLAB `.m`.
- `sim_g0.py` — Simulatore offline STM32G0 (1° ordine ZOH + ritardo + deadzone comune o per ruota `--deadzone-left-pct` / `--deadzone-right-pct` + quantizzazione a `1092 tick/giro`).
- `tests/test_motor_id.py` — Suite `unittest` offline.

## Schema CSV `motor` (`log_format.md` Sez. 3.1)

Intestazione esatta:

```csv
t_ms,pwm_l_pct,pwm_r_pct,enc_l_ticks,enc_r_ticks,vel_l_mms,vel_r_mms,v_batt_mv
```

| Colonna | Tipo | Unità | Note importanti |
|---|---|---|---|
| `t_ms` | `uint32` | `ms` | Timestamp monotono (passo nominale `10 ms`) |
| `pwm_l_pct`, `pwm_r_pct` | `int16` | decimi di `%` | Dominio `-1000..1000` (es. `20%` PWM = `200`, `40%` = `400`) |
| `enc_l_ticks`, `enc_r_ticks` | `int32` | `tick` | Contatore cumulativo (scelto sul G0) oppure delta per passo; a bassi PWM permette di ricalcolare la velocità su finestre più ampie (`1 tick / 10 ms` a `1092 tick/giro` ≈ `0,58 rad/s`; sovrascrivibile con `--ticks-per-rev`) |
| `vel_l_mms`, `vel_r_mms` | `int16` | `mm/s` | Convertita internamente in `rad/s` dividendo per `r = 32.5 mm` |
| `v_batt_mv` | `uint16` | `mV` | Tensione batteria/rail durante la prova |

## Contratto seriale PC <-> STM32G0 (per P3)

1. **Modalità predefinita passiva (partenza prevista lato G0):** il G0 esegue la propria sequenza di test (`20%, 40%, 60%, 80%` PWM da fermo, `Ts = 10 ms`) e invia su **`USART2`** (`PA2/PA3`, `115200` baud, 8N1) prima la riga header `t_ms,pwm_l_pct,...` e poi una riga CSV ogni `10 ms` con `enc_l_ticks` / `enc_r_ticks` cumulativi (`USART1` a `460800` baud è riservata al collegamento con `ESP32`). Eventuali messaggi di debug/boot che non hanno 8 campi separati da virgola vengono scartati automaticamente da `acquire.py`.
2. **Modalità attiva opzionale (`--send-steps`):** se il firmware G0 espone un parser testuale su UART, `acquire.py` può pilotare i gradini inviando comandi ASCII terminati da `\n`:
   - `STEP <pwm_l_d10> <pwm_r_d10> <dur_ms>\n` (es. `STEP 400 400 1200\n`)
   - `STOP\n` (inviato a fine gradino e automaticamente su `Ctrl+C`)

Snippet C minimale lato `STM32G0` (stampa di un campione ogni `10 ms`):

```c
/* pwm_*_d10 in -1000..1000, vel_*_mms in mm/s, v_batt_mv in mV */
printf("%lu,%d,%d,%ld,%ld,%d,%d,%u\n",
       (unsigned long)t_ms,
       (int)pwm_l_d10, (int)pwm_r_d10,
       (long)enc_l_ticks, (long)enc_r_ticks,
       (int)vel_l_mms, (int)vel_r_mms,
       (unsigned int)v_batt_mv);
```

## Comandi rapidi

Dalla radice del repository:

### 1. Eseguire i test unitari (offline)

```bash
python3 -m unittest discover -s tools/motor_id/tests -v
```

### 2. Test completo offline con il simulatore G0

```bash
python3 -m tools.motor_id.sim_g0 --stream-banner --vel-source ticks \
  | python3 -m tools.motor_id.acquire --stdin --surface sim --description sim_check --identify
```

### 3. Acquisizione reale in laboratorio (richiede `pyserial` nell'ambiente lab)

Installazione `pyserial` (solo sul PC di laboratorio):

```bash
python3 -m pip install pyserial
```

Cattura passiva su pavimento (`USART2` a `115200` baud, salvataggio automatico in `tests/integration/results/edc/`):

```bash
python3 -m tools.motor_id.acquire \
  --port /dev/cu.usbmodemXXXX \
  --baud 115200 \
  --surface floor \
  --description step_openloop_6v \
  --fw-commit <hash_g0> \
  --identify
```

Cattura attiva opzionale pilotando i gradini `20,40,60,80%` dal PC:

```bash
python3 -m tools.motor_id.acquire \
  --port /dev/cu.usbmodemXXXX \
  --baud 115200 \
  --send-steps 20,40,60,80 \
  --step-ms 1200 \
  --rest-ms 600 \
  --surface floor \
  --description step_openloop_6v \
  --identify
```

### 4. Identificazione ed export report/MATLAB su CSV già registrati

Se un encoder/motore restituisce velocità di segno opposto al PWM, `identify.py` segnala automaticamente `SEGNO INVERTITO` (distinguendolo dallo stallo) e suggerisce `--invert-left` o `--invert-right` (disponibili anche con `acquire.py --identify` e `--ticks-per-rev`).

```bash
python3 -m tools.motor_id.identify \
  tests/integration/results/edc/20261221_1030_g0_motor_step_openloop_6v.csv \
  --md-out tests/integration/results/edc/motor_id_report.md \
  --json-out tests/integration/results/edc/motor_id_report.json \
  --matlab-out tests/integration/results/edc/plot_motor_id.m
```

### Note operative per gradini incrementali (fuori dalla zona morta)

Per evitare che la deadzone o la dinamica residua falsino la stima di `K` e `tau` sui gradini incrementali (`u0 -> u1`):

- mantenere ogni livello di plateau stabile per almeno `1 s`, così che la ruota raggiunga il regime prima della transizione;
- mantenere la ruota sempre in movimento su entrambi i livelli (`u0` e `u1` sopra la soglia di stallo);
- non effettuare inversioni di direzione/segno tra i plateau consecutivi.

`identify.py` segnala automaticamente i plateau precedenti più corti di `5·tau` e calcola `k_mean` solo sui gradini incrementali quando presenti (i gradini da fermo vengono riportati separatamente in `k_from_rest_mean`).
