# Prove a gradino del G0 (G0-7, `T22`)

Il G0 esegue da solo la sequenza di gradini di duty del modello `models/matlab_stateflow/g0/g0_ident_seq.slx` e salva le misure in RAM, così la prova si fa anche a terra senza cavi. Dopo la corsa le misure si leggono via SWD e diventano un CSV nello schema `motor` di `docs/specs/log_format.md` (Sez. 3.1), da analizzare con `tools/motor_id/identify.py`.

## Sequenza

13 livelli da 1,5 s, stesso duty sulle due ruote (19,5 s, 1950 campioni a 10 ms):

`0 → 0,4 → 0,6 → 0,8 → 0,6 → 0,4 → 0 → −0,4 → −0,6 → −0,8 → −0,6 → −0,4 → 0`

I livelli stanno sopra la zona morta (0,30 da ferma) e i gradini restano entro 0,4. Il driver limita il duty del canale A (ruota destra) a ±0,4 da quello che corrisponde alla velocità della ruota (1570 conteggi/s per duty 1): i gradini in salita 0,4 → 0,6 → 0,8 passano interi solo se al livello precedente la ruota destra supera circa 314 conteggi/s. Sul banco è sempre vero; a terra il G0 conta i periodi in cui il duty è stato ridotto (`limitati`): se non è zero, in quei periodi `pwm_r_pct` non è il duty applicato.

## Misure in RAM (`g0_seq_log` in `app_freertos.c`)

| Campo | Contenuto |
|---|---|
| `magic` | `0x37473047` ("G0G7" in memoria) |
| `n` | campioni registrati (1950 a corsa completa) |
| `saturati` | conteggi del periodo tagliati a ±127 (atteso 0: circa 14 a duty 0,9) |
| `limitati` | periodi in cui il driver ha ridotto il duty del canale A |
| `stato` | 0 vuota, 1 in corsa, 2 completa, 3 interrotta (fail-silent) |
| `livelli`, `per_livello` | 13, 150 |
| `vbatt_mv[13]` | batteria (PA1, partitore 12 k / 10 k) a metà di ogni livello |
| `duty_deci[13]` | duty comandato di ogni livello, in decimi di % (lo script avvisa se è diverso da `build_g0_ident_seq.m`) |
| `ticks_r[1950]`, `ticks_l[1950]` | conteggi del periodo di ogni ruota, avanti positivo |

## Procedura

1. Caricare il firmware (`STM32_Programmer_CLI -c port=SWD mode=UR -w firmware/stm32_g0/Debug/stm32_g0.elf -v -rst`).
2. Sul banco a ruote sollevate o a terra, premere **SW2** (almeno 50 ms; un tasto già basso all'accensione non avvia nulla): il primo livello è a duty 0 per 1,5 s, poi partono i gradini. Si fa una sola corsa per accensione; con il debugger la corsa parte anche scrivendo `g0_seq_avvia = 1`. Durante la corsa nessuno script deve scrivere `g0_duty_r` / `g0_duty_l` (es. `passi_motori.py`): a fine corsa il driver tornerebbe a quei duty.
3. Per fermare subito: **SW1** tenuto premuto (fail-silent, motori fermi; la corsa risulta interrotta).
4. A corsa finita **non spegnere e non resettare** la scheda (la RAM si azzera): ricollegare lo ST-LINK e scaricare le misure senza reset:

```bash
python3 -m tools.g0_ident.dump_seq --surface pavimento --fw-commit <commit> \
  --save-bin tests/integration/results/edc/<nome>.bin
```

Il CSV va in `tests/integration/results/edc/` con il nome di `log_format.md` Sez. 2.2. Con `--bin <file>` lo script converte un dump già salvato.

5. Identificazione (serve la versione di `identify.py` con i gradini incrementali, PR #36: quella precedente riconosce solo i gradini da fermo):

```bash
python3 -m tools.motor_id.identify tests/integration/results/edc/<file>.csv --omega-source encoder
```

## Note

- Nel CSV la riga a `t_ms = 10 k` contiene i conteggi del periodo che finisce in quell'istante e il duty applicato in quel periodo (comandato al campione precedente).
- `vel_*_mms` è calcolata dai conteggi del singolo periodo (un conteggio vale circa 18,7 mm/s): per l'identificazione usare `--omega-source encoder`. Per la stessa ragione l'indice di adattamento di `tfest` va calcolato sui conteggi cumulativi (modello K/(s(τs + 1))), non sulla velocità del singolo periodo: con un primo ordine esatto la velocità per periodo dà circa il 40–50%, i conteggi cumulativi oltre il 99%.
- Le misure sono in `.bss`: qualsiasi reset (anche dell'IWDG) le azzera. Lo scarico usa `mode=HOTPLUG`, che non resetta la scheda.

## Test

```bash
python3 -m unittest discover -s tools/g0_ident/tests -t .
```
