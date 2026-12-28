# Prove sui motori del G0 (G0-7, `T22`)

Il G0 esegue da solo le sequenze di duty del modello `models/matlab_stateflow/g0/g0_ident_seq.slx` e salva le misure in RAM, così le prove si fanno anche a terra senza cavi. Dopo la corsa le misure si leggono via SWD e diventano un CSV nello schema `motor` di `docs/specs/log_format.md` (Sez. 3.1).

## Firmware delle prove

Le prove sono escluse dal firmware normale: in `app_freertos.c` il flag `G0_PROVE_MOTORI` vale 0 e toglie chiamata, funzioni e buffer (circa 12 KB di RAM, 8 con `G0_MISURA_TEMPI` a 1), quindi SW2 non fa niente. Per le prove si compila con il flag a 1, senza modificare il file:

```bash
<STM32CubeIDE> --launcher.suppressErrors -nosplash \
  -application org.eclipse.cdt.managedbuilder.core.headlessbuild -data <workspace temporaneo> \
  -import <repository>/firmware/stm32_g0 -cleanBuild stm32_g0/Debug -D G0_PROVE_MOTORI=1
```

Per avviare da SW2 le prove del controllo si aggiunge `-D G0_PID_DA_SW2=1`: da solo, o insieme a `G0_MISURA_TEMPI`, non compila.

CubeIDE può riscrivere `.cproject` e `.settings/language.settings.xml`: non vanno committati.

Dopo le prove si ricarica il firmware compilato con il flag a 0.

## Prove

Stesso duty sulle due ruote, 19,5 s e 1950 campioni a 10 ms per ogni prova. Si va avanti e poi si torna indietro. La distanza è stimata dalle velocità a ruote sollevate.

| Pressioni di SW2 | Prova | Livelli | Distanza |
|---:|---|---|---:|
| 1 | gradini (K e τ) | 13 da 1,5 s: `0 → 0,4 → 0,6 → 0,8 → 0,6 → 0,4 → 0`, poi gli stessi negativi, `0` | 1,1 m |
| 2 | zona morta | 30 da 0,65 s: `0`, da `0,15` a `0,50` a passi di 0,05, poi `0,40 → 0,30 → 0,25 → 0,20 → 0,15 → 0,10`; gli stessi negativi | 0,5 m |
| 3 | velocità | 13 da 1,5 s: `0 → 0,4 → 0,7 → 0,9 → 0,9 → 0,6 → 0`, poi gli stessi negativi, `0` | 1,5 m |

- Dopo l'ultima pressione passano 2 s, poi parte la sequenza, che comincia con un livello a duty 0. I LED accesi (1, 2 o 3) sono le pressioni contate e poi la prova in corso. Più di 3 pressioni annullano la scelta: i LED si spengono e si ricomincia dopo 2 s senza toccare il tasto (se i LED non corrispondono alla prova voluta, SW1).
- Un tasto già basso all'accensione non conta. Si fa una sola corsa per accensione.
- Con il debugger la prova parte anche scrivendo `g0_seq_avvia` = 1, 2 o 3.

Le prove del controllo delle ruote danno velocità e rotazione al posto del duty e passano da rampe, uniciclo e `g0_motor_ctrl`. 10 livelli da 1,95 s. Partono dal debugger, con i LED spenti, oppure da SW2 con il firmware compilato con `G0_PID_DA_SW2` a 1:

| `g0_seq_avvia` | Prova | Livelli |
|---:|---|---|
| 4 | marcia | `0 → 0,05 → 0,10 → 0,15 → 0,20 → 0,10 → 0 → -0,10 → -0,20 → 0` m/s |
| 5 | manovre | `0 → 0,10 → -0,10` m/s, `2 → -2` rad/s sul posto, `0,20` m/s con `2` rad/s, `0,20` m/s, frenata dolce, `0,20` m/s, frenata di emergenza |

Con `G0_PID_DA_SW2` a 1 una pressione avvia la marcia, due le manovre (i LED mostrano 1 o 2) e le prove a duty da SW2 non ci sono. La corsa parte e prosegue solo con l'ESP32 collegato che comanda velocità e rotazione nulle: senza i suoi comandi l'E-Stop non arriverebbe.

Le prove di partenza portano a 0,50 il limite del duty della destra. Si fanno solo dal debugger e **a ruote sollevate**; 30 livelli da 0,65 s, che alternano zero e duty: 5 partenze a 0,40, 5 a 0,45 e 5 a 0,50.

| `g0_seq_avvia` | Ruote | Verso |
|---:|---|---|
| 6 | destra | avanti |
| 7 | destra | indietro |
| 8 | tutte e due | avanti |
| 9 | tutte e due | indietro |

Si fermano alla prima caduta di EN/FAULT, oppure dopo 0,2 s, prima di muovere le ruote, se il controllo della linea non risponde. Con `G0_MISURA_TEMPI` a 1 non partono, perché mancano le misure estese.

Uno stop dell'ESP32, un suo comando che muove il rover o lo frena in emergenza, i comandi scaduti e il fail-silent interrompono qualsiasi prova.

Nelle altre prove il driver limita il duty del canale A (ruota destra) a ±0,4 da quello che corrisponde alla velocità della ruota (1570 conteggi/s per duty 1):

- nelle prove 1 e 3 i gradini in salita passano interi solo se al livello precedente la destra è abbastanza veloce (circa 314 conteggi/s prima di 0,6, 471 prima di 0,7, 785 prima di 0,9). A 0,4 sul banco la destra faceva 450–540 conteggi/s: nella prova 3 qualche periodo limitato è normale, la velocità a regime resta valida, ma se `limitati` non è zero il transitorio della destra non si usa per τ;
- nella prova 2, se la destra non è ancora partita a 0,40, i livelli 0,45 e 0,50 restano a 0,40: la soglia di partenza della destra si misura solo fino a 0,40.

Il G0 conta i periodi in cui il duty è stato ridotto (`limitati`): se non è zero, in quei periodi `pwm_r_pct` non è il duty applicato.

## Misure in RAM (`g0_seq_log` in `app_freertos.c`)

| Campo | Contenuto |
|---|---|
| `magic` | `0x41473047` ("G0GA" in memoria) con le misure estese, `0x39473047` ("G0G9") senza; lo script legge anche i dump "G0G8", senza `duty_r` e `duty_l`, e "G0G7", anche senza `prova` e `max_livelli` |
| `n` | campioni registrati (1950 a corsa completa) |
| `saturati` | conteggi del periodo tagliati a ±127 (atteso 0: circa 14 a duty 0,9) |
| `limitati` | periodi in cui il driver ha ridotto il duty del canale A |
| `stato` | 0 vuota, 1 in corsa, 2 completa, 3 interrotta (fail-silent, E-Stop, comandi scaduti, guasti o EN/FAULT nelle partenze) |
| `livelli`, `per_livello` | livelli della prova e periodi per livello |
| `prova`, `max_livelli` | da 1 a 9; dimensione delle due tabelle seguenti (30) |
| `vbatt_mv[30]` | batteria (PA1, partitore 12 k / 10 k) a metà di ogni livello |
| `duty_deci[30]` | duty comandato di ogni livello, in decimi di %, o velocità in mm/s nelle prove 4 e 5 (lo script avvisa se è diverso da `build_g0_ident_seq.m`) |
| `ticks_r[1950]`, `ticks_l[1950]` | conteggi del periodo di ogni ruota, avanti positivo |
| `duty_r[1950]`, `duty_l[1950]` | duty chiesto al driver in ogni periodo, in centesimi |

Con `G0_MISURA_TEMPI` a 0 ci sono anche le misure estese. Con la misura dei tempi restano fuori, perché leggere la batteria in tMotor cambierebbe i tempi:

| Campo | Contenuto |
|---|---|
| `appl_r[1950]` | duty applicato alla destra, in centesimi |
| `vbatt_30[1950]` | batteria in ogni periodo, in passi da 30 mV |
| `en[488]` | EN/FAULT, due bit per periodo: 1 linea bassa alla lettura, 2 caduta durante il periodo, anche breve |
| `en_cadute`, `en_primo` | periodi con EN/FAULT bassa o caduta, e il primo (65535 = nessuno); uno stop dell'ESP32 o SW1 non contano. La caduta che ferma una partenza è nell'ultimo campione |
| `en_prova` | 1 se il controllo della linea funziona: a inizio corsa, a duty zero, il G0 la abbassa per 20 µs e deve vederla cadere |

## Procedura

1. Caricare il firmware compilato con `G0_PROVE_MOTORI` a 1 (`STM32_Programmer_CLI -c port=SWD mode=UR -w firmware/stm32_g0/Debug/stm32_g0.elf -v -rst`).
2. A terra: ESP32 collegato e joypad acceso, E-Stop pronto e già provato a ruote sollevate. Senza ESP32 l'unico stop è SW1 sul rover in moto.
3. Premere **SW2** 1, 2 o 3 volte, con `G0_PID_DA_SW2` 1 o 2 (almeno 50 ms per pressione, pause sotto i 2 s) e controllare i LED. Durante la corsa nessuno script deve scrivere `g0_duty_r` / `g0_duty_l` (es. `passi_motori.py`): a fine corsa il driver tornerebbe a quei duty.
4. Per fermare subito: E-Stop dal joypad oppure **SW1** tenuto premuto (motori fermi, LED spenti; la corsa risulta interrotta). La corsa si interrompe anche se scadono i comandi dell'ESP32. Dopo SW1 si riparte solo con un reset.
5. A corsa finita **non spegnere e non resettare** la scheda (la RAM si azzera): collegare lo ST-LINK e scaricare le misure senza reset. Lo `.elf` deve essere quello caricato sulla scheda.

```bash
python3 -m tools.g0_ident.dump_seq --elf <file .elf caricato> --surface pavimento \
  --fw-commit <commit> --save-bin <nome>.bin
```

Il CSV va in `tests/integration/results/edc/` con il nome di `log_format.md` Sez. 2.2 (`step_openloop`, `zona_morta` o `velocita`). Con `--bin <file>` lo script converte un dump già salvato. Se ci sono le misure estese scrive accanto anche `<nome>_esteso.csv`; il CSV `motor` contiene sempre il duty chiesto.

6. Per un'altra corsa: reset, poi di nuovo dal punto 2.

## Analisi

```bash
python3 -m tools.motor_id.identify <csv della prova 1> --omega-source encoder   # versione della PR #36
python3 -m tools.g0_ident.zona_morta <csv di una prova>
python3 -m tools.g0_ident.pid_banco <csv della prova 4 o 5>
python3 -m tools.g0_ident.partenze <csv _esteso di una prova da 6 a 9>
```

`pid_banco` stampa, per ogni livello e ruota, errore a regime, sovraelongazione, assestamento e duty.

`partenze` stampa, per ogni partenza, conteggi e ritardo delle ruote, duty applicato alla destra, tensione minima e cadute di EN/FAULT, poi quante partenze sono riuscite a ogni duty.

In MATLAB, `run_g0_identificazione` (in `models/matlab_stateflow/g0/`) stima K e τ con `tfest` sulle corse in `edc/`; l'elenco dei file è all'inizio dello script.

`zona_morta` stampa la velocità di ogni livello (ultimi 300 ms) di qualsiasi prova, quindi anche quella a 0,9 della prova 3. Per la prova 2 dà anche, per ogni ruota e verso, il primo duty in salita con la ruota in moto (partenza da ferma) e l'ultimo duty in discesa con la ruota ancora in moto (arresto; n.d. se la ruota non si è vista fermare). La risoluzione è 0,05. A terra le due ruote sono legate dal telaio: se una parte prima, il rover gira e può trascinare l'altra; vale il risultato ripetuto su più corse.

## Note

- Nel CSV la riga a `t_ms = 10 k` contiene i conteggi del periodo che finisce in quell'istante e il duty applicato in quel periodo (comandato al campione precedente).
- `vel_*_mms` è calcolata dai conteggi del singolo periodo (un conteggio vale circa 18,7 mm/s): per l'identificazione usare `--omega-source encoder`. Per la stessa ragione l'indice di adattamento di `tfest` va calcolato sui conteggi cumulativi (modello K/(s(τs + 1))), non sulla velocità del singolo periodo: con un primo ordine esatto la velocità per periodo dà circa il 40–50%, i conteggi cumulativi oltre il 99%.
- Le misure sono in `.bss`: qualsiasi reset (anche dell'IWDG) le azzera. Lo scarico usa `mode=HOTPLUG`, che non resetta la scheda.

## Test

```bash
python3 -m unittest discover -s tools/g0_ident/tests -t .
```
