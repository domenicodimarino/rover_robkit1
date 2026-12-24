# Analisi temporale STM32G071 – T13 (P3)

**Data prova:** 23 dicembre 2026 (analisi del 24 dicembre)  
**Autore:** Alessandro Scandone (P3 – STM32G0); prova sulla scheda eseguita da Domenico Di Marino (P4)  
**Hardware:** STEVAL-ROBKIT1-2 (STM32G071CBT6 Cortex-M0+ @ 64 MHz), FreeRTOS 10.3.1 CMSIS-RTOS v2 @ 1000 Hz  
**Firmware:** build Debug con PID delle ruote e gestione dei guasti, **non ancora su main**, più la misura dei tempi (flag G0_MISURA_TEMPI)  
**Condizioni:** ruote sollevate, 4 pile AA, ESP32 collegato con CMD_H7 (0x020) ogni 20 ms a v = 0  
**Dati:** `rtsa/20261223_g0_rtsa_*.csv`, formato di `docs/specs/log_format.md` sez. 3.5

---

## 1. Risultato

- Tutti i task finiscono entro la deadline, sia nelle misure sia nella RTA.
- L'utilizzazione del G0 passa dal 36,5% stimato al **92,0%**: 50,8 punti sono tDiag, che stampa il riepilogo su USART2 in modo bloccante. Senza tDiag è il 41,3%. È un caso peggiore, non il carico medio: il riepilogo si stampa una volta al secondo, cioè in un job di tDiag su dieci, mentre il modello lo conta in tutti.
- $U_D$ = 93,2% supera il bound di Liu e Layland (72,9%): il test sufficiente non conclude, decide la RTA. Il margine più piccolo in rapporto alla deadline è quello di tDiag, 7,4 ms su 100.

## 2. Task, misure e RTA

Massimi su otto letture: sei corse del PID, una corsa interrotta dall'E-Stop e una con solo traffico. Tempi in µs.

| Task | ID | Prio | T | D | Attivazioni | Durata max | Risposta max | C nel modello | R calcolato |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| TIM17 (interrupt) | 6 | 56 | 800 | 800 | – | 2,3 | – | 4,6 | 53 |
| tSafety | 0 | 48 | 10 000 (min) | 2 000 | 2 082 | 28 | 43 | 28 | 81 |
| tMotor | 1 | 40 | 10 000 | 10 000 | 168 306 | 584 | 599 | 584 | 665 |
| tCommRx | 2 | 32 | 15 000 (min) | 15 000 | 98 227 | 841 | 855 | 1 682 | 2 356 |
| tTelemetry | 3 | 31 | 20 000 | 20 000 | 84 154 | 714 | 4 644 | 714 | 10 102 |
| tImuOdo | 4 | 24 | 20 000 | 20 000 | 84 154 | 3 960 | 4 259 | 3 960 | 7 057 |
| tDiag | 5 | 8 | 100 000 | 100 000 | 16 834 | 50 762 | 52 050 | 50 762 | 92 590 |

Le priorità sono quelle CMSIS del firmware. TIM17 non è un task: ha un valore più alto di tutti perché l'interrupt precede sempre i task.

## 3. Scelte del modello

- **TIM17:** in ogni periodo da 800 µs l'interrupt scatta due volte (PHASE del canale A a 1,25 kHz), quindi C = 2 × 2,3 µs. Nei 2,3 µs è compreso 1 µs stimato per ingresso e uscita.
- **tCommRx:** una cornice può svegliare il task due volte, perché la ricezione avvisa anche a metà e a fine buffer: C = 2 × 841 µs. Tra le fini di due cornici sono passati almeno 15 528 µs, quindi il periodo minimo di 15 ms è rispettato. La deadline è uguale al periodo.
- **tTelemetry:** parte quando tImuOdo finisce. Il suo jitter di rilascio è il tempo di risposta calcolato di tImuOdo, arrotondato in su (7 058 µs); deadline e misura partono entrambe dal rilascio di tImuOdo. Dalla propria notifica la risposta massima è 728 µs. La lettura di VBAT è in questo task, non in tMotor, quindi è già nei 714 µs.
- **tImuOdo:** il massimo comprende la configurazione dell'IMU all'avvio, circa 3,7 ms.
- **Blocco:** 18 µs, cioè il ritardo massimo misurato dell'interrupt di TIM17 (17,5 µs) arrotondato in su. La sezione critica del passo dei motori dura 8,8 µs.
- **Jitter di rilascio:** 30 µs, ancora stimato.

## 4. Catene end-to-end

- **Catene 1–5:** aggiunta la ricezione del comando sul G0 (tCommRx, 2,36 ms), che prima mancava. La più lunga è la 2: **239,33 ms** su 250, prima 238,36.
- **Catena 6, E-Stop:** **4,54 ms**, prima 2,06. Ora comprende tCommRx e il caso di uno stop trasmesso subito dietro un comando (0,304 ms di UART in più). Nella prova questo caso non è stato osservato; se le due cornici arrivano senza pausa la misura non le distingue.

## 5. Limiti

- Sono massimi osservati, non limiti dimostrati. Valgono per il firmware misurato: se cambia, si rimisura.
- Il massimo di tImuOdo comprende la configurazione riuscita dell'IMU, non un errore sul bus I2C: ogni accesso bloccato costa 2–3 ms in più.
- Solo build Debug; la Release non è stata misurata.
- `exec_us` va dall'inizio alla fine del task e comprende le interferenze, non è il tempo netto di CPU previsto da `log_format.md`. Usato come C è prudente: la RTA conta le interferenze due volte.
- In ogni riga dei CSV `exec_us` e `resp_us` sono massimi separati e possono venire da attivazioni diverse; gli istanti non sono registrati e valgono 0.
- La risposta di tCommRx parte dall'avviso della UART e non comprende la latenza di quell'interrupt.
- Il ritardo di TIM17 si osserva solo in cinque punti fissi rispetto al tick: può essere sottostimato.
- Nei CSV la deadline di tCommRx (15 000 µs) è stata fissata dopo la prova; le misure sono quelle lette dalla scheda.
- L'orario esatto della prova non è stato registrato, quindi manca nei nomi dei file.
- I CSV non vanno passati a `--import-csv`: tCommRx tornerebbe a una sola attivazione per cornice.

## 6. Verifica

```text
python3 tools/rtsa_schedulability/analyze_schedulability.py
cd tools/rtsa_schedulability && python3 test_schedulability.py -v
```

Esito: PASS, test 12/12. Un test confronta WCET e WCRT dei sei task nel modello con i massimi dei CSV; TIM17 e blocco vengono dalle righe di commento degli stessi file.
