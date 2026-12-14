# Prove sul kit – T10 e T12 (STM32G071, scheda motori)

**Data prova:** 10 dicembre 2026  
**Autore:** Alessandro Scandone (P3 – STM32G0)  
**Branch:** g0/task (commit 77b857c)  
**Hardware:** STEVAL-ROBKIT1-2 (STM32G071CBT6 Cortex-M0+ @ 64 MHz), FreeRTOS 10.3.1 CMSIS-RTOS v2 @ 1000 Hz, tempi misurati con TIM14 a 1 MHz, riepilogo su USART2 @ 115200 baud (porta seriale virtuale dello ST-LINK)  
**Alimentazione:** solo 3,3 V dall'uscita OUT dello STLINK-V3PWR su J1 pin 2 (massa su J1 pin 12); VBAT non collegata, motori senza tensione  
**Verifiche al computer:** build Debug 0 errori e 0 warning · SIL g0_filtro_test 201/201 · SIL g0_deadline_check 40/40 · tests/unit 24/24 · cppcheck MISRA sul codice generato 0 violazioni

---

## 1. Cosa gira

- 6 task come da specifiche (sez. 4.8); al posto degli algoritmi un'attesa attiva della durata prevista (tMotor 1,5 ms, tImuOdo 2 ms, tTelemetry 0,5 ms).
- Precedenza tImuOdo → tTelemetry con notifica: la telemetria parte solo a calcolo finito, nello stesso ciclo.
- Controllo delle deadline con il modello Stateflow g0_deadline_check (codice generato, un'istanza per tMotor, tImuOdo e tTelemetry): alla terza deadline mancata di fila il G0 va in fail-silent; tSafety mette PD2 (STBY/RESET dello STSPIN240) basso e il PWM di TIM1 e TIM16 a zero, e la telemetria non trasmette più.
- IWDG a circa 200 ms, rinfrescato da tDiag solo se tMotor, tImuOdo e tTelemetry hanno girato nell'ultimo intervallo.
- Prova di guasto: con SW1 premuto tMotor aggiunge 10 ms di lavoro a ogni job.

## 2. Funzionamento normale (T10)

Riepilogo dopo 72 s, senza toccare niente:

| Task | Periodo atteso [ms] | Periodo min–max [ms] | Esecuzione max [ms] | Stack libero [byte] | Deadline mancate | Esito |
|---|---:|---:|---:|---:|---:|---|
| tSafety | a evento | – | – | 380 / 512 | 0 | PASS |
| tMotor | 10 | 10,000–10,000 | 1,502 | 880 / 1024 | 0 | PASS |
| tCommRx | a evento | – | – | 900 / 1024 | 0 | PASS |
| tTelemetry | 20 (dopo tImuOdo) | 19,985–20,015 | 0,501 | 888 / 1024 | 0 | PASS |
| tImuOdo | 20 | 19,985–20,015 | 2,001 | 872 / 1024 | 0 | PASS |
| tDiag | 100 | – | 42,5 (stampa del riepilogo) | 776 / 1536 | – | PASS |

- Scostamento massimo dei periodi: 0,08% (criterio ±1%).
- Nessun reset del watchdog (reset_iwdg=0) in oltre 100 s.
- Stack: minimo libero dall'avvio (osThreadGetStackSpace); il più carico è tDiag (circa metà usata, per il buffer di stampa), gli altri sotto il 27%.
- tDiag ha l'esecuzione più lunga perché stampa il riepilogo su UART in modo bloccante; è il task a priorità più bassa e non ritarda gli altri.

## 3. Prova di guasto: deadline mancate e fail-silent (T12)

| Passo | Atteso | Misurato | Esito |
|---|---|---|---|
| Riposo | fail_silent=0, nessuna deadline mancata | fail_silent=0, M=0 per tutti | PASS |
| SW1 premuto | 3 deadline mancate di fila di tMotor → fail-silent | tMotor M=3, fail_silent=1 | PASS |
| Tempo di reazione | arresto entro un periodo (10 ms) | rilevamento e azione nello stesso ms (103624–103624 ms) | PASS |
| Driver dei motori | PD2 basso, PWM a zero | letti via SWD a scheda in funzione: GPIOD ODR = 0, TIM1 CCR1 = 0, TIM16 CCR1 = 0 | PASS |
| Telemetria | non trasmette più | tTelemetry esegue in 2 µs invece di 500 µs | PASS |
| SW1 rilasciato | resta in fail-silent fino al reset | fail_silent=1 anche dopo il rilascio | PASS |
| Watchdog | nessun reset | reset_iwdg=0 | PASS |

- tImuOdo e tTelemetry segnano una deadline mancata ciascuno: durante i tre job lunghi tMotor, a priorità più alta, occupa la CPU e un job di tImuOdo finisce in ritardo. Resta un caso isolato, lontano dalla soglia di 3 di fila.
- SW1 ha il pull-up R46: premuto porta PA5 a massa. La prima versione leggeva la polarità opposta e il fail-silent scattava da solo 34 ms dopo l'avvio (3 deadline mancate di tMotor, azione nello stesso ms); corretta nel commit 77b857c.

## 4. Log seriale (USART2, 115200 baud)

Formato: T = periodo min–max in µs, E = esecuzione max in µs, S = stack libero in byte, N = esecuzioni, M = deadline mancate. Fra parentesi il tick di rilevamento del fail-silent e quello dell'azione di tSafety.

Funzionamento normale:

```text
t=71905 ms timeout_rx=287 reset_iwdg=0 fail_silent=0 (0-0 ms)
tSafety    T=0-0 E=0 S=380 N=0 M=0
tMotor     T=10000-10000 E=1502 S=880 N=7191 M=0
tCommRx    T=0-0 E=0 S=900 N=0 M=0
tTelemetry T=19985-20015 E=501 S=888 N=3596 M=0
tImuOdo    T=19985-20015 E=2001 S=872 N=3596 M=0
tDiag      T=0-0 E=42523 S=776 N=719 M=0
```

Prima e dopo la pressione di SW1:

```text
t=102905 ms timeout_rx=411 reset_iwdg=0 fail_silent=0 (0-0 ms)
tSafety    T=0-0 E=0 S=380 N=0 M=0
tMotor     T=10000-10000 E=1502 S=880 N=10291 M=0
tCommRx    T=0-0 E=0 S=900 N=0 M=0
tTelemetry T=19985-20015 E=501 S=888 N=5146 M=0
tImuOdo    T=19985-20015 E=2001 S=872 N=5146 M=0
tDiag      T=0-0 E=42783 S=776 N=1029 M=0
t=103905 ms timeout_rx=415 reset_iwdg=0 fail_silent=1 (103624-103624 ms)
...
t=105905 ms timeout_rx=423 reset_iwdg=0 fail_silent=1 (103624-103624 ms)
tSafety    T=0-0 E=0 S=376 N=1 M=0
tMotor     T=10000-10000 E=1501 S=832 N=10591 M=3
tCommRx    T=0-0 E=0 S=900 N=0 M=0
tTelemetry T=19985-20015 E=2 S=888 N=5296 M=1
tImuOdo    T=19985-20015 E=2001 S=872 N=5296 M=1
tDiag      T=0-0 E=42480 S=776 N=1059 M=0
```

## 5. Watchdog, timeout dei comandi e stato all'avvio

Sul G0 ci sono due tempi diversi da non confondere:

| | Watchdog hardware (IWDG) | Timeout dei comandi dell'ESP32 |
|---|---|---|
| Valore | 200 ms | 250 ms |
| Dove è definito | configurazione dell'IWDG nel .ioc (iwdg.c) | ROVER_TIMEOUT_G0_WATCHDOG_MS in rover_params.h, usato come G0_COMM_TIMEOUT_MS in app_freertos.c |
| A cosa serve | riportare in funzione la scheda se CPU o scheduler si bloccano | fermare i motori se l'ESP32 smette di mandare comandi (specifiche: "il G0, se non riceve niente dall'ESP32 per 250 ms, ferma i motori da solo") |
| Cosa succede | reset della scheda | motori fermi, la scheda continua a funzionare |

Il nome ROVER_TIMEOUT_G0_WATCHDOG_MS fa pensare al watchdog hardware, ma è il timeout dei comandi. La costante è condivisa con gli altri (la usano anche i test del G4), quindi non la cambio in questa PR: propongo di rinominarla in ROVER_TIMEOUT_G0_CMD_MS con una modifica a parte.

### 5.1 Watchdog hardware (IWDG)

- **Tempo:** LSI a 32 kHz, prescaler 32 (1 kHz), reload 199: 200 ms nominali. L'LSI ha una tolleranza di ±5% (datasheet STM32G071), quindi il timeout reale sta fra circa 190 e 211 ms.
- **Chi lo rinfresca:** tDiag, il task periodico a priorità più bassa (100 ms), all'inizio di ogni job. Lo rinfresca solo se nell'ultimo intervallo di 100 ms hanno girato tMotor, tImuOdo e tTelemetry (G0_ALIVE_MASK); altrimenti salta il rinfresco.
- **Perché tDiag e non tSafety:** se un task ad alta priorità occupa la CPU, tDiag non gira e il watchdog interviene. tSafety ha la priorità più alta e continuerebbe a girare anche in quel caso, nascondendo il blocco.
- **Margine:** fra due rinfreschi passano 100 ms più il ritardo dovuto ai task a priorità più alta (pochi ms), contro un timeout di almeno 190 ms. Se invece un rinfresco salta, il successivo arriva circa 200 ms dopo l'ultimo, cioè oltre il timeout minimo: un solo controllo fallito porta in pratica al reset.
- **Cosa copre:** blocco della CPU o dello scheduler, task critici che non girano più (fame di CPU, blocco su una risorsa), hook di stack overflow e malloc fallita (mettono i motori fermi, si fermano e aspettano il reset).
- **Cosa non copre:**
  - non controlla che i task facciano la cosa giusta, solo che girino (controllo di vita, non di correttezza);
  - le deadline mancate non bloccano il rinfresco: le gestisce il controllo delle deadline, che dopo 3 mancate di fila porta al fail-silent attraverso tSafety (sez. 3);
  - non è una protezione al ciclo di controllo: 200 ms sono circa 20 periodi di tMotor (10 ms). Serve a ripartire dopo un blocco; la reazione veloce è quella del fail-silent.
- **Debug:** con il core fermo nel debugger l'IWDG è congelato (__HAL_DBGMCU_FREEZE_IWDG), così un breakpoint non resetta la scheda. Al riavvio il riepilogo segnala con reset_iwdg=1 se l'ultimo reset è stato del watchdog.
- **Errata ES0418:** l'LSI può diventare instabile quando alimenta l'RTC o il clock security system sull'LSE; sul G0 non usiamo né l'uno né l'altro.

### 5.2 Timeout dei comandi (tCommRx)

- Oggi tCommRx aspetta una notifica con timeout di 250 ms e, se non arriva, conta solo il timeout (timeout_rx nel riepilogo). Il collegamento con l'ESP32 non è ancora attivo, quindi il contatore sale di continuo: è atteso.
- Non entra nella maschera dell'IWDG, ed è giusto così: senza comandi il G0 deve fermare i motori, non resettarsi.
- **Da implementare** insieme al driver dei motori e al collegamento UART con l'ESP32:
  - alla ricezione di un comando valido: rinfrescare il timeout e accettare il setpoint;
  - al timeout, dopo che è arrivato almeno un comando: setpoint a zero e motori fermi con la rampa di frenata, finché non arriva un nuovo comando valido. Non è un fail-silent: la scheda riparte da sola quando il collegamento torna;
  - prima del primo comando i motori restano fermi e il timeout non fa niente;
  - segnalare l'evento nella telemetria.

### 5.3 Stato all'avvio

Dopo il reset, finché il driver dei motori non viene avviato:

- REF (PD1) basso;
- uscite PWM disabilitate: TIM1 e TIM16 configurati ma non avviati (CC1E e MOE a zero), CCR a zero;
- encoder non avviati;
- STBY/RESET (PD2) alto: è il valore iniziale impostato da CubeMX.

Con REF basso e PWM disabilitato i motori non possono muoversi. STBY alto però lascia il driver attivo: quando si scriverà il driver conviene partire con STBY basso e alzarlo solo all'avvio del driver, insieme a REF e al PWM.

## 6. Da fare

- Ripetere la prova con il carico vero (PID, odometria, IMU) quando i modelli saranno integrati.
- Allineare le righe del riepilogo al formato CSV di docs/specs/log_format.md.
- Collegare il timeout dei comandi al fermo motori (sez. 5.2).
- STBY basso all'avvio e alzato dal driver dei motori (sez. 5.3).
- Rivalutare lo stack di tSafety (128 parole, 380 byte liberi su 512 con il carico simulato) quando entrerà la logica vera; il riepilogo seriale riporta già lo stack libero di ogni task.
- Allineare i parametri del G0 nel modello di schedulabilità T13 (tools/rtsa_schedulability/system_model.json) con i task e i tempi di questo firmware, e riportarci il razionale del watchdog di questa sezione.
- Proporre la rinomina di ROVER_TIMEOUT_G0_WATCHDOG_MS in ROVER_TIMEOUT_G0_CMD_MS.
