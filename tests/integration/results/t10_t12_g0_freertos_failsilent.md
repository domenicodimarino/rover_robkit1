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

## 5. Da fare

- Ripetere la prova con il carico vero (PID, odometria, IMU) quando i modelli saranno integrati.
- Allineare le righe del riepilogo al formato CSV di docs/specs/log_format.md.
