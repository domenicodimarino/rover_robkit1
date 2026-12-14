# Prove sul kit – driver dei motori e degli encoder (STM32G071)

**Data prova:** 14 dicembre 2026  
**Autore:** Alessandro Scandone (P3 – STM32G0)  
**Branch:** g0/driver  
**Hardware:** STEVAL-ROBKIT1-2 con i due motoriduttori del kit, ruote sollevate; 3,3 V dallo STLINK-V3PWR su J1 pin 2; VBAT da alimentatore da banco 6,0 V con limite di corrente 1 A su J1 pin 1 e 3, massa comune  
**Driver:** STSPIN240 (PWMA = PA8 / TIM1_CH1, PWMB = PD0 / TIM16_CH1, PHASE_A = PB10, PHASE_B = PB11, REF = PD1, STBY/RESET = PD2); encoder A su TIM2, encoder B su TIM3  
**Verifiche al computer:** build Debug 0 errori e 0 warning · SIL g0_motor_driver 300/300 · SIL g0_deadline_check 40/40 · SIL g0_filtro_test 201/201 · tests/unit 24/24 · cppcheck MISRA sul test SIL 0 violazioni

---

## 1. Cosa gira

- Logica del driver nel modello g0_motor_driver (Stateflow e MATLAB Function, codice generato con Embedded Coder), chiamato da tMotor ogni 10 ms:
  - stati Spento → Avvio (un periodo, STBY e REF alti, PWM a zero) → Attivo; senza abilitazione (fail-silent) torna in Spento;
  - duty con segno per ruota (positivo = avanti), saturato a ±0,9, sotto 0,01 motore libero;
  - comandi scaduti (contatore dei comandi fermo per 1 s): duty a zero; prima del primo comando i motori restano fermi;
  - encoder: conteggi del periodo con avanti positivo e velocità in conteggi/s su una finestra variabile di 1–10 periodi (almeno 20 conteggi).
- Ruota sinistra (motore B, canale B): PWM su TIM16 a 1,28 kHz, PHASE_B basso = avanti.
- Ruota destra (motore A, canale A): sulla nostra scheda motori il canale A non avvia la ruota con PWM sotto il 100% (prove dell'11/12: il difetto segue il canale, non il motore; sulla scheda di un altro gruppo il canale A funziona). Si usa il PHASE modulato: PWM_A fisso a 49957 su 49960 e PHASE_A commutato a 10 kHz dall'interrupt di TIM17, con duty di PHASE = (1 + d)/2 tra 5% e 95%. Tensione media sul motore = (2 · duty di PHASE − 1) · VBAT. A comando zero PWM_A a 0, TIM17 fermo e PHASE_A basso.
- Duty scritti via SWD nelle variabili di prova del firmware, insieme al contatore dei comandi; velocità lette dalle uscite del modello.

## 2. Verso di rotazione

3 s per passo; verso controllato a vista.

| Ruota | Duty | Velocità [conteggi/s] | Registri | Verso a vista | Esito |
|---|---:|---:|---|---|---|
| sinistra | +0,5 | +600 | TIM16 CCR1 = 24980, PHASE_B basso | avanti | PASS |
| sinistra | −0,5 | −600 | TIM16 CCR1 = 24980, PHASE_B alto | indietro | PASS |
| destra | +0,5 | +667 | TIM1 CCR1 = 49957, PHASE_A 4800/6400 (75%) | avanti | PASS |
| destra | −0,5 | −667 | TIM1 CCR1 = 49957, PHASE_A 1600/6400 (25%) | indietro | PASS |

Con PHASE_A alto la ruota destra va avanti, come nel firmware ST.

## 3. Zona morta

Duty in salita da 0,10 a 0,50 e poi in discesa, 2 s per passo; velocità a fine passo.

| Duty | Sinistra, salita | Sinistra, discesa | Destra, salita | Destra, discesa |
|---:|---:|---:|---:|---:|
| 0,10 | 0 | 0 | 0 | 0 |
| 0,15 | 0 | 90 | 0 | 120 |
| 0,20 | 0 | 170 | 0 | 210 |
| 0,25 | 0 | 233 | 0 | 275 |
| 0,30 | 314 | 314 | 350 | 367 |
| 0,35 | 383 | 400 | 440 | 440 |
| 0,40 | 460 | 460 | 500 | 525 |
| 0,45 | 525 | 525 | 600 | 600 |
| 0,50 | 625 | – | 700 | – |

- Entrambe le ruote partono da ferme a 0,30 e restano in moto fino a 0,15; tra le due soglie c'è isteresi.
- Oltre la zona morta circa 13–14 conteggi/s per punto di duty; la ruota destra è circa il 10% più veloce.
- Con il PHASE modulato il canale A si comporta come il canale B.

## 4. Fail-silent con SW1

Ruota in moto a +0,4; SW1 premuto (tMotor aggiunge 10 ms di lavoro a ogni job).

| Passo | Atteso | Ruota sinistra | Ruota destra | Esito |
|---|---|---|---|---|
| Rilevamento | 3 deadline mancate di tMotor → fail-silent | M=3, fail_silent=1 | M=3, fail_silent=1 | PASS |
| Tempo di reazione | arresto entro un periodo | stesso ms (344964–344964 ms) | stesso ms (104234–104234 ms) | PASS |
| Driver | STBY e REF bassi, PWM a zero | GPIOD ODR = 0, TIM16 CCR1 = 0 | GPIOD ODR = 0, TIM1 CCR1 = 0, TIM17 fermo, PHASE_A basso | PASS |
| Ruota | ferma | ferma | ferma | PASS |
| Watchdog | nessun reset | reset_iwdg=0 | reset_iwdg=0 | PASS |

Al primo tentativo sulla ruota destra la scheda si è spenta per un attimo (riavvio senza watchdog). L'uscita 3,3 V dello STLINK-V3PWR è risultata accesa e senza protezioni intervenute; il secondo tentativo, identico, è andato a buon fine. Causa probabile: un falso contatto o un calo sull'alimentazione del banco.

## 5. Log seriale (USART2, 115200 baud)

Formato come nelle prove T10/T12: T = periodo min–max in µs, E = esecuzione max in µs, S = stack libero in byte, N = esecuzioni, M = deadline mancate.

Funzionamento normale con il driver attivo:

```text
t=307905 ms timeout_rx=1231 reset_iwdg=0 fail_silent=0 (0-0 ms)
tSafety    T=0-0 E=0 S=380 N=0 M=0
tMotor     T=10000-10000 E=1502 S=800 N=30791 M=0
tCommRx    T=0-0 E=0 S=900 N=0 M=0
tTelemetry T=19985-20015 E=501 S=880 N=15396 M=0
tImuOdo    T=19985-20015 E=2001 S=872 N=15396 M=0
tDiag      T=0-0 E=43045 S=752 N=3079 M=0
```

Fail-silent con la ruota destra in moto:

```text
t=120905 ms timeout_rx=483 reset_iwdg=0 fail_silent=1 (104234-104234 ms)
tSafety    T=0-0 E=0 S=376 N=1 M=0
tMotor     T=10000-10000 E=1501 S=800 N=12091 M=3
tCommRx    T=0-0 E=0 S=900 N=0 M=0
tTelemetry T=19985-20015 E=2 S=888 N=6046 M=2
tImuOdo    T=19985-20015 E=2001 S=872 N=6046 M=2
tDiag      T=0-0 E=42480 S=752 N=1209 M=0
```

## 6. Correzioni dopo le prove

Dopo le prove, dalla revisione del codice (verificate al computer con SIL e build, poi sul kit con il ricontrollo qui sotto):
- con il core fermo nel debugger TIM1 e TIM16 si fermano e le uscite PWM vanno al livello di riposo basso (senza l'interrupt di TIM17 il canale A andrebbe a tensione piena);
- in HardFault, Error_Handler e negli assert di FreeRTOS il driver va in standby per prima cosa;
- duty NaN, infinito o fuori da [-1, 1]: motore fermo (prova SIL dedicata, 2/2);
- allo stop del canale A il PWM_A va a zero subito (aggiornamento forzato di TIM1), prima di fermare il PHASE;
- dopo ogni scrittura di CCR1 di TIM17 il livello di PHASE_A si riallinea al contatore (primo periodo e cambi di duty a metà periodo).

Ricontrollo sul kit con il firmware corretto (2 s per passo):

| Prova | Misurato | Esito |
|---|---|---|
| sinistra ±0,5 | +667 / −700 conteggi/s, ferma a fine passo | PASS |
| destra ±0,5 | +700 / −700 conteggi/s, ferma a fine passo | PASS |
| SW1 con la destra a +0,4 | fail_silent=1, fermo nello stesso ms (75414–75414 ms); STBY e REF bassi, PHASE_A basso, TIM1 CCR1 = 0, TIM17 fermo; nessun riavvio | PASS |

## 7. Da fare

- Identificazione dei motori con prove a gradino (G0-7), compensazione della zona morta nel PID (G0-8).
- Comandi dall'ESP32 al posto delle variabili di prova, con scadenza a 250 ms.
- Conteggi per giro da riconfermare con 20 giri a motore.
