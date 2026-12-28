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
  - comandi scaduti (contatore dei comandi fermo per 1 s; 250 ms dal 17/12, sez. 8): duty a zero; prima del primo comando i motori restano fermi;
  - encoder: conteggi del periodo con avanti positivo e velocità in conteggi/s su una finestra variabile di 1–10 periodi (almeno 20 conteggi).
- Ruota sinistra (motore B, canale B): PWM su TIM16 a 1,28 kHz, PHASE_B basso = avanti.
- Ruota destra (motore A, canale A): sulla nostra scheda motori il canale A non avvia la ruota con PWM sotto il 100% (prove dell'11/12: il difetto segue il canale, non il motore; sulla scheda di un altro gruppo il canale A funziona). Si usa il PHASE modulato: PWM_A fisso a 49957 su 49960 e PHASE_A commutato dall'interrupt di TIM17 (a 10 kHz nelle prove fino al 17/12, a 1,25 kHz dal 21/12, sez. 10), con duty di PHASE = (1 + d)/2 tra 5% e 95%. Tensione media sul motore = (2 · duty di PHASE − 1) · VBAT. A comando zero PWM_A a 0, TIM17 fermo e PHASE_A basso.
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

## 7. Ricontrollo del 17 dicembre 2026

Ultimo firmware di g0/driver (commit 09380a9, build Debug 0 errori e 0 warning), stesso banco del 14/12 (ruote sollevate, VBAT 6,0 V con limite 1 A). Duty e contatore dei comandi scritti via SWD; velocità calcolata dai contatori di TIM2 e TIM3 letti a inizio e fine passo, dopo 1 s di assestamento; linea EN/FAULT (PA15) letta a ogni comando.

Verso e zona morta, confronto con il 14/12:

| Prova | 14/12 | 17/12 | Esito |
|---|---|---|---|
| Destra ±0,5 (3 s per passo) | +700 / −700 conteggi/s | +716 / −702 conteggi/s | PASS |
| Sinistra ±0,5 (3 s per passo) | +667 / −700 conteggi/s | +661 / −668 conteggi/s | PASS |
| Destra: partenza in salita / ultimo duty in moto in discesa | 0,30 (350) / 0,15 (120) | 0,30 (371) / 0,15 (120) | PASS |
| Sinistra: partenza in salita / ultimo duty in moto in discesa | 0,30 (314) / 0,15 (90) | 0,25 (259) / 0,15 (91) | PASS |
| EN/FAULT del driver | mai bassa | mai bassa | PASS |

Oltre la zona morta circa 17 conteggi/s per punto di duty su tutte e due le ruote (destra 371 → 717 tra 0,30 e 0,50, sinistra 340 → 657).

Prova di calore, 10 minuti di fila a +0,5 per ruota, velocità ogni 30 s:

| Ruota | Velocità a 30 s | Velocità a 10 min | Corrente a fine prova | Driver e motore a fine prova | EN/FAULT |
|---|---:|---:|---:|---|---|
| Destra (canale A, PHASE modulato) | 727 conteggi/s | 753 conteggi/s (stabile da 3 min) | 0,073 A | tiepidi | mai bassa |
| Sinistra (canale B, PWM) | 658 conteggi/s | 739 conteggi/s (stabile da 7 min) | 0,068 A | tiepidi | mai bassa |

- La velocità sale nei primi minuti (riduttore che si scalda) e poi resta stabile; nessun calo durante la prova.
- Con il PHASE modulato la corrente a fine prova è circa il 7% più alta; al tatto nessuna differenza di temperatura tra i due canali.

Scheda motori a scheda spenta, con il multimetro dalle saldature dei connettori (cavi dei motori staccati):
- prova diodo sulle uscite: verso massa canale A 0,521 / 0,524 V, canale B 0,525 / 0,525 V; verso VBAT canale A 0,471 / 0,471 V, canale B 0,470 / 0,471 V; nei versi opposti e tra le due uscite OL su entrambi;
- R15 / R16 (PHASE e PWM del canale A) 331,2 / 332 Ω, R17 / R18 (canale B) 332 / 331 Ω; resistenze di misura della corrente R21–R24 integre;
- nessuna differenza tra i due canali: il difetto del canale A non è in un componente esterno al driver.

Velocità alta, ruote sollevate, VBAT 6,0 V (limite 1 A, mai raggiunto, tensione stabile); partenza con rampa da 0 al duty in 1 s, velocità media tra 3 s e 15 s; corrente letta sull'alimentatore:

| Duty | Destra (conteggi/s) | Sinistra (conteggi/s) | Corrente destra | Corrente sinistra | EN/FAULT |
|---:|---:|---:|---:|---:|---|
| 0,6 | 878 | 848 (partenza a gradino) | 0,086–0,088 A | 0,090 A | mai bassa |
| 0,7 | 1054 | 1026 | 0,100 A | 0,100–0,110 A | mai bassa |
| 0,8 | 1242 | 1199 | 0,110 A | 0,113–0,115 A | mai bassa |
| 0,9 | 1415 (0,265 m/s) | 1377 (0,258 m/s) | 0,123 A | 0,123 A | mai bassa |

- Con 1092 conteggi/giro e ruote da 65 mm, 0,25 m/s sono circa 1337 conteggi/s: a duty 0,9 e ruote sollevate il margine è circa 6% a destra e 3% a sinistra. A terra, il 23 dicembre, a duty 0,9 il rover arriva a 0,218–0,230 m/s con 5 pile e a 0,151–0,153 m/s in avanti con 4 (`edc/README.md`).
- Canale A con partenza a gradino da ferma a duty 0,6: EN/FAULT bassa in 8 campioni nel primo secondo (tra 0,08 e 1,1 s), poi mai più; la ruota accelera comunque (873 conteggi/s). Con la rampa di 1 s a 0,6, 0,7, 0,8 e 0,9 non succede; sul canale B la partenza a gradino a 0,6 non la provoca. A ruota ferma, con il PHASE modulato a tensione piena alternata, lo spunto di corrente fa intervenire la protezione del driver per brevi istanti: sul canale A il duty va fatto salire con una rampa.

Corrente a duty basso, ruote ferme (sotto la soglia di partenza), 15 s per passo:

| Duty | Destra (PHASE modulato) | Sinistra (PWM) | EN/FAULT |
|---:|---:|---:|---|
| 0,10 | 0,043 A | 0,006–0,008 A | mai bassa |
| 0,15 | 0,050 A | 0,018–0,020 A | mai bassa |
| 0,20 | 0,060 A | 0,033–0,035 A | mai bassa |

Con la ruota ferma il canale modulato assorbe dall'alimentatore circa 0,03–0,04 A in più; la corrente che oscilla tra driver e motore non passa tutta dall'alimentatore, quindi il confronto termico resta quello della prova di 10 minuti (driver tiepido su entrambi i canali).

Conteggi per giro, ruote girate a mano con il G0 acceso e i motori senza tensione:
- destra: 21 866 conteggi in 20 giri, 1093,3 per giro;
- sinistra: 22 978 conteggi in 21 giri, 1094,2 per giro;
- entrambe entro lo 0,2% da 1092 (scarto dovuto al riposizionamento a mano del segno sulla ruota).

## 8. Correzioni della revisione della PR #24 (17 dicembre 2026)

Modifiche al modello g0_motor_driver (codice rigenerato con Embedded Coder) e al firmware:
- scadenza dei comandi a 250 ms (25 periodi da 10 ms) invece di 1 s; il valore viene da ROVER_TIMEOUT_G0_WATCHDOG_MS in rover_params.h, letto dallo script del modello;
- canale A modulato disattivabile: nuovo ingresso a_modulato del modello, impostato dal firmware con G0_CANALE_A_MODULATO (1 sulla nostra scheda, 0 su una scheda sana: PWM su TIM1 e PHASE_A per il verso, come il canale B); nuova uscita ph_a. Il PWM normale sul canale A è verificato solo in SIL (periodi 100..159 e terzo caso della prova del limite): sulla nostra scheda il canale A non funziona sotto il 100%, va provato su una scheda sana;
- limite sul canale A modulato: il duty applicato resta entro 0,4 da quello che corrisponde alla velocità misurata della ruota (1570 conteggi/s per duty 1), in salita e in discesa. Da ferma la ruota parte al massimo a 0,4 e il limite segue la velocità; limita la corrente in partenza, in inversione e in frenata, e passano interi solo i gradini entro 0,4 dalla velocità attuale (anche quelli verso il basso sono limitati); un comando sotto 0,01 lascia la ruota libera come prima. Il limite si basa sull'encoder destro: con l'encoder guasto (velocità sempre zero) la ruota destra non supera 0,4;
- carichi simulati dei task spenti (G0_CARICO_SIMULATO = 0): i tempi del riepilogo sono quelli del lavoro vero (tMotor 75 us, tImuOdo 646 us).

Verifiche al computer: build Debug 0 errori e 0 warning; SIL g0_motor_driver 300/300, duty NaN 2/2, nuova prova del limite del canale A 3/3; SIL g0_imu 150/150, g0_deadline_check 40/40, g0_filtro_test 201/201; nessuna violazione MISRA. Nella sequenza SIL i duty sono ora limitati a ±0,6 nel tratto finale, così la scadenza dei comandi si vede da sola (periodo 195, 25 periodi dopo l'ultimo comando) invece di coincidere con il caso di duty non valido.

Scelta del salto massimo da ferma. Con un primo valore di 0,5, la partenza della ruota destra da ferma a 0,6 è stata limitata a 0,5 come previsto, ma la ruota non è partita in 3 s ed EN/FAULT era bassa in 12 campioni su 25. Partenze da ferma della ruota destra, 5 per duty, 1,5 s ciascuna (velocità media in conteggi/s / campioni con EN/FAULT bassa):

| Duty | 1 | 2 | 3 | 4 | 5 |
|---:|---:|---:|---:|---:|---:|
| 0,30 | 354 / 0 | 371 / 0 | 377 / 0 | 362 / 0 | 368 / 0 |
| 0,35 | 444 / 0 | 444 / 0 | 447 / 0 | 443 / 0 | 449 / 0 |
| 0,40 | 531 / 0 | 531 / 0 | 531 / 0 | 534 / 0 | 533 / 0 |
| 0,45 | 599 / 0 | 607 / 0 | 601 / 0 | 604 / 0 | 603 / 0 |
| 0,50 | 680 / 1 | 681 / 1 | 676 / 0 | 680 / 1 | 696 / 0 |

Fino a 0,45 la protezione non interviene mai, a 0,5 in 3 partenze su 5: il salto massimo è stato portato a 0,4.

Prove sul kit con il limite a 0,4, stesso banco (ruote sollevate, VBAT 6,0 V, limite 1 A); il duty applicato al canale A è ricavato dal registro CCR1 di TIM17 (duty = 2 · CCR1 / 6400 − 1), letto insieme agli encoder circa ogni 0,13 s:

| Prova | Atteso | Misurato | Esito |
|---|---|---|---|
| Destra da ferma a 0,6 | partenza limitata, nessun intervento della protezione | duty applicato 0,40 al primo campione, 0,60 dal secondo (0,14 s); 874 conteggi/s; EN/FAULT mai bassa | PASS |
| Destra da ferma a 0,9 | come sopra | 0,41, poi 0,90 dal secondo campione; 1384–1395 conteggi/s; EN/FAULT mai bassa | PASS |
| Sinistra da ferma a 0,6 (canale B, riferimento) | nessun intervento | 822–832 conteggi/s; EN/FAULT mai bassa | PASS |
| Destra da 0,4 in moto a 0,8 | limitato a circa 0,76 (558/1570 + 0,4) per qualche periodo, poi 0,8 | 558 conteggi/s a 0,4; duty applicato 0,80 alla prima lettura dopo il gradino (circa 0,1 s dopo: con una lettura ogni 0,13 s la limitazione dei primi periodi non si vede); 1234 conteggi/s; EN/FAULT mai bassa | PASS |
| Scadenza dei comandi | PWM a zero circa 250 ms dopo l'ultimo comando | PWM ancora attivi a 0,195 s, CCR di TIM16 a zero e TIM17 fermo a 0,282 s | PASS |

Durante tutte le prove: nessuna deadline mancata, fail_silent = 0, reset_iwdg = 0.

## 9. Conformità MISRA del codice generato (20 dicembre 2026)

Le specifiche (sez. 4.0, decisione del 20/12) chiedono la conformità a MISRA C:2012 anche del codice generato, con deroghe solo alle regole advisory. Prima delle modifiche cppcheck segnalava 38 righe sui quattro modelli del G0: 19 in g0_motor_driver.c, 8 in g0_imu.c, 6 in g0_deadline_check.c, 5 in g0_filtro_test.c.

| Regola | Dove | Causa | Correzione |
|---|---|---|---|
| 10.4 (required) | g0_motor_driver, g0_imu, g0_deadline_check | confronti tra contatori senza segno e costanti con segno (es. `eta < 25`) | `CastingMode = Standards` in `g0_codegen_config.m` |
| 12.1 (advisory) | g0_motor_driver, g0_deadline_check | parentesi implicite nelle espressioni | `ParenthesesLevel = Maximum` |
| 15.7 (required) | tutti tranne g0_deadline_check | `else if` senza `else` finale | stesse impostazioni |
| 17.7 (required) | g0_motor_driver | `memcpy` generato da `typecast` nel controllo dei duty non validi, valore di ritorno non usato | controllo riscritto come `abs(duty) <= 1` in forma positiva: falso per NaN e infiniti, senza `typecast` |
| 7.3 (required) | g0_motor_driver | falso positivo di cppcheck sulla variabile `dl` (la regola riguarda il suffisso `l` delle costanti) | variabili rinominate `d_dx`, `d_sx` nel modello |
| 8.7 (advisory) | tutti | funzioni e variabili di interfaccia del modello, usate da `app_freertos.c` | deroga scritta in `firmware/stm32_g0/EmbeddedCoder/README.md` |

Dopo la rigenerazione resta solo la 8.7. La prova SIL dei duty non validi copre ora anche +inf e -inf su ogni ruota.

Verifiche: SIL g0_motor_driver 300/300, duty NaN/inf 6/6, limite del canale A 3/3; SIL g0_imu 150/150; SIL g0_deadline_check 40/40; SIL g0_filtro_test 201/201; tests/unit 30/30; tests/unit/g4 0 fallite; build Debug 0 errori e 0 warning (text 60160 B, data 96 B, bss 17416 B).

Nella stessa revisione: la scadenza dei comandi usa ROVER_TIMEOUT_G0_CMD_MS (app_freertos.c e build_g0_motor_driver.m), e i commenti che parlavano di 1 s sono corretti a 250 ms.

## 10. Due ruote insieme e frequenza del PHASE (21 dicembre 2026)

Banco: ruote sollevate, VBAT 6,0 V da alimentatore con limite 1 A. Nelle prove precedenti velocità ed EN/FAULT erano state misurate con una ruota alla volta. Velocità in conteggi/s; EN/FAULT letta via SWD a ogni comando (circa ogni 0,13 s).

### Il problema a 10 kHz

| Prova | Misurato |
|---|---|
| Una ruota alla volta, ±0,5 | destra −705 / +710, sinistra −688 / +670; EN/FAULT mai bassa (0/112) |
| Insieme in avanti a 0,4, filo dell'alimentatore sostituito, 3 partenze | nessuna ruota parte; EN/FAULT bassa 18, 13 e 13 letture su 24 |
| Come sopra, firmware del 17/12 (d247cdc), 3 partenze | destra mai partita; EN/FAULT bassa 13, 14 e 14 su 24 |
| Quattro combinazioni di verso a 0,4, due volte | risultato variabile: la stessa combinazione una volta parte e una volta no |
| Insieme in avanti, rampe di 1 s fino a 0,8, 3 volte | destra mai partita |
| Firmware originale ST, 4 partenze insieme | a regime circa 520 su tutte e due; canale B sempre a duty 0,42–0,43, canale A 0,50, 0,89 e 0,58; nella quarta la destra si ferma con PWM tra 0,80 e 1,00; EN/FAULT bassa 11 su 253 |

- Alimentatore stabile a 6,0 V, al massimo 0,11 A durante il blocco: il limite di corrente non interviene.
- Le modifiche del firmware dopo il 17/12 non c'entrano. Il canale A della scheda è instabile anche con il firmware ST; il PHASE modulato a 10 kHz peggiorava il comportamento.

### Scelta della frequenza

Prescaler di TIM17 cambiato dal debugger, due ruote insieme in avanti, 1 s a 0,4 e 2 s a 0,8, due passaggi per frequenza. Velocità a 0,8:

| Frequenza | Destra | Sinistra | EN/FAULT bassa |
|---:|---:|---:|---:|
| 5 kHz | 696 / 806 | 1163 / 1187 | 1/48 |
| 2,5 kHz | 820 / 876 | 1172 / 1181 | 0/48 |
| 1,25 kHz | 1149 / 1180 | 1180 / 1178 | 0/48 |
| 0,625 kHz | 1183 / 1189 | 1171 / 1170 | 0/48 |

A 10 kHz, in una prova separata a 0,4, la destra non è partita in 8 partenze su 8 (3 insieme, 5 con la sinistra in ritardo di 0,5 s); a 5 e a 2,5 kHz è partita 3 volte su 3.

Scelta: **1,25 kHz**, prescaler di TIM17 = 7 in CubeMX; periodo (6400) e modello del driver invariati. Gli interrupt di TIM17 scendono da 20 000 a 2 500 al secondo. A 0,625 kHz la sequenza completa passa lo stesso: resta come riserva.

### Prova di calore a 1,25 kHz

Due ruote insieme in avanti a 0,5 per 10 minuti, firmware con la frequenza nuova:

| Grandezza | Misurato |
|---|---|
| Destra | 682–720 conteggi/s, 715 a fine prova |
| Sinistra | 662–694 conteggi/s, 694 a fine prova |
| EN/FAULT bassa | 12 letture su 4686 (0,26%), senza arresti |
| Corrente dall'alimentatore | 0,187 A all'inizio, 0,175–0,188 A a metà, 0,168–0,180 A alla fine |
| Driver e motori | temperatura normale al tatto |

Il difetto del canale A resta sulla scheda: la frequenza più bassa lo aggira a ruote sollevate, a terra va verificato.

## 11. Prove a gradino sul banco (21 dicembre 2026)

Sequenza g0_ident_seq (tools/g0_ident) sulle due ruote insieme, PHASE a 1,25 kHz: 1950 campioni, conteggi saturati 0, periodi con duty limitato 0. Dati in `edc/20261221_1217_g0_motor_step_openloop_6v.csv`. La corsa è stata fatta con il firmware 3cc3e71 e il prescaler impostato dal debugger allo stesso valore poi messo in CubeMX.

Con `tools/motor_id/identify.py` (velocità dagli encoder), 10 gradini riconosciuti per ruota:

| Ruota | K, gradini in moto [rad/s/%] | τ al 63% [s] | τ da adattamento [s] |
|---|---:|---:|---:|
| Sinistra | 0,0953 | 0,052 | 0,056 |
| Destra | 0,0947 | 0,051 | 0,057 |

Primo ordine adattato sui conteggi cumulativi, 8 gradini in moto per ruota:

| Ruota | K medio (min–max) [conteggi/s per duty 1] | τ medio (min–max) [s] | Adattamento |
|---|---:|---:|---:|
| Sinistra | 1665 (1590–1740) | 0,070 (0,047–0,090) | 99,0–99,9% |
| Destra | 1640 (1390–1900) | 0,094 (0,069–0,124) | 97,8–99,7% |

- Il primo ordine basta (criterio: adattamento di almeno il 90%). K coincide tra i due metodi (1640 conteggi/s per duty 1 = 0,0944 rad/s/%); τ dipende dal metodo, tra 0,05 e 0,09 s.
- La destra è meno regolare della sinistra: K varia di più da un gradino all'altro.
- Una sola corsa per frequenza, a ruote sollevate: i valori a terra di K, τ e zona morta sono in `edc/README.md`.

## 12. Gradini, zona morta e velocità a 0,9 sul banco (22 dicembre 2026)

Firmware de95466, sola scheda motori, VBAT 6,0 V, ruote sollevate e insieme, PHASE a 1,25 kHz. Quattro corse complete da 1950 campioni, conteggi saturati 0, periodi con duty limitato 0. Dati in `edc/20261222_*`.

| Gradini (`identify.py`) | Sinistra | Destra |
|---|---:|---:|
| K, gradini in moto [rad/s/%] | 0,0877 | 0,0876 |
| τ al 63% [s] | 0,044 | 0,046 |
| τ da adattamento [s] | 0,053 | 0,051 |

| Zona morta (`zona_morta.py`) | Sinistra, corse 1 / 2 | Destra, corse 1 / 2 |
|---|---:|---:|
| Partenza in avanti | 0,35 / 0,30 | 0,30 / 0,25 |
| Partenza indietro | 0,30 / 0,30 | 0,30 / 0,30 |
| Arresto, nei due versi | 0,15 / 0,15 | 0,15 / 0,15 |

| Duty 0,9 | Sinistra | Destra |
|---|---:|---:|
| Avanti | 1297 conteggi/s (0,243 m/s) | 1317 (0,246 m/s) |
| Indietro | 1290 (0,241 m/s) | 1303 (0,244 m/s) |

- Con le due ruote insieme 0,25 m/s (1337 conteggi/s) non si raggiungono nemmeno a ruote sollevate.
- K è circa l'8% più basso della corsa del 21 dicembre: causa non accertata. La batteria nel CSV è una sola lettura per livello e varia tra 5,4 e 6,1 V in tutte e due le corse: non basta per confrontare la tensione sotto carico.
- EN/FAULT (PA15) non è letto dal firmware e queste corse non lo registrano: non si può escludere qualche intervento della protezione.
- Duty da 0,6 a zero: 4,7–4,9 mm fino all'arresto.
- SW1 durante una corsa (zona morta, duty -0,30): ruote ferme, corsa interrotta.
- SW2, a motori spenti: 1, 2, 3 e 4 pressioni ravvicinate contate giuste; con 4 non parte nessuna corsa.

## 13. K e τ con tfest (22 dicembre 2026)

Script `models/matlab_stateflow/g0/run_g0_identificazione.m` (MATLAB R2025b, System Identification Toolbox) sulle corse delle sezioni 11 e 12. Per ogni gradino tra due livelli in moto dello stesso verso, `tfest` stima K/(s(τs + 1)) sui conteggi cumulativi, tolta la velocità misurata nei 0,6 s prima del gradino. Tre corse, 44 gradini. Banco, 6,0 V, ruote sollevate.

| Ruota e verso | K medio (min–max) [rad/s per duty 1] | τ medio (min–max) [s] | Adattamento minimo |
|---|---:|---:|---:|
| Sinistra, avanti | 9,26 (8,84–9,86) | 0,063 (0,048–0,091) | 98,7% |
| Sinistra, indietro | 9,06 (8,43–9,68) | 0,057 (0,045–0,068) | 99,3% |
| Destra, avanti | 8,82 (7,96–10,58) | 0,070 (0,040–0,153) | 97,5% |
| Destra, indietro | 9,46 (8,54–10,63) | 0,062 (0,039–0,083) | 98,3% |

- Adattamento di almeno il 97,5% su tutti i gradini (criterio: 90%); scarto massimo 6,5 conteggi. Il criterio da solo non basta per τ, perché sui conteggi cumulativi pesa soprattutto la velocità a regime: con τ bloccato a 0,3 s e K libero, 3 gradini su 44 superano ancora il 90%.
- τ dipende da come si tratta la velocità iniziale. Qui è fissata a quella misurata; lasciandola libera, K e τ si compensano e alcuni gradini diventano mal condizionati: a destra in avanti la media di τ sale oltre 0,14 s, soprattutto per il gradino da 0,4 a 0,6 del 21/12 (K 2,5 contro 8,4 a regime), mentre la mediana è 0,076 s. Il controllo di velocità va quindi provato su un intervallo largo di τ, fino a 0,20 s.
- Su una corsa simulata con gli stessi livelli e i conteggi interi lo script ritrova K entro lo 0,1% e τ entro 1 ms.
- τ è più lungo quando si accelera verso duty alti, su tutte e due le ruote (causa non accertata):

| Gradini | Numero | τ medio (min–max) [s] |
|---|---:|---:|
| in accelerazione, da 0,7 a 0,9 | 4 | 0,098 (0,066–0,153) |
| in accelerazione, da 0,6 a 0,8 | 8 | 0,072 (0,060–0,086) |
| tutti gli altri | 32 | 0,056 (0,039–0,073) |

Il valore massimo, 0,153 s, è della destra in avanti da 0,7 a 0,9; `identify.py` dà 0,158 s. La corsa a 0,9 è una sola e va ripetuta.

Confronto con `tools/motor_id/identify.py` (`--omega-source encoder`) sugli stessi gradini:

| Ruota e verso | K `tfest` | K `identify.py` | τ `tfest` | τ `identify.py` (adattamento) |
|---|---:|---:|---:|---:|
| Sinistra, avanti | 9,26 | 9,29 | 0,063 | 0,057 |
| Sinistra, indietro | 9,06 | 9,06 | 0,057 | 0,054 |
| Destra, avanti | 8,82 | 8,91 | 0,070 | 0,064 |
| Destra, indietro | 9,46 | 9,45 | 0,062 | 0,055 |

K coincide entro l'1%; τ con `tfest` è più lungo di 3–7 ms. Rispetto alla seconda tabella della sez. 11, qui la velocità iniziale è fissata a quella misurata: sulla stessa corsa del 21/12 τ cambia meno da un gradino all'altro (0,051–0,071 s a sinistra, 0,057–0,086 a destra).

Velocità a regime di tutti i livelli assestati, zona morta compresa: ω = K · (duty − attrito).

| Ruota e verso | K [rad/s per duty 1] | Attrito [duty] | Livelli |
|---|---:|---:|---:|
| Sinistra, avanti | 9,25 | 0,100 | 31 |
| Sinistra, indietro | 9,20 | 0,089 | 33 |
| Destra, avanti | 9,02 | 0,063 | 33 |
| Destra, indietro | 9,48 | 0,101 | 34 |

Valori validi solo a ruote sollevate.

## 14. Da fare

- Lettura di EN/FAULT nel firmware e segnalazione in 0x40 (G0-12).
- Prove a terra (G0-7): gradini, zona morta e velocità a duty 0,9 fatti il 23 dicembre senza H7 e G4, circa 900 g (`edc/README.md`). Restano la corsa di velocità con 4 pile nuove, le prove con la massa completa e la ripetizione delle corse.
- Compensazione della zona morta nel PID (G0-8).
- Comandi dall'ESP32 al posto delle variabili di prova.
- Controllo di plausibilità dell'encoder (G0-12): duty oltre la zona morta e velocità zero per più periodi = guasto dell'encoder. Serve anche al limite del canale A, che con l'encoder destro guasto tiene la ruota entro 0,4 senza segnalare niente.
- Costante della scadenza: separata da P4 in ROVER_TIMEOUT_G0_CMD_MS e ROVER_TIMEOUT_G0_ALIVE_MS (PR #35); il G0 usa CMD_MS. ROVER_TIMEOUT_G0_WATCHDOG_MS tolta con la #57.
