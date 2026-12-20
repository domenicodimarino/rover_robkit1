# Prove sul kit – IMU LSM6DSR (STM32G071)

**Data prova:** 14 dicembre 2026  
**Autore:** Alessandro Scandone (P3 – STM32G0)  
**Branch:** g0/driver  
**Hardware:** STEVAL-ROBKIT1-2, IMU LSM6DSR della scheda motori su I2C2 (SCL = PA11, SDA = PA12, indirizzo 0xD7 con SA0 a VDD); solo 3,3 V dallo STLINK-V3PWR su J1 pin 2, motori senza tensione  
**Verifiche al computer:** build Debug 0 errori e 0 warning · SIL g0_imu 150/150 · SIL g0_motor_driver 300/300 (+ 2/2 duty NaN) · SIL g0_deadline_check 40/40 · SIL g0_filtro_test 201/201 · tests/unit 24/24 · cppcheck MISRA sui test SIL 0 violazioni

---

## 1. Cosa gira

- Driver ST lsm6dsr_reg.c/.h (pacchetto STSW-ROBKIT1), invariato; il firmware fornisce solo le funzioni di lettura e scrittura dei registri su I2C2.
- Configurazione come nel firmware ST: accelerometro e giroscopio a 104 Hz, ±2 g, ±2000 dps, aggiornamento dei registri a blocchi (BDU). Se all'avvio l'IMU non risponde, si ritenta ogni 50 cicli (1 s).
- tImuOdo ogni 20 ms: se il registro di stato segnala dati nuovi di accelerometro e giroscopio, legge i dati grezzi e chiama il modello g0_imu (codice generato).
- Modello g0_imu: conversione in m/s^2 (0,061 mg/LSB) e rad/s (70 mdps/LSB); guasto con 5 letture di fila senza dati (100 ms) o con dati grezzi identici per 25 letture (0,5 s).
- Riepilogo su USART2 ogni secondo: N = letture con dati nuovi, E = cicli senza, G = guasto, a = accelerazione [mm/s^2], w = velocità angolare [mrad/s].

## 2. Funzionamento

| Prova | Atteso | Misurato | Esito |
|---|---|---|---|
| Riconoscimento (WHO_AM_I) e configurazione | IMU pronta all'avvio | letture dal primo secondo | PASS |
| Dati nuovi a ogni ciclo di 20 ms | N +50 al secondo | N +50 al secondo per circa 4 minuti (oltre 12 000 letture) | PASS |
| Cicli senza dati | 0 | E = 1, solo il primo ciclo subito dopo la configurazione | PASS |
| Guasto | assente | G = 0 per tutta la prova | PASS |
| Fermo in piano | circa 9807 mm/s^2 su un asse, velocità angolare circa 0 | a = 69, 908, 10074 mm/s^2; w = 1, −7, −1 mrad/s | PASS |
| tImuOdo | periodo 20 ms, nessuna deadline mancata | T = 19,984–20,016 ms, M = 0; stack libero 568 / 1024 byte | PASS |

Il modulo dell'accelerazione da fermo è circa 10,1 m/s^2 (3% sopra g) e il giroscopio ha uno scostamento sotto 0,5 °/s: valori tipici del sensore senza taratura.

## 3. Assi

Rover mosso a mano; riepilogo una volta al secondo.

| Movimento | Accelerazione | Velocità angolare | Esito |
|---|---|---|---|
| Fermo in piano | z ≈ +10 100 mm/s^2 | ≈ 0 | +z verso l'alto |
| Muso sollevato | y ≈ +3600 mm/s^2 | x > 0 durante il movimento (+250 mrad/s) | +y in avanti |
| Lato sinistro sollevato | x ≈ −4200 mm/s^2 | y > 0 durante il movimento (+359 mrad/s) | +x verso destra |
| Rotazione oraria vista dall'alto | – | z < 0 (fino a −238 mrad/s) | PASS |
| Rotazione antioraria vista dall'alto | – | z > 0 (fino a +434 mrad/s) | PASS |

Assi dell'IMU allineati a quelli del rover: x = destra, y = avanti, z = alto (terna destrorsa). Una rotazione verso sinistra dà velocità angolare z positiva.

## 4. Log seriale (USART2, 115200 baud)

```text
t=4905 ms timeout_rx=19 reset_iwdg=0 fail_silent=0 (0-0 ms)
IMU N=245 E=1 G=0 a=69,908,10074 w=1,-7,-1
tImuOdo    T=19984-20016 E=2001 S=568 N=246 M=0
```

Rotazione antioraria:

```text
IMU N=12095 E=1 G=0 a=-209,-650,10122 w=14,-14,135
IMU N=12145 E=1 G=0 a=-174,-689,10102 w=0,-20,421
IMU N=12245 E=1 G=0 a=-281,-625,10109 w=-64,94,434
```

## 5. Correzioni dopo le prove

Dalla revisione del codice, verificate al computer (build 0 errori e 0 warning, SIL 150/150) e poi sul kit il 17/12 (qui sotto):
- dopo un errore I2C (timeout a metà trasferimento, bus occupato) la periferica I2C2 si reinizializza e l'IMU si riconfigura, al massimo una volta al secondo: senza questo un errore lasciava il bus occupato, ogni lettura aspettava 25 ms e scattavano fail-silent e reset dal watchdog;
- dopo 5 cicli di fila senza dati l'IMU si riconfigura (per esempio se ha perso la configurazione per un calo di tensione);
- inizializzazione completa come nel driver ST: banco dei registri utente, I3C disattivato, auto-incremento, FIFO in bypass;
- il riepilogo conta a parte i cicli senza dati e gli errori I2C: IMU nuove=… senza=… i2c=… G=….

Ricontrollo sul kit il 17 dicembre 2026 con l'ultimo firmware di g0/driver (commit 09380a9), motori fermi:

| Prova | Atteso | Misurato | Esito |
|---|---|---|---|
| Dati nuovi a ogni ciclo di 20 ms | nuove +50 al secondo | nuove +50 al secondo per circa 3 minuti e mezzo (10 145 letture a t = 202,9 s) | PASS |
| Cicli senza dati | 0 dopo l'avvio | senza = 1, solo il primo ciclo dopo la configurazione | PASS |
| Errori I2C | 0 | i2c = 0 | PASS |
| Guasto | assente | G = 0 | PASS |
| Fermo | circa 9807 mm/s^2 su z, velocità angolare circa 0 | a = −238, −1599, 10027 mm/s^2; w = 0, −7, −1 mrad/s | PASS |
| Task | nessuna deadline mancata, nessun reset | M = 0 su tutti i task, reset_iwdg = 0, fail_silent = 0 | PASS |

L'accelerazione su y (circa −1,6 m/s^2) viene dal rover sollevato e inclinato sul banco. Il ripristino dopo un errore I2C sul kit non è stato provato.

## 6. Correzioni della revisione della PR #24 (17 dicembre 2026)

- l'inizializzazione si ferma al primo accesso I2C fallito: con il bus che si blocca durante la configurazione costa un solo timeout (2–3 ms con il tick da 1 ms) invece di fino a otto (16–24 ms), sotto il periodo di 20 ms di tImuOdo;
- prima di reinizializzare I2C2 dopo un errore, il bus viene sbloccato: SCL e SDA come uscite open-drain, impulsi su SCL a 100 kHz finché SDA torna alto (al massimo 9), poi una condizione di STOP.

Verifiche: build 0 errori e 0 warning, SIL g0_imu 150/150. Sul kit, con il firmware nuovo e durante le prove dei motori della sezione 8 di g0_driver_motori_encoder.md: IMU nuove = 4445 a t = 88,9 s (circa 50 al secondo), senza = 1, i2c = 0, G = 0; tImuOdo 646 us di esecuzione, nessuna deadline mancata. Lo sblocco del bus non è stato provato sul kit: un bus bloccato non si riesce a provocare a comando.

## 7. Da fare
- Filtro passa-basso LPF2 dell'accelerometro prima di usare i dati per l'odometria (vibrazioni dei motori, lettura ogni 20 ms).
- Taratura di zero e guadagno se servirà all'odometria o alla sicurezza (G0-12).
- Gestione del guasto dell'IMU nel modello di sicurezza del G0 (G0-12).
