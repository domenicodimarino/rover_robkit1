# Prove sul kit – Link USART1 tra G0 ed ESP32

**Data prova:** 21 dicembre 2026  
**Autore:** Alessandro Scandone (P3 – STM32G0)  
**Branch:** g0/link-esp32 (c3a4291)  
**Hardware:** STEVAL-ROBKIT1-2 con 3,3 V dallo STLINK-V3PWR; ESP32-S3 alimentato via USB, con il bench dell'arbitro T32-esp (TWAI in loopback, UART reale); motori alimentati a 6,0 V solo nella sezione 4, a ruote sollevate  
**Verifiche al computer:** tests/unit/g0_uart 6502/6502 · SIL g0_comandi 400/400 (+ 6 prove dei tempi) · build Debug 0 errori e 0 warning

---

## 1. Collegamento

| ESP32-S3 | J1 scheda motori | G0 |
|---|---|---|
| GPIO 6 (TX) | 4 | PB7 (USART1_RX) |
| GPIO 7 (RX) | 5 | PB6 (USART1_TX) |
| GND | 10, 11 o 12 | GND |

460800 baud, 8N1. Il bench manda 0x20 ogni 20 ms per 1 s, passa a 0x21 dopo la perdita di H7 e infine ripete lo stop 0x12 ogni 50 ms.

## 2. Ricezione dei comandi

| Prova | Atteso | Misurato | Esito |
|---|---|---|---|
| Comandi per corsa | 74 (50 + 23 + 1) | 74 in 3 corse con il tasto RESET e in 14 su 15 con il riavvio via USB | PASS |
| Passaggio da 0x20 a 0x21 | nessuna scadenza | stato attivo, riferimenti da 150 a 110 mm/s | PASS |
| Stop ripetuto | 20 al secondo | 20 al secondo, riferimenti a zero | PASS |
| Uscita dallo stop | con comandi di nuovo validi | a ogni riavvio dell'ESP32, nessuna cornice scartata | PASS |
| Errore di linea al RESET dell'ESP32 | ricezione che riparte | ripartita ogni volta | PASS |
| Filo di ricezione staccato durante i comandi | comandi scaduti | comandi scaduti, nessun errore di linea in più | PASS |
| Errori di CRC, sequenza e valori | 0 | 0 | PASS |

La prima corsa della serie da 15 conta 81 comandi perché una corsa era già in corso all'inizio della misura.

## 3. Telemetria

| Prova | Atteso | Misurato | Esito |
|---|---|---|---|
| Cornici trasmesse dal G0 | 80 al secondo | 80 al secondo, nessun ciclo saltato | PASS |
| Frame CAN del bench con il G0 attivo | più di 160 | 331–337 | PASS |
| Frame CAN del bench con il G0 in fail-silent | solo comandi e stato dell'ESP32 | 160, 3 volte su 3 | PASS |

Il bench non stampa il contatore delle cornici UART ricevute: la ricezione sull'ESP32 si ricava dalla differenza tra le ultime due righe.

## 4. Stop e scadenza con le ruote in moto

Duty 0,4 su entrambe le ruote, comandato dal debugger per tutta la prova; un campione ogni 0,14 s circa. Velocità prima dello stop: destra 525–575, sinistra 440–480 conteggi/s.

| Prova | Misurato | Esito |
|---|---|---|
| Stop 0x12, 3 volte | driver disattivato, ruote ferme entro circa 0,3 s | PASS |
| ESP32 che smette di trasmettere, 3 volte | scadenza dopo 0,22 s ± 0,15 (attesi 0,25), ruote ferme entro circa 0,3 s | PASS |
| Duty ancora comandato dopo l'arresto | ruote ferme | PASS |
| Ritorno dei comandi validi | ruote di nuovo in moto | PASS |

EN/FAULT mai basso.

## 5. Task

Nessuna deadline mancata e nessun fail-silent non voluto. Durate massime a regime: tMotor 100 us, tCommRx 385 us, tTelemetry 366 us, tImuOdo 798 us. Stack libero minimo: tSafety 376 byte.

## 6. Ancora aperto

- I comandi ricevuti non muovono i motori: i riferimenti saranno usati dal PID, con le rampe di frenata.
- Cornici corrotte (`UART_CRC`, `CAN_CRC`) e singole sequenze duplicate/vecchie (`SEQ_DUP`, `SEQ_OLD`) sono state verificate su hardware reale nella PR `#65` (`tests/integration/results/esp32_fault_injection_t36.md`, sez. 4); resta provato solo al computer il caso del comando congelato (stessa cornice e stessa sequenza ripetuta per oltre `250 ms`).
- 12 cornici integre con un ID non previsto, scartate, comparse una volta sola mentre si spostava la USB dell'ESP32: causa non trovata.
- In 0x40 è segnalato solo il guasto dell'IMU; mancano driver, encoder e tensione del rail.
