# Prove sul kit – frequenza del PWM dei motori (STM32G071)

**Data prova:** 10 dicembre 2026  
**Autore:** Alessandro Scandone (P3 – STM32G0)  
**Hardware:** STEVAL-ROBKIT1-2 con i due motoriduttori del kit, ruote sollevate; 3,3 V dallo STLINK-V3PWR su J1 pin 2; VBAT da alimentatore da banco 6,0 V con limite di corrente 0,5–1 A su J1 pin 1 e 3, massa comune  
**Driver:** STSPIN240 (PWMA = PA8 / TIM1_CH1, PWMB = PD0 / TIM16_CH1, PHASE_A = PB10, PHASE_B = PB11, REF = PD1, STBY/RESET = PD2, EN/FAULT = PA15)

---

## 1. Problema

Con la configurazione iniziale (TIM1 e TIM16 a 20 kHz, periodo 3199) nessun motore girava, a qualsiasi duty, nemmeno al 100%. Registri del G0 corretti (timer attivo, canale e uscite abilitati, PA8 in funzione alternata, PHASE, REF e STBY alti, EN/FAULT alto). VBAT presente sulla scheda (circa 6,2 V letti dal partitore su PA1). Corrente assorbita dai motori: 11 mA.

## 2. Confronto con il firmware ST

Con il firmware originale (STSW-ROBKIT1-2, Robkit_MotorCtrl) e il pulsante SW4 le ruote girano: 130–150 mA a vuoto, picco 230 mA all'avvio. Registri letti via SWD durante il movimento:

| | Firmware ST | Nostra configurazione iniziale |
|---|---|---|
| Periodo TIM1 e TIM16 (ARR) | 49959 → **1,28 kHz** | 3199 → 20 kHz |
| Duty massimo usato | 49957 su 49959 (mai il 100% pieno) | fino al 100% |
| PHASE, REF, STBY, EN | come nella nostra configurazione | – |

## 3. Prove con il nostro firmware

Motori comandati scrivendo i registri via SWD a firmware in esecuzione.

| Prova | Periodo | Duty | Risultato |
|---|---|---|---|
| motore A | 3199 (20 kHz) | 100% | fermo |
| motore A | 49959 (1,28 kHz) | 49957/49959 | **gira** (−4077 conteggi encoder in 2,5 s) |
| motore B, PHASE_B alto | 49959 | 70% | **gira**, +2024 conteggi in 2 s |
| motore B, PHASE_B basso | 49959 | 70% | **gira**, −2008 conteggi in 2 s |

Conclusione: il periodo del PWM è stato portato a **49959 (1,28 kHz)**, come nel firmware ST.

## 4. Altri risultati

- Motore A = ruota destra, motore B = ruota sinistra.
- Motore B: avanti con PHASE_B basso.
- Motore A: con il firmware ST e con il nostro gira solo vicino al duty massimo; al 70% e al 95% non parte. A mano la ruota destra è più dura della sinistra. Anche il firmware ST, in movimento, comanda circa 100% a destra e 43% a sinistra. Da verificare la meccanica della ruota destra prima delle prove di identificazione.
- PD1 (REF) va portato alto per far girare i motori: il driver lo farà all'avvio del controllo motori.
