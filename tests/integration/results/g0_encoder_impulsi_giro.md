# Prove sul kit – impulsi per giro degli encoder (STM32G071)

**Data prova:** 10 dicembre 2026  
**Autore:** Alessandro Scandone (P3 – STM32G0)  
**Hardware:** STEVAL-ROBKIT1-2 con i due motoriduttori e le ruote del kit; encoder alimentati a 3,3 V dallo STLINK-V3PWR (uscita OUT su J1 pin 2), motori senza tensione

---

## 1. Collegamenti (schema UM3457, fig. 58)

| Motore | Connettore | Canali | Timer |
|---|---|---|---|
| A | J4 | PA0 (TIM2_CH1), PB3 (TIM2_CH2) | TIM2, 32 bit |
| B | J3 | PC6 (TIM3_CH1), PB5 (TIM3_CH2) | TIM3, 16 bit |

- Alimentazione degli encoder: dal 3,3 V tramite R31 e R32 (0 Ω, montate); R29 e R30 verso VBAT non montate. La misura si può quindi fare senza pile.
- Timer in modalità encoder TI12: si contano i fronti di entrambi i canali, cioè 4 conteggi per impulso.

## 2. Prova

- Timer avviati via SWD sul firmware in esecuzione; contatori letti ogni mezzo secondo circa.
- Ogni ruota girata a mano 10 giri in avanti, con un segno sul battistrada.

| Ruota | Conteggi in 10 giri | Conteggi per giro |
|---|---:|---:|
| motore A (TIM2) | −10920 | 1092 |
| motore B (TIM3) | −10914 | 1091 |

- Le due ruote differiscono dello 0,05%: il valore è **circa 1092 conteggi per giro di ruota** in modalità a 4 fronti.
- È coerente con 3 impulsi per giro del motore (12 conteggi) e un riduttore 1:91 (12 × 91 = 1092). Il valore attuale di rover_params.h, 540, vale circa la metà: corrisponde a contare 2 fronti invece di 4. Il firmware ST usa 1060.
- Con la ruota in avanti entrambi i contatori scendono: il driver deve cambiare il segno.

## 3. Effetto sui parametri comuni

Con la ruota da 65 mm (circonferenza π × 0,065 m = 0,2042 m):

| Parametro | Valore della dispensa | Valore misurato |
|---|---:|---:|
| ROVER_ENCODER_TICKS_PER_REV | 540 | 1092 |
| ROVER_ENCODER_M_PER_TICK | 0,00037818 | 0,00018700 |

Il 17/12 la misura è stata ripetuta su più giri, sempre girando le ruote a mano (G0 acceso, motori senza tensione): 1093,3 conteggi per giro a destra su 20 giri e 1094,2 a sinistra su 21 (g0_driver_motori_encoder.md, sezione 7). Lo scarto dello 0,1–0,2% viene dal riportare a mano il segno in alto: 1092 è confermato. Il valore è stato portato in rover_params.h, insieme all'odometria, nella PR #31.

## 4. Log

```text
0 s    TIM2(motore A)=0      TIM3(motore B)=0
38 s   TIM2(motore A)=-1     TIM3(motore B)=-31
...
73 s   TIM2(motore A)=-1     TIM3(motore B)=-10914
...
195 s  TIM2(motore A)=-10920 TIM3(motore B)=-10914
```
