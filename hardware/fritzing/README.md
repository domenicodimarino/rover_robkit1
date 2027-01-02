# Cablaggio Fritzing – Mini Rover STEVAL-ROBKIT1 (T39)

File sorgente ed export vettoriali/raster del cablaggio completo tra le quattro schede del sistema (**STM32H725**, **STM32G474RE**, **STM32G071**, **ESP32-S3-N16R8**), il bus CAN a 500 kbit/s, i sensori esterni e i due rami di alimentazione.

## File inclusi

- `cablaggio.fzz`: progetto Fritzing completo (vista **Breadboard** e vista **Schematic** sincronizzate pin-per-pin, 47 net, 0 ratsnest, con parti custom incorporate per `STEVAL-ROBKIT1-1`, `STEVAL-ROBKIT1-2`, `ESP32-S3-N16R8`, `MCP2551` e `HW-184 MCP2515`).
- `cablaggio_breadboard.svg` / `cablaggio_breadboard.png`: vista breadboard.
- `cablaggio_schematic.svg` / `cablaggio_schematic.png`: schema elettrico.

## Architettura di alimentazione (2 pacchi separati, masse in comune)

| Ramo | Sorgente | Protezione / Regolazione | Carichi alimentati | Note |
|---|---|---|---|---|
| **Ramo 1 (Kit + Motori)** | `VCC1` (`4×AA` alcaline, `6 V`) | Fusibile `F1` nel portafusibile del kit fra pacco batterie e `J4` (originale `1,6 A` → sostituito con **`T2A` ritardato `5×20 mm`**; non inserire un secondo fusibile in serie) | `STEVAL-ROBKIT1-1 (H7)` su `J4-1/2`; cavo diretto verso `STEVAL-ROBKIT1-2 (G0)` su **`J7-1 ↔ J1-1` e `J7-3 ↔ J1-3` (`VBAT` motori)**, **`J7-2 ↔ J1-2` (`3V3`)** e **`J7-10/11/12 ↔ J1-10/11/12` (`GND` dirette)**; `HW-184 (M1)` dai **`5 V` regolati** di `H7 CN1-2 (5V0)` | Del cavo piatto originale `J7 ↔ J1` restano **diretti** alimentazione e masse (`pin 1, 2, 3, 10, 11, 12`), così la corrente di ritorno dei motori non passa dalla breadboard (un solo filo collega `J1-12` al rail GND comune). Restano **interrotti** `J1-4/5` (UART deviata su ESP32) e **`J7-9 / J1-9` (`NRST` del G0)**, così la H7 non può resettare il G0. |
| **Ramo 2 (Logica aggiunta)** | `VCC2` (`5×NiMH`, `6 V` nom.) | Fusibile `F2` (**`T1A` ritardato `5×20 mm`**, valore da confermare fisicamente in laboratorio) → **Regolatore DC-DC `5 V` (`REG1`)** *(buck-boost / LDO adatto a `5×NiMH`, modello esatto da confermare in laboratorio)* | Uscita regolata `+5 V` (`REG1 OUT+`) direttamente sul rail breadboard `+5V` (`MCP1`, `MCP2`, `3× HC-SR04`, `ESP32-S3 5V`) **e** sull'ingresso **`E5V` (`CN7 pin 6`)** della `NUCLEO-G474RE` (`J1`) | Su `NUCLEO-G474RE` (`UM2505` Rev 7, sez. 7.4.1) impostare il ponticello **`JP5` su `5-6 (E5V)`** (`4,75–5,25 V`, max `500 mA`: i carichi `5 V` esterni prendono corrente direttamente da `REG1` senza passare dalla Nucleo). **Attenzione:** in Fritzing `REG1` usa il simbolo `LM2596` solo come segnaposto grafico; l'`LM2596` reale **non è adatto** a un pacco da `6 V` (dropout troppo alto) e va montato un regolatore `5 V` adatto a `V_in = 5,0–7,2 V`. |
| **GND comune** | Tutti i negativi collegati | – | `VCC1-`, `VCC2-`, `REG1 IN-/OUT-`, `H7`, `G0` (`J7-10/11/12 ↔ J1-10/11/12` diretti + 1 filo verso breadboard), `G4`, `ESP32-S3`, `MCP1`, `MCP2`, `M1`, `3× HC-SR04`, tutti i partitori | Obbligatorio come riferimento comune per CAN e UART. |

## Mappa dei collegamenti principali

| Collegamento | Lato A | Lato B | Adattamento / Note |
|---|---|---|---|
| **CAN – ESP32-S3** | `ESP32 GPIO 4 (TX)` / `GPIO 5 (RX)` | `MCP1 CTX` / `CRX` (`MCP2551`, 5 V) | Partitore `1 kΩ / (1 kΩ + 1 kΩ)` (`R1 / R2+R3`) su `CRX -> GPIO 5` (`3,33 V`). |
| **CAN – Nucleo G4** | `G4 PA12 (FDCAN1_TX)` / `PA11 (FDCAN1_RX)` | `MCP2 CTX` / `CRX` (`MCP2551`, 5 V) | `PA11` su STM32G474RE è 5 V tolerant (`FT`). |
| **CAN – H7 (`SPI5`)** | `H7 CN1-19 PJ10 (MOSI)`, `CN1-21 PJ11 (MISO)`, `CN1-23 PK0 (SCK)`, `CN1-24 PD10 (CS)`, `CN1-22 PB14 (INT)` | `M1 (HW-184)` `SI`, `SO`, `SCK`, `CS`, `INT` | Partitori `1 kΩ / (1 kΩ + 1 kΩ)` su `SO -> PJ11` (`R17 / R18+R23`) e su `INT -> PB14` (`R19 / R20+R24`). Vedi nota su `V_IH` di `SI`/`SCK`/`CS`. |
| **Terminazione bus CAN** | `M1` jumper `Term` (`120 Ω` onboard) | `R4 = 100 Ω` su breadboard tra `CANH` e `CANL` | Resistenza equivalente nominale `100 Ω \|\| 120 Ω = 54,5 Ω` (entro `45–65 Ω`). **Prima di alimentare, misurare con multimetro `CANH–CANL` a sistema spento:** se le breakout `MCP2551` integrano già una resistenza da `120 Ω`, la parallela scenderebbe a `37,5 Ω` o `29 Ω` e occorre rimuovere `R4` (e/o il jumper `Term` su `M1`). |
| **UART1 ESP32 ↔ G0** | `ESP32 GPIO 6 (TX)` / `GPIO 7 (RX)` | `G0 J1-4 (PB7 RX)` / `J1-5 (PB6 TX)` | 460800 baud, 8N1, livelli 3,3 V diretti. |
| **Cavo potenza H7 ↔ G0** | `H7 J7-1/3 (VBAT)`, `J7-2 (3V3)`, `J7-10/11/12 (GND)` | `G0 J1-1/3 (VBAT)`, `J1-2 (3V3)`, `J1-10/11/12 (GND)` | Collegamenti diretti nel cavo piatto (un solo filo di riferimento massa da `J1-12` alla breadboard). `J7-9 / J1-9 (NRST)` interrotto per impedire reset involontari del G0 da parte della H7. |
| **UART riserva H7 ↔ G4** | `G4 PC10 (USART3_TX)` / `PC11 (USART3_RX)` | `H7 CN1-10 (PD2 UART5_RX)` / `CN1-8 (PB13 UART5_TX)` | Pin lato H7 provvisori su `UART5`, da confermare con l'integrazione H7. |
| **Sonar Front (`Sensor 3`)** | `G4 PB4 (TRIG)` / `PA8 (ECHO)` | `HC-SR04 Sensor 3` | Partitore `10 kΩ / (10 kΩ + 10 kΩ)` (`R13 / R9+R10`) su `ECHO -> PA8`. |
| **Sonar Left (`Sensor 2`)** | `G4 PB5 (TRIG)` / `PA9 (ECHO)` | `HC-SR04 Sensor 2` | Partitore `10 kΩ / (10 kΩ + 10 kΩ)` (`R12 / R11+R8`) su `ECHO -> PA9`. |
| **Sonar Right (`Sensor 1`)** | `G4 PB6 (TRIG)` / `PA10 (ECHO)` | `HC-SR04 Sensor 1` | Partitore `10 kΩ / (10 kΩ + 10 kΩ)` (`R14 / R15+R16`) su `ECHO -> PA10`. |
| **Temperatura** | `G4` interno (`ADC1_IN16`) | — *(nessun componente esterno)* | Usa il sensore di temperatura interno della MCU `STM32G474RE` calibrato da ROM (`TS_CAL1`/`TS_CAL2`, PR `#80`); pin `PC0` libero e `TMP36` rimosso dallo schema. |
| **Lettura batteria G4** | `G4 PC1 (ADC1_IN7)` | `VCC1+` (a valle di `F1`) | Partitore `R21 = 33 kΩ` / `R22 = 10 kΩ` (`G4_BATT_DIVIDER_R1/R2_OHM` in `g4_hw_params.h`, già allineato a `4×AA` in PR `#59`). |
| **Lettura batteria H7** | `H7 CN1-13 (PC4)` | `VCC1+` (a valle di `F1`) | Secondo partitore dedicato `R25 = 33 kΩ` / `R26 = 10 kΩ` (stessa presa a valle di `F1`). |

## Note hardware e avvertenze di laboratorio

- **Ordine di accensione USB + alimentazione esterna:**
  - Su `NUCLEO-G474RE` con `JP5` su `5-6 (E5V)` (`UM2505` Rev 7, sez. 7.4.1): **alimentare prima `E5V` (alimentazione esterna) e poi collegare l'USB**.
  - Su `ESP32-S3-N16R8`: **scollegare il filo `5V` dell'ESP32 dal rail breadboard** ogni volta che si collega la porta USB dell'ESP32 al PC, per evitare retroalimentazione tra USB e `REG1`.
- **Livelli SPI su `MCP2515` (`HW-184` alimentato a `5 V`):** le linee `SI`, `SCK` e `CS` pilotate dalla H7 escono a `3,3 V`, leggermente sotto il valore minimo `V_IH = 0,7 × VCC = 3,5 V` specificato nel datasheet dell'MCP2515 con `VCC = 5 V`. In laboratorio verificare la stabilità della comunicazione SPI5 (eventualmente prevedere traslazione di livello o verifica dei margini).
- **Pulsanti su G4 (`BTN_ESTOP` su `PB1`, `BTN_STOP` su `PB2`):** non sono montati nello schema perché, secondo `docs/specs/Specifiche_di_progetto.md` v1.7 (sez. 3.1 e 4.1), i comandi arrivano dal joypad Bluetooth `8BitDo Ultimate 2C` collegato all'ESP32 senza pulsanti fisici sulla G4.
- **Note grafiche sui simboli Fritzing:**
  - I due portabatterie mostrano l'etichetta grafica `4×AAA` perché è il simbolo standard disponibile in libreria Fritzing; fisicamente i pacchi sono `4×AA` alcaline (`VCC1`) e `5×NiMH` (`VCC2`).
  - Il regolatore `REG1` usa il simbolo grafico `LM2596` solo come segnaposto: **non montare un LM2596 su `6 V`** (vedi tabella alimentazione sopra).
  - **ToF (`VL53L8CX`), motori ed encoder** non sono disegnati nello schema perché sono cablati direttamente sui connettori dedicati delle schede del kit `STEVAL-ROBKIT1-1` e `STEVAL-ROBKIT1-2`.

## Legenda colori

- **Rosso / Rosso scuro:** `+5V` regolati / `VBAT` (`+6V`)
- **Arancio:** `+3,3V`
- **Nero:** `GND` comune
- **Giallo-oro / Verde:** `CANH` / `CANL`
- **Blu / Ottanio:** `CAN TX` (`CTX`) / `CAN RX` (`CRX`)
- **Azzurro / Verde acqua:** `UART1` (`ESP32 <-> G0`)
- **Marrone / Ocra:** `UART` di riserva (`H7 <-> G4`)
- **Viola / Grigio-blu / Azzurro:** `TRIG` / `ECHO 5V` / `ECHO 3,3V` dei sonar
- **Arancio scuro / Verde / Viola / Blu / Magenta (lato H7):** `SPI5` (`MOSI`, `MISO`, `SCK`, `CS`) e `INT`
- **Bordeaux:** misura `V_BATT` verso i partitori `G4 PC1` e `H7 CN1-13 (PC4)`

## Anteprime

### Vista Breadboard
![Vista Breadboard](cablaggio_breadboard.png)

### Schema Elettrico
![Schema Elettrico](cablaggio_schematic.png)
