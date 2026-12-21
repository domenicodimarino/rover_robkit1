# Cablaggio Fritzing – Mini Rover STEVAL-ROBKIT1 (T39)

File sorgente ed export vettoriali/raster del cablaggio completo tra le quattro schede del sistema (**STM32H725**, **STM32G474RE**, **STM32G071**, **ESP32-S3-N16R8**), il bus CAN a 500 kbit/s, i sensori esterni e i due rami di alimentazione.

## File inclusi

- `cablaggio.fzz`: progetto Fritzing completo (vista **Breadboard** e vista **Schematic** sincronizzate pin-per-pin, 46 net, 0 ratsnest, con parti custom incorporate per `STEVAL-ROBKIT1-1`, `STEVAL-ROBKIT1-2`, `ESP32-S3-N16R8`, `MCP2551` e `HW-184 MCP2515`).
- `cablaggio_breadboard.svg` / `cablaggio_breadboard.png`: vista breadboard.
- `cablaggio_schematic.svg` / `cablaggio_schematic.png`: schema elettrico.

## Architettura di alimentazione (2 pacchi separati, masse in comune)

| Ramo | Sorgente | Protezione | Carichi alimentati | Note |
|---|---|---|---|---|
| **Ramo 1 (Kit + Motori)** | `VCC1` (`4×AA` alcaline, `6 V`) | Fusibile `F1` | `STEVAL-ROBKIT1-1 (H7)` su `J4-1/2`; pass-through `VBAT` (`J7-1 -> J1-1`) e `3V3` (`J7-2 -> J1-2`) verso `STEVAL-ROBKIT1-2 (G0)`; `HW-184 (M1)` dai **`5 V` regolati** di `H7 CN1-2 (5V0)` | Il cavo piatto originale `J7 <-> J1` viene interrotto sui soli segnali UART (`J1-4/5`), mantenendo `VBAT`, `3V3` e `GND` verso la scheda motori. |
| **Ramo 2 (Logica aggiunta)** | `VCC2` (`5×NiMH`, `6 V` nom.) | Fusibile `F2` | `NUCLEO-G474RE (J1)` su `VIN` (`JP5` su `E5V`); uscita regolata `G4 5V` -> rail breadboard `+5V` (`MCP1`, `MCP2`, `3× HC-SR04`, `ESP32-S3 5V`); uscita `G4 3V3` -> rail `+3V3` (`TMP36`) | Il regolatore interno `LD1117S50TR` su `VIN` ha ~1,1 V di dropout: usare celle NiMH cariche (`~6,5 V`) o inserire uno step-down 5 V dedicato se la tensione scende sotto 5,8 V. |
| **GND comune** | Tutti i negativi collegati | – | `VCC1-`, `VCC2-`, `H7`, `G0`, `G4`, `ESP32-S3`, `MCP1`, `MCP2`, `M1`, `3× HC-SR04`, `TMP36`, tutti i partitori | Obbligatorio come riferimento comune per CAN e UART. |

## Mappa dei collegamenti principali

| Collegamento | Lato A | Lato B | Adattamento / Note |
|---|---|---|---|
| **CAN – ESP32-S3** | `ESP32 GPIO 4 (TX)` / `GPIO 5 (RX)` | `MCP1 CTX` / `CRX` (`MCP2551`, 5 V) | Partitore `1 kΩ / (1 kΩ + 1 kΩ)` (`R1 / R2+R3`) su `CRX -> GPIO 5` (`3,33 V`). |
| **CAN – Nucleo G4** | `G4 PA12 (FDCAN1_TX)` / `PA11 (FDCAN1_RX)` | `MCP2 CTX` / `CRX` (`MCP2551`, 5 V) | `PA11` su STM32G474RE è 5 V tolerant (`FT`). |
| **CAN – H7 (`SPI5`)** | `H7 CN1-19 PJ10 (MOSI)`, `CN1-21 PJ11 (MISO)`, `CN1-23 PK0 (SCK)`, `CN1-24 PD10 (CS)`, `CN1-22 PB14 (INT)` | `M1 (HW-184)` `SI`, `SO`, `SCK`, `CS`, `INT` | Partitori `1 kΩ / (1 kΩ + 1 kΩ)` su `SO -> PJ11` (`R17 / R18+R23`) e su `INT -> PB14` (`R19 / R20+R24`). |
| **Terminazione bus CAN** | `M1` jumper `Term` (`120 Ω` onboard) | `R4 = 100 Ω` su breadboard tra `CANH` e `CANL` | Resistenza equivalente `100 Ω || 120 Ω = 54,5 Ω` (entro 45–65 Ω, validata a banco a 500 kbit/s). |
| **UART1 ESP32 ↔ G0** | `ESP32 GPIO 6 (TX)` / `GPIO 7 (RX)` | `G0 J1-4 (PB7 RX)` / `J1-5 (PB6 TX)` | 460800 baud, 8N1, livelli 3,3 V diretti. |
| **UART riserva H7 ↔ G4** | `G4 PC10 (USART3_TX)` / `PC11 (USART3_RX)` | `H7 CN1-10 (PD2 UART5_RX)` / `CN1-8 (PB13 UART5_TX)` | Pin lato H7 provvisori su `UART5`, da confermare con l'integrazione H7. |
| **Sonar Front (`Sensor 3`)** | `G4 PB4 (TRIG)` / `PA8 (ECHO)` | `HC-SR04 Sensor 3` | Partitore `10 kΩ / (10 kΩ + 10 kΩ)` (`R13 / R9+R10`) su `ECHO -> PA8`. |
| **Sonar Left (`Sensor 2`)** | `G4 PB5 (TRIG)` / `PA9 (ECHO)` | `HC-SR04 Sensor 2` | Partitore `10 kΩ / (10 kΩ + 10 kΩ)` (`R12 / R11+R8`) su `ECHO -> PA9`. |
| **Sonar Right (`Sensor 1`)** | `G4 PB6 (TRIG)` / `PA10 (ECHO)` | `HC-SR04 Sensor 1` | Partitore `10 kΩ / (10 kΩ + 10 kΩ)` (`R14 / R15+R16`) su `ECHO -> PA10`. |
| **Temperatura** | `G4 PC0 (ADC1_IN6)` | `U1 (TMP36) VOUT` | Alimentato a `3,3 V` da `G4 3V3` (offset 500 mV, 10 mV/°C, vedi `g4_hw_params.h`). |
| **Lettura batteria G4** | `G4 PC1 (ADC1_IN7)` | `VCC1+` (a valle di `F1`) | Partitore `R21 = 33 kΩ` / `R22 = 10 kΩ` (vedi `G4_BATT_DIVIDER_R1/R2_OHM` in `g4_hw_params.h`). |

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
- **Bordeaux:** misura `V_BATT` verso partitore `G4 PC1`

## Anteprime

### Vista Breadboard
![Vista Breadboard](cablaggio_breadboard.png)

### Schema Elettrico
![Schema Elettrico](cablaggio_schematic.png)
