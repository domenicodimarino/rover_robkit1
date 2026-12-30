# Specifiche di progetto – Mini Rover

**Versione 1.7 – bozza da approvare in gruppo**

Questo documento dice **cosa costruiamo e con quali scelte**. Chi fa cosa lo decide il gruppo: ogni board ha un autore (H7, G4, G0, ESP32).

**Correzioni della v1.7 (21/12, dalle revisioni della PR #40)**
- Guasti dei motori (4.6): "motore che non risponde" e "motori fermi" valgono solo con un comando **sopra la zona morta**.
- Misura della velocità delle ruote (4.2): conteggio degli impulsi o tempo tra gli impulsi, **da decidere** dopo le prove a gradino.
- MISRA (4.0): rimando al punto aperto su `rover.c` di cantools.
- Punti in discussione (sez. 6): chiusi i due punti della revisione della PR #21; aggiunto il comportamento dopo il giro di 180°.

**Novità della v1.6 (20/12)**
- **Ostacolo improvviso** (sez. 4.3): vale per tutti e tre i sonar; il rover ruota sul posto, senza avanzare, anche da fermo e con la levetta al centro (REQ-OBB-11 della traccia).
- **Guida manuale con ostacoli** (sez. 4.3): se il comando va verso un ostacolo il rover lo ignora e si sposta verso un lato libero, restando in manuale; SICUREZZA riceve quindi anche il comando della levetta (sez. 4.10).
- **Regola MISRA** (sez. 4.0): tutto il codice che va sulle schede deve essere conforme a MISRA C:2012.
- **Assetto e direzione con MotionFX** (sez. 4.2), al posto di MotionEC: usa anche il giroscopio. La traccia nomina MotionEC: da confermare con il docente (sez. 6, punto 13).

**Correzioni della v1.5 (19/12)**
- La traccia è **una sola** (`Traccia del Progetto RTSA.pdf`): la terza consegna è quella della sua sez. 5.3 (AES), che qui prima era chiamata ESD con una traccia a parte.
- Tolte le date di consegna: si può consegnare anche a marzo.
- Joypad sull'ESP32 al posto del joystick su G4: **approvato dal professore** (chiude il punto 12).

**Correzioni della v1.4 (18/12, dopo la revisione della PR #40)**
- Tabella dei messaggi (4.7) completa: aggiunti 0x012 e 0x041; ID della G4 separati (0x038 distanze, 0x039 stato dei sonar e temperatura, 0x03B batteria e diagnostica).
- Tabella dei guasti (4.6): G0 muto, rail 6 V del G0 fuori range, tutti e due gli encoder guasti (decisioni del 17/12).
- Una sola definizione di "rover cieco".
- La SD non può condividere la SPI con il controller CAN (sez. 4.7).
- Tabella dei task (4.8) allineata ai task reali; i task della H7 sono in `docs/specs/h7_task_freertos.md`.
- Joypad scelto (8BitDo Ultimate 2C, BLE), cartelle del repository aggiornate, tolti i rimandi a documenti non pubblicati.

**Novità della v1.3**
- Comandi da un **joypad Bluetooth collegato all'ESP32** (non più joystick e pulsanti su G4): il rover si può guidare a mano anche se muore G4 o H7 (approvato dal professore, sez. 6 punto 12).
- Pulsante del joypad: 1 click = giro di 180° e poi avanti, 2 click = guida autonoma on/off. Niente pulsante rosso.
- In caso di disaccordo tra H7 e G4 decide **sempre** H7: G4 ed ESP32 non possono fermare il rover.
- Guasto grave → stop definitivo; guasto non grave → modalità degradata a velocità ridotta, **senza fermarsi**.
- Rover cieco (ToF non disponibile e almeno un sonar non disponibile, oppure ToF non disponibile e G4 persa) → stop definitivo. ESP32 persa → stop definitivo.
- Joypad perso o guasto → il rover passa in guida autonoma. All'accensione resta in manuale, fermo, finché il joypad non si è collegato la prima volta (17/12).
- Tre guasti non gravi di qualunque tipo → stop, non solo tre sensori (17/12).
- Nuova sezione 4.10: il modello di H7 (classificatore dei guasti, supervisore INIT / OPERATIONAL / DEGRADED / FAULT_STOP, chart separati collegati da segnali) e cosa sa la H7.
- Avvio (INIT) al massimo 2 s: G4 o ESP32 che non rispondono sono dichiarate perse; autotest dei sensori H7 non concluso entro 2 s → modalità degradata.
- Guida autonoma: dritto e reazione agli ostacoli; lato libero scelto in modo ripetibile.
- Batteria bassa e temperatura alta portano in modalità degradata (con isteresi); la velocità dipende solo dal modo.

---

## 1. Un unico progetto, tre consegne

Il rover e la sua architettura sono **unici**: da un solo sistema si estraggono le tre consegne richieste dai corsi.

La traccia è una sola, `Traccia del Progetto RTSA.pdf`; la sua sez. 5 definisce le tre consegne.

| Consegna | Sezione della traccia | Contenuto del pacchetto |
|---|---|---|
| **RTSA** | 5 e 5.1 | Architettura FreeRTOS (task, periodi, WCET, schedulabilità, cambi di modo) con stub |
| **EDC** | 5 e 5.2 | Identificazione motori, algoritmi di controllo digitale, percezione ToF/IMU e simulazioni |
| **AES** | 5 e 5.3 | Il sistema completo e integrato su tutte e quattro le schede |

Le date non sono vincolanti: si può consegnare anche a marzo, quindi il lavoro si ordina per dipendenze e non per scadenze.

Per ogni consegna servono un documento dedicato e un pacchetto di codice con **solo** i moduli di quell'esame.

**Architettura unica del controllo.** Il **PID delle ruote e le rampe girano sempre sul G0 a 10 ms**, come previsto dalla scheda motori e da EDC, senza ritardi di rete dentro l'anello veloce. **H7 e G4 lavorano a 20 ms** e implementano in diversità la supervisione (ostacoli, guasti, modalità) e il controllo di direzione, inviando al G0 velocità, rotazione e tipo di frenata desiderati (conferma al punto aperto 11).

**Cosa consegnare**
- **RTSA:** documento (task, WCET, analisi di schedulabilità, cambi di modo, misure) e progetti FreeRTOS con stub.
- **EDC:** documento (identificazione, sintesi dei controllori, parametri motivati, simulazioni) e librerie di controllo, con modelli e codice generato indicato come tale.
- **AES:**
  - documento di specifiche;
  - modelli UML (Visual Paradigm) e progetto MATLAB Stateflow, con la configurazione di Embedded Coder;
  - repository con codice documentato con Doxygen e licenza su ogni file;
  - progetto STM32 completo per ogni scheda;
  - schema Fritzing, foto e video del cablaggio;
  - test di unità e di integrazione con i risultati;
  - manuali di montaggio, setup e operativo;
  - video delle prove di funzionamento.

---

## 2. Il sistema in breve

```
        3 sonar, temperatura                       ToF, magnetometro, IMU, SD
                    │                                        │
              ┌─────┴─────┐       UART di riserva      ┌─────┴─────┐
              │    G4     │◄──────────────────────────►│    H7     │
              │ (backup)  │                            │(primario) │
              └─────┬─────┘                            └─────┬─────┘
                    │              BUS CAN                   │
        ════════════╪════════════════════════════════════════╪════════
                                       │
                                 ┌─────┴─────┐
        joypad ))) Bluetooth ))) │   ESP32   │  comandi del joypad sul CAN,
                                 │           │  sceglie quale comando inoltrare
                                 └─────┬─────┘
                                       │ UART
                                 ┌─────┴─────┐
                                 │    G0     │  PID dei motori, rampe, encoder, IMU
                                 └───────────┘
```

- **H7 e G4** calcolano entrambi il comando di guida (velocità, rotazione e frenata) in modo indipendente, con algoritmi diversi. Se non sono d'accordo vince **sempre** H7.
- **ESP32** riceve i comandi del joypad Bluetooth e li manda sul CAN a H7 e G4. Inoltra al G0 il comando di H7; se H7 tace, passa a quello di G4.
- **G0** muove i motori: esegue il PID delle ruote a 10 ms, applica le rampe, calcola l'odometria e ferma tutto da solo se i comandi smettono di arrivare.
- Se muore una delle due board, l'altra continua da sola a velocità ridotta (**modalità degradata**). Il joypad passa dall'ESP32, quindi la guida manuale resta possibile con qualunque delle due board.
- Se muore l'ESP32 i comandi non arrivano più al G0: il rover si ferma.

| Scheda | Sensori e interfacce | Cosa fa |
|---|---|---|
| H7 (STM32H725) | ToF 8×8, magnetometro, IMU, ADC batteria, SD, CAN (MCP2515 su SPI) | supervisione e controllo di direzione, primaria: Stateflow a grafico + Embedded Coder |
| G4 (STM32G474) | 3 sonar (0°, ±45°), temperatura, ADC batteria, CAN | supervisione e controllo di direzione, di riserva: Stateflow a grafico flat, numeri interi |
| G0 (STM32G071) | driver motori STSPIN240, 2 encoder, IMU, tensione rail 6 V | PID dei motori a 10 ms, rampe, uniciclo, odometria, sicurezza locale |
| ESP32 | CAN + UART verso G0 + joypad Bluetooth | ponte e arbitro dei comandi, ricezione del joypad |

---

## 3. Requisiti e come li soddisfiamo

### 3.1 Requisiti della traccia (sez. 3 e 4)
O = obbligatorio, S = a scelta, Op = opzionale (lo facciamo).

| # | Requisito | Tipo | Come lo soddisfiamo |
|---|---|---|---|
| 1 | Comandi da joystick su G4 | O | joypad Bluetooth collegato all'ESP32, che manda i comandi sul CAN a H7 e G4. La traccia vuole il joystick su G4: variante **approvata dal professore** (sez. 6, punto 12) |
| 2 | Levetta + 1 o 2 pulsanti | S | levetta analogica del joypad + 1 pulsante |
| 3 | Significato della levetta | S | inclinazione = velocità e direzione, centro = fermo |
| 4 | Uso dei pulsanti | S | 1 click = giro di 180° e poi avanti; 2 click = guida autonoma on/off (sez. 4.1) |
| 5 | Marcia avanti e indietro, motori sincronizzati | O | PID di ogni ruota sul G0 + controllo di direzione su H7/G4; indietro con la levetta, al massimo 0,10 m/s (sez. 4.4) |
| 6 | PID sulla velocità, anche in frenata | O | PID a 10 ms e rampe sul G0 (sez. 4.2) |
| 7 | Rotazione sul posto | O | ruote a velocità opposte |
| 8 | Lettura di tutti i sensori | O | driver su ogni scheda |
| 9 | Ostacoli fino a 3 m, davanti e a ±45° | O | 3 sonar letti in sequenza |
| 10 | Stop prima di toccare un ostacolo fermo | O | frenata dolce da 1 m, fermo a circa 85 cm |
| 11 | Frenata dolce | Op | rampa a 0,35 m/s² |
| 12 | Ostacolo improvviso < 70 cm: frenata di emergenza e rotazione verso un lato libero | O | su tutti e tre i sonar, anche da fermo (sez. 4.3) |
| 13 | Da fermo non si avanza con un ostacolo davanti | O | avanzamento bloccato sotto 1 m |
| 14 | Retromarcia da fermo = rotazione di 180° e poi avanti | Op | 1 click del pulsante del joypad (sez. 4.4) |
| 15 | Combo per la retromarcia diretta | Op | non realizzato |
| 16 | Stop in caso di guasto | O | stop definitivo per i guasti gravi e quando il rover diventa cieco (sez. 4.6) |
| 17 | Marcia degradata con alcuni guasti | Op | i guasti non gravi portano in modalità degradata a velocità ridotta, senza fermarsi (sez. 4.6) |
| 18 | Evitare un ostacolo in movimento fra 1,5 e 3 m; stop entro 75 cm | O | sez. 4.3 |
| 19 | Due board diverse con algoritmi diversi | O | supervisione e controllo di direzione diversi su H7 e G4: algoritmi, notazione del modello, aritmetica e autore (sez. 4.5) |
| 20 | Controllo degli errori nei messaggi tra board | O | CRC e numero di sequenza su ogni messaggio |
| 21 | Degradata se muore una board | O | la board rimasta comanda da sola il G0 a velocità ridotta (sez. 4.5 e 4.6) |
| 22 | Velocità ridotta su allarme temperatura o batteria | O | batteria bassa o temperatura alta portano in modalità degradata, che ha la velocità ridotta (sez. 4.6) |

Malfunzionamenti da gestire (traccia, sez. 4): una board guasta, entrambe, un driver motore, entrambi, un encoder, l'accelerometro, comandi non ricevuti, motori che non rispondono, temperatura troppo alta. Vedi sez. 4.6.

La traccia (sez. 5.3, AES) chiede anche di definire: stato globale e partizioni, protocolli, automa Stateflow, ciclo acquisizione → elaborazione → attuazione, gestione degli errori, task e schedulazione. Sono tutti nelle sezioni seguenti.

### 3.2 Consegna RTSA (traccia sez. 5.1)
- Task, periodi, deadline e priorità **su ogni scheda** (anche ESP32).
- Stima dei tempi di esecuzione peggiori (WCET).
- Task per la modalità degradata e per lo stop di emergenza; come si fermano e si riprendono gli altri task.
- Precedenze tra task.
- Verifica di schedulabilità sulla carta e misura sulla scheda.
- Codice FreeRTOS con "stub" che simulano il carico al posto degli algoritmi.

### 3.3 Consegna EDC (traccia sez. 5.2)
- Identificazione del motore dalla risposta al gradino: G(s) = K/(τs+1).
- PID discreto in C, periodo 10 ms, anti-windup, errore a regime ≤ 1%.
- Modello uniciclo e odometria; Heading PID con MotionEC (noi usiamo MotionFX: sez. 6, punto 13).
- Frenata dolce v(t) = v0 − a·t.
- ToF in tre zone, arresto a 15 cm, rilevamento del vuoto (cliff) a 25 cm.
- Pitch e roll dall'IMU di H7: stop in salita oltre +20°, frenata in discesa oltre −20°.
- Parte del codice generata con Embedded Coder e indicata chiaramente.

---

## 4. Scelte di progetto

### 4.0 Come produciamo il codice
**Obiettivo: scrivere a mano meno codice possibile.** La logica si disegna come modello e il codice si genera.

| Cosa | Strumento | Codice generato |
|---|---|---|
| Clock, pin, periferiche, driver HAL, FreeRTOS (task, code, semafori) | STM32CubeMX | sì |
| Driver dei sensori ST (ToF, bussola, IMU), MotionFX, FatFS | pacchetti software ST (X-CUBE-TOF1, X-CUBE-MEMS1, driver MEMS ST) | già pronti |
| Tutti i messaggi CAN e UART | un file di descrizione dei messaggi (`rover.dbc`) | codifica e decodifica in C generate con `cantools` |
| H7: supervisione, Heading PID, ToF a zone, soglie di assetto (la stima è di MotionFX) | Simulink + Stateflow **a grafico**, numeri `single` | Embedded Coder |
| G4: supervisione, controllo della direzione su encoder | Simulink + Stateflow **a grafico flat** (un solo livello, contatori espliciti), numeri interi `int16`/`int32` | Embedded Coder |
| G0: PID delle ruote, rampe, uniciclo, odometria, guasti, sicurezza locale | Simulink + Stateflow | Embedded Coder |
| Arbitro ESP32 e lettura del joypad | Stateflow | Embedded Coder |
| Architettura e scenari (componenti, deployment, sequenza) | UML in Visual Paradigm | solo documentazione |

**Cosa resta da scrivere a mano:**
- il collegamento tra modelli e task: ogni task chiama la funzione `step` del modello e gli passa ingressi e uscite;
- i pochi driver senza libreria pronta: tempi dei sonar, MCP2515, PWM dello STSPIN240;
- un piccolo modulo comune in `firmware/common` che riempie e controlla numero di sequenza e CRC dei messaggi, perché `cantools` genera solo codifica e decodifica;
- la cornice dei messaggi UART (inizio, lunghezza, CRC);
- i punti per simulare i guasti durante le prove.

**Regole sul codice generato:**
- si rigenera sempre dal modello e non si modifica a mano;
- sta solo in una cartella con il nome dello strumento che lo genera (`EmbeddedCoder/` o `cantools/`), con un'intestazione che dice da quale modello e con quale strumento è stato generato (richiesta esplicita della traccia);
- i modelli si provano prima in simulazione in Simulink, poi si confronta il codice generato con il modello sugli stessi ingressi (prova SIL di Embedded Coder).

**Regola obbligatoria: conformità MISRA C:2012** (decisa il 20/12)
- Tutto il codice che va sulle schede, scritto a mano o generato (Embedded Coder, cantools), **deve essere conforme a MISRA C:2012**.
- Nessuna segnalazione sulle regole *mandatory* e *required*. Si ammettono solo deroghe a regole *advisory*, scritte con regola, file e motivo (README del modulo o Makefile).
- Il codice generato non si corregge a mano: si cambiano il modello e le impostazioni (`CastingMode = Standards`, `ParenthesesLevel = Maximum`; indici e calcoli senza segno).
- Si controlla con `cppcheck --addon=misra --enable=style --std=c99` (copre una parte delle regole) prima di aprire o approvare una PR, anche sui file generati.
- Sono escluse le librerie di terze parti non modificate (HAL e driver ST, MotionFX, FreeRTOS, Bluepad32); nei file di CubeMX vale per le parti scritte da noi.
- **Oggi non è conforme** `rover.c`, generato da cantools: come renderlo conforme è un punto aperto (sez. 6).

**Impostazioni dei modelli Simulink:**
- niente `double` in nessun modello, tutto in `single`;
- G0 (Cortex-M0+, senza unità per i numeri con la virgola, 36 KB di RAM):
  - i calcoli in `single` vengono emulati in software: il tempo si misura con il WCET;
  - se il ciclo da 10 ms non basta, PID e odometria passano in virgola fissa;
- Embedded Coder con il target generico ERT:
  - solo tempo discreto, nessun tempo assoluto;
  - niente logging su file e niente gestione dei numeri non finiti;
  - una funzione `step` per ogni periodo;
- sull'ESP32 i file generati si aggiungono al componente nel `CMakeLists.txt` di ESP-IDF.


### 4.1 Comandi
- **Joypad Bluetooth collegato all'ESP32.** L'ESP32 manda levetta, click e stato del collegamento sul CAN a H7 e G4. Così il rover si guida a mano anche se muore una delle due board.
- **Levetta:** inclinazione in avanti/indietro = velocità, a destra/sinistra = rotazione. Zona morta ±5%. In presenza di ostacoli il comando può essere ignorato (sez. 4.3).
- **Pulsante del joypad** (è l'unico pulsante usato):
  - **1 click** = marcia indietro girando di 180° e poi avanti (sez. 4.4);
  - **2 click** = guida autonoma on/off (sez. 4.10).
- **Guida autonoma:** il rover va dritto alla velocità massima permessa; quando incontra un ostacolo reagisce come in sez. 4.3 (frena, ruota verso un lato libero) e poi riparte dritto. Usa i sonar e il ToF. È permessa finché funziona il ToF **oppure** funzionano tutti e tre i sonar; se non è più permessa il rover è cieco e si ferma (sez. 4.6).
- **In guida autonoma** la levetta e il click singolo sono ignorati: conta solo il doppio click, per tornare in manuale.
- **Joypad perso o guasto** (Bluetooth scollegato, oppure un asse legge un valore impossibile per 100 ms): il rover passa in **guida autonoma**; se era già in autonoma continua. Quando il joypad torna a funzionare il rover **resta in autonoma** finché l'operatore non fa 2 click. **All'accensione** il rover resta in manuale, fermo, finché il joypad non si è collegato almeno una volta: la guida autonoma scatta solo se il joypad si perde dopo.

### 4.2 Velocità e controllo
- Velocità massima 0,25 m/s, rotazione massima 2 rad/s.
- **G0** esegue l'anello veloce ogni 10 ms:
  - misura la velocità di ciascuna ruota dal conteggio degli impulsi dell'encoder o dal tempo tra gli impulsi (più preciso alle basse velocità), da decidere dopo le prove a gradino (sez. 6); con il tempo tra gli impulsi serve un timeout di velocità zero quando la ruota è ferma;
  - applica le rampe di accelerazione (0,5 m/s²), frenata dolce (0,35 m/s²) e frenata di emergenza (≥ 1 m/s²);
  - converte velocità e rotazione desiderate nelle velocità delle due ruote (modello uniciclo) e regola ciascuna ruota con un **PID discreto a 10 ms con anti-windup a clamping**, progettato su G(s) = K/(τs+1).
- **H7 e G4** (ogni 20 ms) mandano solo **dove andare** (velocità e rotazione desiderate) e **come frenare** (normale, dolce, emergenza), con **controllo di direzione diverso sulle due board**:

  | | H7 | G4 |
  |---|---|---|
  | Controllo di direzione | Heading PID su bussola, giroscopio e accelerometro (MotionFX, che dà anche pitch e roll) | anello sulla differenza di strada percorsa dalle due ruote (encoder dal G0), senza bussola |
  | Calcoli | `single` | interi `int16`/`int32` (mm/s, mrad) |

- Gli assi della bussola LIS2MDL sono ruotati di 180° rispetto al rover: si corregge nella lettura.
- Il PID è modellato in Simulink e generato con Embedded Coder. La traccia, per la EDC, dice "scrivere in C il PID": se il docente lo chiede scritto a mano (punto aperto 8), si aggiunge la versione a mano, che è di poche righe, e la versione generata serve per il confronto.

### 4.3 Ostacoli
- I sonar si leggono a turno: frontale, sinistro, frontale, destro (40 ms ciascuno).
- Dal momento in cui un sonar vede l'ostacolo a quando i motori frenano passano al massimo **circa 250 ms**. A 0,25 m/s il rover si ferma in circa 15 cm (frenata dolce) o 10 cm (emergenza).

| Situazione | Reazione |
|---|---|
| Marcia avanti, ostacolo davanti a 1 m o meno | frenata dolce fino a fermo: il rover si ferma a circa 85 cm, prima di entrare nella fascia dei 75 cm |
| Ostacolo a 75 cm o meno nella direzione di marcia, o ostacolo in movimento che si avvicina sotto 75 cm | frenata di emergenza |
| Ostacolo **improvviso** sotto 70 cm, in uno qualsiasi dei tre sonar: compare già sotto 70 cm, oppure la distanza cala di oltre 30 cm tra due letture | frenata di emergenza, poi rotazione sul posto, senza avanzare, verso un lato libero (oltre 1 m), anche da fermo e con qualunque comando della levetta; se sono liberi tutti e due, si sceglie quello con più spazio, e a parità il destro (scelta ripetibile, così le prove danno sempre lo stesso risultato); se nessuno è libero resta fermo |
| Da fermo, ostacolo davanti sotto 1 m | non avanza (può ruotare; in manuale con la levetta in avanti vedi sotto) |
| Ostacolo in movimento fra 1,5 e 3 m: visto da un sonar e poi da un altro entro una finestra di tempo | senza fermarsi, sterza verso il lato del **primo** sonar che l'ha visto |
| ToF: ostacolo basso a 15 cm | frenata di emergenza e rotazione verso il lato libero |
| ToF: vuoto oltre 25 cm (scalino) | frenata di emergenza |

- **Finestra per l'ostacolo in movimento:** minimo 160 ms (un giro completo dei sonar), massimo da circa 1,5 s (a 1,5 m) a circa 3 s (a 3 m). Il massimo si calcola dall'apertura del cono del sonar scelto e da una velocità minima dell'ostacolo di 0,5 m/s.
- Mentre il rover ruota, il riconoscimento degli ostacoli improvvisi o in movimento è sospeso, perché la rotazione fa "spostare" anche gli ostacoli fermi.
- **Quanto ruotare:** almeno 45° verso il lato libero (l'angolo dei sonar laterali) e finché davanti ci sono più di 1 m. Finita la rotazione, le prime letture fanno da riferimento: un ostacolo già lì non conta di nuovo come improvviso.
- La regola dei 75 cm vale per il sonar nella direzione in cui si sta andando e per l'ostacolo in movimento che si sta evitando. La traccia dice "entro i 75 cm dal sensore" parlando dell'ostacolo in movimento. Applicarla a qualunque sonar fermerebbe il rover vicino a ogni parete laterale. Si conferma con il docente (punto aperto 1).
- Il ToF si legge quando segnala un nuovo dato (circa 15 volte al secondo in modalità 8×8), non a ogni ciclo da 20 ms.

**Guida manuale con ostacoli** (solo in OPERATIONAL; il rover **resta in manuale**)
1. Levetta in avanti con un ostacolo davanti entro 1 m: il rover frena come in tabella, ignora il comando e ruota sul posto verso un lato libero (scelto come per l'ostacolo improvviso).
2. Quando davanti è libero torna il comando della levetta: se è ancora in avanti, il rover va avanti nella nuova direzione.
3. Sterzata verso un lato con un ostacolo a meno di 50 cm (valore da tarare): si toglie solo la sterzata verso quel lato, il resto del comando resta.
4. Un comando che non va verso un ostacolo si esegue, comprese rotazione sul posto e retromarcia.
5. Nessun lato libero: il rover resta fermo; l'operatore può ruotare o arretrare.
6. Levetta al centro e un ostacolo che si avvicina senza essere improvviso: il rover resta fermo.

La rotazione della regola 1 si interrompe se l'operatore rilascia la levetta o cambia comando; quella per ostacolo improvviso no. Dietro non ci sono sensori, quindi la retromarcia non è protetta.

### 4.4 Retromarcia
- 1 click del pulsante del joypad, da fermo → il rover ruota di 180° e poi va avanti, se davanti è libero.
- **Levetta tirata indietro** → il rover va indietro (vera retromarcia), al massimo 0,10 m/s perché dietro non ci sono sensori.
- La combo per la retromarcia diretta non c'è più: non serve, la retromarcia si fa con la levetta.
- In modalità degradata la retromarcia è vietata.

### 4.5 Ridondanza: H7 e G4
**Diversità.** Le due board seguono la stessa specifica ma sono diverse in tutto il resto:

| | H7 | G4 |
|---|---|---|
| Processore | Cortex-M7 520 MHz | Cortex-M4 170 MHz |
| Supervisione | completa: ToF, sonar (distanze ricevute da G4), bussola | reattiva a soglie: sonar più i dati di ToF, scalino e inclinazione ricevuti da H7 |
| Controllo di direzione | Heading PID con bussola e giroscopio (MotionFX) | anello sulla differenza degli encoder, senza bussola (sez. 4.2) |
| Notazione del modello | Stateflow **a grafico**: stati annidati, eventi, `after`/`duration` | Stateflow **a grafico flat**: un solo livello, nessun `after`/`duration`, contatori espliciti |
| Calcoli | numeri decimali (`single`) | numeri interi `int16`/`int32` (distanze in mm, velocità in mm/s, angoli in mrad) |
| Generazione del codice | Embedded Coder con funzioni rientranti, ottimizzazione `-O2` | Embedded Coder con funzioni non rientranti e dati statici, ottimizzazione `-Os` |
| Autore | autore della H7 | autore della G4 |

**Il punto in comune è Embedded Coder.** La traccia chiede espressamente Stateflow ed Embedded Coder, quindi lo usano tutte e due le board. Il rischio di un errore del generatore che colpisca entrambe si riduce così:
- algoritmi diversi, notazione diversa, aritmetica diversa e impostazioni di generazione diverse, che producono codice C con struttura diversa;
- per ogni board si confronta il codice generato con il modello sugli stessi ingressi (prova SIL);
- per H7 e G4 insieme si confrontano le decisioni sugli stessi dati registrati (prova di confronto H7–G4).

Per il resto le due board non hanno niente in comune oltre al formato dei messaggi. I due autori non si scambiano modelli finché non hanno finito.

**Consenso.** Ogni 20 ms entrambe calcolano velocità, rotazione e tipo di frenata partendo dagli stessi dati e confrontano i comandi:
- se sono uguali (entro 0,03 m/s e 0,25 rad/s), tutto ok;
- se sono diversi, vince **sempre** H7, qualunque sia la durata del disaccordo;
- G4 non può fermare il rover né imporre un comando diverso finché H7 è viva;
- il disaccordo viene solo registrato (log su SD), non cambia il comportamento del rover.

**Board che si blocca.** Se una board non manda messaggi validi per 100 ms:
- l'altra passa in modalità degradata e continua, in manuale con il joypad o in guida autonoma (se muore G4, H7 guida in autonoma con il solo ToF, sez. 4.10);
- l'ESP32, dopo 150 ms, passa al comando dell'altra board (che, in degradata, limita già la velocità);
- l'ESP32, se non riceve niente da nessuna delle due per 200 ms, ferma i motori;
- il G0, se non riceve niente dall'ESP32 per 250 ms, ferma i motori da solo.

Una board esclusa resta esclusa fino allo spegnimento, anche se si riavvia.

### 4.6 Guasti e modalità degradata
**Regola generale.**
- **Guasto grave** → il rover si ferma e resta fermo fino allo spegnimento.
- **Rover cieco** (ToF non disponibile e almeno un sonar non disponibile, oppure ToF non disponibile e G4 persa) → come un guasto grave.
- **Guasto non grave** → il rover passa in **modalità degradata** e continua a muoversi a velocità ridotta, **senza fermarsi**. Per ora, in prova, si torna in modalità normale se il guasto sparisce (sez. 4.10).
- **Batteria bassa o temperatura alta** → come un guasto non grave: il rover passa in modalità degradata, e la velocità ridotta della degradata soddisfa la richiesta della traccia (requisito 22 della sez. 3.1). Quando la batteria torna ≥ 30% per 2 s o la temperatura ≤ 40 °C per 3 s la causa sparisce (isteresi, per non rimbalzare).

**Velocità ridotte:**
- **Livello 1:** 0,12 m/s, in modalità degradata (qualunque sia la causa).
- **Livello 2:** 0,10 m/s, con due guasti non gravi o un guasto che riduce i sensori (ToF, encoder). Con 1092 impulsi per giro della ruota, a 0,10 m/s sono circa 5 impulsi ogni 10 ms; più in basso il controllo diventa meno stabile. Il valore minimo si conferma con le prove EDC.
- **Stop:** con tre guasti non gravi di qualunque tipo (sensori, sonar, batteria bassa, temperatura alta, G4 persa, autotest), o quando il rover diventa cieco.

In modalità degradata:
- le regole della guida manuale con ostacoli e la rotazione per ostacolo improvviso (sez. 4.3) non si applicano;
- nessuna retromarcia;
- frenata di emergenza appena si vede un ostacolo entro 1 m;
- in **guida autonoma degradata**, dopo la frenata il rover **ruota sul posto per cercare un lato libero** e poi riparte. Il lato libero si sceglie con i sensori rimasti: i sonar laterali se G4 è viva, altrimenti le zone sinistra e destra del ToF (colonne 0–1 e 6–7). Se nessun lato è libero resta fermo.

| Guasto | Tipo | Come ce ne accorgiamo | Cosa succede |
|---|---|---|---|
| H7 morta | non grave | nessun messaggio valido per 100 ms | G4 continua da sola in degradata, livello 1 (manuale con il joypad o autonoma) |
| G4 morta | non grave | nessun messaggio valido per 100 ms | H7 continua in degradata, livello 1: manuale con il joypad o autonoma con il solo ToF |
| G4 morta + ToF guasto | grave (cieco) | combinazione dei due casi | stop |
| ToF guasto + almeno un sonar guasto | grave (cieco) | diagnosi dei sensori | stop |
| ESP32 morta | grave | nessun messaggio valido per 100 ms | stop: i comandi non arrivano più al G0 (che comunque ferma i motori dopo 250 ms) |
| G0 muto (ESP32 viva) | grave | 0x040 assente da 250 ms, o mai arrivato entro 2 s dall'accensione | stop |
| Rail 6 V del G0 fuori range | grave | bit 7 di `g0_fault_flags` (0x040) | stop |
| H7 e G4 morte | grave | ESP32 e G0 non ricevono comandi | stop |
| Un motore non risponde | grave | ruota ferma anche se comandata sopra la zona morta, per 0,3 s | stop |
| Driver motori in errore | grave | segnale di guasto del driver | stop |
| Motori fermi senza errore del driver | grave | nessuna ruota si muove per 0,5 s, anche se comandata sopra la zona morta | stop |
| Un encoder guasto | non grave | la ruota gira (lo confermano l'altro encoder e il giroscopio) ma l'encoder non conta | degradata, livello 2. Tutti e due gli encoder guasti → grave (come motore guasto), stop |
| IMU guasta | non grave | non risponde, dati bloccati o impossibili, le due IMU non concordano | degradata, livello 1 |
| Magnetometro (bussola) guasto | non grave | non risponde o dà valori bloccati | degradata, livello 1 |
| ToF guasto (sonar buoni) | non grave | non risponde o dà valori bloccati | degradata, livello 2 |
| Un sonar guasto (ToF buono) | non grave | non risponde o dà valori bloccati | degradata, livello 1 (livello 2 se c'è anche un altro guasto non grave). La H7 lo sa dal flag "sonar OK" di G4 |
| Joypad perso o guasto | – | Bluetooth scollegato, oppure valore impossibile per 100 ms | guida autonoma (sez. 4.1) |
| Temperatura ≥ 45 °C per 3 s | non grave | sensore su G4, valore mandato sul CAN | degradata, finché non torna ≤ 40 °C per 3 s |
| Temperatura ≥ 55 °C per 5 s | grave | sensore su G4 | stop |
| Batteria ≤ 25% per 2 s | non grave | lettura di ciascuna board (G4 e H7) | degradata, finché non torna ≥ 30% per 2 s |
| Batteria ≤ 10% per 2 s | grave | come sopra | stop |
| Autotest dei sensori H7 non concluso | non grave | autotest non finito entro 2 s dall'accensione | degradata; se l'autotest finisce in ritardo la causa sparisce |
| SD guasta | – | errore di scrittura | solo avviso |

**Zona morta dei motori** (misurata sul kit, PR #24): la ruota parte da ferma solo da duty 0,30 e in moto si ferma sotto 0,15. Con un comando più basso la ruota ferma non è un guasto.

### 4.7 Comunicazione
**Bus CAN a 500 kbit/s.** Ogni messaggio ha un numero di sequenza e un CRC, quindi i messaggi vecchi, ripetuti o rovinati si scartano.

Tutti i messaggi sono descritti **una sola volta** nel file `firmware/common/rover.dbc`, con numero di sequenza e CRC come segnali espliciti di ogni messaggio. Da lì si genera il codice di codifica e decodifica per tutte le schede, e gli stessi messaggi da 8 byte viaggiano anche sulle UART, dentro una cornice con CRC. Così l'ESP32 inoltra i messaggi del G0 così come sono, senza tradurli.

| ID | Messaggio | Chi lo manda | Ogni |
|---|---|---|---|
| 0x010 / 0x011 | Stop di emergenza (guasto grave della board che sta comandando) | H7 / G4 | quando serve |
| 0x012 | Stop dell'ESP32 (tutte e due le board mute o escluse) | ESP32 | quando serve |
| 0x018 / 0x019 | Richiesta di escludere l'altra board | H7 / G4 | quando serve |
| 0x020 / 0x021 | Comando di guida (velocità, rotazione, tipo di frenata) | H7 / G4 | 20 ms |
| 0x030–0x033 | Dati dei sensori di H7 | H7 | 20 ms |
| 0x038 / 0x039 / 0x03B | Dati di G4: distanze dei 3 sonar / stato dei sonar (flag "sonar OK") e temperatura / batteria e diagnostica | G4 | 20 ms |
| 0x03A | Comandi del joypad (levetta, click, joypad collegato e valido) | ESP32 | 20 ms |
| 0x040 | Velocità delle ruote e stato del G0 | ESP32 | 20 ms |
| 0x041 | IMU del G0 e tensione del rail 6 V | ESP32 | 50 ms |
| 0x050 | Odometria del G0 | ESP32 | 100 ms |
| 0x058 | Stato dell'ESP32 | ESP32 | 100 ms |

- Il bus è occupato circa al 16%.
- **Perché i dati dei sensori stanno sul CAN e non sulla UART:** la traccia chiede che le board comunichino su CAN. La UART diretta resta una copia di riserva.
- **Nessun messaggio perso sul controller CAN di H7** (MCP2515, solo 2 buffer di ricezione):
  - ogni scheda distribuisce i propri messaggi nei 20 ms, uno ogni 4 ms, invece di mandarli tutti insieme;
  - H7 li legge appena arrivano, tramite interrupt;
  - i due buffer lavorano in cascata.

  Se nelle prove sul banco si perdono comunque messaggi, i dati dei sensori si mandano ogni 40 ms, cioè alla frequenza dei sonar, invece che ogni 20 ms.
- **UART tra H7 e G4:** porta una copia del comando di guida e dei dati dei sensori ogni 20 ms, e degli stop e delle richieste di esclusione quando servono. Se un messaggio CAN arriva rovinato si usa la copia. Se si guasta la UART, il sistema continua.
- **UART tra ESP32 e G0:** comandi verso il G0 e telemetria indietro, con CRC.
- **Prima del CAN (banco EDC):** mentre si cabla il bus CAN, H7 può parlare temporaneamente col G0 attraverso il cavo originale del kit usando lo stesso formato `rover.dbc`, così si provano i controlli EDC senza bloccare il lavoro.
- **SD su H7 (opzionale):** **non** può condividere la SPI con il controller CAN. A 4 Mbit/s un blocco da 512 byte tiene il bus per più di 1 ms, e una SD non permette di rilasciare il CS a metà blocco: si perderebbero messaggi CAN.
  - La SD si usa solo con una periferica dedicata (SDMMC o un'altra SPI su pin liberi), e il task SD non aspetta la fine della scrittura (la scheda può restare occupata 5–20 ms per blocco).
  - Se non c'è una periferica libera, il logging si toglie e nelle prove i dati vanno sulla UART di debug.

### 4.8 Task e tempi (RTSA)
- **Priorità:** più alta ai task con periodo più breve; lo stop di emergenza ha la priorità più alta di tutti.
- **Ordine:** in ogni ciclo i task si passano il turno con una notifica: prima si leggono i sensori, poi si calcola, poi si trasmette.
- **Cambio di modo:**
  - in stop di emergenza i task non essenziali (logging, diagnostica) saltano il loro lavoro;
  - in degradata un task dedicato prende il posto di quello di controllo normale;
  - dallo stop per guasto grave non si torna al normale fino allo spegnimento; dalla degradata, per ora in prova, si torna quando il guasto sparisce (sez. 4.10).
- **Deadline:** ogni task misura i propri tempi. Se un task importante manca la deadline 3 volte di fila, la board smette di trasmettere e l'altra la esclude.

| Scheda | Task principali |
|---|---|
| H7 | Stop (a evento) · CAN (interrupt + ogni 4 ms) · Sensori IMU, bussola e batteria 20 ms → Supervisione 20 ms → Degradata 20 ms (solo in degradata) · ToF (nuovo dato, circa 15 Hz) · UART di riserva 20 ms · Diagnostica 100 ms · SD 200 ms (solo con periferica dedicata). Periodi, deadline e priorità in `docs/specs/h7_task_freertos.md` |
| G4 | Stop (a evento) · Temperatura 10 ms · Sonar 40 ms · Supervisione 20 ms → Trasmissione 20 ms · Degradata 20 ms · Diagnostica 100 ms |
| G0 | Sicurezza (a evento) · PID e rampe 10 ms · Ricezione comandi dall'ESP32 · IMU e odometria 20 ms · Telemetria 20 ms · Diagnostica 100 ms |
| ESP32 | Stop (a evento) · Ricezione CAN e inoltro al G0 ogni 4 ms · Controllo timeout 10 ms · Degradata 20 ms · Stato 100 ms · Joypad Bluetooth 20 ms (timer BTstack sul Core 0) |

### 4.9 Licenze
- File scritti da noi: GPL-3.0-or-later (la traccia chiede GPLv2 o successiva).
- File generati da ST ed Espressif: restano con la loro licenza.
- MotionFX è una libreria chiusa di ST: va aggiunta una nota di permesso nella licenza.

### 4.10 Modello di H7: supervisore e stati
Il modello di H7 rappresenta **solo lo stato interno della H7**: usa solo informazioni che la H7 misura da sola o che le arrivano sul CAN. È diviso in tre parti, ognuna modellata e provata per conto suo:

1. **Classificatore dei guasti**: dai segnali grezzi decide se c'è un guasto grave o non grave (tabella 4.6). Contiene anche i tempi di conferma (es. 100 ms di silenzio di una board) e i controlli dei sensori (valori bloccati o impossibili).
2. **Supervisore**: decide solo la modalità del rover.
3. **Stati**: cosa fa il rover in ciascuna modalità.

**Supervisore**
```
                         INIT
          ┌───────────────┼────────────────┐
 [avvio concluso]   [guasto grave]   [avvio concluso e guasto non grave]
          ▼               │                ▼
     OPERATIONAL ──[guasto non grave]──► DEGRADED
          ▲               │                │
          └──[nessuna causa da 1 s]────────┘
 INIT, OPERATIONAL o DEGRADED ──[guasto grave]──► FAULT_STOP   (definitivo)
```
- Ingressi: `grave_fault`, `minor_fault`, `init_done`. Uscita: `h7_mode` (INIT, OPERATIONAL, DEGRADED, FAULT_STOP).
- **Numeri del modo sul CAN.** I messaggi di comando di H7 e G4 hanno due campi:
  - `fsm_state` = stato del supervisore, uguale su H7 e G4: INIT = 0, OPERATIONAL = 1, DEGRADED = 2, FAULT_STOP = 3. È il valore di `h7_mode` (enum `H7Mode`); la G4 lo confronta con il suo stato;
  - `op_mode` = modalità con il livello di velocità (`rover_op_mode_t` in `rover_params.h`, `rover.dbc`): INIT = 0, NORMAL = 1, DEGRADED_L1 = 2, DEGRADED_L2 = 3, STOP = 4. La H7 lo ricava da `h7_mode` e `speed_level` (DEGRADED → L1 o L2, FAULT_STOP → STOP).
- Il guasto grave ha sempre la precedenza, anche durante l'avvio.
- **INIT (avvio):** si aspetta il primo messaggio valido di G4 e dell'ESP32 e la fine dell'autotest dei sensori della H7 (`selftest_done`), al massimo **2 s**. Una board che non risponde entro 2 s è dichiarata persa (G4 → degradata, ESP32 → stop). Se l'autotest non finisce entro 2 s si esce lo stesso ma in **DEGRADED** (non si può dire che tutto funzioni); se l'autotest finisce più tardi si torna in OPERATIONAL con la solita conferma di 1 s. In INIT il rover sta fermo.
- **In prova:** si torna da DEGRADED a OPERATIONAL quando **nessuna causa di degrado è presente da almeno 1 s**: così un sensore a intermittenza non fa rimbalzare il rover. Se la prova non convince si torna alla degradata definitiva.
- FAULT_STOP è definitivo fino allo spegnimento.
- Il classificatore porta fuori anche le informazioni sulla causa che serviranno allo stato DEGRADED: `g4_lost` (G4 persa) e `n_sensor_faults` (quanti sensori sono guasti tra ToF, magnetometro, IMU, encoder).

**Come è disegnato il modello.** Ogni funzione è un chart separato nel modello Simulink, raggruppato in un'area e collegato agli altri con segnali con nome (niente stati annidati in profondità):

| Area | Blocco | Ingressi → Uscite |
|---|---|---|
| CLASSIFICATORE GUASTI | sottosistema con i chart G4, ESP32, Autotest, Batteria, Temperatura e la funzione Regole che combina le cause | guasti dei sensori, `g4_msg_valid`, `g4_sonar_ok`, `esp_msg_valid`, `batt_pct`, `temp_c`, `selftest_done` → `grave_fault`, `minor_fault`, `init_done`, `g4_lost`, `n_sensor_faults`, `limite_l2` |
| SUPERVISORE | chart del supervisore + blocco del livello di velocità | `grave_fault`, `minor_fault`, `init_done`, `limite_l2` → `h7_mode`, `speed_level` |
| GUIDA | chart MANUAL ↔ AUTONOMOUS | `double_click`, `joypad_ok`, `h7_mode` → `drive_mode` |
| SICUREZZA (da fare) | chart Ostacoli | distanze di sonar e ToF, inclinazione, comando della levetta, `drive_mode`, `h7_mode` → tipo di reazione |

**Regola di fondo: OPERATIONAL = tutto funziona.** Qualunque causa di degrado (sensore guasto, batteria bassa, temperatura alta, G4 persa, …) porta in DEGRADED, e la velocità ridotta dipende **solo dal modo**, non dalla causa:
- INIT e FAULT_STOP → fermo (`speed_level` = 3);
- OPERATIONAL → livello 0 (0,25 m/s);
- DEGRADED → livello 1 (0,12 m/s), o 2 (0,10 m/s) nei casi della sez. 4.6 (il classificatore li segnala con `limite_l2`).

**Cause di DEGRADED nel classificatore**
- guasti non gravi dei sensori (tabella 4.6);
- **sonar guasto** (flag "sonar OK" di G4 a 0), valutato dopo il primo messaggio di G4; se G4 è persa conta solo "G4 persa";
- **batteria bassa**, con isteresi: ≤ 25% per 2 s → bassa; ≥ 30% per 2 s → di nuovo ok;
- **temperatura alta**, con isteresi: ≥ 45 °C per 3 s → alta; ≤ 40 °C per 3 s → di nuovo ok;
- **G4 persa** (nessun messaggio valido per 100 ms, o nessuna risposta entro 2 s dall'accensione);
- **autotest non concluso** entro 2 s dall'accensione.

**Cause di FAULT_STOP nel classificatore:** batteria ≤ 10% per 2 s, temperatura ≥ 55 °C per 5 s, ESP32 persa, motore o driver guasti, rover cieco (ToF guasto e sonar non disponibili o G4 persa; i sonar si valutano dopo il primo messaggio di G4), tre guasti non gravi di qualunque tipo.

Quando tutte le cause spariscono si torna in OPERATIONAL (in prova, vedi sopra), tranne "G4 persa", che resta fino allo spegnimento (sez. 4.5).

**GUIDA**
- si parte da MANUAL e ci si resta finché il joypad non si è collegato almeno una volta;
- MANUAL → AUTONOMOUS con 2 click, oppure con joypad perso o guasto dopo il primo collegamento;
- il doppio click arriva come impulso di 100 ms: conta solo il fronte di salita;
- in FAULT_STOP `drive_mode` resta bloccata all'ultimo valore;
- AUTONOMOUS → MANUAL solo con 2 click (se il joypad torna, il rover resta in autonoma);
- il chart è unico per OPERATIONAL e DEGRADED, quindi la sottomodalità si conserva da sola nel passaggio tra i due;
- in MANUAL: levetta = velocità e rotazione; levetta indietro = retromarcia al massimo a 0,10 m/s; 1 click da fermo = giro di 180° e poi avanti, se davanti è libero (sez. 4.4) – da aggiungere;
- in AUTONOMOUS (sez. 4.1): il rover va dritto alla velocità massima permessa; gli ostacoli li gestisce SICUREZZA, poi riparte dritto. Levetta e click singolo sono ignorati.

**SICUREZZA** (da fare): le reazioni all'ambiente: quelle della sez. 4.3 (sonar, ToF, scalino; in manuale dipendono anche dal comando della levetta) e l'inclinazione (stop in salita oltre +20°, frenata in discesa oltre −20°, sez. 3.3). Il chart sceglie solo il **comportamento** (frenata dolce, emergenza, rotazione, …); velocità e rotazione da mandare al G0 si calcolano in Simulink fuori dal chart.

**Stato DEGRADED**: da definire. Le regole già decise:
- guida manuale o autonoma, ed entrando in DEGRADED si conserva la sottomodalità; per gli ostacoli valgono le regole della degradata (sotto), non quelle di OPERATIONAL;
- G4 morta: niente sonar, la guida autonoma usa il solo ToF; G4 morta con il ToF già guasto è un guasto grave (rover cieco);
- livello 1, oppure 2 con due guasti non gravi o con ToF o encoder guasti (sez. 4.6);
- nessuna retromarcia, frenata di emergenza entro 1 m, in autonoma rotazione verso un lato libero (sez. 4.6).
- Con il solo ToF i lati a ±45° restano scoperti, perché il ToF vede solo davanti (circa 45° di apertura): è un limite accettato, coperto dalla frenata di emergenza entro 1 m.

**Stato FAULT_STOP**: comanda lo stop dei motori e resta fermo.

**Cosa sa la H7**

| Informazione | Da dove arriva | Chi la usa |
|---|---|---|
| Distanze dei tre sonar | G4 (0x038) | SICUREZZA / OSTACOLI |
| Flag "sonar OK" (tutti e tre funzionano) | G4 (0x039) | classificatore (sonar guasto non grave, rover cieco) |
| Temperatura (valore) | G4 (0x039) | classificatore (≥ 45 °C per 3 s non grave, ≥ 55 °C per 5 s grave) |
| Distanze del ToF, scalino | sensore H7 | SICUREZZA / OSTACOLI |
| Inclinazione (pitch, roll) | IMU H7 | SICUREZZA / OSTACOLI |
| Guasto di ToF, magnetometro, IMU | diagnosi dei sensori H7 | classificatore (non grave) |
| Livello della batteria | ADC H7 | classificatore (≤ 25% per 2 s non grave, ≤ 10% per 2 s grave) |
| Encoder, motore, driver | G0 (0x040) | classificatore (encoder non grave, motore e driver gravi) |
| G4 / ESP32 rispondono | messaggi validi negli ultimi 100 ms | classificatore (G4 persa non grave, ESP32 persa grave) |
| Autotest dei sensori finito | H7 all'accensione | classificatore (fine di INIT; non concluso entro 2 s → non grave) |
| Levetta, click, joypad collegato e valido | ESP32 (0x03A) | GUIDA; la levetta anche SICUREZZA / OSTACOLI |

La H7 conosce le **distanze** dei sonar ma non la loro **diagnosi**: dei sonar guasti sa solo quello che dice il flag "sonar OK".

---

## 5. Componenti da scegliere

| Cosa | Proposta | Da verificare |
|---|---|---|
| Sonar | da scegliere dopo una prova a 3 m su un pannello 30×30 cm. Candidati: US-100 o HC-SR04P (funzionano a 3,3 V, quindi niente partitore sull'uscita ECHO verso G4); l'HC-SR04 classico spesso non arriva a 3 m | portata reale e apertura del cono |
| Temperatura | **scelto:** sensore interno STM32G474 (`ADC1_IN16`, calibrazione ST `TS_CAL1`/`TS_CAL2`). Misura la temperatura del die MCU (al banco ~28–29 °C dopo >20 min, margine ~16 °C sui 45 °C; da ripetere sul rover completo). Formula normalizzata a `VREF+ = 3,300 V` (misurati `3,286 V` via ST-LINK → errore `+1,4 °C` a 45 °C, lato sicuro; con `VREF+` superiore a 3,3 V tende a sottostimare, es. ~`-5 °C` a 3,35 V) | verifica termica sul rover completo |
| Joypad | **scelto:** 8BitDo Ultimate 2C, Bluetooth LE, collegato all'ESP32 con Bluepad32 (`third_party/bluepad32`) | – |
| Transceiver CAN | SN65HVD230 (3,3 V) previsto su tutte le schede | nelle prove sono stati usati moduli a 5 V (MCP2551 sulla G4, modulo MCP2515 sulla H7): da sostituire o adattare |
| Batteria | 4×AA o LiPo 2S con step-down | serve per la tabella tensione → percentuale. Il partitore già presente sul G0 legge al massimo 7,26 V: va bene per il rail a 6 V o per 4×AA, non per una LiPo 2S collegata direttamente (8,4 V) |
| Strumenti | secondo ST-LINK, analizzatore logico, sniffer CAN, Tracealyzer, Visual Paradigm, Fritzing | licenza Embedded Coder in MATLAB |
| Generatori | `cantools` (open source) | verificare in MATLAB (`ver`) che ci sia Embedded Coder. Fixed-Point Designer non è indispensabile: G4 usa interi nativi `int16`/`int32` con unità scelte (mm, mm/s, mrad) |

---

## 6. Punti da chiarire con i docenti

1. La regola "fermarsi entro 75 cm" vale per qualunque sonar o solo per l'ostacolo che si sta evitando?
2. Se l'ostacolo in movimento è visto prima dal sonar frontale, da che parte si sterza? (Proposta: dal lato opposto al secondo sonar.)
3. ~~Per i guasti non gravi va bene "prima stop, poi si riparte piano su comando"?~~ **Deciso:** guasto non grave → degradata a velocità ridotta, senza fermarsi (sez. 4.6).
4. "Inversione" a 15 cm (EDC) significa retromarcia o cambiare direzione? (Proposta: ruotare sul posto, perché dietro non ci sono sensori.)
5. ~~Se muore G4 non c'è più il joystick: va bene muovere il rover solo con i pulsanti di H7, o meglio collegare il joystick anche a H7?~~ **Deciso:** il joypad è sull'ESP32, quindi con G4 morta H7 si guida ancora a mano o in autonoma con il ToF (sez. 4.10).
6. Il guasto "il sistema non accetta comandi" riguarda solo il joypad? (Proposta: joypad perso o guasto → guida autonoma, sez. 4.1.)
7. Va bene la licenza GPL-3.0-or-later, con la nota per MotionFX?
8. Il PID può essere generato con Embedded Coder o deve essere scritto a mano in C?
9. ~~Lo stop di G4 quando H7 "sbaglia" è compatibile con la regola "H7 ha la precedenza"?~~ **Deciso:** G4 non può fermare il rover; in caso di disaccordo decide sempre H7 (sez. 4.5).
10. Per la diversità di livello 2 va bene usare Embedded Coder su tutte e due le board, con algoritmi, aritmetica e impostazioni di generazione diversi (sez. 4.5)?
11. Trattandosi di un unico rover, confermate che il PID di basso livello delle ruote resta sul G0 (10 ms) per tutte le consegne (RTSA, EDC e AES), mentre la diversità di livello 2 tra H7 e G4 copre la supervisione, la gestione ostacoli/guasti e il controllo di direzione?
12. ~~La traccia (REQ-OBB-01) chiede un joystick collegato a G4. Va bene un joypad Bluetooth collegato all'ESP32?~~ **Deciso:** il professore approva il joypad sull'ESP32, che manda i comandi sul CAN a H7 e G4. La guida manuale resta possibile anche se muore G4.
13. La traccia (EDC) chiede la "Sensor Fusion MotionEC" per l'Heading PID. Vogliamo usare **MotionFX**, sempre di ST: unisce anche il giroscopio (MotionEC usa solo accelerometro e magnetometro) e dà anche pitch e roll. Va bene?

**Punti ancora in discussione nel gruppo** (non decisi in questo documento):
- velocità in guida autonoma: la massima permessa (0,25 m/s) o un valore più basso (la G4 oggi usa 0,18 m/s);
- 0,25 m/s come velocità massima, da confermare con le prove a terra;
- finestra di tempo per riconoscere un ostacolo in movimento;
- sonar guasti contati uno per uno o come un unico guasto;
- misura della velocità delle ruote: tempo tra due impulsi o impulsi in una finestra fissa (si decide dopo le prove a gradino);
- arbitro dell'ESP32 e lettura del joypad scritti a mano in C invece che in Stateflow;
- dopo il giro di 180° (sez. 4.4 e 4.10): il rover avanza da solo o torna sotto il comando della levetta (oggi la G4 torna alla levetta)? La traccia (REQ-OPZ-04) dice che "procede avanzando in marcia normale"; H7 e G4 devono fare lo stesso;
- come rendere conforme a MISRA `rover.c`, generato da cantools (oggi non lo è).

---

## 7. Organizzazione del repository

```
firmware/common/      rover.dbc (messaggi), parametri (inc/rover_params.h), cantools/ (codec generato),
                      inc/rover_msg.h + src/rover_msg.c (numero di sequenza e CRC)
firmware/stm32_h7/    firmware H7 + EmbeddedCoder/
firmware/stm32_g4/    firmware G4 + EmbeddedCoder/
firmware/stm32_g0/    firmware G0 + EmbeddedCoder/
firmware/esp32/       firmware ESP32 + EmbeddedCoder/
firmware/esp32_sim/   simulatore dei messaggi CAN per i test
models/               modelli Simulink/Stateflow (matlab_stateflow/), UML (uml/)
tools/                strumenti: identificazione dei motori (motor_id), analisi RTSA (rtsa_schedulability)
third_party/          librerie esterne (bluepad32 per il joypad)
tests/                test di unità e di integrazione con i risultati
hardware/             Fritzing, foto e video del cablaggio
docs/                 specifiche, documenti RTSA ed EDC, manuali
media/                video delle prove
```

- Tutti i numeri (soglie, tempi, velocità) stanno in un solo file: `firmware/common/inc/rover_params.h`.
- Il codice generato sta solo nella cartella con il nome dello strumento (`EmbeddedCoder/` o `cantools/`), con un'intestazione che lo dichiara, e non si modifica a mano (sez. 4.0).
