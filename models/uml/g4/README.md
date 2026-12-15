# Modelli UML — Nodo STM32G474RE (P2 / Consegna EDC)

**Autore:** Giovanni Adinolfi (P2 – STM32G4)  
**Target:** `NUCLEO-G474RE` (`STM32G474RET6` Cortex-M4F @ `170 MHz`)  
**Moduli coperti:** `T10` (FreeRTOS 7 task statici), `T33` (3 sonar `F-L-F-R` + monitor temp/batt), `T31` (`USART3` backup + fallback CAN), `T32` (`g4_supervisor` intero puro + controllo direzione encoder `L = 135 mm`), integrazione `g4_can` (PR `#20`) e `rover_msg` (`firmware/common`).

---

## 1. Indice dei Diagrammi UML Esportati (`220 DPI`)

| # | Diagramma UML | Sorgente Graphviz (`.dot`) | Immagine PNG | Scopo (EDC / ESD / RTSA) |
|---:|---|---|---|---|
| 1 | **Component & Deployment** | `src/uml_01_g4_component_architecture.dot` | `figures/uml_01_g4_component_architecture.png` | Architettura HW/SW della `NUCLEO-G474RE`, periferiche, 7 task FreeRTOS, componenti Embedded Coder/C e collegamenti CAN/UART verso `H7`, `ESP32` e `PC` |
| 2 | **State Machine** | `src/uml_02_g4_state_machine.dot` | `figures/uml_02_g4_state_machine.png` | Macchina a stati gerarchica del supervisore G4 (`INIT`, `OPERATIONAL`, `DEGRADED {L1, L2}`, `FAULT_STOP` terminale) con guardie, isteresi e priorita |
| 3 | **Activity / Sequence Flow** | `src/uml_03_g4_sequence_normal_and_failover.dot` | `figures/uml_03_g4_sequence_normal_and_failover.png` | Flusso operativo del ciclo `20 ms`, consenso `H7 <-> G4` (anche in frenata ostacolo/ToF), failover `H7` silente (`DEGRADED_L1`) e fallback `CAN -> USART3` |
| 4 | **Class / Module Diagram** | `src/uml_04_g4_class_modules.dot` | `figures/uml_04_g4_class_modules.png` | Strutture dati, API pubbliche, dipendenze MISRA-C:2012 (`0` violazioni) e impronta ARM Cortex-M4F (`-Os`) di tutti i moduli P2 |

---

## 2. Sequenza Rapida del Ciclo `20 ms` (Mermaid nativo GitHub)

```mermaid
sequenceDiagram
    autonumber
    participant SNR as task_sonar / task_joy_temp
    participant SUP as task_supervision (g4_supervisor)
    participant TX as task_tx (FDCAN1 + USART3)
    participant H7 as STM32H7 (P1)
    participant ESP as ESP32-S3 Arbitro (P4)

    SNR->>SUP: dist F/L/R (F-L-F-R), temp_deci_c, batt_pct
    H7-->>SUP: 0x20 CMD_H7, 0x30..33 ToF/IMU (CAN o backup USART3)
    ESP-->>SUP: 0x3A ESP32_JOYSTICK, 0x40 G0_WHEEL_STATE (v_L, v_R)
    Note over SUP: g4_supervisor_step() intero puro<br/>PI encoder L=135 mm + consenso H7<->G4
    alt Accordo H7 <-> G4 (NORMAL)
        SUP->>TX: xTaskNotifyGive (prec_viol = 0)
        TX->>ESP: CAN 0x21 CMD_G4, 0x38 SONAR, 0x39 TEMP, 0x3B HEALTH
        TX-->>H7: USART3 IT copia backup (14 B, 1.22 ms, 0 ms blocco)
    else H7 silente >= 100 ms (DEGRADED_L1)
        Note over SUP: h7_isolated = 1 permanente<br/>EventGroup -> task_degraded (max 120 mm/s)
        SUP->>TX: xTaskNotifyGive
        TX->>ESP: CAN 0x21 CMD_G4 (ESP32 failover a 150 ms)
    else Disaccordo 3 cicli (60 ms) o Guasto Grave
        SUP->>ESP: CAN 0x11 ESTOP_G4 immediato (Catena 6: 2.06 ms -> G0)
    end
```

---

## 3. Rigenerazione dei PNG da Sorgenti `.dot`

Richiede Graphviz (`dot`):

```bash
for f in uml_01_g4_component_architecture uml_02_g4_state_machine uml_03_g4_sequence_normal_and_failover uml_04_g4_class_modules; do
  dot -Tpng -Gdpi=220 "models/uml/g4/src/${f}.dot" -o "models/uml/g4/figures/${f}.png"
done
```
