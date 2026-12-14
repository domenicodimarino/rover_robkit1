# Evidenze Driver Sensori STM32G4 (3 Sonar F-L-F-R e Monitor Ambientale) – T33

**Autore:** Giovanni Adinolfi (P2 – STM32G4)  
**Data prova:** 14 dicembre 2026  
**Branch:** `g4/drivers-t33`  
**Hardware target:** NUCLEO-G474RE (STM32G474RET6 Cortex-M4F @ `170 MHz`, `TIM1` Input Capture 3 canali + `ADC1` DMA 4 canali)  
**Verifiche statiche e host:** `tests/unit` `24/24 PASS` · `tests/unit/g4` `146/146 PASS` · `cppcheck --addon=misra` su tutti i 5 moduli puri `App/Src/` = **0 violazioni** · `arm-none-eabi-gcc` (`-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Os -Wall -Wextra -Werror`) = **0 warning, 0 errori**

*(Nota architetturale: il driver `FDCAN1` lato STM32G4 viene fornito dalla PR `#20` `can/stm32-drivers` insieme al driver `MCP2515` H7 per mantenere un'unica API CAN coerente su tutte le board; questa PR consegna i moduli sensori specifici P2.)*

---

## 1. Moduli Implementati in `firmware/stm32_g4/App/`

1. **`g4_sonar_sched.{h,c}` (scheduler 3 sonar `F-L-F-R`, 0 dipendenze HAL/RTOS):**
   - Sequenza anti-crosstalk ciclica `Front -> Left -> Front -> Right` (`40 ms/slot`), clamping a `4000 mm` (`G4_SONAR_MAX_VALID_MM`).
   - Rilevazione ostacoli improvvisi (`< 700 mm` o calo `>= 300 mm` tra due letture consecutive) con sospensione automatica durante la rotazione sul posto (`is_rotating == true`, Spec. Sez. 4.3).
   - Diagnostica guasto per singolo sensore (`sonar_health`: `5` timeout consecutivi -> bit fault `0`, ripristino automatico alla prima lettura valida) e calcolo `sonar_age_ms` saturato a `255 ms`.
2. **`g4_env_monitor.{h,c}` (monitoraggio analogico intero `TMP36` / batteria / joystick):**
   - Soglie e timer di persistenza da `rover_params.h` e Spec. Sez. 4.1 / 4.6:
     - Temperatura `TMP36`: `>= 45.0 C` per `3 s` -> `ROVER_TEMP_WARN` (isteresi `3.0 C`), `>= 55.0 C` per `5 s` -> `ROVER_TEMP_CRIT` (latched -> STOP).
     - Batteria: `<= 25%` per `2 s` -> `G4_BATT_WARN` (isteresi `300 mV`), `<= 10%` per `2 s` -> `G4_BATT_CRIT` (latched -> STOP).
     - Guasto joystick: `< 100` o `> 3995` LSB per `>= 100 ms` -> `joy_fault` (STOP).
   - `g4_env_monitor_requires_degraded()` ritorna `true` solo in assenza di condizioni critiche di `STOP` (`!g4_env_monitor_requires_stop()`).

---

## 2. Verifiche Eseguite

- **`make -C tests/unit/g4 clean test misra`:** `146/146` asserzioni PASS (compresi casi combinati `WARN + CRIT`), **0 violazioni MISRA-C:2012** su tutti e 5 i moduli puri `App/Src/`.
- **`make -C tests/unit clean test`:** `24/24 PASS`.
- **Cross-compilazione ARM Cortex-M4F (`-Os -Wall -Wextra -Werror`):** `0` warning, `0` errori — footprint `g4_sonar_sched.o` = `367 B` Flash / `0 B` RAM, `g4_env_monitor.o` = `464 B` Flash / `0 B` RAM (totale `831 B` Flash, `0 B` RAM statica).
