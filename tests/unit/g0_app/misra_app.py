#!/usr/bin/env python3
"""Controllo MISRA di app_freertos.c: ammette solo le segnalazioni motivate in EmbeddedCoder/README.md.

Mini Rover STEVAL-ROBKIT1
Copyright (C) 2026 Mini Rover Team
SPDX-License-Identifier: GPL-3.0-or-later
"""

import collections
import concurrent.futures
import pathlib
import re
import subprocess
import sys

FW = pathlib.Path(__file__).resolve().parents[3] / "firmware"
G0 = FW / "stm32_g0"
SRC = G0 / "Core/Src/app_freertos.c"
RTOS = G0 / "Middlewares/Third_Party/FreeRTOS/Source"
INCLUDE = [
    G0 / "Core/Inc", G0 / "App/Inc", G0 / "EmbeddedCoder", FW / "common/inc", FW / "common/cantools",
    G0 / "Drivers/STM32G0xx_HAL_Driver/Inc", G0 / "Drivers/CMSIS/Device/ST/STM32G0xx/Include",
    G0 / "Drivers/CMSIS/Include", G0 / "Drivers/BSP/Components/lsm6dsr", RTOS / "include",
    RTOS / "CMSIS_RTOS_V2", RTOS / "portable/GCC/ARM_CM0",
]
DEFINE = ["USE_HAL_DRIVER", "DEBUG", "STM32G071xx", "CMSIS_device_header=<stm32g0xx.h>",
          "__GNUC__=14", "__ARM_ARCH_6M__=1"]
CONFIG = {
    "normale": [],
    "prove, guasti simulati e misure": ["G0_PROVE_MOTORI=1", "G0_GUASTI_SIMULATI=1", "G0_MISURA_TEMPI=1",
                                        "G0_MISURA_CTRL=1"],
    "prove con misure estese": ["G0_PROVE_MOTORI=1"],
    "prove con misure estese e guasti simulati": ["G0_PROVE_MOTORI=1", "G0_GUASTI_SIMULATI=1"],
    "PID da SW2": ["G0_PROVE_MOTORI=1", "G0_PID_DA_SW2=1"],
    "PID generato": ["G0_PID_GENERATO=1"],
}

TASK = r"t(Safety|Motor|CommRx|Telemetry|ImuOdo|Diag)"

# Regola -> testo ammesso nel punto segnalato
AMMESSE = {
    "2.5": r"#define (G0_SEQ_(MAX_LIVELLI|CAMPIONI|MAGIC|PROVA_CTRL|VUOTA|IN_CORSA|COMPLETA|INTERROTTA|GUASTI|TOLL_DUTY|PROVA_MANOVRE|PAUSA|ESTESO|EN_PER_BYTE|EN_BYTE"
           r"|VBATT_PASSO|PROVA_PARTENZE)|G0_EN_(BASSA|CADUTA|NESSUNA|PROVA_N|PROVA_FINE|PROVA_US)|G0_SALTO_PARTENZE|G0_PID_DA_SW2"
           r"|G0_SIM_(LINEA|ENC_R|ENC_L|TENSIONE|IMU)|G0_PH_PERIODO|G0_TEMPI_(CATENA|PROVE|RX_MAX_MS)|G0_MISURA_PASSI)\b",
    "7.2": r"portYIELD_FROM_ISR\(sveglia\);$",
    "7.3": r"Pull = GPIO_NOPULL;$",
    "8.4": TASK + r"(Handle|_attributes)\b",
    "8.7": TASK + r"_attributes\b|(vApplicationStackOverflowHook|vApplicationMallocFailedHook|MX_FREERTOS_Init"
           r"|g0_assert_failed|g0_tempi_al_tick|HAL_UARTEx_RxEventCallback|HAL_UART_ErrorCallback)\(",
    "8.9": r"g0_(duty_r|duty_l|duty_seq|ctrl_us|seq_avvia|seq_ripeti|misura_max|misura_tot);",
    "11.4": r"\w+_GPIO_Port\b|(TIM1|TIM17|SysTick|SCB|RCC|EXTI)->|__HAL_RCC_(CLEAR_RESET_FLAGS|DBGMCU_CLK_ENABLE)\(\);$"
            r"|__HAL_DBGMCU_FREEZE_(IWDG|TIM1|TIM16)\(\);$",
    "13.4": r"__HAL_TIM_SET_COMPARE\(",
    "14.4": r"portYIELD_FROM_ISR\(sveglia\);$|__HAL_RCC_DBGMCU_CLK_ENABLE\(\);$",
    "17.3": r"taskDISABLE_INTERRUPTS\(\);$",
}
# Header scritti a mano: macro e tipi usati solo da altri file
HEADER = (G0 / "App/Inc", FW / "common/inc")
AMMESSE_HEADER = {"2.3", "2.4", "2.5"}
RIGA = re.compile(r"^(.*):(\d+):(\d+):(\w+):([\w.\-]+):(.*)$")


def analizza(define):
    cmd = ["cppcheck", "--addon=misra", "--std=c11", "--enable=style,information,missingInclude", "--check-level=exhaustive",
           "--suppress=missingIncludeSystem",
           "--template={file}:{line}:{column}:{severity}:{id}:{message}"]
    cmd += [f"-D{d}" for d in DEFINE + define] + [f"-I{i}" for i in INCLUDE] + [str(SRC)]
    esito = subprocess.run(cmd, capture_output=True, text=True, check=False)
    return esito.returncode, esito.stdout + esito.stderr


def main():
    righe = SRC.read_text(encoding="utf-8").splitlines()
    mancanti = [str(i) for i in INCLUDE if not i.is_dir()]
    if mancanti:
        print("Cartelle non trovate:", *mancanti)
        return 1
    ok = True
    with concurrent.futures.ThreadPoolExecutor() as pool:
        risultati = list(pool.map(analizza, CONFIG.values()))
    for nome, (codice, testo) in zip(CONFIG, risultati):
        ammesse = collections.Counter()
        altre = []
        for m in filter(None, map(RIGA.match, testo.splitlines())):
            file, riga, colonna, gravita, regola, messaggio = m[1], int(m[2]), int(m[3]), m[4], m[5], m[6]
            if regola in ("missingInclude", "misra-config", "syntaxError"):
                altre.append(f"{file}:{riga}: {regola}: {messaggio}")
            elif file == str(SRC) and regola.startswith("misra-c2012-"):
                num = regola.removeprefix("misra-c2012-")
                punto = righe[riga - 1][max(colonna - 1, 0):]
                if num in AMMESSE and re.match(AMMESSE[num], punto):
                    ammesse[num] += 1
                else:
                    altre.append(f"riga {riga}: {num}: {righe[riga - 1].strip()}")
            elif pathlib.Path(file).parent in HEADER and regola.startswith("misra-c2012-"):
                if regola.removeprefix("misra-c2012-") not in AMMESSE_HEADER:
                    altre.append(f"{file}:{riga}: {regola}")
            elif file == str(SRC) and gravita in ("error", "warning"):
                altre.append(f"riga {riga}: {regola}: {messaggio}")
        # Nessuna segnalazione ammessa: l'analisi non è arrivata in fondo
        if codice != 0 or not ammesse:
            altre.append(f"analisi non riuscita (codice {codice})")
        elenco = ", ".join(f"{r} x{n}" for r, n in sorted(ammesse.items(), key=lambda x: float(x[0])))
        print(f"[MISRA] {nome}: {sum(ammesse.values())} motivate ({elenco}), {len(altre)} da correggere")
        for a in altre:
            print("  ", a)
        ok = ok and not altre
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
