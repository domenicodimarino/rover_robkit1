#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Prove al PC delle prove sui motori di app_freertos.c.

Copia da app_freertos.c le funzioni della sequenza e di EN/FAULT, le unisce a test_prove_app.c
con pin e registri simulati e le esegue con i modelli generati g0_ident_seq e g0_motor_driver,
con le prove normali, con i guasti simulati e con le prove del controllo da SW2.
"""

from __future__ import annotations

from pathlib import Path
import re
import subprocess
import sys

QUI = Path(__file__).resolve().parent
G0 = QUI.parents[2] / "firmware" / "stm32_g0"
APP = G0 / "Core" / "Src" / "app_freertos.c"
MODELLI = ("g0_motor_driver", "g0_ident_seq")
FUNZIONI = ("g0_seq_controllo", "g0_seq_satura", "g0_en_leggi", "g0_en_ferma", "g0_seq_registra_esteso",
            "g0_seq_registra_stop", "g0_seq_registra", "g0_seq_step")
CONFIGURAZIONI = {"prove": (0, 0), "guasti simulati": (0, 1), "PID da SW2": (1, 0)}
MACRO = re.compile(r"#define G0_(SEQ|EN|SALTO|SIM|PH_PERIODO|ADC)\w*\s")


def senza_rami_esclusi(testo: str, define: dict[str, int]) -> str:
    """Toglie i rami #if (NOME op 0) esclusi, così resta una sola definizione per macro."""
    uscita: list[str] = []
    pila: list[bool | None] = []
    for riga in testo.split("\n"):
        s = riga.strip()
        if s.startswith("#if"):
            m = re.fullmatch(r"#if \((\w+) (==|!=) 0\)", s)
            noto = define.get(m.group(1)) if m else None
            pila.append(None if noto is None or m is None else (noto == 0) == (m.group(2) == "=="))
            if pila[-1] is not None:
                continue
        elif s == "#else" and pila[-1] is not None:
            pila[-1] = not pila[-1]
            continue
        elif s == "#endif" and pila.pop() is not None:
            continue
        if False not in pila:
            uscita.append(riga)
    return "\n".join(uscita)


def funzione(testo: str, nome: str) -> str:
    m = re.search(rf"^static [^\n;]*\b{nome}\([^;{{]*\)\n\{{.*?^\}}\n", testo, re.M | re.S)
    if m is None:
        raise SystemExit(f"{nome} non trovata in {APP.name}")
    return m.group(0)


def genera(pid: int, guasti: int) -> str:
    define = {"G0_PROVE_MOTORI": 1, "G0_MISURA_TEMPI": 0, "G0_SEQ_ESTESO": 1,
              "G0_GUASTI_SIMULATI": guasti, "G0_PID_DA_SW2": pid}
    app = senza_rami_esclusi(APP.read_text(encoding="utf-8"), define)
    macro = [r for r in app.split("\n") if MACRO.match(r) and "G0_SEQ_ESTESO" not in r]
    fine = app.index("} g0_seq_log_t;")
    tipo = app[app.rindex("typedef struct", 0, fine):fine] + "} g0_seq_log_t;\n"
    init = funzione(app.replace("void MX_FREERTOS_Init(void) {\n", "static void exti_init(void)\n{\n"), "exti_init")
    exti = "\n".join(r for r in init.split("\n") if "EXTI->" in r)
    corpo = "\n".join(funzione(app, n) for n in FUNZIONI)
    testo = "\n".join(f"#define {k} ({v})" for k, v in define.items()) + "\n" + "\n".join(macro) + "\n"
    prova = (QUI / "test_prove_app.c").read_text(encoding="utf-8")
    prova = prova.replace("/* @TIPO@ */", testo + tipo)
    prova = prova.replace("/* @EXTI@ */", exti).replace("/* @FUNZIONI@ */", corpo)
    # Le scritture in FPR1 azzerano i bit a 1
    return re.sub(r"EXTI->FPR1 = (\w+);", r"EXTI->FPR1 &= ~\1;", prova)


def main() -> int:
    build = QUI / "build"
    build.mkdir(exist_ok=True)
    errori = 0
    for nome, (pid, guasti) in CONFIGURAZIONI.items():
        base = build / f"prove_{pid}{guasti}"
        base.with_suffix(".c").write_text(genera(pid, guasti), encoding="utf-8")
        cartelle = [G0 / "EmbeddedCoder" / m for m in MODELLI]
        comando = ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=undefined",
                   *(f"-I{c}" for c in cartelle), str(base.with_suffix(".c")),
                   *(str(c / f"{m}.c") for c, m in zip(cartelle, MODELLI)), "-lm", "-o", str(base)]
        print(f"== {nome}", flush=True)
        if subprocess.run(comando).returncode != 0 or subprocess.run([str(base)]).returncode != 0:
            errori += 1
    return 1 if errori else 0


if __name__ == "__main__":
    sys.exit(main())
