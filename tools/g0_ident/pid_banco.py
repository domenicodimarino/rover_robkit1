# SPDX-License-Identifier: GPL-3.0-or-later
"""Analisi delle prove del controllo delle ruote (prove 4 e 5 di ``g0_ident_seq``).

Per ogni livello del CSV scritto da ``dump_seq`` dà, per ruota, velocità richiesta e
media nell'ultimo secondo, errore, sovraelongazione, tempo di assestamento (entro il
5%, dalla fine della rampa) e duty medio. La sovraelongazione usa la velocità media su
50 ms: un conteggio in un solo periodo vale 18,7 mm/s.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import re
import sys

from tools.g0_ident.dump_seq import CAMPIONI_MAX, SEQ_SCRIPT, read_levels
from tools.motor_id.common import (
    ENCODER_TICKS_PER_REV,
    NOMINAL_TS_MS,
    WHEEL_RADIUS_MM,
    read_motor_csv,
)

MM_PER_TICK = 2.0 * 3.141592653589793 * WHEEL_RADIUS_MM / ENCODER_TICKS_PER_REV
PASSO_M = 0.135
V_RUOTA_MAX_MMS = 200.0
ACC_MMS2 = 500.0
ACC_OMEGA = 4.0
MEDIA = 5
UN_SECONDO = 1000 // NOMINAL_TS_MS
# Attesa dopo la fine della rampa prima di calcolare la media [s]
ATTESA_S = 0.3


@dataclass(frozen=True)
class Esito:
    """Risultato di un livello per una ruota (velocità in mm/s, tempi in s)."""

    livello: int
    ruota: str
    richiesta: float
    media: float
    errore_pct: float | None
    sovra_pct: float | None
    assest_s: float | None
    duty_pct: float


def leggi_omega(prova: int, script: Path = SEQ_SCRIPT) -> tuple[float, ...]:
    """Rotazione di ogni livello di una prova del controllo, da ``build_g0_ident_seq.m``."""
    testo = script.read_text(encoding="utf-8")
    trovato = re.search(rf"^prove\({prova}\)\.omega\s*=\s*\[([^\]]*)\];", testo, re.MULTILINE)
    if trovato is None:
        raise ValueError(f"Rotazioni della prova {prova} non trovate in {script}")
    return tuple(float(v) for v in trovato.group(1).split())


def velocita_ruote(v: float, omega: float) -> tuple[float, float]:
    """Velocità richieste (destra, sinistra) in mm/s, con il limite comune alle due ruote."""
    destra = 1000.0 * (v + omega * PASSO_M / 2.0)
    sinistra = 1000.0 * (v - omega * PASSO_M / 2.0)
    massimo = max(abs(destra), abs(sinistra))
    scala = V_RUOTA_MAX_MMS / massimo if massimo > V_RUOTA_MAX_MMS else 1.0
    return destra * scala, sinistra * scala


def analizza(enc: dict[str, list[int]], pwm: dict[str, list[int]], prova: int) -> list[Esito]:
    """Calcola gli esiti di tutti i livelli da conteggi cumulativi e duty (decimi di %)."""
    velocita = read_levels(prova)
    omega = leggi_omega(prova)
    n = len(enc["destra"])
    if n % len(velocita) != 0:
        raise ValueError(f"{n} campioni non divisibili per {len(velocita)} livelli: corsa non completa")
    per = n // len(velocita)
    if n != CAMPIONI_MAX:
        raise ValueError(f"{n} campioni invece di {CAMPIONI_MAX}: corsa non completa")
    esiti: list[Esito] = []
    for i in range(len(velocita)):
        richieste = velocita_ruote(velocita[i], omega[i])
        prima = velocita_ruote(velocita[i - 1], omega[i - 1]) if i > 0 else (0.0, 0.0)
        rampa = 0.0
        if i > 0:
            rampa = max(1000.0 * abs(velocita[i] - velocita[i - 1]) / ACC_MMS2,
                        abs(omega[i] - omega[i - 1]) / ACC_OMEGA)
        # Ultimo secondo, o meno se la rampa finisce tardi
        finestra = min(UN_SECONDO, per - 1 - round((rampa + ATTESA_S) * 1000.0 / NOMINAL_TS_MS))
        for j, ruota in enumerate(("destra", "sinistra")):
            e = enc[ruota]
            a, b = i * per, (i + 1) * per - 1
            rif = richieste[j]
            media = (e[b] - e[b - finestra]) * MM_PER_TICK * UN_SECONDO / finestra
            duty = sum(pwm[ruota][b - finestra + 1:b + 1]) / finestra / 10.0
            errore = sovra = assest = None
            if abs(rif) > 0.0:
                errore = 100.0 * (media / rif - 1.0)
                v50 = [(e[k] - e[k - MEDIA]) * MM_PER_TICK / (MEDIA * NOMINAL_TS_MS / 1000.0)
                       for k in range(max(a, MEDIA), b + 1)]
                verso = 1.0 if rif >= prima[j] else -1.0
                sovra = max(0.0, 100.0 * max(verso * (x - rif) for x in v50) / abs(rif))
                # Con 50 ms un conteggio vale 3,7 mm/s: sotto 75 mm/s il 5% non si distingue
                soglia = max(0.05 * abs(rif), 1.01 * MM_PER_TICK / (MEDIA * NOMINAL_TS_MS / 1000.0))
                fuori = [k for k, x in enumerate(v50) if abs(x - rif) > soglia]
                ultimo = (fuori[-1] + 1) * NOMINAL_TS_MS / 1000.0 if fuori else 0.0
                assest = max(0.0, ultimo - rampa)
            esiti.append(Esito(i + 1, ruota, rif, media, errore, sovra, assest, duty))
    return esiti


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("csv", type=Path)
    args = p.parse_args(argv)
    ds = read_motor_csv(args.csv, strict_monotonic=True)
    prova = int(ds.metadata.get("prova", "0"))
    if prova not in (4, 5):
        print(f"Prova {prova}: servono le prove 4 o 5", file=sys.stderr)
        return 1
    if ds.metadata.get("stato") != "completa":
        print("Corsa non completa", file=sys.stderr)
        return 1
    enc = {"destra": [s.enc_r_ticks for s in ds.samples], "sinistra": [s.enc_l_ticks for s in ds.samples]}
    pwm = {"destra": [s.pwm_r_pct for s in ds.samples], "sinistra": [s.pwm_l_pct for s in ds.samples]}
    print("livello ruota     richiesta  media   errore  sovra  assest  duty")

    def campo(x: float | None, formato: str) -> str:
        return "-" if x is None else format(x, formato)

    for r in analizza(enc, pwm, prova):
        print(f"{r.livello:7d} {r.ruota:9s} {r.richiesta:8.1f} {r.media:7.1f} {campo(r.errore_pct, '+.2f'):>7s}% "
              f"{campo(r.sovra_pct, '.1f'):>5s}% {campo(r.assest_s, '.2f'):>5s}s {r.duty_pct:6.1f}%")
    return 0


if __name__ == "__main__":
    sys.exit(main())
