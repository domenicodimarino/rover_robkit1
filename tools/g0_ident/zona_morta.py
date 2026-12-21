# SPDX-License-Identifier: GPL-3.0-or-later
"""Velocità di ogni livello delle prove del G0 e soglie della prova 2 (zona morta).

Legge il CSV ``motor`` scritto da ``dump_seq.py``, stampa la velocità di ogni livello e,
per la prova 2, trova per ogni ruota e verso:
- partenza: primo livello della salita da ferma in cui la ruota gira;
- arresto: ultimo livello della discesa in cui la ruota gira ancora (solo se poi la si vede ferma).
La velocità di un livello è quella media dei suoi ultimi 300 ms.
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
import sys

from tools.motor_id.common import NOMINAL_TS_MS, MotorSample, read_motor_csv

FINESTRA = 30          # campioni alla fine del livello (300 ms)
VEL_MINIMA = 30.0      # conteggi/s: sotto, la ruota è considerata ferma
LIMITE_DESTRA = 400    # duty massimo della destra da ferma (DUTY_SALTO), decimi di %


@dataclass(frozen=True)
class Livello:
    """Duty (decimi di %) e velocità finale di un livello, in conteggi/s."""

    duty_deci: int
    vel_l: float
    vel_r: float
    vbatt_mv: int


def trova_livelli(samples: Sequence[MotorSample]) -> list[Livello]:
    """Divide il CSV in livelli a duty costante e ne calcola la velocità finale."""
    livelli: list[Livello] = []
    inizio = 0
    for k in range(1, len(samples) + 1):
        if k < len(samples) and samples[k].pwm_r_pct == samples[inizio].pwm_r_pct:
            continue
        fine = k - 1
        if fine - inizio >= FINESTRA:
            a, b = samples[fine - FINESTRA], samples[fine]
            dt = FINESTRA * NOMINAL_TS_MS / 1000.0
            livelli.append(Livello(b.pwm_r_pct, (b.enc_l_ticks - a.enc_l_ticks) / dt,
                                   (b.enc_r_ticks - a.enc_r_ticks) / dt, a.v_batt_mv))
        inizio = k
    return livelli


def soglie(livelli: Sequence[Livello], lato: str, verso: int) -> tuple[int | None, int | None]:
    """Duty di partenza e di arresto (decimi di %, senza segno) di una ruota in un verso."""
    ramo = [v for v in livelli if v.duty_deci * verso > 0]
    if not ramo:
        return None, None
    picco = max(range(len(ramo)), key=lambda i: abs(ramo[i].duty_deci))

    def gira(v: Livello) -> bool:
        return verso * (v.vel_l if lato == "l" else v.vel_r) >= VEL_MINIMA

    partenza = next((abs(v.duty_deci) for v in ramo[:picco + 1] if gira(v)), None)
    arresto = None
    for v in ramo[picco:]:
        if not gira(v):
            return partenza, arresto
        arresto = abs(v.duty_deci)
    # ruota mai vista ferma in discesa (es. corsa interrotta): soglia non misurata
    return partenza, None


def testo_partenza(partenza: int | None, lato: str, limitata: bool) -> str:
    """Soglia di partenza da stampare; da ferma la destra non riceve più di 0,40."""
    if lato == "r" and limitata and (partenza is None or partenza > LIMITE_DESTRA):
        return "oltre 0.40, non misurabile"
    return "mai" if partenza is None else f"{partenza / 1000:.2f}"


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Velocità dei livelli e zona morta dalle prove del G0.")
    p.add_argument("csv", type=Path, nargs="+")
    args = p.parse_args(argv)
    for percorso in args.csv:
        ds = read_motor_csv(percorso)
        print(f"{percorso.name}")
        if ds.metadata.get("stato") != "completa":
            print("  attenzione: corsa non completa", file=sys.stderr)
        livelli = trova_livelli(ds.samples)
        print("  duty   sinistra  destra [conteggi/s]  batteria [mV]")
        for v in livelli:
            print(f"  {v.duty_deci / 1000:+.2f}  {v.vel_l:8.0f}  {v.vel_r:6.0f}  {v.vbatt_mv:18d}")
        limitati = ds.metadata.get("limitati_canale_a", "0")
        if limitati != "0":
            print(f"  duty della destra ridotto dal driver per {limitati} periodi")
        if ds.metadata.get("prova") != "2":
            continue
        for lato, nome in (("l", "sinistra"), ("r", "destra")):
            for verso, dir_ in ((1, "avanti"), (-1, "indietro")):
                part, arr = soglie(livelli, lato, verso)
                print(f"  {nome} {dir_}: partenza {testo_partenza(part, lato, limitati != '0')}, "
                      f"arresto {'n.d.' if arr is None else f'{arr / 1000:.2f}'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
