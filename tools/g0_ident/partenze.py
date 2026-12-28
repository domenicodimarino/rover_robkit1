# SPDX-License-Identifier: GPL-3.0-or-later
"""Esito delle partenze da ferma del G0 (prove 6..9).

Legge il CSV ``_esteso`` scritto da ``dump_seq.py``. Per ogni partenza stampa conteggi e
ritardo di ogni ruota comandata, duty massimo applicato alla destra, tensione minima e cadute di
EN/FAULT; poi il riepilogo per duty e verso. Una ruota è partita se alla fine del livello gira
nel verso chiesto; una partenza tagliata da uno stop vale solo come "interrotta".
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
import csv
from dataclasses import dataclass
from pathlib import Path
import sys

from tools.g0_ident.zona_morta import FINESTRA, VEL_MINIMA
from tools.motor_id.common import NOMINAL_TS_MS

# Livelli da 65 periodi (build_g0_ident_seq.m); all'ultimo ne manca uno, che cade dopo la fine
PERIODI_MIN = 64
CONTEGGI_MOTO = 3      # conteggi nel verso chiesto per dire che la ruota si è mossa


@dataclass(frozen=True)
class Ruota:
    """Conteggi nel verso chiesto, ritardo del movimento [ms] ed esito."""

    conteggi: int
    ritardo_ms: int | None
    partita: bool


@dataclass(frozen=True)
class Partenza:
    """Un livello con duty diverso da zero."""

    t_ms: int
    duty_pct: int
    completa: bool
    destra: Ruota | None
    sinistra: Ruota | None
    applicato_pct: int
    vbatt_min_mv: int
    cadute: int


def leggi_esteso(path: Path) -> list[dict[str, int]]:
    """Righe del CSV esteso, tutte intere."""
    with path.open(encoding="utf-8", newline="") as f:
        return [{k: int(v) for k, v in riga.items()} for riga in csv.DictReader(f)]


def _ruota(ticks: Sequence[int], verso: int) -> Ruota:
    somma = 0
    ritardo = None
    for k, t in enumerate(ticks):
        somma += verso * t
        if ritardo is None and somma >= CONTEGGI_MOTO:
            ritardo = (k + 1) * NOMINAL_TS_MS
    fine = ticks[-FINESTRA:]
    velocita = verso * sum(fine) * 1000.0 / (len(fine) * NOMINAL_TS_MS)
    return Ruota(somma, ritardo, len(ticks) >= PERIODI_MIN and velocita >= VEL_MINIMA)


def trova_partenze(righe: Sequence[dict[str, int]]) -> list[Partenza]:
    """Gruppi di periodi consecutivi con lo stesso duty chiesto, diverso da zero."""
    partenze: list[Partenza] = []
    inizio = 0
    for k in range(1, len(righe) + 1):
        a = righe[inizio]
        if k < len(righe) and all(righe[k][c] == a[c] for c in ("duty_r_pct", "duty_l_pct")):
            continue
        gruppo = righe[inizio:k]
        inizio = k
        duty = a["duty_r_pct"] if a["duty_r_pct"] != 0 else a["duty_l_pct"]
        if duty == 0:
            continue
        verso = 1 if duty > 0 else -1
        partenze.append(Partenza(
            t_ms=a["t_ms"],
            duty_pct=duty,
            completa=len(gruppo) >= PERIODI_MIN,
            destra=_ruota([r["ticks_r"] for r in gruppo], verso) if a["duty_r_pct"] != 0 else None,
            sinistra=_ruota([r["ticks_l"] for r in gruppo], verso) if a["duty_l_pct"] != 0 else None,
            applicato_pct=max((r["appl_r_pct"] for r in gruppo), key=abs),
            vbatt_min_mv=min(r["v_batt_mv"] for r in gruppo),
            cadute=sum(1 for r in gruppo if r["en_bassa"] or r["en_caduta"]),
        ))
    return partenze


def _testo(r: Ruota | None) -> str:
    if r is None:
        return f"{'-':>16s}"
    ritardo = "fermo" if r.ritardo_ms is None else f"{r.ritardo_ms} ms"
    return f"{r.conteggi:6d} {ritardo:>9s}"


def riepilogo(partenze: Sequence[Partenza]) -> list[str]:
    """Una riga per duty: partenze riuscite, tensione minima e cadute."""
    righe = []
    for duty in dict.fromkeys(p.duty_pct for p in partenze):
        gruppo = [p for p in partenze if p.duty_pct == duty]
        intere = [p for p in gruppo if p.completa]
        esiti = [f"{nome} {sum(1 for r in ruote if r.partita)}/{len(ruote)}"
                 for nome, ruote in (("destra", [p.destra for p in intere if p.destra]),
                                     ("sinistra", [p.sinistra for p in intere if p.sinistra])) if ruote]
        interrotte = len(gruppo) - len(intere)
        righe.append(f"  duty {duty / 100:+.2f}: {', '.join(esiti) or 'nessuna partenza intera'}; "
                     f"minimo {min(p.vbatt_min_mv for p in gruppo)} mV; "
                     f"EN/FAULT bassa in {sum(p.cadute for p in gruppo)} periodi"
                     + (f"; {interrotte} interrotta" if interrotte else ""))
    return righe


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Esito delle partenze da ferma (prove 6..9 del G0).")
    p.add_argument("csv", type=Path, nargs="+", help="CSV _esteso scritto da dump_seq")
    args = p.parse_args(argv)
    for percorso in args.csv:
        print(percorso.name)
        partenze = trova_partenze(leggi_esteso(percorso))
        if not partenze:
            print("  nessuna partenza", file=sys.stderr)
            continue
        print("  t [ms]  duty  applicato  destra           sinistra         min [mV]  EN/FAULT")
        for v in partenze:
            print(f"  {v.t_ms:6d}  {v.duty_pct / 100:+.2f}  {v.applicato_pct / 100:+9.2f}  {_testo(v.destra)} "
                  f"{_testo(v.sinistra)}  {v.vbatt_min_mv:7d}  {v.cadute if v.cadute else 'ok'}")
        print("\n".join(riepilogo(partenze)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
