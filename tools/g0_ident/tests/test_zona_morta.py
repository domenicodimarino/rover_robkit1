# SPDX-License-Identifier: GPL-3.0-or-later
"""Test di zona_morta: soglie ritrovate su una ruota simulata con attrito."""

from __future__ import annotations

import unittest

from tools.g0_ident.dump_seq import SeqLog, build_samples, read_levels
from tools.g0_ident.zona_morta import soglie, testo_partenza, trova_livelli


def _ruota(duty: list[float], per: int, parte: float, ferma: float) -> list[int]:
    """Conteggi per periodo: primo ordine (tau 0,1 s) con soglie di partenza e arresto."""
    vel = pos = 0.0
    prec = 0
    ticks = []
    moto = False
    for d in duty:
        for _ in range(per):
            moto = abs(d) >= (ferma if moto else parte) - 1e-9
            obiettivo = 1600.0 * (abs(d) - 0.05) * (1 if d > 0 else -1) if moto else 0.0
            vel += 0.1 * (obiettivo - vel)
            pos += vel * 0.01
            ticks.append(round(pos) - prec)
            prec = round(pos)
    return ticks


class TestZonaMorta(unittest.TestCase):
    def _livelli(self, sinistra: tuple[float, float], destra: tuple[float, float],
                 n: int = 1950):
        duty = list(read_levels(2))
        log = SeqLog(n=n, saturati=0, limitati=0, stato="completa", per_livello=65, prova=2,
                     vbatt_mv=tuple(6000 + 10 * i for i in range(30)), duty_deci=tuple(round(1000 * d) for d in duty),
                     ticks_r=tuple(_ruota(duty, 65, *destra))[:n],
                     ticks_l=tuple(_ruota(duty, 65, *sinistra))[:n])
        return trova_livelli(build_samples(log))

    def test_soglie(self) -> None:
        livelli = self._livelli((0.30, 0.15), (0.40, 0.20))
        self.assertEqual(len(livelli), 30)
        self.assertEqual([v.vbatt_mv for v in livelli], [6000 + 10 * i for i in range(30)])
        for verso in (1, -1):
            self.assertEqual(soglie(livelli, "l", verso), (300, 150))
            self.assertEqual(soglie(livelli, "r", verso), (400, 200))

    def test_ruota_che_non_parte(self) -> None:
        livelli = self._livelli((0.30, 0.15), (0.60, 0.20))
        self.assertEqual(soglie(livelli, "r", 1), (None, None))

        self.assertEqual(testo_partenza(None, "r", True), "oltre 0.40, non misurabile")
        self.assertEqual(testo_partenza(450, "r", True), "oltre 0.40, non misurabile")
        self.assertEqual(testo_partenza(450, "l", True), "0.45")

    def test_corsa_interrotta(self) -> None:
        # fermata nel livello 0,40 in salita e nel livello 0,30 in discesa
        for n in (7 * 65, 11 * 65):
            livelli = self._livelli((0.30, 0.15), (0.30, 0.15), n)
            self.assertEqual(soglie(livelli, "l", 1), (300, None))


if __name__ == "__main__":
    unittest.main()
