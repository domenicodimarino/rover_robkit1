# SPDX-License-Identifier: GPL-3.0-or-later
"""Test di pid_banco: velocità richieste ed esiti su una corsa sintetica."""

from __future__ import annotations

import math
import unittest

from tools.g0_ident.dump_seq import read_levels
from tools.g0_ident.pid_banco import MM_PER_TICK, analizza, leggi_omega, velocita_ruote

PER = 195


def _corsa(prova: int, guadagno: float) -> tuple[dict[str, list[int]], dict[str, list[int]]]:
    """Ruote che seguono il riferimento con un ritardo del primo ordine di 50 ms."""
    v = read_levels(prova)
    w = leggi_omega(prova)
    enc: dict[str, list[int]] = {"destra": [], "sinistra": []}
    for j, ruota in enumerate(("destra", "sinistra")):
        pos = vel = 0.0
        for k in range(PER * len(v)):
            rif = guadagno * velocita_ruote(v[k // PER], w[k // PER])[j]
            vel += (rif - vel) * 0.2
            pos += vel * 0.01
            enc[ruota].append(math.floor(pos / MM_PER_TICK))
    pwm = {r: [250] * (PER * len(v)) for r in enc}
    return enc, pwm


class TestPidBanco(unittest.TestCase):
    def test_limite_comune(self) -> None:
        destra, sinistra = velocita_ruote(0.2, 2.0)
        self.assertAlmostEqual(destra, 200.0)
        self.assertAlmostEqual(sinistra / destra, 0.065 / 0.335)
        self.assertEqual(velocita_ruote(0.1, 0.0), (100.0, 100.0))

    def test_inseguimento_esatto(self) -> None:
        for prova in (4, 5):
            for r in analizza(*_corsa(prova, 1.0), prova):
                self.assertAlmostEqual(r.duty_pct, 25.0)
                if r.errore_pct is None:
                    self.assertAlmostEqual(r.media, 0.0, delta=0.3)
                else:
                    self.assertLess(abs(r.errore_pct), 0.8)

    def test_errore_rilevato(self) -> None:
        esiti = analizza(*_corsa(4, 1.03), 4)
        self.assertAlmostEqual(esiti[8].errore_pct or 0.0, 3.0, delta=0.3)

    def test_corsa_incompleta(self) -> None:
        enc, pwm = _corsa(4, 1.0)
        with self.assertRaises(ValueError):
            analizza({r: e[:1000] for r, e in enc.items()}, pwm, 4)


if __name__ == "__main__":
    unittest.main()
