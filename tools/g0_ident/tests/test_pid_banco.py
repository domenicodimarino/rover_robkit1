# SPDX-License-Identifier: GPL-3.0-or-later
"""Test di pid_banco: velocità richieste ed esiti su una corsa sintetica."""

from __future__ import annotations

import math
import unittest

from tools.g0_ident.dump_seq import read_levels
from tools.g0_ident.pid_banco import (ACC_MMS2, ACC_OMEGA, MM_PER_TICK, analizza, leggi_omega,
                                      velocita_ruote)

PER = 195


def _verso(x: float, meta: float, passo: float) -> float:
    return min(x + passo, meta) if x < meta else max(x - passo, meta)


def _corsa(prova: int, guadagno: float) -> tuple[dict[str, list[int]], dict[str, list[int]]]:
    """Ruote che seguono il riferimento, con le rampe e un ritardo del primo ordine di 50 ms."""
    v = read_levels(prova)
    w = leggi_omega(prova)
    enc: dict[str, list[int]] = {"destra": [], "sinistra": []}
    for j, ruota in enumerate(("destra", "sinistra")):
        pos = vel = v_r = w_r = 0.0
        for k in range(PER * len(v)):
            v_r = _verso(v_r, v[k // PER], ACC_MMS2 / 1000.0 * 0.01)
            w_r = _verso(w_r, w[k // PER], ACC_OMEGA * 0.01)
            rif = guadagno * velocita_ruote(v_r, w_r)[j]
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
