# SPDX-License-Identifier: GPL-3.0-or-later
"""Prove dell'analisi delle partenze da ferma."""

from __future__ import annotations

import unittest

from tools.g0_ident.dump_seq import read_levels
from tools.g0_ident.partenze import riepilogo, trova_partenze


def _righe(prova: int, *, solo_destra: bool, ferma_a: int | None = None, caduta: int | None = None,
           soglia: float = 0.45) -> list[dict[str, int]]:
    """Corsa simulata: sotto la soglia la destra resta ferma, la sinistra parte sempre."""
    livelli = read_levels(prova)
    righe = []
    for k in range(65 * len(livelli) if ferma_a is None else ferma_a):
        d = livelli[(k - 1) // 65] if k > 0 else 0.0
        segno = (d > 0) - (d < 0)
        righe.append({
            "t_ms": 10 * k, "livello": k // 65 + 1, "duty_r_pct": round(100 * d),
            "appl_r_pct": round(100 * d), "duty_l_pct": 0 if solo_destra else round(100 * d),
            "ticks_r": 5 * segno if abs(d) >= soglia else 0, "ticks_l": 0 if solo_destra else 6 * segno,
            "v_batt_mv": 5100 if d else 5400, "en_bassa": 0, "en_caduta": int(k == caduta),
        })
    return righe


class TestPartenze(unittest.TestCase):
    def test_destra_indietro(self) -> None:
        p = trova_partenze(_righe(7, solo_destra=True))
        self.assertEqual([v.duty_pct for v in p], [-40] * 5 + [-45] * 5 + [-50] * 5)
        self.assertTrue(all(v.sinistra is None for v in p))
        destre = [v.destra for v in p if v.destra is not None]
        self.assertEqual([r.partita for r in destre], [False] * 5 + [True] * 10)
        self.assertIsNone(destre[0].ritardo_ms)
        self.assertEqual(destre[5].ritardo_ms, 10)

    def test_due_ruote(self) -> None:
        p = trova_partenze(_righe(8, solo_destra=False))
        self.assertEqual(len(p), 15)
        self.assertTrue(all(v.completa for v in p))
        self.assertIn("destra 0/5, sinistra 5/5; minimo 5100 mV", riepilogo(p)[0])

    def test_interrotta(self) -> None:
        """Una partenza tagliata dallo stop non conta tra le riuscite né tra le fallite.

        L'ultima riga è il campione della caduta, registrato dal G0 dopo lo stop.
        """
        p = trova_partenze(_righe(6, solo_destra=True, ferma_a=65 * 11 + 20, caduta=65 * 11 + 19))
        self.assertFalse(p[-1].completa)
        self.assertEqual((p[-1].duty_pct, p[-1].cadute), (45, 1))
        self.assertIn("nessuna partenza intera", riepilogo(p)[1])
        self.assertIn("1 interrotta", riepilogo(p)[1])

    def test_caduta_al_primo_periodo(self) -> None:
        """La corrente di spunto può far cadere EN/FAULT già nel primo periodo della partenza."""
        p = trova_partenze(_righe(6, solo_destra=True, ferma_a=65 * 11 + 2, caduta=65 * 11 + 1))
        self.assertEqual((p[-1].duty_pct, p[-1].cadute, p[-1].completa), (45, 1, False))

    def test_ruota_nel_verso_sbagliato(self) -> None:
        righe = _righe(6, solo_destra=True)
        for r in righe:
            r["ticks_r"] = -r["ticks_r"]
        self.assertFalse(any(v.destra and v.destra.partita for v in trova_partenze(righe)))


if __name__ == "__main__":
    unittest.main()
