# SPDX-License-Identifier: GPL-3.0-or-later
"""Test di dump_seq: decodifica di g0_seq_log e conversione nel CSV ``motor``."""

from __future__ import annotations

from pathlib import Path
import struct
import tempfile
import unittest

from tools.g0_ident.dump_seq import (
    CAMPIONI_MAX,
    HEADER,
    HEADER_G7,
    MAGIC,
    MAGIC_G7,
    MAGIC_G8,
    build_samples,
    main,
    parse_seq_log,
    read_levels,
)
from tools.motor_id.common import read_motor_csv

LIVELLI = 13
PER_LIVELLO = 150
MAX_LIVELLI = 30
CAMPIONI = LIVELLI * PER_LIVELLO


DUTY = [0, 400, 600, 800, 600, 400, 0, -400, -600, -800, -600, -400, 0]


def _dump(n: int, ticks_r: list[int], ticks_l: list[int], *, stato: int = 2,
          magic: int = MAGIC, prova: int = 1, duty: list[int] | None = None,
          per_livello: int = PER_LIVELLO) -> bytes:
    """Byte di g0_seq_log come in RAM (struttura da 7936 byte; 4036 nel formato G0G8)."""
    duty = DUTY if duty is None else duty
    pad_r = ticks_r + [0] * (CAMPIONI_MAX - len(ticks_r))
    pad_l = ticks_l + [0] * (CAMPIONI_MAX - len(ticks_l))
    zeri = [0] * (MAX_LIVELLI - len(duty))
    vbatt = [6000 + 10 * i for i in range(len(duty))] + zeri
    return (HEADER.pack(magic, n, 1, 2, stato, len(duty), per_livello, prova, MAX_LIVELLI)
            + struct.pack(f"<{MAX_LIVELLI}H", *vbatt)
            + struct.pack(f"<{MAX_LIVELLI}h", *(duty + zeri))
            + struct.pack(f"<{CAMPIONI_MAX}b", *pad_r)
            + struct.pack(f"<{CAMPIONI_MAX}b", *pad_l)
            + (b"" if magic == MAGIC_G8 else bytes([30] * CAMPIONI_MAX + [226] * CAMPIONI_MAX)))


class TestDumpSeq(unittest.TestCase):
    def test_livelli_dallo_script_del_modello(self) -> None:
        livelli = read_levels()
        self.assertEqual(len(livelli), LIVELLI)
        self.assertEqual([round(1000 * v) for v in livelli], DUTY)
        self.assertEqual(livelli[0], 0.0)
        self.assertEqual(livelli[-1], 0.0)
        self.assertEqual(max(livelli), 0.8)
        # gradini entro 0,4 (limite del driver sul canale A)
        passi = [abs(b - a) for a, b in zip(livelli, livelli[1:])]
        self.assertLessEqual(max(passi), 0.4 + 1e-9)

    def test_prove_del_modello(self) -> None:
        for prova, livelli, massimo in ((2, 30, 0.5), (3, 13, 0.9)):
            v = read_levels(prova)
            self.assertEqual(len(v), livelli)
            self.assertEqual(max(v), massimo)
            self.assertEqual(min(v), -massimo)
            meta = livelli // 2
            avanti, indietro = (v[:meta], v[meta:]) if prova == 2 else (v[:7], v[6:])
            self.assertEqual([-x for x in avanti], [x + 0.0 for x in indietro])

    def test_zona_morta(self) -> None:
        duty = [round(1000 * v) for v in read_levels(2)]
        log = parse_seq_log(_dump(CAMPIONI, [1] * CAMPIONI, [2] * CAMPIONI, prova=2,
                                  duty=duty, per_livello=65))
        self.assertEqual((log.prova, len(log.vbatt_mv)), (2, 30))
        self.assertEqual(list(log.duty_deci), duty)
        self.assertEqual(build_samples(log)[66].pwm_r_pct, 150)

    def test_formato_precedente(self) -> None:
        raw = (HEADER_G7.pack(MAGIC_G7, CAMPIONI, 0, 0, 2, LIVELLI, PER_LIVELLO)
               + struct.pack(f"<{LIVELLI}H", *([6000] * LIVELLI))
               + struct.pack(f"<{LIVELLI}h", *DUTY)
               + struct.pack(f"<{CAMPIONI}b", *([3] * CAMPIONI))
               + struct.pack(f"<{CAMPIONI}b", *([4] * CAMPIONI)) + b"\x00\x00")
        log = parse_seq_log(raw)
        self.assertEqual((log.prova, log.ticks_r[-1], log.ticks_l[0]), (1, 3, 4))

    def test_formato_g8(self) -> None:
        log = parse_seq_log(_dump(CAMPIONI, [3] * CAMPIONI, [4] * CAMPIONI, magic=MAGIC_G8))
        self.assertEqual((log.ticks_l[-1], log.duty_r), (4, ()))
        self.assertEqual(build_samples(log)[151].pwm_r_pct, 400)

    def test_prova_del_controllo(self) -> None:
        livelli = [round(1000 * v) for v in read_levels(4)]
        log = parse_seq_log(_dump(CAMPIONI, [3] * CAMPIONI, [2] * CAMPIONI, prova=4,
                                  duty=livelli, per_livello=195))
        self.assertEqual(list(log.duty_deci), livelli)
        riga = build_samples(log)[500]
        self.assertEqual((riga.pwm_r_pct, riga.pwm_l_pct), (300, -300))

    def test_nessuna_corsa(self) -> None:
        with self.assertRaises(ValueError):
            parse_seq_log(_dump(0, [], [], stato=0))

    def test_decodifica(self) -> None:
        ticks_r = [(k % 30) - 15 for k in range(CAMPIONI)]
        ticks_l = [-(k % 7) for k in range(CAMPIONI)]
        log = parse_seq_log(_dump(CAMPIONI, ticks_r, ticks_l))
        self.assertEqual(log.n, CAMPIONI)
        self.assertEqual(log.stato, "completa")
        self.assertEqual(log.saturati, 1)
        self.assertEqual(log.limitati, 2)
        self.assertEqual(list(log.duty_deci), DUTY)
        self.assertEqual(log.vbatt_mv[12], 6120)
        self.assertEqual(list(log.ticks_r), ticks_r)
        self.assertEqual(list(log.ticks_l), ticks_l)

    def test_firma_errata(self) -> None:
        with self.assertRaises(ValueError):
            parse_seq_log(_dump(0, [], [], magic=0))

    def test_corsa_interrotta(self) -> None:
        log = parse_seq_log(_dump(400, [3] * 400, [2] * 400, stato=3))
        self.assertEqual(log.stato, "interrotta")
        samples = build_samples(log)
        self.assertEqual(len(samples), 400)
        self.assertEqual(samples[-1].enc_r_ticks, 1200)
        self.assertEqual(samples[-1].enc_l_ticks, 800)

    def test_duty_applicato_e_conteggi_cumulativi(self) -> None:
        ticks = [5] * CAMPIONI
        samples = build_samples(parse_seq_log(_dump(CAMPIONI, ticks, ticks)))
        # il duty comandato al campione 150 (0,4) è applicato nel periodo che finisce al 151
        self.assertEqual(samples[150].pwm_r_pct, 0)
        self.assertEqual(samples[151].pwm_r_pct, 400)
        self.assertEqual(samples[151].pwm_l_pct, 400)
        self.assertEqual(samples[1051].pwm_r_pct, -400)
        self.assertEqual(samples[151].t_ms, 1510)
        self.assertEqual(samples[-1].enc_r_ticks, 5 * CAMPIONI)
        # 5 conteggi in 10 ms: 5 * 2 pi 32,5 / 1092 / 0,01 = 93,49 mm/s
        self.assertEqual(samples[10].vel_r_mms, 93)
        self.assertEqual(samples[75].v_batt_mv, 6000)
        self.assertEqual(samples[1949].v_batt_mv, 6120)

    def test_csv_da_dump_salvato(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            dump = Path(tmp) / "log.bin"
            out = Path(tmp) / "prova.csv"
            dump.write_bytes(_dump(CAMPIONI, [4] * CAMPIONI, [-4] * CAMPIONI))
            self.assertEqual(main(["--bin", str(dump), "--out", str(out),
                                   "--surface", "test"]), 0)
            ds = read_motor_csv(out, strict_monotonic=True)
            self.assertEqual(len(ds.samples), CAMPIONI)
            self.assertEqual(ds.metadata["stato"], "completa")
            self.assertEqual(ds.metadata["limitati_canale_a"], "2")
            self.assertEqual(ds.samples[-1].enc_l_ticks, -4 * CAMPIONI)


if __name__ == "__main__":
    unittest.main()
