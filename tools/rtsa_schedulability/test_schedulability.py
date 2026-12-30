#!/usr/bin/env python3
"""
Unit test per lo script di analisi di schedulabilita globale RTSA (T13).

Mini Rover STEVAL-ROBKIT1
Copyright (C) 2026 Mini Rover Team
SPDX-License-Identifier: GPL-3.0-or-later
"""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from analyze_schedulability import (
    compute_board_rta,
    compute_can_rta,
    compute_end_to_end_chains,
    import_rtsa_csv_overrides,
    liu_layland_bound,
    run_analysis,
)


class TestGlobalSchedulability(unittest.TestCase):
    """Verifica algoritmi Liu & Layland, RTA, CAN RTA, import CSV e sistema completo."""

    def setUp(self) -> None:
        self.model_path = Path(__file__).resolve().parent / "system_model.json"
        self.model = json.loads(self.model_path.read_text(encoding="utf-8"))

    def _g0_board(self) -> dict:
        return next(b for b in self.model["boards"] if b["name"] == "STM32G0")

    def test_liu_layland_known_values(self) -> None:
        self.assertAlmostEqual(liu_layland_bound(1), 1.0, places=6)
        self.assertAlmostEqual(liu_layland_bound(2), 0.828427, places=5)
        self.assertAlmostEqual(liu_layland_bound(6), 0.734772, places=5)

    def test_rta_detects_overload(self) -> None:
        overloaded_board = {
            "id": 99,
            "name": "TEST_OVERLOAD",
            "mcu": "TestMCU",
            "wcet_status": "TEST",
            "blocking_us": 0.0,
            "modes": ["NORMAL"],
            "tasks": [
                {
                    "task_id": 0,
                    "name": "t_high",
                    "priority": 20,
                    "period_us": 10000.0,
                    "deadline_us": 10000.0,
                    "wcet_us": 6000.0,
                    "modes": ["NORMAL"],
                },
                {
                    "task_id": 1,
                    "name": "t_low",
                    "priority": 10,
                    "period_us": 15000.0,
                    "deadline_us": 15000.0,
                    "wcet_us": 6000.0,
                    "modes": ["NORMAL"],
                },
            ],
        }
        res = compute_board_rta(overloaded_board, "NORMAL")
        self.assertFalse(res["all_schedulable"])
        self.assertTrue(res["tasks"][0]["schedulable"])
        self.assertFalse(res["tasks"][1]["schedulable"])

    def test_rta_strictly_bounds_all_measured_wcrts(self) -> None:
        """Verifica che R_RTA >= WCRT_mis su tutte le board con dati empirici (G4, ESP32 e G0)."""
        for board in self.model["boards"]:
            for mode in board["modes"]:
                res = compute_board_rta(board, mode)
                self.assertTrue(res["all_schedulable"])
                for task in res["tasks"]:
                    if task["measured_wcrt_us"] is not None:
                        self.assertGreaterEqual(
                            task["rta_wcrt_us"],
                            task["measured_wcrt_us"],
                            msg=f"{board['name']}.{task['name']} ({mode}): "
                                f"R_RTA={task['rta_wcrt_us']} < WCRT_mis={task['measured_wcrt_us']}",
                        )

    def test_can_bus_rta_schedulable_and_realistic_load(self) -> None:
        can_res = compute_can_rta(self.model["can_bus"])
        self.assertTrue(can_res["all_schedulable"])
        self.assertEqual(len(can_res["messages"]), 19)
        self.assertLess(can_res["utilization_periodic"], 0.25)
        self.assertGreater(can_res["utilization_periodic"], 0.10)

    def test_csv_rtsa_import_updates_wcet(self) -> None:
        csv_content = (
            "# board=G4\n"
            "t_ms,board_id,task_id,release_us,start_us,finish_us,exec_us,resp_us,deadline_us,missed\n"
            "100,2,1,1000,1000,1500,500,510,10000,0\n"
            "110,2,1,11000,11000,11620,620,640,10000,0\n"
        )
        with tempfile.TemporaryDirectory() as tmpdir:
            csv_file = Path(tmpdir) / "sample_g4_rtsa.csv"
            csv_file.write_text(csv_content, encoding="utf-8")
            updated = import_rtsa_csv_overrides(self.model, [csv_file])
            self.assertEqual(updated, 1)
            g4_board = next(b for b in self.model["boards"] if b["name"] == "STM32G4")
            joy_task = next(t for t in g4_board["tasks"] if t["task_id"] == 1)
            self.assertEqual(joy_task["wcet_us"], 620.0)
            self.assertEqual(joy_task["measured_wcrt_us"], 640.0)

    def test_course_utilization_bound_ud(self) -> None:
        """Test sufficiente del corso U_D = sum(C_i / D_i) <= U_LL(n).

        Se U_D supera il bound il test non conclude e deve passare la RTA esatta.
        Succede sulla H7, che ha deadline molto piu corte dei periodi, e sul G0, dove tDiag
        stampa sulla seriale in modo bloccante.
        """
        inconclusive = set()
        for board in self.model["boards"]:
            for mode in board["modes"]:
                res = compute_board_rta(board, mode)
                self.assertGreaterEqual(res["utilization_d"], res["utilization"])
                if not res["ll_d_pass"]:
                    inconclusive.add(board["name"])
                    self.assertTrue(res["all_schedulable"], msg=f"{board['name']} ({mode})")
        self.assertEqual(inconclusive, {"STM32H7", "STM32G0"})

    def test_full_system_analysis_passes_and_under_250ms(self) -> None:
        all_ok, report = run_analysis(self.model_path)
        self.assertTrue(all_ok)
        self.assertIn("Analisi Preliminare di Schedulabilita Globale RTSA", report)
        self.assertIn("U_D", report)
        self.assertIn("STM32G4", report)
        self.assertIn("ESP32", report)
        self.assertIn("STM32H7", report)
        self.assertIn("STM32G0", report)

    def test_h7_rta_matches_task_document(self) -> None:
        """R+J della H7 come nella sez. 6 di docs/specs/h7_task_freertos.md [us].

        Fa eccezione task_sd, il task di priorita piu bassa: lo script non gli somma
        il blocco B di 20 us, il documento si.
        """
        common = {
            "task_stop": 190, "task_can": 340, "task_sensors": 1540,
            "task_supervision": 3190,
        }
        expected = {
            "NORMAL": {**common, "task_tof": 4840, "task_uart": 5140,
                       "task_diag": 5940, "task_sd": 6370},
            "DEGRADED": {**common, "task_degraded": 4340, "task_tof": 5840,
                         "task_uart": 6290, "task_diag": 7090, "task_sd": 7370},
        }
        board = next(b for b in self.model["boards"] if b["name"] == "STM32H7")
        for mode, values in expected.items():
            res = compute_board_rta(board, mode)
            got = {t["name"]: round(t["rta_wcrt_us"]) for t in res["tasks"]}
            self.assertEqual(got, values, msg=mode)

    def test_h7_chain_ends_before_output_instant(self) -> None:
        """La consegna a istante fisso vale solo se la catena finisce entro quell'istante."""
        board = next(b for b in self.model["boards"] if b["name"] == "STM32H7")
        instant = board["chain_output_instant_us"]
        for task in board["tasks"]:
            if task["name"] in ("task_sensors", "task_supervision", "task_degraded"):
                self.assertLessEqual(task["deadline_us"], instant, msg=task["name"])

    def test_g0_model_matches_measurements(self) -> None:
        """WCET e WCRT del G0 = massimi dei CSV della prova; tCommRx conta due attivazioni per cornice."""
        csv_dir = Path(__file__).resolve().parents[2] / "tests" / "integration" / "results" / "rtsa"
        csv_paths = sorted(csv_dir.glob("20261223_g0_rtsa_*.csv"))
        self.assertEqual(len(csv_paths), 8)
        measured = json.loads(self.model_path.read_text(encoding="utf-8"))
        self.assertEqual(import_rtsa_csv_overrides(measured, csv_paths), 6)
        tasks = {t["name"]: t for t in self._g0_board()["tasks"]}
        for task in next(b for b in measured["boards"] if b["name"] == "STM32G0")["tasks"]:
            if task["name"] == "TIM17_IRQ":
                continue
            factor = 2.0 if task["name"] == "tCommRx" else 1.0
            self.assertEqual(tasks[task["name"]]["wcet_us"], factor * task["wcet_us"], msg=task["name"])
            self.assertEqual(tasks[task["name"]]["measured_wcrt_us"], task["measured_wcrt_us"], msg=task["name"])

    def test_g0_telemetry_jitter_covers_imu_response(self) -> None:
        """tTelemetry parte alla fine di tImuOdo: il suo jitter copre il WCRT di tImuOdo."""
        res = {t["name"]: t for t in compute_board_rta(self._g0_board(), "NORMAL")["tasks"]}
        self.assertGreaterEqual(res["tTelemetry"]["release_jitter_us"], res["tImuOdo"]["rta_wcrt_us"])

    def test_g0_estop_chain_includes_command_reception(self) -> None:
        """Catena 6: stop dietro un comando, poi tCommRx e tSafety."""
        boards = {
            (b["name"], mode): compute_board_rta(b, mode) for b in self.model["boards"] for mode in b["modes"]
        }
        chains = compute_end_to_end_chains(
            boards, compute_can_rta(self.model["can_bus"]), self.model["uart_esp32_g0"], 250.0
        )
        self.assertEqual(len(chains), 6)
        for chain in chains:
            self.assertIn("WCRT_G0_tCommRx", chain["components_ms"], msg=chain["name"])
        estop = chains[5]["components_ms"]
        self.assertIn("WCRT_G0_tSafety", estop)
        self.assertAlmostEqual(estop["UART_stop_dietro_un_comando"], 0.304, places=3)

    def test_rta_equal_priority_tasks_interfere_mutually(self) -> None:
        """Due task attivi a pari priorita devono vedersi a vicenda nell'interferenza."""
        board = {
            "id": 98,
            "name": "TEST_EQUAL_PRIO",
            "mcu": "TestMCU",
            "wcet_status": "TEST",
            "blocking_us": 20.0,
            "release_jitter_us": 20.0,
            "modes": ["NORMAL"],
            "tasks": [
                {
                    "task_id": 0,
                    "name": "task_stop",
                    "priority": 40,
                    "period_us": 10000.0,
                    "deadline_us": 2000.0,
                    "wcet_us": 150.0,
                    "modes": ["NORMAL"],
                },
                {
                    "task_id": 1,
                    "name": "task_can_rx",
                    "priority": 36,
                    "period_us": 2000.0,
                    "deadline_us": 600.0,
                    "wcet_us": 150.0,
                    "modes": ["NORMAL"],
                },
                {
                    "task_id": 2,
                    "name": "task_can_tx",
                    "priority": 36,
                    "period_us": 2000.0,
                    "deadline_us": 600.0,
                    "wcet_us": 150.0,
                    "modes": ["NORMAL"],
                },
                {
                    "task_id": 3,
                    "name": "task_low_a",
                    "priority": 10,
                    "period_us": 20000.0,
                    "deadline_us": 20000.0,
                    "wcet_us": 100.0,
                    "modes": ["NORMAL"],
                },
                {
                    "task_id": 4,
                    "name": "task_low_b",
                    "priority": 10,
                    "period_us": 20000.0,
                    "deadline_us": 20000.0,
                    "wcet_us": 200.0,
                    "modes": ["NORMAL"],
                },
            ],
        }
        res = compute_board_rta(board, "NORMAL")
        self.assertTrue(res["all_schedulable"])
        by_name = {t["name"]: round(t["rta_wcrt_us"]) for t in res["tasks"]}
        # Entrambi i task a prio 36 vedono task_stop (150), l'altro pari prio (150), B=20 e J=20 -> 490 us
        self.assertEqual(by_name["task_can_rx"], 490)
        self.assertEqual(by_name["task_can_tx"], 490)
        # Entrambi i task alla priorita minima 10 si interferiscono a vicenda ma senza blocking B (nessun task sotto)
        self.assertEqual(by_name["task_low_a"], 770)
        self.assertEqual(by_name["task_low_b"], 770)


if __name__ == "__main__":
    unittest.main()
