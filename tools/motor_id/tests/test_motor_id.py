# SPDX-License-Identifier: GPL-3.0-or-later
"""Suite unittest per acquisizione e identificazione motori open-loop (T22-acq)."""

from __future__ import annotations

from datetime import datetime
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from tools.motor_id.acquire import (
    acquire_from_lines,
    build_acquisition_metadata,
    format_step_command,
    run_active_step_sequence,
)
from tools.motor_id.common import (
    ENCODER_TICKS_PER_REV,
    MOTOR_CSV_HEADER,
    MotorDataset,
    MotorSample,
    WHEEL_RADIUS_MM,
    build_log_filename,
    delta_ticks_to_omega_rads,
    format_metadata_lines,
    omega_rads_to_vel_mms,
    parse_metadata_line,
    parse_motor_row,
    pwm_deci_to_pct,
    pwm_pct_to_deci,
    read_motor_csv,
    vel_mms_to_omega_rads,
    write_motor_csv,
)
from tools.motor_id.identify import (
    detect_encoder_mode,
    format_markdown_report,
    identify_datasets,
)
from tools.motor_id.sim_g0 import MotorPlantParams, SimConfig, simulate_open_loop

REPO_ROOT = Path(__file__).resolve().parents[3]


def _run_module(module: str, args: list[str], *, stdin_text: str | None = None) -> subprocess.CompletedProcess[str]:
    """Esegue un modulo Python del repo in un sottoprocesso."""
    return subprocess.run(
        [sys.executable, "-m", module, *args],
        cwd=REPO_ROOT,
        input=stdin_text,
        capture_output=True,
        text=True,
    )


class TestCommon(unittest.TestCase):
    """Verifica costanti, conversioni, parsing e I/O CSV di ``common.py``."""

    def test_unit_conversions_and_bounds(self) -> None:
        self.assertEqual(ENCODER_TICKS_PER_REV, 1092)
        self.assertAlmostEqual(pwm_deci_to_pct(200), 20.0)
        self.assertAlmostEqual(pwm_deci_to_pct(-450), -45.0)
        self.assertEqual(pwm_pct_to_deci(40.0), 400)
        self.assertEqual(pwm_pct_to_deci(-100.0), -1000)

        self.assertAlmostEqual(vel_mms_to_omega_rads(325.0), 10.0)
        self.assertAlmostEqual(omega_rads_to_vel_mms(10.0), 325.0)
        self.assertAlmostEqual(
            delta_ticks_to_omega_rads(ENCODER_TICKS_PER_REV, 1.0),
            2.0 * math.pi,
        )

        with self.assertRaises(ValueError):
            pwm_pct_to_deci(100.1)
        with self.assertRaises(ValueError):
            pwm_pct_to_deci(float("nan"))
        with self.assertRaises(ValueError):
            vel_mms_to_omega_rads(100.0, wheel_radius_mm=0.0)
        with self.assertRaises(ValueError):
            delta_ticks_to_omega_rads(10, dt_s=0.0)

    def test_parse_motor_row_valid_and_invalid(self) -> None:
        fwd = parse_motor_row("100,200,200,45,44,325,325,6000")
        self.assertEqual(fwd.t_ms, 100)
        self.assertAlmostEqual(fwd.pwm_pct("l"), 20.0)
        self.assertAlmostEqual(fwd.omega_rads("r"), 10.0)

        rev = parse_motor_row("200,-400,-400,-90,-88,-650,-650,5920")
        self.assertAlmostEqual(rev.pwm_pct("l"), -40.0)
        self.assertEqual(rev.vel_mms("l"), -650)

        invalid_rows = (
            "",
            "10,1001,0,0,0,0,0,6000",
            "10,-1001,0,0,0,0,0,6000",
            "-1,0,0,0,0,0,0,6000",
            "10,0,0,0,0,0,0",
            "10,20.5,0,0,0,0,0,6000",
        )
        for bad in invalid_rows:
            with self.assertRaises(ValueError, msg=f"Atteso ValueError per '{bad}'"):
                parse_motor_row(bad)

    def test_metadata_and_filename_helpers(self) -> None:
        self.assertEqual(parse_metadata_line("# board=G0"), ("board", "G0"))
        self.assertIsNone(parse_metadata_line("# solo commento"))
        self.assertEqual(
            format_metadata_lines({"board": "G0", "surface": "floor"}),
            ["# board=G0", "# surface=floor"],
        )
        with self.assertRaises(ValueError):
            format_metadata_lines({"notes": "riga1\nriga2"})

        fname = build_log_filename(
            "Step Open-Loop 6V!",
            timestamp=datetime(2026, 12, 21, 10, 30),
        )
        self.assertEqual(fname, "20261221_1030_g0_motor_step_open_loop_6v.csv")

    def test_csv_roundtrip_utf8_lf_and_monotonic_check(self) -> None:
        samples = [
            MotorSample(0, 0, 0, 0, 0, 0, 0, 6010),
            MotorSample(10, 200, 200, 3, 3, 110, 108, 5990),
            MotorSample(20, 200, 200, 7, 7, 130, 128, 5985),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            csv_path = Path(tmp) / "test_motor.csv"
            written = write_motor_csv(
                csv_path,
                samples,
                metadata={"board": "G0", "test": "roundtrip"},
            )
            self.assertEqual(written, 3)
            raw = csv_path.read_bytes()
            self.assertFalse(raw.startswith(b"\xef\xbb\xbf"))
            self.assertNotIn(b"\r", raw)

            ds = read_motor_csv(csv_path, strict_monotonic=True)
            self.assertEqual(ds.metadata, {"board": "G0", "test": "roundtrip"})
            self.assertEqual(ds.samples, samples)

            bad_mono = Path(tmp) / "dup_t.csv"
            write_motor_csv(
                bad_mono,
                [samples[0], samples[1], samples[1]],
            )
            with self.assertRaises(ValueError):
                read_motor_csv(bad_mono, strict_monotonic=True)

            bad_hdr = Path(tmp) / "bad_hdr.csv"
            bad_hdr.write_text("t_ms,wrong\n0,1\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                read_motor_csv(bad_hdr)


class TestSimG0(unittest.TestCase):
    """Verifica il simulatore offline ``sim_g0.py``."""

    def test_noiseless_first_order_step_and_63_percent_point(self) -> None:
        cfg = SimConfig(
            left=MotorPlantParams(gain_k=0.20, tau_s=0.060, dead_time_s=0.0),
            right=MotorPlantParams(gain_k=0.194, tau_s=0.064, dead_time_s=0.0),
            vel_source="continuous",
        )
        ds = simulate_open_loop(cfg)
        by_t = {s.t_ms: s for s in ds.samples}
        stride_ms = cfg.step_duration_ms + cfg.between_rest_ms

        for idx, level in enumerate(cfg.step_levels_pct):
            t_onset = cfg.pre_rest_ms + idx * stride_ms
            t_end = t_onset + cfg.step_duration_ms - cfg.ts_ms
            expected_l = 0.20 * level
            self.assertAlmostEqual(by_t[t_end].omega_rads("l"), expected_l, delta=0.02)
            ratio_63 = by_t[t_onset + 60].omega_rads("l") / expected_l
            self.assertAlmostEqual(ratio_63, 1.0 - math.exp(-1.0), delta=0.01)

            dticks = by_t[t_end].enc_l_ticks - by_t[t_end - 300].enc_l_ticks
            self.assertAlmostEqual(delta_ticks_to_omega_rads(dticks, 0.300), expected_l, delta=0.05)

    def test_delay_deadzone_ticks_and_vbatt_sag(self) -> None:
        cfg = SimConfig(
            left=MotorPlantParams(gain_k=0.20, tau_s=0.060, dead_time_s=0.010, deadzone_pct=5.0),
            right=MotorPlantParams(gain_k=0.194, tau_s=0.064, dead_time_s=0.010, deadzone_pct=5.0),
            step_levels_pct=(20.0, 80.0),
            vel_source="ticks",
        )
        ds = simulate_open_loop(cfg)
        by_t = {s.t_ms: s for s in ds.samples}

        # A t_onset + 10 ms il ritardo puro L=10 ms mantiene velocità nulla
        self.assertEqual(by_t[310].vel_l_mms, 0)
        # A t=2500 ms (durante il gradino 80%) la tensione batteria scende sotto carico
        self.assertGreater(by_t[0].v_batt_mv, by_t[2500].v_batt_mv)

        dticks_20 = by_t[1490].enc_l_ticks - by_t[1190].enc_l_ticks
        self.assertAlmostEqual(delta_ticks_to_omega_rads(dticks_20, 0.300), 0.20 * 15.0, delta=0.05)

    def test_cli_output_file_and_stream_banner(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out_csv = Path(tmp) / "sim_cli.csv"
            res_file = _run_module("tools.motor_id.sim_g0", ["--output", str(out_csv)])
            self.assertEqual(res_file.returncode, 0, res_file.stderr)
            ds = read_motor_csv(out_csv, strict_monotonic=True)
            self.assertEqual(len(ds.samples), 750)

            res_stream = _run_module(
                "tools.motor_id.sim_g0",
                ["--stream-banner", "--steps", "20"],
            )
            self.assertEqual(res_stream.returncode, 0, res_stream.stderr)
            lines = res_stream.stdout.splitlines()
            self.assertTrue(lines[0].startswith("[G0-SIM]"))
            self.assertIn("Encoder=1092tick/rev", lines[1])
            self.assertIn(MOTOR_CSV_HEADER, lines)

    def test_cli_per_wheel_deadzone(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out_csv = Path(tmp) / "asym_dz.csv"
            res = _run_module(
                "tools.motor_id.sim_g0",
                [
                    "--output",
                    str(out_csv),
                    "--steps",
                    "20,60",
                    "--deadzone-left-pct",
                    "5",
                    "--deadzone-right-pct",
                    "35",
                ],
            )
            self.assertEqual(res.returncode, 0, res.stderr)
            ds = read_motor_csv(out_csv, strict_monotonic=True)
            self.assertEqual(ds.metadata["sim_deadzone_l_pct"], "5")
            self.assertEqual(ds.metadata["sim_deadzone_r_pct"], "35")
            rep = identify_datasets([ds])
            self.assertFalse(rep.left.steps[0].stalled)
            self.assertTrue(rep.right.steps[0].stalled)
            self.assertFalse(rep.right.steps[1].stalled)


class TestIdentify(unittest.TestCase):
    """Verifica segmentazione gradini, stima K/tau/L, qualità ed export."""

    def test_ideal_four_step_identification(self) -> None:
        cfg = SimConfig(
            left=MotorPlantParams(gain_k=0.20, tau_s=0.060, dead_time_s=0.0),
            right=MotorPlantParams(gain_k=0.194, tau_s=0.064, dead_time_s=0.0),
            vel_source="continuous",
        )
        ds = simulate_open_loop(cfg)
        rep = identify_datasets([ds])

        self.assertEqual(len(rep.left.steps), 4)
        self.assertEqual(len(rep.right.steps), 4)
        self.assertEqual(rep.quality.enc_mode, "cumulative")

        assert rep.left.k_mean is not None and rep.right.k_mean is not None
        assert rep.left.k_linear_origin is not None and rep.right.k_linear_origin is not None
        assert rep.left.tau_63_mean_s is not None and rep.right.tau_63_mean_s is not None
        assert rep.left.tau_fit_mean_s is not None and rep.right.tau_fit_mean_s is not None
        assert rep.left.r2_mean is not None and rep.right.r2_mean is not None

        self.assertAlmostEqual(rep.left.k_mean, 0.20, delta=0.20 * 0.005)
        self.assertAlmostEqual(rep.right.k_mean, 0.194, delta=0.194 * 0.005)
        self.assertAlmostEqual(rep.left.k_linear_origin, 0.20, delta=0.20 * 0.005)
        self.assertAlmostEqual(rep.left.tau_63_mean_s, 0.060, delta=0.002)
        self.assertAlmostEqual(rep.left.tau_fit_mean_s, 0.060, delta=0.002)
        self.assertAlmostEqual(rep.right.tau_63_mean_s, 0.064, delta=0.002)
        self.assertAlmostEqual(rep.right.tau_fit_mean_s, 0.064, delta=0.002)
        self.assertGreater(rep.left.r2_mean, 0.999)
        self.assertGreater(rep.right.r2_mean, 0.999)

        for step in rep.left.steps:
            assert step.omega_ss_enc_rads is not None
            self.assertAlmostEqual(step.omega_ss_enc_rads, step.omega_ss_rads, delta=0.05)

    def test_realistic_delayed_deadzone_and_ticks_identification(self) -> None:
        cfg = SimConfig(
            left=MotorPlantParams(gain_k=0.20, tau_s=0.060, dead_time_s=0.010, deadzone_pct=5.0),
            right=MotorPlantParams(gain_k=0.194, tau_s=0.064, dead_time_s=0.010, deadzone_pct=5.0),
            vel_source="ticks",
        )
        ds = simulate_open_loop(cfg)
        rep = identify_datasets([ds])

        assert rep.left.delay_l_mean_s is not None and rep.right.delay_l_mean_s is not None
        assert rep.left.tau_fopdt_mean_s is not None and rep.right.tau_fopdt_mean_s is not None
        assert rep.left.k_affine_slope is not None and rep.right.k_affine_slope is not None
        assert rep.left.deadzone_est_pct is not None and rep.right.deadzone_est_pct is not None

        # Con vel_source="ticks" la media su [t - Ts, t] aggiunge ~0.5*Ts (5 ms) al ritardo apparente
        self.assertAlmostEqual(rep.left.delay_l_mean_s, 0.010, delta=0.008)
        self.assertAlmostEqual(rep.right.delay_l_mean_s, 0.010, delta=0.008)
        self.assertAlmostEqual(rep.left.tau_fopdt_mean_s, 0.060, delta=0.008)
        self.assertAlmostEqual(rep.right.tau_fopdt_mean_s, 0.064, delta=0.008)
        self.assertAlmostEqual(rep.left.k_affine_slope, 0.20, delta=0.20 * 0.05)
        self.assertAlmostEqual(rep.right.k_affine_slope, 0.194, delta=0.194 * 0.05)
        self.assertAlmostEqual(rep.left.deadzone_est_pct, 5.0, delta=1.0)
        self.assertAlmostEqual(rep.right.deadzone_est_pct, 5.0, delta=1.0)
        self.assertTrue(any("zona morta" in w for w in rep.quality.warnings))

    def test_delta_encoder_mode_and_omega_source_encoder(self) -> None:
        cfg = SimConfig(
            left=MotorPlantParams(gain_k=0.20, tau_s=0.060, dead_time_s=0.0),
            right=MotorPlantParams(gain_k=0.194, tau_s=0.064, dead_time_s=0.0),
            step_levels_pct=(40.0, 60.0),
            vel_source="continuous",
        )
        ds_cum = simulate_open_loop(cfg)
        delta_samples: list[MotorSample] = []
        for idx, s in enumerate(ds_cum.samples):
            dl = 0 if idx == 0 else s.enc_l_ticks - ds_cum.samples[idx - 1].enc_l_ticks
            dr = 0 if idx == 0 else s.enc_r_ticks - ds_cum.samples[idx - 1].enc_r_ticks
            delta_samples.append(
                MotorSample(
                    t_ms=s.t_ms,
                    pwm_l_pct=s.pwm_l_pct,
                    pwm_r_pct=s.pwm_r_pct,
                    enc_l_ticks=dl,
                    enc_r_ticks=dr,
                    vel_l_mms=s.vel_l_mms,
                    vel_r_mms=s.vel_r_mms,
                    v_batt_mv=s.v_batt_mv,
                )
            )

        mode, _, _ = detect_encoder_mode(delta_samples)
        self.assertEqual(mode, "delta")

        ds_delta = MotorDataset(metadata=ds_cum.metadata, samples=delta_samples)
        rep = identify_datasets([ds_delta], omega_source="encoder")
        assert rep.left.k_mean is not None and rep.left.tau_63_mean_s is not None
        self.assertAlmostEqual(rep.left.k_mean, 0.20, delta=0.005)
        self.assertAlmostEqual(rep.left.tau_63_mean_s, 0.060, delta=0.008)

    def test_stalled_and_reverse_steps(self) -> None:
        cfg_stall = SimConfig(
            left=MotorPlantParams(gain_k=0.20, tau_s=0.060, deadzone_pct=10.0),
            right=MotorPlantParams(gain_k=0.20, tau_s=0.060, deadzone_pct=10.0),
            step_levels_pct=(5.0, 40.0),
            vel_source="continuous",
        )
        rep_stall = identify_datasets([simulate_open_loop(cfg_stall)])
        self.assertEqual(len(rep_stall.left.steps), 2)
        self.assertTrue(rep_stall.left.steps[0].stalled)
        self.assertFalse(rep_stall.left.steps[1].stalled)
        assert rep_stall.left.k_mean is not None
        self.assertAlmostEqual(rep_stall.left.k_mean, 0.20 * (30.0 / 40.0), delta=0.005)
        self.assertTrue(any("stallo" in w for w in rep_stall.quality.warnings))

        cfg_rev = SimConfig(
            left=MotorPlantParams(gain_k=0.20, tau_s=0.060),
            right=MotorPlantParams(gain_k=0.194, tau_s=0.064),
            step_levels_pct=(-40.0,),
            vel_source="continuous",
        )
        rep_rev = identify_datasets([simulate_open_loop(cfg_rev)])
        step_l = rep_rev.left.steps[0]
        self.assertLess(step_l.omega_ss_rads, 0.0)
        self.assertAlmostEqual(step_l.k_rads_per_pct, 0.20, delta=0.002)
        assert step_l.tau_63_s is not None
        self.assertAlmostEqual(step_l.tau_63_s, 0.060, delta=0.002)

    def test_multifile_and_cli_exports(self) -> None:
        ds_20 = simulate_open_loop(
            SimConfig(
                left=MotorPlantParams(gain_k=0.20, tau_s=0.060),
                right=MotorPlantParams(gain_k=0.194, tau_s=0.064),
                step_levels_pct=(20.0,),
            )
        )
        ds_60 = simulate_open_loop(
            SimConfig(
                left=MotorPlantParams(gain_k=0.20, tau_s=0.060),
                right=MotorPlantParams(gain_k=0.194, tau_s=0.064),
                step_levels_pct=(60.0,),
            )
        )
        rep_multi = identify_datasets([ds_20, ds_60])
        self.assertEqual(len(rep_multi.left.steps), 2)
        self.assertEqual(rep_multi.quality.non_nominal_dt_count, 0)

        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            csv1 = tmp_dir / "s20.csv"
            csv2 = tmp_dir / "s60.csv"
            md_out = tmp_dir / "report.md"
            json_out = tmp_dir / "report.json"
            m_out = tmp_dir / "plot_id.m"
            write_motor_csv(csv1, ds_20.samples, metadata=ds_20.metadata)
            write_motor_csv(csv2, ds_60.samples, metadata=ds_60.metadata)

            proc = _run_module(
                "tools.motor_id.identify",
                [
                    str(csv1),
                    str(csv2),
                    "--md-out",
                    str(md_out),
                    "--json-out",
                    str(json_out),
                    "--matlab-out",
                    str(m_out),
                ],
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn("Riepilogo modello G(s)", md_out.read_text(encoding="utf-8"))
            parsed = json.loads(json_out.read_text(encoding="utf-8"))
            self.assertEqual(len(parsed["source_files"]), 2)
            self.assertIn("detectImportOptions", m_out.read_text(encoding="utf-8"))
            self.assertIn("Riferimenti iniziali PID", format_markdown_report(rep_multi))

    def test_inverted_polarity_detection_and_override(self) -> None:
        cfg = SimConfig(
            left=MotorPlantParams(gain_k=0.20, tau_s=0.060),
            right=MotorPlantParams(gain_k=0.194, tau_s=0.064),
            step_levels_pct=(40.0, 60.0),
            vel_source="continuous",
        )
        ds_pos = simulate_open_loop(cfg)
        inv_samples = [
            MotorSample(
                t_ms=s.t_ms,
                pwm_l_pct=s.pwm_l_pct,
                pwm_r_pct=s.pwm_r_pct,
                enc_l_ticks=-s.enc_l_ticks,
                enc_r_ticks=-s.enc_r_ticks,
                vel_l_mms=-s.vel_l_mms,
                vel_r_mms=-s.vel_r_mms,
                v_batt_mv=s.v_batt_mv,
            )
            for s in ds_pos.samples
        ]
        ds_inv = MotorDataset(metadata=ds_pos.metadata, samples=inv_samples)

        rep_raw = identify_datasets([ds_inv])
        self.assertEqual(len(rep_raw.left.steps), 2)
        self.assertTrue(all(st.sign_inverted and not st.stalled for st in rep_raw.left.steps))
        self.assertTrue(all(st.sign_inverted and not st.stalled for st in rep_raw.right.steps))
        self.assertIsNone(rep_raw.left.k_mean)
        self.assertIsNone(rep_raw.right.k_mean)
        self.assertTrue(any("segno opposto" in w for w in rep_raw.quality.warnings))
        self.assertFalse(any("stallo" in w for w in rep_raw.quality.warnings))
        md_raw = format_markdown_report(rep_raw)
        self.assertIn("SEGNO INVERTITO", md_raw)

        rep_fixed = identify_datasets([ds_inv], invert_left=True, invert_right=True)
        self.assertFalse(any(st.sign_inverted or st.stalled for st in rep_fixed.left.steps))
        self.assertFalse(any(st.sign_inverted or st.stalled for st in rep_fixed.right.steps))
        assert rep_fixed.left.k_mean is not None and rep_fixed.right.k_mean is not None
        assert rep_fixed.left.tau_63_mean_s is not None and rep_fixed.right.tau_63_mean_s is not None
        self.assertAlmostEqual(rep_fixed.left.k_mean, 0.20, delta=0.002)
        self.assertAlmostEqual(rep_fixed.right.k_mean, 0.194, delta=0.002)
        self.assertAlmostEqual(rep_fixed.left.tau_63_mean_s, 0.060, delta=0.002)
        self.assertAlmostEqual(rep_fixed.right.tau_63_mean_s, 0.064, delta=0.002)
        self.assertFalse(any("segno opposto" in w or "stallo" in w for w in rep_fixed.quality.warnings))

        with tempfile.TemporaryDirectory() as tmp:
            inv_csv = Path(tmp) / "inv.csv"
            m_out = Path(tmp) / "plot_inv.m"
            write_motor_csv(inv_csv, inv_samples, metadata=ds_pos.metadata)
            proc = _run_module(
                "tools.motor_id.identify",
                [str(inv_csv), "--invert-left", "--invert-right", "--matlab-out", str(m_out)],
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertNotIn("SEGNO INVERTITO", proc.stdout)
            m_text = m_out.read_text(encoding="utf-8")
            self.assertIn("omega_l = (-1) * double(T.vel_l_mms)", m_text)
            self.assertIn("omega_r = (-1) * double(T.vel_r_mms)", m_text)

        # Fallback monotonicità decrescente in detect_encoder_mode con velocità prossima a zero
        low_vel_inv = [
            MotorSample(t_ms=0, pwm_l_pct=200, pwm_r_pct=200, enc_l_ticks=0, enc_r_ticks=0, vel_l_mms=0, vel_r_mms=0, v_batt_mv=6000),
            MotorSample(t_ms=10, pwm_l_pct=200, pwm_r_pct=200, enc_l_ticks=-2, enc_r_ticks=-2, vel_l_mms=0, vel_r_mms=0, v_batt_mv=6000),
            MotorSample(t_ms=20, pwm_l_pct=200, pwm_r_pct=200, enc_l_ticks=-5, enc_r_ticks=-5, vel_l_mms=0, vel_r_mms=0, v_batt_mv=6000),
        ]
        enc_mode, _, _ = detect_encoder_mode(low_vel_inv)
        self.assertEqual(enc_mode, "cumulative")

    def test_incremental_up_and_down_steps_after_ramp(self) -> None:
        """Verifica gradini incrementali 50% -> 80% -> 50% (es. limite Δduty <= 0.4 su G0)."""
        ts_ms = 10
        ts_s = ts_ms / 1000.0
        k_l, tau_l, dz_l = 0.20, 0.060, 10.0
        k_r, tau_r, dz_r = 0.194, 0.064, 10.0
        delay_steps = 1  # L = 10 ms

        # Profilo: rampa 0->50% (200 ms), plateau 50% (800 ms), 80% (1200 ms), 50% (1200 ms), rampa 50->0% (200 ms)
        pwm_profile: list[float] = []
        pwm_profile.extend(2.5 * i for i in range(20))   # 0 -> 47.5%
        pwm_profile.extend([50.0] * 80)                  # baseline 50%
        pwm_profile.extend([80.0] * 120)                 # gradino +30%
        pwm_profile.extend([50.0] * 120)                 # gradino -30%
        pwm_profile.extend(50.0 - 2.5 * i for i in range(1, 21))

        def _eff_u(u_pct: float, dz: float) -> float:
            if abs(u_pct) <= dz:
                return 0.0
            return math.copysign(abs(u_pct) - dz, u_pct)

        alpha_l = math.exp(-ts_s / tau_l)
        alpha_r = math.exp(-ts_s / tau_r)
        w_l = 0.0
        w_r = 0.0
        enc_l_f = 0.0
        enc_r_f = 0.0
        hist_u: list[float] = []
        samples: list[MotorSample] = []

        for idx, u_pct in enumerate(pwm_profile):
            samples.append(
                MotorSample(
                    t_ms=idx * ts_ms,
                    pwm_l_pct=pwm_pct_to_deci(u_pct),
                    pwm_r_pct=pwm_pct_to_deci(u_pct),
                    enc_l_ticks=round(enc_l_f),
                    enc_r_ticks=round(enc_r_f),
                    vel_l_mms=round(omega_rads_to_vel_mms(w_l)),
                    vel_r_mms=round(omega_rads_to_vel_mms(w_r)),
                    v_batt_mv=6000,
                )
            )
            hist_u.append(u_pct)
            u_del = hist_u[idx - delay_steps] if idx >= delay_steps else 0.0
            w_l_next = alpha_l * w_l + (1.0 - alpha_l) * (k_l * _eff_u(u_del, dz_l))
            w_r_next = alpha_r * w_r + (1.0 - alpha_r) * (k_r * _eff_u(u_del, dz_r))
            enc_l_f += 0.5 * (w_l + w_l_next) * ts_s * (ENCODER_TICKS_PER_REV / (2.0 * math.pi))
            enc_r_f += 0.5 * (w_r + w_r_next) * ts_s * (ENCODER_TICKS_PER_REV / (2.0 * math.pi))
            w_l = w_l_next
            w_r = w_r_next

        ds = MotorDataset(metadata={"board": "G0", "mode": "ram_incremental"}, samples=samples)
        rep = identify_datasets([ds])

        self.assertEqual(len(rep.left.steps), 2)
        self.assertEqual(len(rep.right.steps), 2)

        up_l, dn_l = rep.left.steps
        up_r, dn_r = rep.right.steps
        self.assertAlmostEqual(up_l.pwm_init_pct, 50.0)
        self.assertAlmostEqual(up_l.pwm_pct, 80.0)
        self.assertAlmostEqual(up_l.delta_pwm_pct, 30.0)
        self.assertAlmostEqual(dn_l.pwm_init_pct, 80.0)
        self.assertAlmostEqual(dn_l.pwm_pct, 50.0)
        self.assertAlmostEqual(dn_l.delta_pwm_pct, -30.0)

        for st, k_exp, tau_exp in (
            (up_l, k_l, tau_l),
            (dn_l, k_l, tau_l),
            (up_r, k_r, tau_r),
            (dn_r, k_r, tau_r),
        ):
            self.assertFalse(st.stalled)
            self.assertFalse(st.sign_inverted)
            self.assertAlmostEqual(st.k_rads_per_pct, k_exp, delta=0.005)
            assert st.tau_fopdt_s is not None and st.delay_l_s is not None and st.r2_fopdt is not None
            self.assertAlmostEqual(st.tau_fopdt_s, tau_exp, delta=0.006)
            self.assertAlmostEqual(st.delay_l_s, 0.010, delta=0.004)
            self.assertGreater(st.r2_fopdt, 0.995)

        assert rep.left.deadzone_est_pct is not None and rep.right.deadzone_est_pct is not None
        self.assertAlmostEqual(rep.left.deadzone_est_pct, dz_l, delta=0.5)
        self.assertAlmostEqual(rep.right.deadzone_est_pct, dz_r, delta=0.5)

        md = format_markdown_report(rep)
        self.assertIn("50.0 -> 80.0", md)
        self.assertIn("80.0 -> 50.0", md)

        # Verifica anche con omega_source='encoder'
        rep_enc = identify_datasets([ds], omega_source="encoder")
        assert rep_enc.left.k_mean is not None and rep_enc.right.k_mean is not None
        self.assertAlmostEqual(rep_enc.left.k_mean, k_l, delta=0.008)
        self.assertAlmostEqual(rep_enc.right.k_mean, k_r, delta=0.008)

        # Verifica rilevamento polarita invertita anche su gradini incrementali
        inv_samples = [
            MotorSample(
                t_ms=s.t_ms,
                pwm_l_pct=s.pwm_l_pct,
                pwm_r_pct=s.pwm_r_pct,
                enc_l_ticks=-s.enc_l_ticks,
                enc_r_ticks=-s.enc_r_ticks,
                vel_l_mms=-s.vel_l_mms,
                vel_r_mms=-s.vel_r_mms,
                v_batt_mv=s.v_batt_mv,
            )
            for s in samples
        ]
        rep_inv = identify_datasets([MotorDataset(metadata={}, samples=inv_samples)])
        self.assertTrue(all(st.sign_inverted for st in rep_inv.left.steps))
        rep_inv_fix = identify_datasets(
            [MotorDataset(metadata={}, samples=inv_samples)],
            invert_left=True,
            invert_right=True,
        )
        self.assertFalse(any(st.sign_inverted for st in rep_inv_fix.left.steps))
        assert rep_inv_fix.left.k_mean is not None
        self.assertAlmostEqual(rep_inv_fix.left.k_mean, k_l, delta=0.005)

    def test_staircase_from_rest_ignores_final_zero(self) -> None:
        """Verifica scalinata 0 -> 30 -> 60 -> 90 -> 60 -> 30 -> 0 (5 gradini, stop a 0 ignorato)."""
        ts_ms = 10
        ts_s = ts_ms / 1000.0
        k_val, tau_s = 0.20, 0.050
        alpha = math.exp(-ts_s / tau_s)
        levels = [(0.0, 20), (30.0, 60), (60.0, 60), (90.0, 60), (60.0, 60), (30.0, 60), (0.0, 40)]

        w = 0.0
        enc_f = 0.0
        t_idx = 0
        samples: list[MotorSample] = []
        for u_pct, count in levels:
            for _ in range(count):
                samples.append(
                    MotorSample(
                        t_ms=t_idx * ts_ms,
                        pwm_l_pct=pwm_pct_to_deci(u_pct),
                        pwm_r_pct=pwm_pct_to_deci(u_pct),
                        enc_l_ticks=round(enc_f),
                        enc_r_ticks=round(enc_f),
                        vel_l_mms=round(omega_rads_to_vel_mms(w)),
                        vel_r_mms=round(omega_rads_to_vel_mms(w)),
                        v_batt_mv=6000,
                    )
                )
                w_next = alpha * w + (1.0 - alpha) * (k_val * u_pct)
                enc_f += 0.5 * (w + w_next) * ts_s * (ENCODER_TICKS_PER_REV / (2.0 * math.pi))
                w = w_next
                t_idx += 1

        rep = identify_datasets([MotorDataset(metadata={}, samples=samples)])
        self.assertEqual(len(rep.left.steps), 5)
        self.assertEqual(
            [(st.pwm_init_pct, st.pwm_pct) for st in rep.left.steps],
            [(0.0, 30.0), (30.0, 60.0), (60.0, 90.0), (90.0, 60.0), (60.0, 30.0)],
        )
        assert rep.left.k_mean is not None and rep.left.tau_fit_mean_s is not None
        self.assertAlmostEqual(rep.left.k_mean, k_val, delta=0.005)
        self.assertAlmostEqual(rep.left.tau_fit_mean_s, tau_s, delta=0.004)

    def test_mixed_rest_and_incremental_deadzone_k_separation_and_short_pre_warning(self) -> None:
        """Verifica che k_mean non mescoli da riposo (0->30) e incrementali con deadzone 10% + warning < 5*tau."""
        ts_ms = 10
        ts_s = ts_ms / 1000.0
        k_true, tau_s, dz_pct = 0.20, 0.060, 10.0
        alpha = math.exp(-ts_s / tau_s)
        levels = [(0.0, 20), (30.0, 100), (60.0, 100), (90.0, 100), (60.0, 100), (30.0, 100), (0.0, 40)]

        w = 0.0
        enc_f = 0.0
        t_idx = 0
        samples: list[MotorSample] = []
        for u_pct, count in levels:
            u_eff = max(0.0, u_pct - dz_pct)
            for _ in range(count):
                samples.append(
                    MotorSample(
                        t_ms=t_idx * ts_ms,
                        pwm_l_pct=pwm_pct_to_deci(u_pct),
                        pwm_r_pct=pwm_pct_to_deci(u_pct),
                        enc_l_ticks=round(enc_f),
                        enc_r_ticks=round(enc_f),
                        vel_l_mms=round(omega_rads_to_vel_mms(w)),
                        vel_r_mms=round(omega_rads_to_vel_mms(w)),
                        v_batt_mv=6000,
                    )
                )
                w_next = alpha * w + (1.0 - alpha) * (k_true * u_eff)
                enc_f += 0.5 * (w + w_next) * ts_s * (ENCODER_TICKS_PER_REV / (2.0 * math.pi))
                w = w_next
                t_idx += 1

        rep = identify_datasets([MotorDataset(metadata={}, samples=samples)])
        self.assertEqual(len(rep.left.steps), 5)
        self.assertFalse(rep.left.steps[0].is_incremental)
        self.assertTrue(all(st.is_incremental for st in rep.left.steps[1:]))
        # Gradino da riposo: K_secante = 0.20 * (30-10)/30 = 0.1333
        self.assertAlmostEqual(rep.left.steps[0].k_rads_per_pct, 0.20 * 20.0 / 30.0, delta=0.005)
        # k_mean deve usare solo i gradini incrementali (0.200), non la media mista (0.187)
        self.assertEqual(rep.left.k_mean_source, "incremental")
        assert rep.left.k_mean is not None and rep.left.k_from_rest_mean is not None
        self.assertAlmostEqual(rep.left.k_mean, k_true, delta=0.005)
        self.assertAlmostEqual(rep.left.k_from_rest_mean, 0.20 * 20.0 / 30.0, delta=0.005)
        self.assertIn("gradini misti", format_markdown_report(rep))

        # Plateau precedente corto (< 5*tau): tau=80 ms -> 5*tau=400 ms, baseline 220 ms -> warning atteso
        tau_slow = 0.080
        alpha_slow = math.exp(-ts_s / tau_slow)
        short_levels = [(0.0, 10), (50.0, 23), (80.0, 100)]
        w = 0.0
        enc_f = 0.0
        t_idx = 0
        short_samples: list[MotorSample] = []
        for u_pct, count in short_levels:
            for _ in range(count):
                short_samples.append(
                    MotorSample(
                        t_ms=t_idx * ts_ms,
                        pwm_l_pct=pwm_pct_to_deci(u_pct),
                        pwm_r_pct=pwm_pct_to_deci(u_pct),
                        enc_l_ticks=round(enc_f),
                        enc_r_ticks=round(enc_f),
                        vel_l_mms=round(omega_rads_to_vel_mms(w)),
                        vel_r_mms=round(omega_rads_to_vel_mms(w)),
                        v_batt_mv=6000,
                    )
                )
                w_next = alpha_slow * w + (1.0 - alpha_slow) * (k_true * u_pct)
                enc_f += 0.5 * (w + w_next) * ts_s * (ENCODER_TICKS_PER_REV / (2.0 * math.pi))
                w = w_next
                t_idx += 1

        rep_short = identify_datasets([MotorDataset(metadata={}, samples=short_samples)])
        self.assertTrue(any("< 5*tau" in msg for msg in rep_short.quality.warnings))


class TestAcquire(unittest.TestCase):
    """Verifica filtro stream, modalità attiva e CLI di ``acquire.py``."""

    def test_acquire_from_lines_filtering_and_drop_non_monotonic(self) -> None:
        lines = [
            "[BOOT] G0 Motor Test\n",
            "# board=G0\n",
            "\n",
            f"{MOTOR_CSV_HEADER}\n",
            "0,0,0,0,0,0,0,6000\n",
            "10,200,200,5,5,100,100,5980\n",
            "10,200,200,5,5,100,100,5980\n",
            "15,1001,200,5,5,100,100,5980\n",
            "20,200,200,10,10,110,110,5980\n",
            "30,200,200,15,15,120,120,5980\n",
        ]
        samples, meta, ignored, malformed, non_mono = acquire_from_lines(
            lines, max_samples=3, drop_non_monotonic=True
        )
        self.assertEqual(meta, {"board": "G0"})
        self.assertEqual(ignored, 1)
        self.assertEqual(malformed, 1)
        self.assertEqual(non_mono, 1)
        self.assertEqual([s.t_ms for s in samples], [0, 10, 20])

        merged = build_acquisition_metadata(
            meta,
            board="G0",
            description="step_openloop",
            surface="bench",
            baud=115200,
            fw_commit="abc1234",
            notes="prova banco",
        )
        self.assertEqual(merged["baud"], "115200")
        self.assertEqual(merged["fw_commit"], "abc1234")
        self.assertEqual(merged["surface"], "bench")

    def test_active_step_sequence_and_stop_on_interrupt(self) -> None:
        self.assertEqual(format_step_command(40.0, 40.0, 1200), "STEP 400 400 1200\n")

        sent: list[str] = []
        t_cur = [0.0]

        def fake_clock() -> float:
            t_cur[0] += 0.25
            return t_cur[0]

        collected = run_active_step_sequence(
            lambda: "0,200,200,0,0,0,0,6000\n",
            lambda data: sent.append(data.decode("ascii")),
            [20.0],
            pre_rest_ms=100,
            step_ms=400,
            rest_ms=100,
            clock_fn=fake_clock,
        )
        self.assertEqual(sent[0], "STEP 200 200 400\n")
        self.assertEqual(sent[-1], "STOP\n")
        self.assertGreaterEqual(len(collected), 1)

        sent_ki: list[str] = []

        def raise_ki() -> str | None:
            raise KeyboardInterrupt

        with self.assertRaises(KeyboardInterrupt):
            run_active_step_sequence(
                raise_ki,
                lambda data: sent_ki.append(data.decode("ascii")),
                [20.0],
                pre_rest_ms=100,
                step_ms=400,
                rest_ms=100,
                clock_fn=lambda: 0.0,
            )
        self.assertEqual(sent_ki, ["STOP\n"])

    def test_cli_pipe_sim_to_acquire_and_identify(self) -> None:
        sim_proc = _run_module(
            "tools.motor_id.sim_g0",
            ["--stream-banner", "--steps", "20,40,60,80"],
        )
        self.assertEqual(sim_proc.returncode, 0, sim_proc.stderr)

        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            acq_proc = _run_module(
                "tools.motor_id.acquire",
                [
                    "--stdin",
                    "--out-dir",
                    str(tmp_dir),
                    "--description",
                    "step_openloop_sim",
                    "--surface",
                    "sim",
                    "--identify",
                ],
                stdin_text=sim_proc.stdout,
            )
            self.assertEqual(acq_proc.returncode, 0, acq_proc.stderr)
            self.assertIn("ignorate=3, malformate=0, non_monotone=0", acq_proc.stderr)
            self.assertIn("## Riepilogo modello G(s)", acq_proc.stdout)

            csv_files = list(tmp_dir.glob("*_g0_motor_step_openloop_sim.csv"))
            self.assertEqual(len(csv_files), 1)
            raw = csv_files[0].read_bytes()
            self.assertFalse(raw.startswith(b"\xef\xbb\xbf"))
            self.assertNotIn(b"\r", raw)
            ds = read_motor_csv(csv_files[0], strict_monotonic=True)
            self.assertEqual(len(ds.samples), 750)

    @unittest.skipIf(
        importlib.util.find_spec("serial") is not None,
        "pyserial è installato in questo ambiente",
    )
    def test_missing_pyserial_reports_clean_error(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            proc = _run_module(
                "tools.motor_id.acquire",
                ["--port", "/dev/null", "--out-dir", tmp],
            )
            self.assertEqual(proc.returncode, 2)
            self.assertIn("pyserial", proc.stderr)
            self.assertNotIn("Traceback", proc.stderr)


if __name__ == "__main__":
    unittest.main()
