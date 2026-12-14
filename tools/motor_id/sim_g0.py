# SPDX-License-Identifier: GPL-3.0-or-later
"""Simulatore offline della scheda STM32G0 per test open-loop (T22-acq).

Genera sequenze a gradino PWM nel formato CSV ``motor`` definito in
``docs/specs/log_format.md`` (Sez. 3.1) secondo il modello ridotto del 1o ordine
con eventuale ritardo puro:

    G(s) = K / (tau * s + 1) * exp(-L * s)

Supporta scrittura su file CSV oppure streaming su stdout (con banner iniziale
simulato e pacing temporale) per testare ``acquire.py`` e ``identify.py`` senza
hardware reale.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime
import math
from pathlib import Path
import random
import sys
import time

from .common import (
    DEFAULT_STEP_LEVELS_PCT,
    ENCODER_TICKS_PER_REV,
    INT16_MAX,
    INT16_MIN,
    MOTOR_CSV_HEADER,
    NOMINAL_TS_MS,
    NOMINAL_VBATT_MV,
    WHEEL_RADIUS_MM,
    MotorDataset,
    MotorSample,
    delta_ticks_to_omega_rads,
    format_metadata_lines,
    omega_rads_to_vel_mms,
    pwm_deci_to_pct,
    pwm_pct_to_deci,
    write_motor_csv,
)

# Parametri fisici di default (coerenti con STEVAL-ROBKIT1-2 e PDF 2v2 Sez. 2.2)
DEFAULT_K_L: float = 0.20
DEFAULT_K_R: float = 0.194
DEFAULT_TAU_L_S: float = 0.060
DEFAULT_TAU_R_S: float = 0.064
DEFAULT_DELAY_S: float = 0.010
DEFAULT_DEADZONE_PCT: float = 0.0

DEFAULT_PRE_REST_MS: int = 300
DEFAULT_STEP_DURATION_MS: int = 1200
DEFAULT_BETWEEN_REST_MS: int = 600
DEFAULT_VBATT_SAG_MV_AT_100PCT: float = 350.0
DEFAULT_SEED: int = 42

MS_PER_SECOND: float = 1000.0
PCT_FULL_SCALE: float = 100.0
TWO_MOTORS_PCT_SCALE: float = 200.0

VALID_VEL_SOURCES: tuple[str, str] = ("continuous", "ticks")

def _build_boot_banner(ts_ms: int, ticks_per_rev: int) -> tuple[str, ...]:
    """Costruisce il banner simulato di boot coerente con periodo ed encoder configurati."""
    return (
        "[G0-SIM] STEVAL-ROBKIT1-2 Open-Loop Test Firmware v0.1",
        f"[G0-SIM] PWM=20kHz Ts={ts_ms}ms Encoder={ticks_per_rev}tick/rev",
        "[G0-SIM] Starting CSV motor telemetry stream...",
    )


@dataclass(frozen=True)
class MotorPlantParams:
    """Parametri del modello del 1o ordine di un singolo asse motore."""

    gain_k: float
    tau_s: float
    dead_time_s: float = 0.0
    deadzone_pct: float = 0.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.gain_k) or self.gain_k <= 0.0:
            raise ValueError(f"Guadagno K non valido: {self.gain_k}")
        if not math.isfinite(self.tau_s) or self.tau_s <= 0.0:
            raise ValueError(f"Costante di tempo tau_s non valida: {self.tau_s}")
        if not math.isfinite(self.dead_time_s) or self.dead_time_s < 0.0:
            raise ValueError(f"Tempo morto dead_time_s non valido: {self.dead_time_s}")
        if (
            not math.isfinite(self.deadzone_pct)
            or self.deadzone_pct < 0.0
            or self.deadzone_pct >= PCT_FULL_SCALE
        ):
            raise ValueError(
                f"Deadzone PWM non valida ({self.deadzone_pct}%): attesa [0, 100)"
            )


@dataclass(frozen=True)
class SimConfig:
    """Configurazione completa della simulazione open-loop a gradini."""

    left: MotorPlantParams
    right: MotorPlantParams
    step_levels_pct: tuple[float, ...] = DEFAULT_STEP_LEVELS_PCT
    ts_ms: int = NOMINAL_TS_MS
    pre_rest_ms: int = DEFAULT_PRE_REST_MS
    step_duration_ms: int = DEFAULT_STEP_DURATION_MS
    between_rest_ms: int = DEFAULT_BETWEEN_REST_MS
    vbatt_idle_mv: int = NOMINAL_VBATT_MV
    vbatt_sag_mv_at_100pct: float = DEFAULT_VBATT_SAG_MV_AT_100PCT
    vel_source: str = "continuous"
    vel_noise_std_rads: float = 0.0
    seed: int = DEFAULT_SEED
    wheel_radius_mm: float = WHEEL_RADIUS_MM
    ticks_per_rev: int = ENCODER_TICKS_PER_REV

    def __post_init__(self) -> None:
        if self.ts_ms <= 0:
            raise ValueError(f"Periodo ts_ms non valido: {self.ts_ms}")
        if not self.step_levels_pct:
            raise ValueError("Almeno un livello di gradino PWM è richiesto")
        for level in self.step_levels_pct:
            # Verifica range convertendo in decimi di %
            pwm_pct_to_deci(level)
        if self.pre_rest_ms < 0 or self.pre_rest_ms % self.ts_ms != 0:
            raise ValueError(
                f"pre_rest_ms ({self.pre_rest_ms}) deve essere >= 0 e multiplo di ts_ms ({self.ts_ms})"
            )
        if (
            self.step_duration_ms < self.ts_ms
            or self.step_duration_ms % self.ts_ms != 0
        ):
            raise ValueError(
                f"step_duration_ms ({self.step_duration_ms}) deve essere >= ts_ms e multiplo di {self.ts_ms}"
            )
        if self.between_rest_ms < 0 or self.between_rest_ms % self.ts_ms != 0:
            raise ValueError(
                f"between_rest_ms ({self.between_rest_ms}) deve essere >= 0 e multiplo di ts_ms ({self.ts_ms})"
            )
        if self.vbatt_idle_mv < 0:
            raise ValueError(f"vbatt_idle_mv non valido: {self.vbatt_idle_mv}")
        if (
            not math.isfinite(self.vbatt_sag_mv_at_100pct)
            or self.vbatt_sag_mv_at_100pct < 0.0
        ):
            raise ValueError(
                f"vbatt_sag_mv_at_100pct non valido: {self.vbatt_sag_mv_at_100pct}"
            )
        if self.vel_source not in VALID_VEL_SOURCES:
            raise ValueError(
                f"vel_source non valido '{self.vel_source}': atteso {VALID_VEL_SOURCES}"
            )
        if not math.isfinite(self.vel_noise_std_rads) or self.vel_noise_std_rads < 0.0:
            raise ValueError(
                f"vel_noise_std_rads non valido: {self.vel_noise_std_rads}"
            )
        if not math.isfinite(self.wheel_radius_mm) or self.wheel_radius_mm <= 0.0:
            raise ValueError(f"wheel_radius_mm non valido: {self.wheel_radius_mm}")
        if self.ticks_per_rev <= 0:
            raise ValueError(f"ticks_per_rev non valido: {self.ticks_per_rev}")


@dataclass
class _ChannelRuntime:
    """Stato interno di simulazione di un singolo canale motore."""

    plant: MotorPlantParams
    pole_a: float
    delay_steps: int
    omega: float = 0.0
    tick_accum: float = 0.0
    enc_ticks: int = 0
    u_eff_hist: list[float] | None = None

    def __post_init__(self) -> None:
        self.u_eff_hist = []

    def step(
        self,
        sample_idx: int,
        pwm_pct: float,
        ts_s: float,
        config: SimConfig,
        rng: random.Random,
    ) -> tuple[int, int]:
        """Avanza di un campione ts_s e restituisce (enc_ticks, vel_mms)."""
        assert self.u_eff_hist is not None
        u_eff = _apply_deadzone(pwm_pct, self.plant.deadzone_pct)
        self.u_eff_hist.append(u_eff)

        if sample_idx == 0:
            omega_meas = 0.0
        else:
            u_idx = sample_idx - 1 - self.delay_steps
            u_delayed = self.u_eff_hist[u_idx] if u_idx >= 0 else 0.0
            omega_prev = self.omega
            self.omega = (
                self.pole_a * omega_prev
                + (1.0 - self.pole_a) * self.plant.gain_k * u_delayed
            )
            dtheta = 0.5 * (omega_prev + self.omega) * ts_s
            self.tick_accum += (dtheta / (2.0 * math.pi)) * config.ticks_per_rev
            enc_now = round(self.tick_accum)
            delta_ticks = enc_now - self.enc_ticks
            self.enc_ticks = enc_now

            if config.vel_source == "ticks":
                omega_meas = delta_ticks_to_omega_rads(
                    delta_ticks, ts_s, config.ticks_per_rev
                )
            else:
                omega_meas = self.omega

        if config.vel_noise_std_rads > 0.0 and sample_idx > 0:
            omega_meas += rng.gauss(0.0, config.vel_noise_std_rads)

        vel_mms = round(omega_rads_to_vel_mms(omega_meas, config.wheel_radius_mm))
        vel_clamped = max(INT16_MIN, min(INT16_MAX, vel_mms))
        return self.enc_ticks, vel_clamped


def _apply_deadzone(pwm_pct: float, deadzone_pct: float) -> float:
    """Applica una zona morta simmetrica al comando PWM in percentuale."""
    if abs(pwm_pct) <= deadzone_pct:
        return 0.0
    return math.copysign(abs(pwm_pct) - deadzone_pct, pwm_pct)


def build_step_profile(config: SimConfig) -> list[tuple[int, int, int]]:
    """Costruisce il profilo temporale ``(t_ms, pwm_l_deci, pwm_r_deci)``."""
    profile: list[tuple[int, int, int]] = []
    t_ms = 0

    def _append_segment(duration_ms: int, pwm_deci: int) -> None:
        nonlocal t_ms
        n_steps = duration_ms // config.ts_ms
        for _ in range(n_steps):
            profile.append((t_ms, pwm_deci, pwm_deci))
            t_ms += config.ts_ms

    _append_segment(config.pre_rest_ms, 0)
    for level_pct in config.step_levels_pct:
        pwm_deci = pwm_pct_to_deci(level_pct)
        _append_segment(config.step_duration_ms, pwm_deci)
        _append_segment(config.between_rest_ms, 0)

    return profile


def simulate_open_loop(config: SimConfig) -> MotorDataset:
    """Esegue la simulazione open-loop a gradini con discretizzazione ZOH esatta."""
    ts_s = config.ts_ms / MS_PER_SECOND
    rng = random.Random(config.seed)
    profile = build_step_profile(config)

    left_rt = _ChannelRuntime(
        plant=config.left,
        pole_a=math.exp(-ts_s / config.left.tau_s),
        delay_steps=round(config.left.dead_time_s / ts_s),
    )
    right_rt = _ChannelRuntime(
        plant=config.right,
        pole_a=math.exp(-ts_s / config.right.tau_s),
        delay_steps=round(config.right.dead_time_s / ts_s),
    )

    samples: list[MotorSample] = []
    for idx, (t_ms, pwm_l_deci, pwm_r_deci) in enumerate(profile):
        pwm_l_pct = pwm_deci_to_pct(pwm_l_deci)
        pwm_r_pct = pwm_deci_to_pct(pwm_r_deci)

        enc_l, vel_l = left_rt.step(idx, pwm_l_pct, ts_s, config, rng)
        enc_r, vel_r = right_rt.step(idx, pwm_r_pct, ts_s, config, rng)

        avg_load = (abs(pwm_l_pct) + abs(pwm_r_pct)) / TWO_MOTORS_PCT_SCALE
        v_batt_mv = max(
            0, round(config.vbatt_idle_mv - config.vbatt_sag_mv_at_100pct * avg_load)
        )

        samples.append(
            MotorSample(
                t_ms=t_ms,
                pwm_l_pct=pwm_l_deci,
                pwm_r_pct=pwm_r_deci,
                enc_l_ticks=enc_l,
                enc_r_ticks=enc_r,
                vel_l_mms=vel_l,
                vel_r_mms=vel_r,
                v_batt_mv=v_batt_mv,
            )
        )

    metadata: dict[str, str] = {
        "board": "G0_SIM",
        "date": datetime.now().strftime("%Y-%m-%d"),
        "test": "step_openloop_sim",
        "surface": "sim",
        "ts_ms": str(config.ts_ms),
        "sim_k_l": f"{config.left.gain_k:.6g}",
        "sim_tau_l_s": f"{config.left.tau_s:.6g}",
        "sim_delay_l_s": f"{config.left.dead_time_s:.6g}",
        "sim_k_r": f"{config.right.gain_k:.6g}",
        "sim_tau_r_s": f"{config.right.tau_s:.6g}",
        "sim_delay_r_s": f"{config.right.dead_time_s:.6g}",
        "sim_deadzone_pct": f"{config.left.deadzone_pct:.6g}",
        "sim_deadzone_l_pct": f"{config.left.deadzone_pct:.6g}",
        "sim_deadzone_r_pct": f"{config.right.deadzone_pct:.6g}",
        "sim_ticks_per_rev": str(config.ticks_per_rev),
        "sim_vel_source": config.vel_source,
        "sim_seed": str(config.seed),
    }
    return MotorDataset(metadata=metadata, samples=samples)


def _parse_steps_arg(raw: str) -> tuple[float, ...]:
    """Analizza una lista CSV di livelli PWM in percentuale (es. '20,40,60,80')."""
    parts = [part.strip() for part in raw.split(",") if part.strip()]
    if not parts:
        raise ValueError("Specificare almeno un gradino PWM in --steps")
    return tuple(float(part) for part in parts)


def _build_arg_parser() -> argparse.ArgumentParser:
    """Costruisce il parser CLI per ``sim_g0.py``."""
    parser = argparse.ArgumentParser(
        description="Simulatore offline STM32G0 per prove a gradino open-loop (T22-acq)."
    )
    parser.add_argument(
        "--output",
        default="-",
        help="Percorso file CSV di uscita oppure '-' per stdout (default: stdout).",
    )
    parser.add_argument(
        "--steps",
        default="20,40,60,80",
        help="Gradini PWM (%%) separati da virgola (default: 20,40,60,80).",
    )
    parser.add_argument("--k-l", type=float, default=DEFAULT_K_L, help="Guadagno K motore sinistro.")
    parser.add_argument("--k-r", type=float, default=DEFAULT_K_R, help="Guadagno K motore destro.")
    parser.add_argument("--tau-l", type=float, default=DEFAULT_TAU_L_S, help="Costante tau [s] sinistro.")
    parser.add_argument("--tau-r", type=float, default=DEFAULT_TAU_R_S, help="Costante tau [s] destro.")
    parser.add_argument("--delay-l", type=float, default=DEFAULT_DELAY_S, help="Tempo morto L [s] sinistro.")
    parser.add_argument("--delay-r", type=float, default=DEFAULT_DELAY_S, help="Tempo morto L [s] destro.")
    parser.add_argument(
        "--deadzone-pct",
        type=float,
        default=DEFAULT_DEADZONE_PCT,
        help="Zona morta statica PWM comune in %% (default: 0.0).",
    )
    parser.add_argument(
        "--deadzone-left-pct",
        type=float,
        default=None,
        help="Zona morta statica PWM motore sinistro in %% (override di --deadzone-pct).",
    )
    parser.add_argument(
        "--deadzone-right-pct",
        type=float,
        default=None,
        help="Zona morta statica PWM motore destro in %% (override di --deadzone-pct).",
    )
    parser.add_argument("--ts-ms", type=int, default=NOMINAL_TS_MS, help="Periodo campionamento [ms].")
    parser.add_argument("--pre-rest-ms", type=int, default=DEFAULT_PRE_REST_MS, help="Pausa iniziale [ms].")
    parser.add_argument("--step-ms", type=int, default=DEFAULT_STEP_DURATION_MS, help="Durata gradino [ms].")
    parser.add_argument("--rest-ms", type=int, default=DEFAULT_BETWEEN_REST_MS, help="Pausa tra gradini [ms].")
    parser.add_argument(
        "--vel-source",
        choices=VALID_VEL_SOURCES,
        default="continuous",
        help="Sorgente velocità: continua o quantizzata da tick encoder.",
    )
    parser.add_argument(
        "--noise-rads",
        type=float,
        default=0.0,
        help="Deviazione standard rumore gaussiano su omega [rad/s].",
    )
    parser.add_argument("--vbatt-mv", type=int, default=NOMINAL_VBATT_MV, help="Tensione batteria a vuoto [mV].")
    parser.add_argument(
        "--sag-mv",
        type=float,
        default=DEFAULT_VBATT_SAG_MV_AT_100PCT,
        help="Calo tensione batteria al 100%% PWM [mV].",
    )
    parser.add_argument("--seed", type=int, default=DEFAULT_SEED, help="Seed PRNG per rumore.")
    parser.add_argument(
        "--stream-banner",
        action="store_true",
        help="Stampa righe di boot simulate prima del CSV su stdout.",
    )
    parser.add_argument(
        "--pace",
        action="store_true",
        help="Attende ts_ms tra una riga e la successiva in uscita su stdout.",
    )
    return parser


def _write_stdout_stream(
    dataset: MotorDataset,
    ts_ms: int,
    ticks_per_rev: int,
    *,
    stream_banner: bool,
    pace: bool,
) -> None:
    """Emette il dataset su stdout gestendo banner simulato, pacing e BrokenPipe."""
    ts_s = ts_ms / MS_PER_SECOND
    try:
        if stream_banner:
            for banner_line in _build_boot_banner(ts_ms, ticks_per_rev):
                sys.stdout.write(f"{banner_line}\n")
        for meta_line in format_metadata_lines(dataset.metadata):
            sys.stdout.write(f"{meta_line}\n")
        sys.stdout.write(f"{MOTOR_CSV_HEADER}\n")
        sys.stdout.flush()
        for sample in dataset.samples:
            sys.stdout.write(f"{sample.to_csv_row()}\n")
            if pace:
                sys.stdout.flush()
                time.sleep(ts_s)
        sys.stdout.flush()
    except BrokenPipeError:
        pass


def main(argv: list[str] | None = None) -> int:
    """Entry-point CLI del simulatore G0 offline."""
    parser = _build_arg_parser()
    args = parser.parse_args(argv)

    step_levels = _parse_steps_arg(args.steps)
    dz_left = args.deadzone_pct if args.deadzone_left_pct is None else args.deadzone_left_pct
    dz_right = args.deadzone_pct if args.deadzone_right_pct is None else args.deadzone_right_pct
    config = SimConfig(
        left=MotorPlantParams(
            gain_k=args.k_l,
            tau_s=args.tau_l,
            dead_time_s=args.delay_l,
            deadzone_pct=dz_left,
        ),
        right=MotorPlantParams(
            gain_k=args.k_r,
            tau_s=args.tau_r,
            dead_time_s=args.delay_r,
            deadzone_pct=dz_right,
        ),
        step_levels_pct=step_levels,
        ts_ms=args.ts_ms,
        pre_rest_ms=args.pre_rest_ms,
        step_duration_ms=args.step_ms,
        between_rest_ms=args.rest_ms,
        vbatt_idle_mv=args.vbatt_mv,
        vbatt_sag_mv_at_100pct=args.sag_mv,
        vel_source=args.vel_source,
        vel_noise_std_rads=args.noise_rads,
        seed=args.seed,
    )
    dataset = simulate_open_loop(config)

    if args.output == "-":
        _write_stdout_stream(
            dataset,
            config.ts_ms,
            config.ticks_per_rev,
            stream_banner=args.stream_banner,
            pace=args.pace,
        )
    else:
        write_motor_csv(Path(args.output), dataset.samples, metadata=dataset.metadata)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
