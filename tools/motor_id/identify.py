# SPDX-License-Identifier: GPL-3.0-or-later
"""Identificazione open-loop G(s) = K / (tau*s + 1) per T22-acq.

Legge uno o più file CSV nello schema ``motor`` (``docs/specs/log_format.md``),
rileva automaticamente i gradini di PWM, stima guadagno statico ``K`` e costante
di tempo ``tau`` secondo la Sez. 2.4 di
``2v2-controllo_pid_motori_dettagliato_esame_robkit.pdf`` (metodo del 63.2%% e
verifica con fit esponenziale del 1o ordine / FOPDT), verifica la qualità dei
dati ed esporta report Markdown, JSON e script MATLAB per i grafici EDC.
"""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import statistics
import sys

from .common import (
    ENCODER_TICKS_PER_REV,
    NOMINAL_TS_MS,
    WHEEL_RADIUS_MM,
    MotorDataset,
    MotorSample,
    delta_ticks_to_omega_rads,
    read_motor_csv,
)

# Soglie di segmentazione e identificazione (nessun numero magico)
REST_PWM_THRESHOLD_PCT: float = 1.0
MIN_STEP_PWM_PCT: float = 5.0
MIN_PRE_REST_SAMPLES: int = 2
MIN_PRE_PLATEAU_MS: int = 200
MIN_PRE_PLATEAU_TAU_FACTOR: float = 5.0
MIN_STEP_DURATION_MS: int = 250
PWM_PLATEAU_TOL_PCT: float = 1.0
STEADY_STATE_FRACTION: float = 0.25
MIN_STEADY_SAMPLES: int = 5
MIN_NON_STALLED_OMEGA_RADS: float = 0.1

TAU_TARGET_FRACTION: float = 1.0 - math.exp(-1.0)
FIT_TAU_MIN_S: float = 0.005
FIT_TAU_MAX_S: float = 0.500
FIT_COARSE_GRID_POINTS: int = 40
FIT_DELAY_STEP_S: float = 0.002
FIT_DELAY_MAX_S: float = 0.060
GOLDEN_RATIO_INV: float = (math.sqrt(5.0) - 1.0) / 2.0
GOLDEN_SEARCH_ITERS: int = 30

# Soglie diagnostiche per QualityReport
ACTIVE_VEL_THRESHOLD_MMS: int = 50
DT_JITTER_WARN_MS: int = 2
ASYMMETRY_WARN_PCT: float = 15.0
VBATT_SAG_WARN_MV: int = 600
ENC_VEL_ERR_WARN_PCT: float = 10.0
DEADZONE_WARN_PCT: float = 1.0

MS_PER_SECOND: float = 1000.0
PCT_SCALE: float = 100.0
POLE_PLACEMENT_SPEEDUP_FACTOR: float = 2.0

VALID_OMEGA_SOURCES: tuple[str, str] = ("vel", "encoder")
VALID_ENC_MODES: tuple[str, str, str] = ("cumulative", "delta", "unknown")


@dataclass(frozen=True)
class StepSegment:
    """Intervallo di campioni corrispondente a un singolo gradino di PWM (da riposo o tra plateau)."""

    side: str
    start_idx: int
    end_idx: int
    t0_ms: int
    duration_ms: int
    pwm_pct: float
    pwm_init_pct: float = 0.0
    pre_start_idx: int | None = None
    pre_end_idx: int | None = None
    pre_duration_ms: int | None = None


@dataclass(frozen=True)
class StepIdentification:
    """Risultati di identificazione per un singolo gradino di un motore."""

    side: str
    step_index: int
    t0_ms: int
    duration_ms: int
    pwm_pct: float
    omega_ss_rads: float
    omega_ss_std_rads: float
    omega_ss_enc_rads: float | None
    k_rads_per_pct: float
    tau_63_s: float | None
    tau_fit_s: float | None
    rmse_rads: float | None
    r2: float | None
    delay_l_s: float | None
    tau_fopdt_s: float | None
    rmse_fopdt_rads: float | None
    r2_fopdt: float | None
    v_batt_mean_mv: float
    stalled: bool
    sign_inverted: bool = False
    pwm_init_pct: float = 0.0
    delta_pwm_pct: float = 0.0
    omega_init_rads: float = 0.0
    is_incremental: bool = False
    pre_duration_ms: int | None = None


@dataclass(frozen=True)
class MotorSummary:
    """Riepilogo aggregato dei parametri identificati su tutti i gradini di un lato."""

    side: str
    steps: tuple[StepIdentification, ...]
    k_mean: float | None
    k_std: float | None
    k_linear_origin: float | None
    k_affine_slope: float | None
    deadzone_est_pct: float | None
    tau_63_mean_s: float | None
    tau_63_std_s: float | None
    tau_fit_mean_s: float | None
    delay_l_mean_s: float | None
    tau_fopdt_mean_s: float | None
    r2_mean: float | None
    r2_fopdt_mean: float | None
    k_from_rest_mean: float | None = None
    k_mean_source: str = "none"


@dataclass(frozen=True)
class QualityReport:
    """Diagnostica di qualità del dataset acquisito."""

    sample_count: int
    dt_min_ms: int | None
    dt_max_ms: int | None
    dt_mean_ms: float | None
    non_nominal_dt_count: int
    v_batt_min_mv: int | None
    v_batt_max_mv: int | None
    v_batt_sag_mv: int | None
    enc_mode: str
    enc_vel_mae_l_rads: float | None
    enc_vel_mae_r_rads: float | None
    asymmetry_k_pct: float | None
    asymmetry_tau_pct: float | None
    warnings: tuple[str, ...]


@dataclass(frozen=True)
class IdentificationReport:
    """Report completo di identificazione per entrambi i motori (L e R)."""

    source_files: tuple[str, ...]
    metadata: dict[str, str]
    wheel_radius_mm: float
    ticks_per_rev: int
    omega_source: str
    left: MotorSummary
    right: MotorSummary
    quality: QualityReport
    invert_left: bool = False
    invert_right: bool = False


def _mean_or_none(values: Sequence[float]) -> float | None:
    """Restituisce la media aritmetica oppure None se la sequenza è vuota."""
    return statistics.fmean(values) if values else None


def _stdev_or_none(values: Sequence[float]) -> float | None:
    """Restituisce la deviazione standard campionaria se len >= 2, altrimenti None."""
    return statistics.stdev(values) if len(values) >= 2 else None


def _relative_diff_pct(val_a: float | None, val_b: float | None) -> float | None:
    """Differenza percentuale simmetrica tra due grandezze positive."""
    if val_a is None or val_b is None:
        return None
    denom = 0.5 * (abs(val_a) + abs(val_b))
    if denom <= 0.0:
        return None
    return PCT_SCALE * abs(val_a - val_b) / denom


def _is_monotonic_cumulative(ticks: Sequence[int]) -> bool:
    """Verifica se una sequenza di tick è monotona (crescente o decrescente) non costante."""
    if len(ticks) < 2 or ticks[-1] == ticks[0]:
        return False
    if ticks[-1] > ticks[0]:
        return all(ticks[i] >= ticks[i - 1] for i in range(1, len(ticks)))
    return all(ticks[i] <= ticks[i - 1] for i in range(1, len(ticks)))


def detect_encoder_mode(
    samples: Sequence[MotorSample],
    wheel_radius_mm: float = WHEEL_RADIUS_MM,
    ticks_per_rev: int = ENCODER_TICKS_PER_REV,
) -> tuple[str, float | None, float | None]:
    """Determina se ``enc_*_ticks`` è cumulativo o delta confrontandolo con ``vel_*_mms``."""
    if len(samples) < 2:
        return "unknown", None, None

    errs_cum_l: list[float] = []
    errs_cum_r: list[float] = []
    errs_delta_l: list[float] = []
    errs_delta_r: list[float] = []

    for idx in range(1, len(samples)):
        prev_s = samples[idx - 1]
        curr_s = samples[idx]
        dt_ms = curr_s.t_ms - prev_s.t_ms
        if dt_ms <= 0:
            continue
        dt_s = dt_ms / MS_PER_SECOND

        for side, errs_cum, errs_delta in (
            ("l", errs_cum_l, errs_delta_l),
            ("r", errs_cum_r, errs_delta_r),
        ):
            vel_mms = curr_s.vel_mms(side)
            if abs(vel_mms) <= ACTIVE_VEL_THRESHOLD_MMS:
                continue
            omega_vel = curr_s.omega_rads(side, wheel_radius_mm)
            d_cum = curr_s.enc_ticks(side) - prev_s.enc_ticks(side)
            d_del = curr_s.enc_ticks(side)
            omega_cum = delta_ticks_to_omega_rads(d_cum, dt_s, ticks_per_rev)
            omega_del = delta_ticks_to_omega_rads(d_del, dt_s, ticks_per_rev)
            errs_cum.append(abs(omega_cum - omega_vel))
            errs_delta.append(abs(omega_del - omega_vel))

    all_cum = errs_cum_l + errs_cum_r
    all_delta = errs_delta_l + errs_delta_r
    if all_cum and all_delta:
        mae_cum = statistics.fmean(all_cum)
        mae_delta = statistics.fmean(all_delta)
        if mae_cum <= mae_delta:
            return "cumulative", _mean_or_none(errs_cum_l), _mean_or_none(errs_cum_r)
        return "delta", _mean_or_none(errs_delta_l), _mean_or_none(errs_delta_r)

    # Fallback se le velocità sono tutte prossime a zero: verifica monotonicità (crescente o decrescente)
    enc_l = [s.enc_l_ticks for s in samples]
    enc_r = [s.enc_r_ticks for s in samples]
    if _is_monotonic_cumulative(enc_l) or _is_monotonic_cumulative(enc_r):
        return "cumulative", None, None
    return "unknown", None, None


@dataclass(frozen=True)
class _PwmPlateau:
    """Plateau di PWM costante entro ``PWM_PLATEAU_TOL_PCT``."""

    start_idx: int
    end_idx: int
    pwm_pct: float
    duration_ms: int
    sample_count: int


def _extract_pwm_plateaus(samples: Sequence[MotorSample], side: str) -> list[_PwmPlateau]:
    """Partiziona la serie PWM del lato ``side`` in plateau consecutivi a livello costante."""
    plateaus: list[_PwmPlateau] = []
    n_samples = len(samples)
    idx = 0

    while idx < n_samples:
        u_ref = samples[idx].pwm_pct(side)
        end_idx = idx
        while (
            end_idx + 1 < n_samples
            and abs(samples[end_idx + 1].pwm_pct(side) - u_ref) <= PWM_PLATEAU_TOL_PCT
        ):
            end_idx += 1
        duration_ms = samples[end_idx].t_ms - samples[idx].t_ms
        plateaus.append(
            _PwmPlateau(
                start_idx=idx,
                end_idx=end_idx,
                pwm_pct=u_ref,
                duration_ms=duration_ms,
                sample_count=end_idx - idx + 1,
            )
        )
        idx = end_idx + 1

    return plateaus


def detect_steps(samples: Sequence[MotorSample], side: str) -> list[StepSegment]:
    """Rileva gradini di PWM da riposo (0 -> u) e incrementali tra plateau (u0 -> u1)."""
    plateaus = _extract_pwm_plateaus(samples, side)
    segments: list[StepSegment] = []

    for p_idx in range(1, len(plateaus)):
        prev_p = plateaus[p_idx - 1]
        curr_p = plateaus[p_idx]

        # Ignora plateau di ritorno a riposo (frenata/coasting a 0% non e un gradino di ID)
        if abs(curr_p.pwm_pct) <= REST_PWM_THRESHOLD_PCT:
            continue
        if curr_p.duration_ms < MIN_STEP_DURATION_MS:
            continue

        prev_is_rest = abs(prev_p.pwm_pct) <= REST_PWM_THRESHOLD_PCT
        if prev_is_rest:
            if prev_p.sample_count < MIN_PRE_REST_SAMPLES:
                continue
            if abs(curr_p.pwm_pct) < MIN_STEP_PWM_PCT:
                continue
            pwm_init = 0.0
        else:
            if prev_p.duration_ms < MIN_PRE_PLATEAU_MS:
                continue
            if abs(curr_p.pwm_pct - prev_p.pwm_pct) < MIN_STEP_PWM_PCT:
                continue
            pwm_init = prev_p.pwm_pct

        segments.append(
            StepSegment(
                side=side,
                start_idx=curr_p.start_idx,
                end_idx=curr_p.end_idx,
                t0_ms=samples[curr_p.start_idx].t_ms,
                duration_ms=curr_p.duration_ms,
                pwm_pct=curr_p.pwm_pct,
                pwm_init_pct=pwm_init,
                pre_start_idx=prev_p.start_idx,
                pre_end_idx=prev_p.end_idx,
                pre_duration_ms=prev_p.duration_ms,
            )
        )

    return segments


def _extract_range_omega(
    samples: Sequence[MotorSample],
    start_idx: int,
    end_idx: int,
    t0_ms: int,
    side: str,
    omega_source: str,
    enc_mode: str,
    wheel_radius_mm: float,
    ticks_per_rev: int,
) -> tuple[list[float], list[float]]:
    """Estrae ``(t_s, omega_rads)`` su un intervallo ``[start_idx..end_idx]``."""
    t_s: list[float] = []
    omega_vals: list[float] = []

    for idx in range(start_idx, end_idx + 1):
        curr_s = samples[idx]
        t_s.append((curr_s.t_ms - t0_ms) / MS_PER_SECOND)
        if omega_source == "vel":
            omega_vals.append(curr_s.omega_rads(side, wheel_radius_mm))
        else:
            if enc_mode == "unknown":
                raise ValueError(
                    "Impossibile usare omega_source='encoder' con enc_mode='unknown'"
                )
            if idx == 0:
                omega_vals.append(0.0)
                continue
            prev_s = samples[idx - 1]
            dt_ms = curr_s.t_ms - prev_s.t_ms
            if dt_ms <= 0:
                omega_vals.append(omega_vals[-1] if omega_vals else 0.0)
                continue
            dt_s = dt_ms / MS_PER_SECOND
            dticks = (
                curr_s.enc_ticks(side) - prev_s.enc_ticks(side)
                if enc_mode == "cumulative"
                else curr_s.enc_ticks(side)
            )
            omega_vals.append(delta_ticks_to_omega_rads(dticks, dt_s, ticks_per_rev))

    return t_s, omega_vals


def _extract_step_omega(
    samples: Sequence[MotorSample],
    segment: StepSegment,
    omega_source: str,
    enc_mode: str,
    wheel_radius_mm: float,
    ticks_per_rev: int,
) -> tuple[list[float], list[float]]:
    """Estrae ``(t_s, omega_rads)`` sul segmento dal segnale velocità o encoder."""
    return _extract_range_omega(
        samples,
        segment.start_idx,
        segment.end_idx,
        segment.t0_ms,
        segment.side,
        omega_source,
        enc_mode,
        wheel_radius_mm,
        ticks_per_rev,
    )


def _compute_steady_encoder_omega(
    samples: Sequence[MotorSample],
    ss_start_idx: int,
    ss_end_idx: int,
    side: str,
    enc_mode: str,
    ticks_per_rev: int,
) -> float | None:
    """Calcola la velocità angolare media a regime dai tick encoder per cross-check."""
    if enc_mode == "unknown" or ss_end_idx <= ss_start_idx:
        return None
    dt_ms = samples[ss_end_idx].t_ms - samples[ss_start_idx].t_ms
    if dt_ms <= 0:
        return None
    dt_s = dt_ms / MS_PER_SECOND
    if enc_mode == "cumulative":
        dticks = samples[ss_end_idx].enc_ticks(side) - samples[ss_start_idx].enc_ticks(side)
    else:
        dticks = sum(
            samples[i].enc_ticks(side) for i in range(ss_start_idx + 1, ss_end_idx + 1)
        )
    return delta_ticks_to_omega_rads(dticks, dt_s, ticks_per_rev)


def _estimate_tau_63(t_s: Sequence[float], y: Sequence[float], omega_ss: float) -> float | None:
    """Stima tau tramite attraversamento al 63.2%% del valore a regime (PDF Sez. 2.4)."""
    target = TAU_TARGET_FRACTION * omega_ss
    for idx in range(1, len(y)):
        if y[idx] >= target:
            y0 = y[idx - 1]
            y1 = y[idx]
            t0 = t_s[idx - 1]
            t1 = t_s[idx]
            if y1 <= y0:
                return t1
            frac = max(0.0, min(1.0, (target - y0) / (y1 - y0)))
            return t0 + frac * (t1 - t0)
    return None


def _sse_first_order(
    t_s: Sequence[float],
    y: Sequence[float],
    omega_ss: float,
    tau_s: float,
    delay_s: float,
) -> float:
    """Somma dei quadrati degli errori rispetto a omega_ss * (1 - exp(-max(0, t-L)/tau))."""
    sse = 0.0
    for t_val, y_val in zip(t_s, y):
        dt = t_val - delay_s
        y_hat = omega_ss * (1.0 - math.exp(-dt / tau_s)) if dt > 0.0 else 0.0
        err = y_val - y_hat
        sse += err * err
    return sse


def _fit_exponential_tau(
    t_s: Sequence[float],
    y: Sequence[float],
    omega_ss: float,
    delay_s: float,
) -> tuple[float, float, float]:
    """Stima tau a ritardo fissato via scansione su griglia + golden-section search."""
    log_min = math.log(FIT_TAU_MIN_S)
    log_max = math.log(FIT_TAU_MAX_S)
    grid = [
        math.exp(log_min + (log_max - log_min) * i / (FIT_COARSE_GRID_POINTS - 1))
        for i in range(FIT_COARSE_GRID_POINTS)
    ]
    grid_losses = [
        _sse_first_order(t_s, y, omega_ss, tau_cand, delay_s) for tau_cand in grid
    ]
    best_idx = min(range(len(grid)), key=lambda i: grid_losses[i])
    low = grid[max(0, best_idx - 1)]
    high = grid[min(len(grid) - 1, best_idx + 1)]

    if high > low:
        c = high - GOLDEN_RATIO_INV * (high - low)
        d = low + GOLDEN_RATIO_INV * (high - low)
        fc = _sse_first_order(t_s, y, omega_ss, c, delay_s)
        fd = _sse_first_order(t_s, y, omega_ss, d, delay_s)
        for _ in range(GOLDEN_SEARCH_ITERS):
            if fc < fd:
                high = d
                d = c
                fd = fc
                c = high - GOLDEN_RATIO_INV * (high - low)
                fc = _sse_first_order(t_s, y, omega_ss, c, delay_s)
            else:
                low = c
                c = d
                fc = fd
                d = low + GOLDEN_RATIO_INV * (high - low)
                fd = _sse_first_order(t_s, y, omega_ss, d, delay_s)
        tau_best = 0.5 * (low + high)
    else:
        tau_best = grid[best_idx]

    sse_best = _sse_first_order(t_s, y, omega_ss, tau_best, delay_s)
    rmse = math.sqrt(sse_best / len(y))
    y_mean = statistics.fmean(y)
    ss_tot = sum((val - y_mean) ** 2 for val in y)
    r2 = 1.0 - (sse_best / ss_tot) if ss_tot > 0.0 else 1.0
    return tau_best, rmse, r2


def _fit_fopdt(
    t_s: Sequence[float],
    y: Sequence[float],
    omega_ss: float,
) -> tuple[float, float, float, float]:
    """Stima (delay_l_s, tau_s, rmse, r2) per modello FOPDT G(s)=K/(tau*s+1)*exp(-Ls)."""
    max_delay = min(FIT_DELAY_MAX_S, 0.5 * t_s[-1]) if t_s else 0.0
    n_delays = max(1, int(round(max_delay / FIT_DELAY_STEP_S)) + 1)
    best: tuple[float, float, float, float] | None = None
    best_rmse = float("inf")

    for step_idx in range(n_delays):
        delay_s = step_idx * FIT_DELAY_STEP_S
        tau_s, rmse, r2 = _fit_exponential_tau(t_s, y, omega_ss, delay_s)
        if rmse < best_rmse:
            best_rmse = rmse
            best = (delay_s, tau_s, rmse, r2)

    assert best is not None
    return best


def identify_step(
    samples: Sequence[MotorSample],
    segment: StepSegment,
    step_index: int,
    *,
    omega_source: str = "vel",
    enc_mode: str = "cumulative",
    wheel_radius_mm: float = WHEEL_RADIUS_MM,
    ticks_per_rev: int = ENCODER_TICKS_PER_REV,
    invert_sign: bool = False,
) -> StepIdentification:
    """Identifica K, tau (63.2%% e fit) e FOPDT (L, tau) su gradini da riposo o incrementali."""
    t_s, omega_raw = _extract_step_omega(
        samples, segment, omega_source, enc_mode, wheel_radius_mm, ticks_per_rev
    )
    if invert_sign:
        omega_raw = [-val for val in omega_raw]

    is_incremental = abs(segment.pwm_init_pct) > REST_PWM_THRESHOLD_PCT
    omega_init = 0.0
    if is_incremental and segment.pre_start_idx is not None and segment.pre_end_idx is not None:
        _, pre_omega = _extract_range_omega(
            samples,
            segment.pre_start_idx,
            segment.pre_end_idx,
            samples[segment.pre_start_idx].t_ms,
            segment.side,
            omega_source,
            enc_mode,
            wheel_radius_mm,
            ticks_per_rev,
        )
        if invert_sign:
            pre_omega = [-val for val in pre_omega]
        n_pre = len(pre_omega)
        n_pre_ss = min(n_pre, max(MIN_STEADY_SAMPLES, round(n_pre * STEADY_STATE_FRACTION)))
        omega_init = statistics.fmean(pre_omega[-n_pre_ss:])

    delta_pwm_pct = segment.pwm_pct - segment.pwm_init_pct
    step_sign = 1.0 if delta_pwm_pct >= 0.0 else -1.0
    y = [step_sign * (val - omega_init) for val in omega_raw]

    n_pts = len(y)
    n_ss = min(n_pts, max(MIN_STEADY_SAMPLES, round(n_pts * STEADY_STATE_FRACTION)))
    ss_slice = y[-n_ss:]
    delta_omega_mag = statistics.fmean(ss_slice)
    omega_ss_std = statistics.stdev(ss_slice) if len(ss_slice) >= 2 else 0.0
    omega_ss_signed = omega_init + step_sign * delta_omega_mag

    ss_start_idx = segment.end_idx - n_ss + 1
    omega_ss_enc = _compute_steady_encoder_omega(
        samples, ss_start_idx, segment.end_idx, segment.side, enc_mode, ticks_per_rev
    )
    if invert_sign and omega_ss_enc is not None:
        omega_ss_enc = -omega_ss_enc
    v_batt_mean = statistics.fmean(
        samples[i].v_batt_mv for i in range(segment.start_idx, segment.end_idx + 1)
    )

    if delta_omega_mag <= -MIN_NON_STALLED_OMEGA_RADS:
        return StepIdentification(
            side=segment.side,
            step_index=step_index,
            t0_ms=segment.t0_ms,
            duration_ms=segment.duration_ms,
            pwm_pct=segment.pwm_pct,
            omega_ss_rads=omega_ss_signed,
            omega_ss_std_rads=omega_ss_std,
            omega_ss_enc_rads=omega_ss_enc,
            k_rads_per_pct=0.0,
            tau_63_s=None,
            tau_fit_s=None,
            rmse_rads=None,
            r2=None,
            delay_l_s=None,
            tau_fopdt_s=None,
            rmse_fopdt_rads=None,
            r2_fopdt=None,
            v_batt_mean_mv=v_batt_mean,
            stalled=False,
            sign_inverted=True,
            pwm_init_pct=segment.pwm_init_pct,
            delta_pwm_pct=delta_pwm_pct,
            omega_init_rads=omega_init,
            is_incremental=is_incremental,
            pre_duration_ms=segment.pre_duration_ms,
        )

    if delta_omega_mag < MIN_NON_STALLED_OMEGA_RADS:
        return StepIdentification(
            side=segment.side,
            step_index=step_index,
            t0_ms=segment.t0_ms,
            duration_ms=segment.duration_ms,
            pwm_pct=segment.pwm_pct,
            omega_ss_rads=omega_ss_signed,
            omega_ss_std_rads=omega_ss_std,
            omega_ss_enc_rads=omega_ss_enc,
            k_rads_per_pct=0.0,
            tau_63_s=None,
            tau_fit_s=None,
            rmse_rads=None,
            r2=None,
            delay_l_s=None,
            tau_fopdt_s=None,
            rmse_fopdt_rads=None,
            r2_fopdt=None,
            v_batt_mean_mv=v_batt_mean,
            stalled=True,
            sign_inverted=False,
            pwm_init_pct=segment.pwm_init_pct,
            delta_pwm_pct=delta_pwm_pct,
            omega_init_rads=omega_init,
            is_incremental=is_incremental,
            pre_duration_ms=segment.pre_duration_ms,
        )

    k_val = delta_omega_mag / abs(delta_pwm_pct)
    tau_63 = _estimate_tau_63(t_s, y, delta_omega_mag)
    tau_fit, rmse, r2 = _fit_exponential_tau(t_s, y, delta_omega_mag, 0.0)
    delay_l, tau_fopdt, rmse_fopdt, r2_fopdt = _fit_fopdt(t_s, y, delta_omega_mag)

    return StepIdentification(
        side=segment.side,
        step_index=step_index,
        t0_ms=segment.t0_ms,
        duration_ms=segment.duration_ms,
        pwm_pct=segment.pwm_pct,
        omega_ss_rads=omega_ss_signed,
        omega_ss_std_rads=omega_ss_std,
        omega_ss_enc_rads=omega_ss_enc,
        k_rads_per_pct=k_val,
        tau_63_s=tau_63,
        tau_fit_s=tau_fit,
        rmse_rads=rmse,
        r2=r2,
        delay_l_s=delay_l,
        tau_fopdt_s=tau_fopdt,
        rmse_fopdt_rads=rmse_fopdt,
        r2_fopdt=r2_fopdt,
        v_batt_mean_mv=v_batt_mean,
        stalled=False,
        sign_inverted=False,
        pwm_init_pct=segment.pwm_init_pct,
        delta_pwm_pct=delta_pwm_pct,
        omega_init_rads=omega_init,
        is_incremental=is_incremental,
        pre_duration_ms=segment.pre_duration_ms,
    )


def summarize_motor(side: str, steps: Sequence[StepIdentification]) -> MotorSummary:
    """Aggrega le stime di tutti i gradini validi (non in stallo) per un motore."""
    valid = [step for step in steps if not step.stalled and not step.sign_inverted]
    if not valid:
        return MotorSummary(
            side=side,
            steps=tuple(steps),
            k_mean=None,
            k_std=None,
            k_linear_origin=None,
            k_affine_slope=None,
            deadzone_est_pct=None,
            tau_63_mean_s=None,
            tau_63_std_s=None,
            tau_fit_mean_s=None,
            delay_l_mean_s=None,
            tau_fopdt_mean_s=None,
            r2_mean=None,
            r2_fopdt_mean=None,
        )

    inc_steps = [s for s in valid if s.is_incremental]
    rest_steps = [s for s in valid if not s.is_incremental]
    if inc_steps:
        # In presenza di gradini incrementali, k_mean usa solo Delta_omega / Delta_u
        # (pendenza differenziale pura per il PID, senza mescolare l'effetto zona morta).
        k_vals = [s.k_rads_per_pct for s in inc_steps]
        k_mean_source = "incremental"
    else:
        k_vals = [s.k_rads_per_pct for s in rest_steps]
        k_mean_source = "from_rest"
    k_from_rest_mean = _mean_or_none([s.k_rads_per_pct for s in rest_steps])
    tau_63_vals = [s.tau_63_s for s in valid if s.tau_63_s is not None]
    tau_fit_vals = [s.tau_fit_s for s in valid if s.tau_fit_s is not None]
    delay_vals = [s.delay_l_s for s in valid if s.delay_l_s is not None]
    tau_fopdt_vals = [s.tau_fopdt_s for s in valid if s.tau_fopdt_s is not None]
    r2_vals = [s.r2 for s in valid if s.r2 is not None]
    r2_fopdt_vals = [s.r2_fopdt for s in valid if s.r2_fopdt is not None]

    u_vals = [abs(s.pwm_pct) for s in valid]
    w_vals = [abs(s.omega_ss_rads) for s in valid]
    sum_uu = sum(u * u for u in u_vals)
    k_linear_origin = sum(u * w for u, w in zip(u_vals, w_vals)) / sum_uu if sum_uu > 0.0 else None

    k_affine_slope: float | None = None
    deadzone_est_pct: float | None = None
    if len(set(round(u, 3) for u in u_vals)) >= 2:
        u_mean = statistics.fmean(u_vals)
        w_mean = statistics.fmean(w_vals)
        sxx = sum((u - u_mean) ** 2 for u in u_vals)
        if sxx > 0.0:
            slope = sum((u - u_mean) * (w - w_mean) for u, w in zip(u_vals, w_vals)) / sxx
            intercept = w_mean - slope * u_mean
            k_affine_slope = slope
            if slope > 0.0:
                deadzone_est_pct = max(0.0, -intercept / slope)

    return MotorSummary(
        side=side,
        steps=tuple(steps),
        k_mean=_mean_or_none(k_vals),
        k_std=_stdev_or_none(k_vals),
        k_linear_origin=k_linear_origin,
        k_affine_slope=k_affine_slope,
        deadzone_est_pct=deadzone_est_pct,
        tau_63_mean_s=_mean_or_none(tau_63_vals),
        tau_63_std_s=_stdev_or_none(tau_63_vals),
        tau_fit_mean_s=_mean_or_none(tau_fit_vals),
        delay_l_mean_s=_mean_or_none(delay_vals),
        tau_fopdt_mean_s=_mean_or_none(tau_fopdt_vals),
        r2_mean=_mean_or_none(r2_vals),
        r2_fopdt_mean=_mean_or_none(r2_fopdt_vals),
        k_from_rest_mean=k_from_rest_mean,
        k_mean_source=k_mean_source,
    )


def _build_quality_report(
    datasets: Sequence[MotorDataset],
    enc_modes: Sequence[str],
    mae_l_list: Sequence[float | None],
    mae_r_list: Sequence[float | None],
    left: MotorSummary,
    right: MotorSummary,
) -> QualityReport:
    """Compila statistiche temporali, batteria, encoder, asimmetria e avvisi."""
    dt_values: list[int] = []
    vbatt_values: list[int] = []
    sample_count = 0

    for ds in datasets:
        sample_count += len(ds.samples)
        for idx, sample in enumerate(ds.samples):
            vbatt_values.append(sample.v_batt_mv)
            if idx > 0:
                dt_values.append(sample.t_ms - ds.samples[idx - 1].t_ms)

    non_nominal_dt = sum(
        1 for dt in dt_values if abs(dt - NOMINAL_TS_MS) > DT_JITTER_WARN_MS
    )
    dt_min = min(dt_values) if dt_values else None
    dt_max = max(dt_values) if dt_values else None
    dt_mean = statistics.fmean(dt_values) if dt_values else None

    vb_min = min(vbatt_values) if vbatt_values else None
    vb_max = max(vbatt_values) if vbatt_values else None
    vb_sag = (vb_max - vb_min) if (vb_min is not None and vb_max is not None) else None

    unique_modes = {m for m in enc_modes if m != "unknown"}
    if len(unique_modes) == 1:
        enc_mode = next(iter(unique_modes))
    elif not unique_modes:
        enc_mode = "unknown"
    else:
        enc_mode = enc_modes[0]

    mae_l = _mean_or_none([v for v in mae_l_list if v is not None])
    mae_r = _mean_or_none([v for v in mae_r_list if v is not None])

    asym_k = _relative_diff_pct(left.k_mean, right.k_mean)
    asym_tau = _relative_diff_pct(left.tau_63_mean_s, right.tau_63_mean_s)

    warnings: list[str] = []
    if non_nominal_dt > 0:
        warnings.append(
            f"Rilevati {non_nominal_dt} intervalli dt != {NOMINAL_TS_MS}±{DT_JITTER_WARN_MS} ms "
            f"(min={dt_min} ms, max={dt_max} ms)."
        )
    if vb_sag is not None and vb_sag > VBATT_SAG_WARN_MV:
        warnings.append(
            f"Calo tensione batteria elevato durante la prova: {vb_sag} mV "
            f"({vb_max} -> {vb_min} mV)."
        )
    if asym_k is not None and asym_k > ASYMMETRY_WARN_PCT:
        warnings.append(
            f"Asimmetria guadagno K sinistra/destra elevata: {asym_k:.1f}%."
        )
    if asym_tau is not None and asym_tau > ASYMMETRY_WARN_PCT:
        warnings.append(
            f"Asimmetria costante tau_63 sinistra/destra elevata: {asym_tau:.1f}%."
        )

    for label, summary, mae in (("sinistro", left, mae_l), ("destro", right, mae_r)):
        inv_cnt = sum(1 for s in summary.steps if s.sign_inverted)
        stalled_cnt = sum(1 for s in summary.steps if s.stalled)
        if inv_cnt > 0:
            flag = "--invert-left" if label == "sinistro" else "--invert-right"
            warnings.append(
                f"Motore {label}: {inv_cnt} gradini con velocità di segno opposto al PWM "
                f"(verificare polarità encoder/motore oppure usare {flag})."
            )
        if stalled_cnt > 0:
            warnings.append(
                f"Motore {label}: {stalled_cnt} gradini con risposta nulla/stallo (< {MIN_NON_STALLED_OMEGA_RADS} rad/s)."
            )
        if not summary.steps:
            warnings.append(f"Motore {label}: nessun gradino PWM rilevato.")
        if summary.deadzone_est_pct is not None and summary.deadzone_est_pct > DEADZONE_WARN_PCT:
            warnings.append(
                f"Motore {label}: zona morta statica stimata ~{summary.deadzone_est_pct:.1f}% PWM."
            )
        for st in summary.steps:
            if not st.is_incremental or st.stalled or st.sign_inverted:
                continue
            tau_est = st.tau_fit_s if st.tau_fit_s is not None else st.tau_63_s
            if (
                st.pre_duration_ms is not None
                and tau_est is not None
                and (st.pre_duration_ms / MS_PER_SECOND) < (MIN_PRE_PLATEAU_TAU_FACTOR * tau_est)
            ):
                min_rec_ms = MIN_PRE_PLATEAU_TAU_FACTOR * tau_est * MS_PER_SECOND
                warnings.append(
                    f"Motore {label}, gradino #{st.step_index} ({st.pwm_init_pct:.0f}% -> {st.pwm_pct:.0f}%): "
                    f"plateau precedente di {st.pre_duration_ms} ms < 5*tau ({min_rec_ms:.0f} ms), "
                    "omega_init potrebbe non essere a regime."
                )
        valid_omegas = [
            abs(s.omega_ss_rads)
            for s in summary.steps
            if not s.stalled and not s.sign_inverted
        ]
        if mae is not None and valid_omegas:
            mean_omega = statistics.fmean(valid_omegas)
            if mean_omega > 0.0 and (PCT_SCALE * mae / mean_omega) > ENC_VEL_ERR_WARN_PCT:
                warnings.append(
                    f"Motore {label}: discrepanza vel_mms vs tick encoder elevata (MAE={mae:.2f} rad/s)."
                )

    return QualityReport(
        sample_count=sample_count,
        dt_min_ms=dt_min,
        dt_max_ms=dt_max,
        dt_mean_ms=dt_mean,
        non_nominal_dt_count=non_nominal_dt,
        v_batt_min_mv=vb_min,
        v_batt_max_mv=vb_max,
        v_batt_sag_mv=vb_sag,
        enc_mode=enc_mode,
        enc_vel_mae_l_rads=mae_l,
        enc_vel_mae_r_rads=mae_r,
        asymmetry_k_pct=asym_k,
        asymmetry_tau_pct=asym_tau,
        warnings=tuple(warnings),
    )


def identify_datasets(
    datasets: Sequence[MotorDataset],
    *,
    wheel_radius_mm: float = WHEEL_RADIUS_MM,
    ticks_per_rev: int = ENCODER_TICKS_PER_REV,
    omega_source: str = "vel",
    invert_left: bool = False,
    invert_right: bool = False,
) -> IdentificationReport:
    """Esegue rilevamento gradini e identificazione su uno o più ``MotorDataset``."""
    if not datasets:
        raise ValueError("Almeno un dataset è richiesto per l'identificazione")
    if omega_source not in VALID_OMEGA_SOURCES:
        raise ValueError(
            f"omega_source non valido '{omega_source}': atteso {VALID_OMEGA_SOURCES}"
        )

    steps_by_side: dict[str, list[StepIdentification]] = {"l": [], "r": []}
    enc_modes: list[str] = []
    mae_l_list: list[float | None] = []
    mae_r_list: list[float | None] = []
    merged_meta: dict[str, str] = {}
    sources: list[str] = []

    for idx, ds in enumerate(datasets):
        sources.append(str(ds.source_path) if ds.source_path else f"<dataset_{idx}>")
        merged_meta.update(ds.metadata)
        enc_mode, mae_l, mae_r = detect_encoder_mode(
            ds.samples, wheel_radius_mm, ticks_per_rev
        )
        enc_modes.append(enc_mode)
        mae_l_list.append(mae_l)
        mae_r_list.append(mae_r)

        for side in ("l", "r"):
            segments = detect_steps(ds.samples, side)
            for seg in segments:
                step_num = len(steps_by_side[side]) + 1
                ident = identify_step(
                    ds.samples,
                    seg,
                    step_num,
                    omega_source=omega_source,
                    enc_mode=enc_mode,
                    wheel_radius_mm=wheel_radius_mm,
                    ticks_per_rev=ticks_per_rev,
                    invert_sign=(invert_left if side == "l" else invert_right),
                )
                steps_by_side[side].append(ident)

    left_summary = summarize_motor("l", steps_by_side["l"])
    right_summary = summarize_motor("r", steps_by_side["r"])
    quality = _build_quality_report(
        datasets, enc_modes, mae_l_list, mae_r_list, left_summary, right_summary
    )

    return IdentificationReport(
        source_files=tuple(sources),
        metadata=merged_meta,
        wheel_radius_mm=wheel_radius_mm,
        ticks_per_rev=ticks_per_rev,
        omega_source=omega_source,
        left=left_summary,
        right=right_summary,
        quality=quality,
        invert_left=invert_left,
        invert_right=invert_right,
    )


def _fmt_opt(value: float | None, fmt: str = ".4f") -> str:
    """Formatta un float opzionale oppure '-' se None."""
    return f"{value:{fmt}}" if value is not None else "-"


def _format_motor_section(label: str, summary: MotorSummary) -> list[str]:
    """Costruisce le righe Markdown dettagliate per un singolo motore."""
    lines = [
        f"### Dettaglio gradini — Motore {label}",
        "",
        "| # | t0 [ms] | Durata [ms] | PWM [%] | omega_ss [rad/s] | omega_enc [rad/s] | K [rad/s/%] | tau_63 [s] | tau_fit [s] | R2 | L_fopdt [s] | tau_fopdt [s] | R2_fopdt | V_batt [mV] | Stato |",
        "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---|",
    ]
    for s in summary.steps:
        if s.sign_inverted:
            status = "SEGNO INVERTITO"
        elif s.stalled:
            status = "STALLO"
        else:
            status = "OK"
        pwm_cell = (
            f"{s.pwm_init_pct:.1f} -> {s.pwm_pct:.1f}"
            if abs(s.pwm_init_pct) > REST_PWM_THRESHOLD_PCT
            else f"{s.pwm_pct:.1f}"
        )
        lines.append(
            f"| {s.step_index} | {s.t0_ms} | {s.duration_ms} | {pwm_cell} | "
            f"{s.omega_ss_rads:.3f} | {_fmt_opt(s.omega_ss_enc_rads, '.3f')} | "
            f"{s.k_rads_per_pct:.4f} | {_fmt_opt(s.tau_63_s, '.4f')} | "
            f"{_fmt_opt(s.tau_fit_s, '.4f')} | {_fmt_opt(s.r2, '.4f')} | "
            f"{_fmt_opt(s.delay_l_s, '.3f')} | {_fmt_opt(s.tau_fopdt_s, '.4f')} | "
            f"{_fmt_opt(s.r2_fopdt, '.4f')} | {s.v_batt_mean_mv:.0f} | {status} |"
        )
    if not summary.steps:
        lines.append("| - | - | - | - | - | - | - | - | - | - | - | - | - | - | NESSUN GRADINO |")
    lines.append("")
    return lines


def _format_tuning_hints(label: str, summary: MotorSummary) -> list[str]:
    """Calcola parametri PID di riferimento (Pole Placement e ZN) come guida per P3."""
    if summary.k_mean is None or summary.tau_63_mean_s is None:
        return [f"- Motore {label}: dati insufficienti per suggerimenti PID."]
    k = summary.k_mean
    tau = summary.tau_63_mean_s
    tau_cl = tau / POLE_PLACEMENT_SPEEDUP_FACTOR
    kp_pp = tau / (k * tau_cl)
    ki_pp = 1.0 / (k * tau_cl)
    lines = [
        f"- **Motore {label} — Pole Placement** (`tau_cl = tau/2 = {tau_cl:.4f} s`, PDF Eq. 22): "
        f"`Kp = {kp_pp:.3f}`, `Ki = {ki_pp:.3f}`"
    ]
    if summary.delay_l_mean_s is not None and summary.delay_l_mean_s > 0.0 and summary.tau_fopdt_mean_s is not None:
        l_val = summary.delay_l_mean_s
        t_val = summary.tau_fopdt_mean_s
        kp_zn = 1.2 * t_val / (k * l_val)
        ti_zn = 2.0 * l_val
        td_zn = 0.5 * l_val
        lines.append(
            f"- **Motore {label} — Ziegler-Nichols** (`L = {l_val:.3f} s`, `tau = {t_val:.4f} s`, PDF Tab. 1): "
            f"`Kp = {kp_zn:.3f}`, `Ki = {kp_zn / ti_zn:.3f}`, `Kd = {kp_zn * td_zn:.4f}`"
        )
    return lines


def format_markdown_report(report: IdentificationReport) -> str:
    """Genera il report completo di identificazione in formato Markdown."""
    q = report.quality
    lines: list[str] = [
        "# Report Identificazione Motori Open-Loop (T22-acq)",
        "",
        f"- **Sorgenti CSV:** {', '.join(f'`{Path(p).name}`' for p in report.source_files)}",
        f"- **Parametri fisici:** `r = {report.wheel_radius_mm:.2f} mm`, `N_tick = {report.ticks_per_rev} tick/giro`, sorgente `omega`: `{report.omega_source}`",
        "",
        "## Riepilogo modello G(s) = K / (tau * s + 1)",
        "",
        "| Motore | K_medio [rad/s/%] | K_origin | K_affine | Deadzone [%] | tau_63 [s] | tau_fit (L=0) [s] | R2_fit | L_fopdt [s] | tau_fopdt [s] | R2_fopdt |",
        "|:---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for label, s in (("Sinistro (L)", report.left), ("Destro (R)", report.right)):
        lines.append(
            f"| {label} | {_fmt_opt(s.k_mean, '.4f')} | {_fmt_opt(s.k_linear_origin, '.4f')} | "
            f"{_fmt_opt(s.k_affine_slope, '.4f')} | {_fmt_opt(s.deadzone_est_pct, '.2f')} | "
            f"{_fmt_opt(s.tau_63_mean_s, '.4f')} | {_fmt_opt(s.tau_fit_mean_s, '.4f')} | "
            f"{_fmt_opt(s.r2_mean, '.4f')} | {_fmt_opt(s.delay_l_mean_s, '.3f')} | "
            f"{_fmt_opt(s.tau_fopdt_mean_s, '.4f')} | {_fmt_opt(s.r2_fopdt_mean, '.4f')} |"
        )
    lines.append("")
    if (
        (report.left.k_mean_source == "incremental" and report.left.k_from_rest_mean is not None)
        or (report.right.k_mean_source == "incremental" and report.right.k_from_rest_mean is not None)
    ):
        lines.append(
            f"> Nota su `K_medio`: in presenza di gradini misti (da riposo + incrementali), `K_medio` "
            f"utilizza i soli gradini incrementali (`Delta omega / Delta u`, pendenza differenziale per il PID); "
            f"media secante dai soli gradini da riposo (`omega / u`): "
            f"L = `{_fmt_opt(report.left.k_from_rest_mean, '.4f')}`, "
            f"R = `{_fmt_opt(report.right.k_from_rest_mean, '.4f')}`."
        )
        lines.append("")
    lines.extend(_format_motor_section("Sinistro (L)", report.left))
    lines.extend(_format_motor_section("Destro (R)", report.right))
    lines.extend(
        [
            "## Controllo qualità acquisizione",
            "",
            f"- **Campioni totali:** `{q.sample_count}` · **dt [ms]:** min `{q.dt_min_ms}`, max `{q.dt_max_ms}`, medio `{_fmt_opt(q.dt_mean_ms, '.2f')}` (fuori specifica: `{q.non_nominal_dt_count}`)",
            f"- **Batteria [mV]:** max `{q.v_batt_max_mv}`, min `{q.v_batt_min_mv}`, calo `{q.v_batt_sag_mv} mV`",
            f"- **Encoder:** modalità `{q.enc_mode}` · MAE cross-check L `{_fmt_opt(q.enc_vel_mae_l_rads, '.3f')} rad/s`, R `{_fmt_opt(q.enc_vel_mae_r_rads, '.3f')} rad/s`",
            f"- **Asimmetria L/R:** `Delta K = {_fmt_opt(q.asymmetry_k_pct, '.2f')}%`, `Delta tau_63 = {_fmt_opt(q.asymmetry_tau_pct, '.2f')}%`",
            "",
        ]
    )
    if q.warnings:
        lines.append("### Avvisi")
        for warn in q.warnings:
            lines.append(f"- {warn}")
        lines.append("")
    else:
        lines.append("- Nessuna anomalia rilevata.")
        lines.append("")

    lines.append("## Riferimenti iniziali PID per P3 (da verificare al banco)")
    lines.append("")
    lines.extend(_format_tuning_hints("L", report.left))
    lines.extend(_format_tuning_hints("R", report.right))
    lines.append("")
    return "\n".join(lines)


def report_to_dict(report: IdentificationReport) -> dict[str, object]:
    """Serializza il report in dizionario compatibile con ``json.dumps``."""
    return asdict(report)


def generate_matlab_plot_script(
    csv_paths: Sequence[Path],
    report: IdentificationReport,
) -> str:
    """Genera uno script MATLAB ``.m`` per importare i CSV e tracciare i grafici EDC."""
    first_csv = str(csv_paths[0]).replace("'", "''")
    k_l = report.left.k_mean if report.left.k_mean is not None else 0.0
    tau_l = report.left.tau_fit_mean_s if report.left.tau_fit_mean_s is not None else 0.06
    k_r = report.right.k_mean if report.right.k_mean is not None else 0.0
    tau_r = report.right.tau_fit_mean_s if report.right.tau_fit_mean_s is not None else 0.06

    if report.left.k_affine_slope is not None and report.left.deadzone_est_pct is not None:
        curve_l_expr = f"{report.left.k_affine_slope:.6f} * max(0, u_grid - {report.left.deadzone_est_pct:.4f})"
    else:
        k_l_static = report.left.k_linear_origin if report.left.k_linear_origin is not None else k_l
        curve_l_expr = f"{k_l_static:.6f} * u_grid"

    if report.right.k_affine_slope is not None and report.right.deadzone_est_pct is not None:
        curve_r_expr = f"{report.right.k_affine_slope:.6f} * max(0, u_grid - {report.right.deadzone_est_pct:.4f})"
    else:
        k_r_static = report.right.k_linear_origin if report.right.k_linear_origin is not None else k_r
        curve_r_expr = f"{k_r_static:.6f} * u_grid"

    u_l = ", ".join(
        f"{abs(s.pwm_pct):.2f}"
        for s in report.left.steps
        if not s.stalled and not s.sign_inverted
    )
    w_l = ", ".join(
        f"{abs(s.omega_ss_rads):.4f}"
        for s in report.left.steps
        if not s.stalled and not s.sign_inverted
    )
    u_r = ", ".join(
        f"{abs(s.pwm_pct):.2f}"
        for s in report.right.steps
        if not s.stalled and not s.sign_inverted
    )
    w_r = ", ".join(
        f"{abs(s.omega_ss_rads):.4f}"
        for s in report.right.steps
        if not s.stalled and not s.sign_inverted
    )
    sign_l = -1 if report.invert_left else 1
    sign_r = -1 if report.invert_right else 1

    return f"""% SPDX-License-Identifier: GPL-3.0-or-later
% Script generato automaticamente da tools/motor_id/identify.py (T22-acq)
% Grafici risposta al gradino open-loop e caratteristica statica per EDC

clear; clc; close all;

csvFile = '{first_csv}';
opts = detectImportOptions(csvFile, 'CommentStyle', '#');
T = readtable(csvFile, opts);

wheelRadiusMm = {report.wheel_radius_mm:.4f};
t_s = (T.t_ms - T.t_ms(1)) / 1000.0;
pwm_l_pct = double(T.pwm_l_pct) / 10.0;
pwm_r_pct = double(T.pwm_r_pct) / 10.0;
omega_l = ({sign_l}) * double(T.vel_l_mms) / wheelRadiusMm;
omega_r = ({sign_r}) * double(T.vel_r_mms) / wheelRadiusMm;

figure('Name', 'Identificazione Open-Loop Motori (T22-acq)', 'Color', 'w');

subplot(2, 1, 1);
plot(t_s, omega_l, 'b-', 'LineWidth', 1.2); hold on;
plot(t_s, omega_r, 'r--', 'LineWidth', 1.2);
grid on;
xlabel('Tempo [s]');
ylabel('\\omega [rad/s]');
title('Risposta al gradino open-loop (K_L={k_l:.4f}, \\tau_L={tau_l:.4f}s | K_R={k_r:.4f}, \\tau_R={tau_r:.4f}s)');
legend('Motore Sinistro', 'Motore Destro', 'Location', 'best');

subplot(2, 1, 2);
plot(t_s, pwm_l_pct, 'b-', 'LineWidth', 1.2); hold on;
plot(t_s, pwm_r_pct, 'r--', 'LineWidth', 1.2);
grid on;
xlabel('Tempo [s]');
ylabel('PWM [%]');
title('Profilo di ingresso PWM');
legend('PWM L', 'PWM R', 'Location', 'best');

figure('Name', 'Caratteristica Statica K = Delta omega / Delta U', 'Color', 'w');
u_l = [{u_l}];
w_l = [{w_l}];
u_r = [{u_r}];
w_r = [{w_r}];
u_grid = linspace(0, 100, 100);
if ~isempty(u_l)
    plot(u_l, w_l, 'bo-', 'LineWidth', 1.4, 'MarkerSize', 6); hold on;
    plot(u_grid, {curve_l_expr}, 'b:', 'LineWidth', 1.1);
end
if ~isempty(u_r)
    plot(u_r, w_r, 'rs-', 'LineWidth', 1.4, 'MarkerSize', 6); hold on;
    plot(u_grid, {curve_r_expr}, 'r:', 'LineWidth', 1.1);
end
grid on;
xlabel('Duty Cycle PWM [%]');
ylabel('Velocita a regime \\omega_{{ss}} [rad/s]');
title('Caratteristica statica sperimentale vs modello lineare');
legend('Dati L', 'Fit K_L', 'Dati R', 'Fit K_R', 'Location', 'northwest');
"""


def _write_text_lf(path: Path, content: str) -> None:
    """Scrive un file di testo UTF-8 senza BOM con terminatore LF."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as fh:
        fh.write(content)


def _build_arg_parser() -> argparse.ArgumentParser:
    """Costruisce il parser CLI per ``identify.py``."""
    parser = argparse.ArgumentParser(
        description="Identificazione parametri motore G(s) = K/(tau*s + 1) da CSV 'motor'."
    )
    parser.add_argument(
        "csv_files",
        nargs="+",
        type=Path,
        help="Uno o più file CSV nello schema 'motor'.",
    )
    parser.add_argument(
        "--md-out",
        type=Path,
        default=None,
        help="Salva il report Markdown su file (default: stampa su stdout).",
    )
    parser.add_argument(
        "--json-out",
        type=Path,
        default=None,
        help="Salva il report strutturato in formato JSON.",
    )
    parser.add_argument(
        "--matlab-out",
        type=Path,
        default=None,
        help="Genera uno script MATLAB .m per i grafici EDC.",
    )
    parser.add_argument(
        "--wheel-radius-mm",
        type=float,
        default=WHEEL_RADIUS_MM,
        help=f"Raggio ruota in mm (default: {WHEEL_RADIUS_MM}).",
    )
    parser.add_argument(
        "--ticks-per-rev",
        type=int,
        default=ENCODER_TICKS_PER_REV,
        help=f"Risoluzione encoder in tick/giro (default: {ENCODER_TICKS_PER_REV}).",
    )
    parser.add_argument(
        "--omega-source",
        choices=VALID_OMEGA_SOURCES,
        default="vel",
        help="Segnale usato per l'identificazione: vel_mms o encoder (default: vel).",
    )
    parser.add_argument(
        "--invert-left",
        action="store_true",
        help="Inverte il segno di velocità ed encoder del motore sinistro.",
    )
    parser.add_argument(
        "--invert-right",
        action="store_true",
        help="Inverte il segno di velocità ed encoder del motore destro.",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    """Entry-point CLI per l'identificazione open-loop da CSV ``motor``."""
    parser = _build_arg_parser()
    args = parser.parse_args(argv)

    datasets = [read_motor_csv(path, strict_monotonic=True) for path in args.csv_files]
    report = identify_datasets(
        datasets,
        wheel_radius_mm=args.wheel_radius_mm,
        ticks_per_rev=args.ticks_per_rev,
        omega_source=args.omega_source,
        invert_left=args.invert_left,
        invert_right=args.invert_right,
    )
    md_text = format_markdown_report(report)

    if args.md_out is not None:
        _write_text_lf(args.md_out, md_text)
    else:
        sys.stdout.write(md_text)

    if args.json_out is not None:
        json_text = json.dumps(report_to_dict(report), indent=2, ensure_ascii=False) + "\n"
        _write_text_lf(args.json_out, json_text)

    if args.matlab_out is not None:
        matlab_text = generate_matlab_plot_script(args.csv_files, report)
        _write_text_lf(args.matlab_out, matlab_text)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
