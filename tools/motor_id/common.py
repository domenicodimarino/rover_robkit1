# SPDX-License-Identifier: GPL-3.0-or-later
"""Definizioni comuni, costanti fisiche e I/O CSV.

Allineato a:
- ``docs/specs/log_format.md`` (Sez. 2 e Sez. 3.1, schema ``motor``);
- ``2v2-controllo_pid_motori_dettagliato_esame_robkit.pdf`` (Sez. 1.4 e Sez. 2).
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from datetime import datetime
import math
from pathlib import Path
import re

# Parametri meccanici ed elettrici STEVAL-ROBKIT1-2
WHEEL_DIAMETER_MM: float = 65.0
WHEEL_RADIUS_MM: float = WHEEL_DIAMETER_MM / 2.0
WHEEL_RADIUS_M: float = WHEEL_RADIUS_MM / 1000.0
# Misura empirica a 4 fronti su STEVAL-ROBKIT1 (PR #9: tests/integration/results/g0_encoder_impulsi_giro.md)
ENCODER_TICKS_PER_REV: int = 1092
GEAR_RATIO: float = 48.0

NOMINAL_TS_MS: int = 10
NOMINAL_TS_S: float = 0.01
NOMINAL_VBATT_MV: int = 6000
DEFAULT_STEP_LEVELS_PCT: tuple[float, ...] = (20.0, 40.0, 60.0, 80.0)

# Limiti dominio intero dello schema CSV "motor"
PWM_DECI_MIN: int = -1000
PWM_DECI_MAX: int = 1000
PWM_DECI_PER_PCT: float = 10.0

INT16_MIN: int = -32768
INT16_MAX: int = 32767
INT32_MIN: int = -2147483648
INT32_MAX: int = 2147483647
UINT16_MIN: int = 0
UINT16_MAX: int = 65535
UINT32_MIN: int = 0
UINT32_MAX: int = 4294967295

MOTOR_CSV_COLUMNS: tuple[str, ...] = (
    "t_ms",
    "pwm_l_pct",
    "pwm_r_pct",
    "enc_l_ticks",
    "enc_r_ticks",
    "vel_l_mms",
    "vel_r_mms",
    "v_batt_mv",
)
MOTOR_CSV_HEADER: str = ",".join(MOTOR_CSV_COLUMNS)
EXPECTED_COLUMN_COUNT: int = len(MOTOR_CSV_COLUMNS)
VALID_SIDES: tuple[str, str] = ("l", "r")

_SLUG_CLEAN_RE = re.compile(r"[^a-z0-9]+")


def _validate_side(side: str) -> str:
    """Verifica che il lato motore sia 'l' oppure 'r'."""
    if side not in VALID_SIDES:
        raise ValueError(f"Lato motore non valido '{side}': atteso 'l' o 'r'")
    return side


def _check_int_range(name: str, value: int, min_val: int, max_val: int) -> int:
    """Verifica che un intero appartenga all'intervallo [min_val, max_val]."""
    if value < min_val or value > max_val:
        raise ValueError(
            f"Campo '{name}' fuori dominio ({value}): atteso [{min_val}, {max_val}]"
        )
    return value


@dataclass(frozen=True)
class MotorSample:
    """Singolo campione dello schema CSV ``motor`` (campionamento nominale 10 ms)."""

    t_ms: int
    pwm_l_pct: int
    pwm_r_pct: int
    enc_l_ticks: int
    enc_r_ticks: int
    vel_l_mms: int
    vel_r_mms: int
    v_batt_mv: int

    def __post_init__(self) -> None:
        _check_int_range("t_ms", self.t_ms, UINT32_MIN, UINT32_MAX)
        _check_int_range("pwm_l_pct", self.pwm_l_pct, PWM_DECI_MIN, PWM_DECI_MAX)
        _check_int_range("pwm_r_pct", self.pwm_r_pct, PWM_DECI_MIN, PWM_DECI_MAX)
        _check_int_range("enc_l_ticks", self.enc_l_ticks, INT32_MIN, INT32_MAX)
        _check_int_range("enc_r_ticks", self.enc_r_ticks, INT32_MIN, INT32_MAX)
        _check_int_range("vel_l_mms", self.vel_l_mms, INT16_MIN, INT16_MAX)
        _check_int_range("vel_r_mms", self.vel_r_mms, INT16_MIN, INT16_MAX)
        _check_int_range("v_batt_mv", self.v_batt_mv, UINT16_MIN, UINT16_MAX)

    def to_csv_row(self) -> str:
        """Restituisce la riga CSV formattata secondo ``MOTOR_CSV_COLUMNS``."""
        return (
            f"{self.t_ms},{self.pwm_l_pct},{self.pwm_r_pct},"
            f"{self.enc_l_ticks},{self.enc_r_ticks},"
            f"{self.vel_l_mms},{self.vel_r_mms},{self.v_batt_mv}"
        )

    def pwm_pct(self, side: str) -> float:
        """Restituisce il duty cycle PWM in percentuale (%) per il lato richiesto."""
        _validate_side(side)
        raw = self.pwm_l_pct if side == "l" else self.pwm_r_pct
        return pwm_deci_to_pct(raw)

    def vel_mms(self, side: str) -> int:
        """Restituisce la velocità lineare in mm/s per il lato richiesto."""
        _validate_side(side)
        return self.vel_l_mms if side == "l" else self.vel_r_mms

    def omega_rads(
        self, side: str, wheel_radius_mm: float = WHEEL_RADIUS_MM
    ) -> float:
        """Restituisce la velocità angolare della ruota in rad/s."""
        return vel_mms_to_omega_rads(self.vel_mms(side), wheel_radius_mm)

    def enc_ticks(self, side: str) -> int:
        """Restituisce il conteggio encoder (cumulativo o delta) per il lato richiesto."""
        _validate_side(side)
        return self.enc_l_ticks if side == "l" else self.enc_r_ticks


@dataclass
class MotorDataset:
    """Dataset completo letto da un CSV ``motor`` con metadati e campioni."""

    metadata: dict[str, str]
    samples: list[MotorSample]
    source_path: Path | None = None


def pwm_deci_to_pct(pwm_deci: int) -> float:
    """Converte il comando PWM da decimi di % (-1000..1000) a % (-100.0..100.0)."""
    _check_int_range("pwm_deci", pwm_deci, PWM_DECI_MIN, PWM_DECI_MAX)
    return pwm_deci / PWM_DECI_PER_PCT


def pwm_pct_to_deci(pwm_pct: float) -> int:
    """Converte il comando PWM da % (-100.0..100.0) a decimi di % (-1000..1000)."""
    if not math.isfinite(pwm_pct):
        raise ValueError(f"Valore PWM non finito: {pwm_pct}")
    deci = round(pwm_pct * PWM_DECI_PER_PCT)
    return _check_int_range("pwm_deci", deci, PWM_DECI_MIN, PWM_DECI_MAX)


def vel_mms_to_omega_rads(
    vel_mms: float, wheel_radius_mm: float = WHEEL_RADIUS_MM
) -> float:
    """Converte la velocità lineare ruota (mm/s) in velocità angolare (rad/s)."""
    if wheel_radius_mm <= 0.0 or not math.isfinite(wheel_radius_mm):
        raise ValueError(f"Raggio ruota non valido: {wheel_radius_mm}")
    return vel_mms / wheel_radius_mm


def omega_rads_to_vel_mms(
    omega_rads: float, wheel_radius_mm: float = WHEEL_RADIUS_MM
) -> float:
    """Converte la velocità angolare ruota (rad/s) in velocità lineare (mm/s)."""
    if wheel_radius_mm <= 0.0 or not math.isfinite(wheel_radius_mm):
        raise ValueError(f"Raggio ruota non valido: {wheel_radius_mm}")
    return omega_rads * wheel_radius_mm


def delta_ticks_to_omega_rads(
    delta_ticks: float,
    dt_s: float,
    ticks_per_rev: int = ENCODER_TICKS_PER_REV,
) -> float:
    """Converte un incremento encoder in velocità angolare ruota (rad/s)."""
    if dt_s <= 0.0 or not math.isfinite(dt_s):
        raise ValueError(f"Intervallo temporale dt_s non valido: {dt_s}")
    if ticks_per_rev <= 0:
        raise ValueError(f"Risoluzione encoder non valida: {ticks_per_rev}")
    return (delta_ticks / ticks_per_rev) * (2.0 * math.pi) / dt_s


def parse_motor_row(line: str) -> MotorSample:
    """Esegue il parsing rigoroso di una riga CSV dello schema ``motor``."""
    stripped = line.strip()
    if not stripped:
        raise ValueError("Riga CSV vuota")
    parts = [part.strip() for part in stripped.split(",")]
    if len(parts) != EXPECTED_COLUMN_COUNT:
        raise ValueError(
            f"Numero colonne non valido: attese {EXPECTED_COLUMN_COUNT}, trovate {len(parts)}"
        )
    try:
        values = [int(part, 10) for part in parts]
    except ValueError as exc:
        raise ValueError(f"Valore non intero nella riga '{stripped}'") from exc

    return MotorSample(
        t_ms=values[0],
        pwm_l_pct=values[1],
        pwm_r_pct=values[2],
        enc_l_ticks=values[3],
        enc_r_ticks=values[4],
        vel_l_mms=values[5],
        vel_r_mms=values[6],
        v_batt_mv=values[7],
    )


def parse_metadata_line(line: str) -> tuple[str, str] | None:
    """Estrae una coppia (chiave, valore) da una riga di metadati ``# key=value``."""
    stripped = line.strip()
    if not stripped.startswith("#"):
        return None
    body = stripped[1:].strip()
    if "=" not in body:
        return None
    key, value = body.split("=", 1)
    key_clean = key.strip()
    if not key_clean:
        return None
    return key_clean, value.strip()


def format_metadata_lines(metadata: Mapping[str, str]) -> list[str]:
    """Formatta i metadati come righe ``# key=value`` validando assenza di CR/LF."""
    lines: list[str] = []
    for raw_key, raw_value in metadata.items():
        key = str(raw_key).strip()
        value = str(raw_value).strip()
        if not key:
            raise ValueError("Chiave metadato vuota non consentita")
        if "\n" in key or "\r" in key or "\n" in value or "\r" in value:
            raise ValueError(f"Caratteri CR/LF non consentiti nel metadato '{key}'")
        lines.append(f"# {key}={value}")
    return lines


def build_log_filename(
    description: str,
    board: str = "g0",
    log_type: str = "motor",
    timestamp: datetime | None = None,
) -> str:
    """Costruisce il nome file conforme a ``log_format.md`` Sez. 2.2."""
    ts = timestamp if timestamp is not None else datetime.now()
    board_slug = _SLUG_CLEAN_RE.sub("_", board.strip().lower()).strip("_")
    type_slug = _SLUG_CLEAN_RE.sub("_", log_type.strip().lower()).strip("_")
    desc_slug = _SLUG_CLEAN_RE.sub("_", description.strip().lower()).strip("_")
    if not board_slug or not type_slug or not desc_slug:
        raise ValueError("board, log_type e description devono produrre slug non vuoti")
    return f"{ts.strftime('%Y%m%d_%H%M')}_{board_slug}_{type_slug}_{desc_slug}.csv"


def write_motor_csv(
    path: Path,
    samples: Iterable[MotorSample],
    metadata: Mapping[str, str] | None = None,
) -> int:
    """Scrive campioni ``motor`` in UTF-8 senza BOM e terminatori LF (``\\n``)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    meta_lines = format_metadata_lines(metadata) if metadata else []
    count = 0
    with path.open("w", encoding="utf-8", newline="\n") as fh:
        for line in meta_lines:
            fh.write(f"{line}\n")
        fh.write(f"{MOTOR_CSV_HEADER}\n")
        for sample in samples:
            fh.write(f"{sample.to_csv_row()}\n")
            count += 1
    return count


def read_motor_csv(
    path: Path, *, strict_monotonic: bool = False
) -> MotorDataset:
    """Legge un file CSV ``motor``, estraendo metadati ``#`` e validando lo schema."""
    metadata: dict[str, str] = {}
    samples: list[MotorSample] = []
    header_seen = False
    prev_t_ms: int | None = None

    with path.open("r", encoding="utf-8-sig") as fh:
        for line_no, raw_line in enumerate(fh, start=1):
            stripped = raw_line.strip()
            if not stripped:
                continue
            if stripped.startswith("#"):
                if not header_seen:
                    parsed_meta = parse_metadata_line(stripped)
                    if parsed_meta is not None:
                        metadata[parsed_meta[0]] = parsed_meta[1]
                continue
            if not header_seen:
                if stripped != MOTOR_CSV_HEADER:
                    raise ValueError(
                        f"Header CSV non valido alla riga {line_no}: "
                        f"atteso '{MOTOR_CSV_HEADER}', trovato '{stripped}'"
                    )
                header_seen = True
                continue
            try:
                sample = parse_motor_row(stripped)
            except ValueError as exc:
                raise ValueError(
                    f"Errore di parsing in {path}:{line_no}: {exc}"
                ) from exc
            if strict_monotonic and prev_t_ms is not None and sample.t_ms <= prev_t_ms:
                raise ValueError(
                    f"Timestamp non strettamente crescente in {path}:{line_no}: "
                    f"{sample.t_ms} <= {prev_t_ms}"
                )
            prev_t_ms = sample.t_ms
            samples.append(sample)

    if not header_seen:
        raise ValueError(f"Header CSV '{MOTOR_CSV_HEADER}' assente in {path}")

    return MotorDataset(metadata=metadata, samples=samples, source_path=path)
