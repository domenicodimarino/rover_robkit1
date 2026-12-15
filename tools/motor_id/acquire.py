# SPDX-License-Identifier: GPL-3.0-or-later
"""Acquisizione seriale/stream dei dati open-loop da STM32G0.

Modalità predefinita passiva (ricezione righe CSV su UART da STM32G0, scartando
eventuali righe di banner/debug) con modalità attiva opzionale (``--send-steps``)
che invia comandi testuali ``STEP <pwm_l_d10> <pwm_r_d10> <dur_ms>`` e ``STOP``.

Salva il dataset nel formato ``motor`` di ``docs/specs/log_format.md`` (Sez. 3.1).
``pyserial`` è importato solo a runtime quando si usa ``--port``.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Iterable, Iterator, Mapping, Sequence
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
import sys
import time
from typing import Any

from .common import (
    ENCODER_TICKS_PER_REV,
    EXPECTED_COLUMN_COUNT,
    MOTOR_CSV_HEADER,
    MotorDataset,
    MotorSample,
    build_log_filename,
    parse_metadata_line,
    parse_motor_row,
    pwm_pct_to_deci,
    write_motor_csv,
)
from .identify import format_markdown_report, identify_datasets

DEFAULT_BAUDRATE: int = 115200
DEFAULT_SERIAL_TIMEOUT_S: float = 0.25
DEFAULT_OUTPUT_DIR: Path = Path("tests/integration/results/edc")
DEFAULT_DESCRIPTION: str = "step_openloop"
DEFAULT_BOARD: str = "G0"
DEFAULT_SURFACE: str = "floor"
VALID_SURFACES: tuple[str, str, str] = ("floor", "bench", "sim")

DEFAULT_PRE_REST_MS: int = 300
DEFAULT_STEP_MS: int = 1200
DEFAULT_REST_MS: int = 600
MS_PER_SECOND: float = 1000.0

STOP_COMMAND: str = "STOP\n"
CSV_COMMA_COUNT: int = EXPECTED_COLUMN_COUNT - 1


@dataclass(frozen=True)
class AcquisitionResult:
    """Esito completo di una sessione di acquisizione ``motor``."""

    samples: tuple[MotorSample, ...]
    metadata: dict[str, str]
    ignored_lines: int
    malformed_csv_lines: int
    non_monotonic_count: int
    output_path: Path | None = None


def format_step_command(pwm_l_pct: float, pwm_r_pct: float, duration_ms: int) -> str:
    """Formatta il comando ASCII ``STEP <pwm_l_d10> <pwm_r_d10> <dur_ms>\\n``."""
    if duration_ms <= 0:
        raise ValueError(f"Durata gradino non valida: {duration_ms} ms")
    deci_l = pwm_pct_to_deci(pwm_l_pct)
    deci_r = pwm_pct_to_deci(pwm_r_pct)
    return f"STEP {deci_l} {deci_r} {duration_ms}\n"


def acquire_from_lines(
    lines: Iterable[str],
    *,
    max_samples: int | None = None,
    max_duration_s: float | None = None,
    drop_non_monotonic: bool = False,
) -> tuple[list[MotorSample], dict[str, str], int, int, int]:
    """Acquisisce e valida righe CSV ``motor`` da un iterabile di testo."""
    if max_samples is not None and max_samples <= 0:
        raise ValueError(f"max_samples deve essere > 0 (ricevuto {max_samples})")
    if max_duration_s is not None and max_duration_s <= 0.0:
        raise ValueError(f"max_duration_s deve essere > 0 (ricevuto {max_duration_s})")

    samples: list[MotorSample] = []
    stream_meta: dict[str, str] = {}
    ignored_lines = 0
    malformed_csv_lines = 0
    non_monotonic_count = 0
    prev_t_ms: int | None = None
    start_t = time.monotonic()

    try:
        for raw_line in lines:
            if max_duration_s is not None and (time.monotonic() - start_t) >= max_duration_s:
                break

            stripped = raw_line.strip()
            if not stripped:
                continue

            if stripped.startswith("#"):
                parsed_meta = parse_metadata_line(stripped)
                if parsed_meta is not None:
                    stream_meta[parsed_meta[0]] = parsed_meta[1]
                continue

            if stripped == MOTOR_CSV_HEADER:
                continue

            if stripped.count(",") != CSV_COMMA_COUNT:
                ignored_lines += 1
                continue

            try:
                sample = parse_motor_row(stripped)
            except ValueError:
                malformed_csv_lines += 1
                continue

            if prev_t_ms is not None and sample.t_ms <= prev_t_ms:
                non_monotonic_count += 1
                if drop_non_monotonic:
                    continue
            prev_t_ms = sample.t_ms if prev_t_ms is None else max(prev_t_ms, sample.t_ms)
            samples.append(sample)

            if max_samples is not None and len(samples) >= max_samples:
                break
    except KeyboardInterrupt:
        pass

    return samples, stream_meta, ignored_lines, malformed_csv_lines, non_monotonic_count


def _open_serial_port(port: str, baudrate: int, timeout_s: float) -> Any:
    """Apre la porta seriale tramite ``pyserial`` importato solo a runtime."""
    try:
        import serial  # type: ignore[import-not-found]
    except ImportError as exc:
        raise RuntimeError(
            "Modulo 'pyserial' non installato in questo ambiente Python. "
            "Installarlo in laboratorio con 'python3 -m pip install pyserial' "
            "oppure usare --input-file / --stdin."
        ) from exc

    try:
        return serial.Serial(port=port, baudrate=baudrate, timeout=timeout_s)
    except Exception as exc:
        raise RuntimeError(
            f"Impossibile aprire la porta seriale '{port}' a {baudrate} baud: {exc}"
        ) from exc


def _iter_serial_lines(ser: Any, deadline_monotonic: float | None) -> Iterator[str]:
    """Itera le righe testuali dalla seriale rispettando eventuale deadline."""
    while True:
        if deadline_monotonic is not None and time.monotonic() >= deadline_monotonic:
            break
        try:
            raw: bytes = ser.readline()
        except KeyboardInterrupt:
            break
        if not raw:
            continue
        yield raw.decode("utf-8", errors="replace")


def run_active_step_sequence(
    read_line_fn: Callable[[], str | None],
    write_bytes_fn: Callable[[bytes], object],
    step_levels_pct: Sequence[float],
    *,
    pre_rest_ms: int = DEFAULT_PRE_REST_MS,
    step_ms: int = DEFAULT_STEP_MS,
    rest_ms: int = DEFAULT_REST_MS,
    clock_fn: Callable[[], float] = time.monotonic,
) -> list[str]:
    """Esegue una sequenza attiva ``STEP`` / ``STOP`` raccogliendo le righe ricevute."""
    if not step_levels_pct:
        raise ValueError("Almeno un livello PWM è richiesto in step_levels_pct")
    if pre_rest_ms < 0 or step_ms <= 0 or rest_ms < 0:
        raise ValueError("Durate temporali non valide per la sequenza attiva")

    collected: list[str] = []

    def _collect_window(duration_ms: int) -> None:
        if duration_ms <= 0:
            return
        deadline = clock_fn() + (duration_ms / MS_PER_SECOND)
        while clock_fn() < deadline:
            line = read_line_fn()
            if line is not None:
                collected.append(line)

    try:
        _collect_window(pre_rest_ms)
        for level_pct in step_levels_pct:
            cmd = format_step_command(level_pct, level_pct, step_ms)
            write_bytes_fn(cmd.encode("ascii"))
            _collect_window(step_ms)
            write_bytes_fn(STOP_COMMAND.encode("ascii"))
            _collect_window(rest_ms)
    finally:
        write_bytes_fn(STOP_COMMAND.encode("ascii"))

    return collected


def build_acquisition_metadata(
    stream_meta: Mapping[str, str],
    *,
    board: str,
    description: str,
    surface: str,
    baud: int | None = None,
    fw_commit: str | None = None,
    notes: str | None = None,
) -> dict[str, str]:
    """Combina i metadati dello stream con i metadati ufficiali di sessione."""
    meta = dict(stream_meta)
    meta["board"] = board
    meta.setdefault("date", datetime.now().strftime("%Y-%m-%d"))
    meta["test"] = description
    meta["surface"] = surface
    if baud is not None:
        meta["baud"] = str(baud)
    if fw_commit:
        meta["fw_commit"] = fw_commit.strip()
    if notes:
        meta["notes"] = notes.strip()
    return meta


def _parse_steps_arg(raw: str) -> tuple[float, ...]:
    """Analizza livelli PWM separati da virgola (es. '20,40,60,80')."""
    parts = [part.strip() for part in raw.split(",") if part.strip()]
    if not parts:
        raise ValueError("Specificare almeno un livello PWM in --send-steps")
    levels = tuple(float(part) for part in parts)
    for lvl in levels:
        pwm_pct_to_deci(lvl)
    return levels


def _build_arg_parser() -> argparse.ArgumentParser:
    """Costruisce il parser CLI per ``acquire.py``."""
    parser = argparse.ArgumentParser(
        description="Acquisizione dati open-loop motori STM32G0 in schema CSV 'motor'."
    )
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="Porta seriale (es. /dev/cu.usbmodem...).")
    source.add_argument("--input-file", type=Path, help="File log/CSV grezzo da acquisire.")
    source.add_argument("--stdin", action="store_true", help="Legge righe grezze da stdin.")

    parser.add_argument(
        "--baud",
        type=int,
        default=DEFAULT_BAUDRATE,
        help=f"Baudrate seriale (default: {DEFAULT_BAUDRATE}).",
    )
    parser.add_argument(
        "--timeout-s",
        type=float,
        default=DEFAULT_SERIAL_TIMEOUT_S,
        help=f"Timeout lettura seriale in secondi (default: {DEFAULT_SERIAL_TIMEOUT_S}).",
    )
    parser.add_argument(
        "--send-steps",
        default=None,
        help="Modalità attiva opzionale: invia STEP/STOP su seriale per livelli PWM (%%), es. '20,40,60,80'.",
    )
    parser.add_argument(
        "--pre-rest-ms",
        type=int,
        default=DEFAULT_PRE_REST_MS,
        help=f"Pausa iniziale prima del primo STEP [ms] (default: {DEFAULT_PRE_REST_MS}).",
    )
    parser.add_argument(
        "--step-ms",
        type=int,
        default=DEFAULT_STEP_MS,
        help=f"Durata di ciascun gradino STEP [ms] (default: {DEFAULT_STEP_MS}).",
    )
    parser.add_argument(
        "--rest-ms",
        type=int,
        default=DEFAULT_REST_MS,
        help=f"Pausa a riposo dopo ogni STEP [ms] (default: {DEFAULT_REST_MS}).",
    )
    parser.add_argument(
        "--max-samples",
        type=int,
        default=None,
        help="Numero massimo di campioni validi da acquisire.",
    )
    parser.add_argument(
        "--max-duration-s",
        type=float,
        default=None,
        help="Durata massima di acquisizione in secondi.",
    )
    parser.add_argument(
        "--drop-non-monotonic",
        action="store_true",
        help="Scarta righe con timestamp t_ms non strettamente crescente.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Percorso esatto del file CSV di destinazione.",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=DEFAULT_OUTPUT_DIR,
        help=f"Cartella di output per nome file automatico (default: {DEFAULT_OUTPUT_DIR}).",
    )
    parser.add_argument(
        "--description",
        default=DEFAULT_DESCRIPTION,
        help=f"Descrizione per nome file e metadati (default: {DEFAULT_DESCRIPTION}).",
    )
    parser.add_argument(
        "--board",
        default=DEFAULT_BOARD,
        help=f"Nome scheda nei metadati e nome file (default: {DEFAULT_BOARD}).",
    )
    parser.add_argument(
        "--surface",
        choices=VALID_SURFACES,
        default=DEFAULT_SURFACE,
        help=f"Condizione prova (default: {DEFAULT_SURFACE}).",
    )
    parser.add_argument("--fw-commit", default=None, help="Hash commit firmware G0.")
    parser.add_argument("--notes", default=None, help="Note libere nei metadati.")
    parser.add_argument(
        "--identify",
        action="store_true",
        help="Esegue subito identify.py sul CSV salvato e stampa il report su stdout.",
    )
    parser.add_argument(
        "--ticks-per-rev",
        type=int,
        default=ENCODER_TICKS_PER_REV,
        help=f"Risoluzione encoder in tick/giro usata con --identify (default: {ENCODER_TICKS_PER_REV}).",
    )
    parser.add_argument(
        "--invert-left",
        action="store_true",
        help="Inverte il segno di velocità ed encoder sinistro durante --identify.",
    )
    parser.add_argument(
        "--invert-right",
        action="store_true",
        help="Inverte il segno di velocità ed encoder destro durante --identify.",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    """Entry-point CLI di acquisizione."""
    parser = _build_arg_parser()
    args = parser.parse_args(argv)

    if args.send_steps is not None and not args.port:
        parser.error("--send-steps può essere usato solo insieme a --port")

    baud_used: int | None = None
    if args.port:
        baud_used = args.baud
        try:
            ser = _open_serial_port(args.port, args.baud, args.timeout_s)
        except RuntimeError as exc:
            sys.stderr.write(f"Errore: {exc}\n")
            return 2

        with ser:
            if args.send_steps is not None:
                step_levels = _parse_steps_arg(args.send_steps)

                def _read_serial_line() -> str | None:
                    raw: bytes = ser.readline()
                    return raw.decode("utf-8", errors="replace") if raw else None

                def _write_serial_bytes(payload: bytes) -> object:
                    res = ser.write(payload)
                    ser.flush()
                    return res

                captured_lines = run_active_step_sequence(
                    _read_serial_line,
                    _write_serial_bytes,
                    step_levels,
                    pre_rest_ms=args.pre_rest_ms,
                    step_ms=args.step_ms,
                    rest_ms=args.rest_ms,
                )
                lines_iter: Iterable[str] = captured_lines
            else:
                deadline = (
                    time.monotonic() + args.max_duration_s
                    if args.max_duration_s is not None
                    else None
                )
                lines_iter = _iter_serial_lines(ser, deadline)

            samples, stream_meta, ignored, malformed, non_mono = acquire_from_lines(
                lines_iter,
                max_samples=args.max_samples,
                max_duration_s=args.max_duration_s,
                drop_non_monotonic=args.drop_non_monotonic,
            )
    elif args.input_file is not None:
        with args.input_file.open("r", encoding="utf-8-sig", errors="replace") as fh:
            samples, stream_meta, ignored, malformed, non_mono = acquire_from_lines(
                fh,
                max_samples=args.max_samples,
                max_duration_s=args.max_duration_s,
                drop_non_monotonic=args.drop_non_monotonic,
            )
    else:
        samples, stream_meta, ignored, malformed, non_mono = acquire_from_lines(
            sys.stdin,
            max_samples=args.max_samples,
            max_duration_s=args.max_duration_s,
            drop_non_monotonic=args.drop_non_monotonic,
        )

    metadata = build_acquisition_metadata(
        stream_meta,
        board=args.board,
        description=args.description,
        surface=args.surface,
        baud=baud_used,
        fw_commit=args.fw_commit,
        notes=args.notes,
    )
    output_path = (
        args.output
        if args.output is not None
        else args.out_dir / build_log_filename(args.description, board=args.board)
    )
    written = write_motor_csv(output_path, samples, metadata=metadata)

    sys.stderr.write(
        f"[acquire] Salvati {written} campioni in {output_path} "
        f"(ignorate={ignored}, malformate={malformed}, non_monotone={non_mono})\n"
    )

    if args.identify:
        if not samples:
            sys.stderr.write(
                "[acquire] Nessun campione valido acquisito: impossibile identificare.\n"
            )
            return 1
        dataset = MotorDataset(
            metadata=metadata, samples=samples, source_path=output_path
        )
        report = identify_datasets(
            [dataset],
            ticks_per_rev=args.ticks_per_rev,
            invert_left=args.invert_left,
            invert_right=args.invert_right,
        )
        sys.stdout.write(format_markdown_report(report))

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
