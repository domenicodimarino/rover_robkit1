# SPDX-License-Identifier: GPL-3.0-or-later
"""Scarico via SWD delle misure delle prove sui motori del G0 e conversione in CSV.

Il firmware del G0 salva in RAM la struttura ``g0_seq_log`` (``app_freertos.c``):
per ogni periodo di 10 ms i conteggi encoder del periodo delle due ruote (un byte
con segno, avanti positivo), il duty comandato di ogni livello e, a metà di ogni
livello, la tensione della batteria.
Questo script legge la struttura con ``STM32_Programmer_CLI`` in modalità hot
plug (nessun reset: la RAM resta com'è) e scrive il CSV nello schema ``motor`` di
``docs/specs/log_format.md`` (Sez. 3.1), leggibile da ``tools/motor_id/identify.py``.

Nelle prove del controllo (4 e 5) i livelli sono velocità e il duty è salvato a ogni
periodo, in centesimi: ``pwm_*_pct`` è quello chiesto dal controllo.

La prova (gradini, zona morta, velocità, controllo) è quella registrata dal G0. Anche il duty di
ogni livello è quello registrato; se è diverso dalla tabella di
``build_g0_ident_seq.m`` lo script lo segnala. ``limitati`` conta i periodi in cui il
driver ha ridotto il duty del canale A (gradino troppo grande per la velocità della
ruota): se non è zero, ``pwm_r_pct`` non è il duty applicato in quei periodi.

Allineamento: i conteggi del campione k sono quelli del periodo che finisce a
``t_ms = 10 k``, in cui era applicato il duty comandato al campione k - 1; nel
CSV ``pwm_*_pct`` della riga k è quindi il duty applicato in quel periodo.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime
import glob
import math
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import tempfile

from tools.motor_id.common import (
    ENCODER_TICKS_PER_REV,
    INT16_MAX,
    INT16_MIN,
    NOMINAL_TS_MS,
    WHEEL_RADIUS_MM,
    MotorSample,
    build_log_filename,
    pwm_pct_to_deci,
    write_motor_csv,
)

REPO = Path(__file__).resolve().parents[2]
DEFAULT_ELF = REPO / "firmware" / "stm32_g0" / "Debug" / "stm32_g0.elf"
DEFAULT_OUT_DIR = REPO / "tests" / "integration" / "results" / "edc"
SEQ_SCRIPT = REPO / "models" / "matlab_stateflow" / "g0" / "build_g0_ident_seq.m"
SYMBOL = "g0_seq_log"

# Intestazione di g0_seq_log_t: magic, n, saturati, limitati, stato, livelli, per_livello,
# prova, max_livelli; i dump "G0G8" non hanno i duty di ogni periodo in coda, quelli del
# 21/12/2026 ("G0G7") neanche gli ultimi due campi
HEADER = struct.Struct("<IHHHBBHBB")
MAGIC = 0x39473047
MAGIC_G8 = 0x38473047
HEADER_G7 = struct.Struct("<IHHHBBH")
MAGIC_G7 = 0x37473047
CAMPIONI_MAX = 1950
PROVE = {1: "step_openloop", 2: "zona_morta", 3: "velocita", 4: "pid_marcia", 5: "pid_manovre"}
PROVA_CTRL = 4
STATI = {0: "vuota", 1: "in_corsa", 2: "completa", 3: "interrotta"}

_CUBE_IDE = "/Applications/STM32CubeIDE.app/Contents/Eclipse/plugins/*/tools/bin/"


@dataclass(frozen=True)
class SeqLog:
    """Contenuto di ``g0_seq_log`` letto dalla RAM del G0."""

    n: int
    saturati: int
    limitati: int
    stato: str
    per_livello: int
    prova: int
    vbatt_mv: tuple[int, ...]
    duty_deci: tuple[int, ...]
    ticks_r: tuple[int, ...]
    ticks_l: tuple[int, ...]
    duty_r: tuple[int, ...] = ()
    duty_l: tuple[int, ...] = ()


def parse_seq_log(raw: bytes) -> SeqLog:
    """Decodifica i byte di ``g0_seq_log`` (little endian, allineamento del Cortex-M0+)."""
    if len(raw) < HEADER.size:
        raise ValueError(f"Dati troppo corti: {len(raw)} byte")
    magic = struct.unpack_from("<I", raw, 0)[0]
    if magic in (MAGIC, MAGIC_G8):
        (_, n, saturati, limitati, stato, livelli, per_livello,
         prova, max_livelli) = HEADER.unpack_from(raw, 0)
        off_vbat = HEADER.size
        capacita = CAMPIONI_MAX
        if stato == 0:
            raise ValueError("Nessuna corsa registrata (stato vuota)")
    elif magic == MAGIC_G7:
        _, n, saturati, limitati, stato, livelli, per_livello = HEADER_G7.unpack_from(raw, 0)
        prova, max_livelli = 1, livelli
        off_vbat = HEADER_G7.size
        capacita = livelli * per_livello
    else:
        raise ValueError(f"Firma non valida: 0x{magic:08X} (attesa 0x{MAGIC:08X})")
    if livelli == 0 or per_livello == 0:
        raise ValueError("Numero di livelli o periodi per livello nullo")
    campioni = livelli * per_livello
    if livelli > max_livelli or campioni > capacita:
        raise ValueError(f"{livelli} livelli da {per_livello} periodi oltre la capacità")
    off_duty = off_vbat + 2 * max_livelli
    off_r = off_duty + 2 * max_livelli
    off_l = off_r + capacita
    attesi = off_l + (3 if magic == MAGIC else 1) * capacita
    if len(raw) < attesi:
        raise ValueError(f"Dati troppo corti: {len(raw)} byte, attesi {attesi}")
    if n > campioni:
        raise ValueError(f"Campioni registrati {n} oltre la capacità {campioni}")
    vbatt = struct.unpack_from(f"<{livelli}H", raw, off_vbat)
    duty = struct.unpack_from(f"<{livelli}h", raw, off_duty)
    ticks_r = struct.unpack_from(f"<{n}b", raw, off_r)
    ticks_l = struct.unpack_from(f"<{n}b", raw, off_l)
    duty_r: tuple[int, ...] = ()
    duty_l: tuple[int, ...] = ()
    if magic == MAGIC:
        duty_r = struct.unpack_from(f"<{n}b", raw, off_l + capacita)
        duty_l = struct.unpack_from(f"<{n}b", raw, off_l + 2 * capacita)
    return SeqLog(
        n=n,
        saturati=saturati,
        limitati=limitati,
        stato=STATI.get(stato, f"sconosciuto_{stato}"),
        per_livello=per_livello,
        prova=prova,
        vbatt_mv=tuple(vbatt),
        duty_deci=tuple(duty),
        ticks_r=tuple(ticks_r),
        ticks_l=tuple(ticks_l),
        duty_r=tuple(duty_r),
        duty_l=tuple(duty_l),
    )


def read_levels(prova: int = 1, script: Path = SEQ_SCRIPT) -> tuple[float, ...]:
    """Legge la tabella dei livelli (duty, o velocità in m/s dalla prova 4) di una prova da ``build_g0_ident_seq.m``."""
    text = script.read_text(encoding="utf-8")
    match = re.search(rf"^prove\({prova}\)\.livelli\s*=\s*\[([^\]]*)\];", text, re.MULTILINE)
    if match is None:
        raise ValueError(f"Livelli della prova {prova} non trovati in {script}")
    return tuple(float(v) for v in match.group(1).split())


def build_samples(
    log: SeqLog,
    *,
    wheel_radius_mm: float = WHEEL_RADIUS_MM,
    ticks_per_rev: int = ENCODER_TICKS_PER_REV,
) -> list[MotorSample]:
    """Ricostruisce le righe del CSV ``motor`` dai conteggi del periodo."""
    mm_per_tick = 2.0 * math.pi * wheel_radius_mm / ticks_per_rev
    dt_s = NOMINAL_TS_MS / 1000.0
    samples: list[MotorSample] = []
    enc_r = 0
    enc_l = 0
    for k in range(log.n):
        if log.prova >= PROVA_CTRL:
            pwm_r = 10 * log.duty_r[k - 1] if k > 0 else 0
            pwm_l = 10 * log.duty_l[k - 1] if k > 0 else 0
        else:
            pwm_r = pwm_l = log.duty_deci[(k - 1) // log.per_livello] if k > 0 else 0
        livello = k // log.per_livello
        enc_r += log.ticks_r[k]
        enc_l += log.ticks_l[k]
        vel_r = round(log.ticks_r[k] * mm_per_tick / dt_s)
        vel_l = round(log.ticks_l[k] * mm_per_tick / dt_s)
        samples.append(
            MotorSample(
                t_ms=k * NOMINAL_TS_MS,
                pwm_l_pct=pwm_l,
                pwm_r_pct=pwm_r,
                enc_l_ticks=enc_l,
                enc_r_ticks=enc_r,
                vel_l_mms=max(INT16_MIN, min(INT16_MAX, vel_l)),
                vel_r_mms=max(INT16_MIN, min(INT16_MAX, vel_r)),
                v_batt_mv=log.vbatt_mv[livello],
            )
        )
    return samples


def _find_tool(name: str, explicit: str | None) -> str:
    if explicit:
        return explicit
    found = shutil.which(name)
    if found:
        return found
    candidates = sorted(glob.glob(_CUBE_IDE + name))
    if candidates:
        return candidates[-1]
    raise FileNotFoundError(f"{name} non trovato: indicarlo con l'opzione apposita")


def symbol_address(elf: Path, nm: str) -> tuple[int, int]:
    """Indirizzo e dimensione di ``g0_seq_log`` nel file .elf caricato sulla scheda."""
    out = subprocess.run(
        [nm, "-S", str(elf)], check=True, capture_output=True, text=True
    ).stdout
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 4 and parts[3] == SYMBOL:
            return int(parts[0], 16), int(parts[1], 16)
    raise ValueError(f"Simbolo {SYMBOL} non trovato in {elf}")


def read_ram_swd(programmer: str, address: int, size: int) -> bytes:
    """Legge la RAM via SWD senza reset (modalità hot plug)."""
    with tempfile.TemporaryDirectory() as tmp:
        dump = Path(tmp) / "g0_seq_log.bin"
        subprocess.run(
            [programmer, "-c", "port=SWD", "mode=HOTPLUG",
             "-u", f"0x{address:08X}", str(size), str(dump)],
            check=True,
        )
        return dump.read_bytes()


def _build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Scarica via SWD le misure delle prove sui motori del G0 e salva il CSV 'motor'."
    )
    p.add_argument("--elf", type=Path, default=DEFAULT_ELF,
                   help="Firmware caricato sulla scheda (per l'indirizzo di g0_seq_log).")
    p.add_argument("--bin", type=Path,
                   help="Usa un dump già salvato invece di leggere la scheda.")
    p.add_argument("--save-bin", type=Path, help="Salva anche il dump grezzo.")
    p.add_argument("--description",
                   help="Descrizione per il nome del file (default: nome della prova).")
    p.add_argument("--surface", default="banco",
                   help="Superficie della prova: banco (ruote sollevate) o pavimento.")
    p.add_argument("--fw-commit", help="Commit del firmware caricato.")
    p.add_argument("--notes", help="Note libere da salvare nei metadati.")
    p.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    p.add_argument("--out", type=Path, help="Percorso esatto del CSV (sostituisce --out-dir).")
    p.add_argument("--nm", help="Percorso di arm-none-eabi-nm.")
    p.add_argument("--programmer", help="Percorso di STM32_Programmer_CLI.")
    return p


def main(argv: list[str] | None = None) -> int:
    args = _build_arg_parser().parse_args(argv)
    if args.bin is not None:
        raw = args.bin.read_bytes()
    else:
        address, size = symbol_address(args.elf, _find_tool("arm-none-eabi-nm", args.nm))
        raw = read_ram_swd(_find_tool("STM32_Programmer_CLI", args.programmer), address, size)
    if args.save_bin is not None:
        args.save_bin.parent.mkdir(parents=True, exist_ok=True)
        args.save_bin.write_bytes(raw)

    log = parse_seq_log(raw)
    samples = build_samples(log)
    attesi = tuple(pwm_pct_to_deci(100.0 * v) for v in read_levels(log.prova))
    if log.duty_deci != attesi:
        print(f"Attenzione: livelli registrati {log.duty_deci} diversi da build_g0_ident_seq.m",
              file=sys.stderr)
    descrizione = args.description or PROVE.get(log.prova, f"prova_{log.prova}")
    meta = {
        "board": "g0",
        "date": datetime.now().strftime("%Y-%m-%d"),
        "test": descrizione,
        "prova": str(log.prova),
        "surface": args.surface,
        "source": "g0_seq_log via SWD",
        "stato": log.stato,
        "saturati": str(log.saturati),
        "limitati_canale_a": str(log.limitati),
        "vbatt_mv_livelli": " ".join(str(v) for v in log.vbatt_mv),
    }
    if args.fw_commit:
        meta["fw_commit"] = args.fw_commit.strip()
    if args.notes:
        meta["notes"] = args.notes.strip()
    out = args.out if args.out is not None else args.out_dir / build_log_filename(descrizione)
    count = write_motor_csv(out, samples, meta)
    print(f"Prova {log.prova} ({PROVE.get(log.prova, 'sconosciuta')}): {count} campioni ({log.stato}, saturati {log.saturati}, "
          f"limitati {log.limitati}) -> {out}")
    if log.stato != "completa":
        print("Attenzione: corsa non completa", file=sys.stderr)
    if log.limitati != 0:
        print("Attenzione: duty del canale A ridotto dal driver in alcuni periodi: "
              "pwm_r_pct non è il duty applicato", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
