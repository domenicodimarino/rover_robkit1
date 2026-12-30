#!/usr/bin/env python3
"""
Analisi globale di schedulabilita RTSA per il Mini Rover STEVAL-ROBKIT1 (T13).

Calcola:
  1. Bound di utilizzazione Liu & Layland per ciascuna delle 4 board (H7, G4, ESP32, G0).
  2. Response Time Analysis (RTA) esatta a priorita fisse (Joseph & Pandya 1986) per ogni
     modalita operativa (NORMAL, DEGRADED) con confronto rispetto ai WCRT misurati.
  3. Analisi del bus CAN 500 kbit/s (Tindell / Davis 2007 non-preemptive fixed-priority RTA)
     su tutti i 19 frame di firmware/common/rover.dbc.
  4. Latenza end-to-end sensore -> attuatore motore rispetto al vincolo <= 250 ms.
  5. Importazione opzionale di WCET misurati da file CSV formato rtsa (log_format.md Sez. 3.5).

Mini Rover STEVAL-ROBKIT1
Copyright (C) 2026 Mini Rover Team
SPDX-License-Identifier: GPL-3.0-or-later
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Any


MAX_RTA_ITERATIONS = 1000


def liu_layland_bound(n_tasks: int) -> float:
    """Calcola il bound sufficiente di Liu & Layland n * (2^(1/n) - 1)."""
    if n_tasks <= 0:
        return 1.0
    return n_tasks * (2.0 ** (1.0 / float(n_tasks)) - 1.0)


def compute_board_rta(board: dict[str, Any], mode: str) -> dict[str, Any]:
    """Esegue Utilizzazione + RTA esatta con release jitter (Audsley / Burns & Wellings)."""
    blocking_us = float(board.get("blocking_us", 0.0))
    default_jitter_us = float(board.get("release_jitter_us", 0.0))
    active_tasks = [
        dict(t) for t in board["tasks"] if mode in t.get("modes", ["NORMAL"])
    ]
    active_tasks.sort(key=lambda t: (-int(t["priority"]), int(t["task_id"])))

    utilization = sum(float(t["wcet_us"]) / float(t["period_us"]) for t in active_tasks)
    utilization_d = sum(float(t["wcet_us"]) / float(t["deadline_us"]) for t in active_tasks)
    ll_bound = liu_layland_bound(len(active_tasks))

    min_priority = min((int(t["priority"]) for t in active_tasks), default=0)

    results = []
    all_schedulable = True

    for idx, task in enumerate(active_tasks):
        c_i = float(task["wcet_us"])
        d_i = float(task["deadline_us"])
        p_i = int(task["priority"])
        j_i = float(task.get("release_jitter_us", default_jitter_us))
        # I task a priorita maggiore o uguale (escludendo se stessi); nessun blocking alla priorita minima
        hp_tasks = [t for j, t in enumerate(active_tasks) if j != idx and int(t["priority"]) >= p_i]
        b_i = blocking_us if p_i > min_priority else 0.0

        w_curr = c_i + b_i
        converged = False
        for _ in range(MAX_RTA_ITERATIONS):
            interference = 0.0
            for hp in hp_tasks:
                j_hp = float(hp.get("release_jitter_us", default_jitter_us))
                interference += math.ceil((w_curr + j_hp) / float(hp["period_us"])) * float(hp["wcet_us"])
            w_next = c_i + b_i + interference
            if (w_next + j_i) > d_i:
                w_curr = w_next
                converged = False
                break
            if math.isclose(w_next, w_curr, rel_tol=1e-9, abs_tol=1e-6):
                w_curr = w_next
                converged = True
                break
            w_curr = w_next

        r_curr = w_curr + j_i
        schedulable = converged and (r_curr <= d_i)
        if not schedulable:
            all_schedulable = False

        results.append(
            {
                "task_id": int(task["task_id"]),
                "name": str(task["name"]),
                "priority": p_i,
                "period_us": float(task["period_us"]),
                "deadline_us": d_i,
                "wcet_us": c_i,
                "release_jitter_us": j_i,
                "rta_wcrt_us": r_curr,
                "measured_wcrt_us": task.get("measured_wcrt_us"),
                "margin_us": d_i - r_curr,
                "schedulable": schedulable,
            }
        )

    return {
        "board_id": int(board["id"]),
        "board_name": str(board["name"]),
        "mcu": str(board["mcu"]),
        "wcet_status": str(board["wcet_status"]),
        "mode": mode,
        "utilization": utilization,
        "utilization_d": utilization_d,
        "ll_bound": ll_bound,
        "ll_pass": utilization <= ll_bound,
        "ll_d_pass": utilization_d <= ll_bound,
        "all_schedulable": all_schedulable,
        "chain_output_instant_us": board.get("chain_output_instant_us"),
        "tasks": results,
    }


def compute_can_rta(can_cfg: dict[str, Any]) -> dict[str, Any]:
    """Esegue la RTA non-preemptive (Tindell / Davis 2007) sul bus CAN."""
    bitrate = float(can_cfg["bitrate_bps"])
    frame_bits = float(can_cfg["frame_bits_worst_case"])
    tau_bit_ms = 1000.0 / bitrate
    c_frame_ms = (frame_bits / bitrate) * 1000.0

    messages = sorted(can_cfg["messages"], key=lambda m: int(str(m["can_id"]), 16))
    u_periodic = sum(
        c_frame_ms / float(m["period_ms"]) for m in messages if bool(m.get("periodic", True))
    )
    u_worst_all = sum(c_frame_ms / float(m["period_ms"]) for m in messages)

    results = []
    all_schedulable = True

    for idx, msg in enumerate(messages):
        d_m = float(msg["deadline_ms"])
        j_m = float(msg.get("jitter_ms", 0.0))
        b_m = c_frame_ms if idx < (len(messages) - 1) else 0.0
        hp_msgs = messages[:idx]

        w_curr = b_m
        converged = False
        for _ in range(MAX_RTA_ITERATIONS):
            interference = 0.0
            for hp in hp_msgs:
                j_hp = float(hp.get("jitter_ms", 0.0))
                t_hp = float(hp["period_ms"])
                interference += math.ceil((w_curr + j_hp + tau_bit_ms) / t_hp) * c_frame_ms
            w_next = b_m + interference
            if (j_m + w_next + c_frame_ms) > d_m:
                w_curr = w_next
                converged = False
                break
            if math.isclose(w_next, w_curr, rel_tol=1e-9, abs_tol=1e-6):
                w_curr = w_next
                converged = True
                break
            w_curr = w_next

        r_m = j_m + w_curr + c_frame_ms
        schedulable = converged and (r_m <= d_m)
        if not schedulable:
            all_schedulable = False

        results.append(
            {
                "can_id": str(msg["can_id"]),
                "name": str(msg["name"]),
                "sender": str(msg["sender"]),
                "periodic": bool(msg.get("periodic", True)),
                "period_ms": float(msg["period_ms"]),
                "deadline_ms": d_m,
                "tx_time_ms": c_frame_ms,
                "wcrt_ms": r_m,
                "schedulable": schedulable,
            }
        )

    return {
        "bitrate_bps": int(bitrate),
        "frame_bits_worst_case": int(frame_bits),
        "frame_tx_ms": c_frame_ms,
        "utilization_periodic": u_periodic,
        "utilization_worst_all": u_worst_all,
        "all_schedulable": all_schedulable,
        "messages": results,
    }


def _lookup_rta_ms(board_res: dict[str, Any], task_name: str) -> float:
    for t in board_res["tasks"]:
        if t["name"] == task_name:
            return float(t["rta_wcrt_us"]) / 1000.0
    raise KeyError(f"Task non trovato: {board_res['board_name']}.{task_name}")


def _lookup_can_ms(can_res: dict[str, Any], msg_name: str) -> float:
    for m in can_res["messages"]:
        if m["name"] == msg_name:
            return float(m["wcrt_ms"])
    raise KeyError(f"Messaggio CAN non trovato: {msg_name}")


def compute_end_to_end_chains(
    board_results: dict[tuple[str, str], dict[str, Any]],
    can_res: dict[str, Any],
    uart_cfg: dict[str, Any],
    limit_ms: float,
) -> list[dict[str, Any]]:
    """Calcola la latenza end-to-end peggiore sensore -> attuatore motore (<= 250 ms)."""
    uart_tx_ms = (
        float(uart_cfg["frame_bytes"])
        * float(uart_cfg["bits_per_byte"])
        / float(uart_cfg["baudrate"])
        * 1000.0
    )

    h7_norm = board_results[("STM32H7", "NORMAL")]
    g4_norm = board_results[("STM32G4", "NORMAL")]
    g4_deg = board_results[("STM32G4", "DEGRADED")]
    esp_norm = board_results[("ESP32", "NORMAL")]
    g0_norm = board_results[("STM32G0", "NORMAL")]

    g4_norm_chain_ms = _lookup_rta_ms(g4_norm, "task_supervision") + _lookup_rta_ms(g4_norm, "task_tx")
    g4_deg_chain_ms = _lookup_rta_ms(g4_deg, "task_degraded") + _lookup_rta_ms(g4_deg, "task_tx")
    # H7: task_can consegna il comando a un istante fisso del ciclo, non appena la catena finisce
    h7_chain_ms = float(h7_norm["chain_output_instant_us"]) / 1000.0 + _lookup_rta_ms(h7_norm, "task_can")
    h7_chain_key = "H7_consegna_a_istante_fisso_plus_WCRT_can"
    esp_fwd_ms = 4.0 + _lookup_rta_ms(esp_norm, "task_can_rx_fwd")
    g0_rx_ms = _lookup_rta_ms(g0_norm, "tCommRx")
    g0_act_ms = 10.0 + _lookup_rta_ms(g0_norm, "tMotor")

    chains = [
        {
            "name": "Catena 1 (NORMAL via H7): Sonar frontale -> G4 -> CAN G4_SONAR_DIST -> H7 -> CAN CMD_H7 -> ESP32 -> UART -> G0 PID",
            "components_ms": {
                "attesa_slot_sonar_frontale (2x40ms)": 80.0,
                "volo_eco_sonar_3m": 18.0,
                "attesa_periodo_G4_sup": 20.0,
                "WCRT_G4_sup_plus_tx": g4_norm_chain_ms,
                "WCRT_CAN_G4_SONAR_DIST_0x038": _lookup_can_ms(can_res, "G4_SONAR_DIST"),
                "attesa_periodo_H7_sup": 20.0,
                h7_chain_key: h7_chain_ms,
                "WCRT_CAN_CMD_H7_0x020": _lookup_can_ms(can_res, "CMD_H7"),
                "ESP32_pacing_plus_WCRT_fwd": esp_fwd_ms,
                "UART_ESP32_G0_14B": uart_tx_ms,
                "WCRT_G0_tCommRx": g0_rx_ms,
                "G0_periodo_plus_WCRT_pid": g0_act_ms,
            },
        },
        {
            "name": "Catena 2 (NORMAL via H7, emergenza <75cm): Sonar laterale +/-45 deg -> G4 -> CAN G4_SONAR_DIST -> H7 -> CAN CMD_H7 -> ESP32 -> UART -> G0 PID",
            "components_ms": {
                "attesa_slot_sonar_laterale (4x40ms)": 160.0,
                "volo_eco_sonar_75cm": 4.4,
                "attesa_periodo_G4_sup": 20.0,
                "WCRT_G4_sup_plus_tx": g4_norm_chain_ms,
                "WCRT_CAN_G4_SONAR_DIST_0x038": _lookup_can_ms(can_res, "G4_SONAR_DIST"),
                "attesa_periodo_H7_sup": 20.0,
                h7_chain_key: h7_chain_ms,
                "WCRT_CAN_CMD_H7_0x020": _lookup_can_ms(can_res, "CMD_H7"),
                "ESP32_pacing_plus_WCRT_fwd": esp_fwd_ms,
                "UART_ESP32_G0_14B": uart_tx_ms,
                "WCRT_G0_tCommRx": g0_rx_ms,
                "G0_periodo_plus_WCRT_pid": g0_act_ms,
            },
        },
        {
            "name": "Catena 3 (DEGRADED solo G4): Sonar frontale -> G4 -> CAN CMD_G4 -> ESP32 -> UART -> G0 PID",
            "components_ms": {
                "attesa_slot_sonar_frontale (2x40ms)": 80.0,
                "volo_eco_sonar_3m": 18.0,
                "attesa_periodo_G4_deg": 20.0,
                "WCRT_G4_deg_plus_tx": g4_deg_chain_ms,
                "WCRT_CAN_CMD_G4_0x021": _lookup_can_ms(can_res, "CMD_G4"),
                "ESP32_pacing_plus_WCRT_fwd": esp_fwd_ms,
                "UART_ESP32_G0_14B": uart_tx_ms,
                "WCRT_G0_tCommRx": g0_rx_ms,
                "G0_periodo_plus_WCRT_pid": g0_act_ms,
            },
        },
        {
            "name": "Catena 4 (DEGRADED solo G4): Sonar laterale +/-45 deg -> G4 -> CAN CMD_G4 -> ESP32 -> UART -> G0 PID",
            "components_ms": {
                "attesa_slot_sonar_laterale (4x40ms)": 160.0,
                "volo_eco_sonar_3m": 18.0,
                "attesa_periodo_G4_deg": 20.0,
                "WCRT_G4_deg_plus_tx": g4_deg_chain_ms,
                "WCRT_CAN_CMD_G4_0x021": _lookup_can_ms(can_res, "CMD_G4"),
                "ESP32_pacing_plus_WCRT_fwd": esp_fwd_ms,
                "UART_ESP32_G0_14B": uart_tx_ms,
                "WCRT_G0_tCommRx": g0_rx_ms,
                "G0_periodo_plus_WCRT_pid": g0_act_ms,
            },
        },
        {
            "name": "Catena 5 (NORMAL via H7): ToF 8x8 / Cliff -> H7 -> CAN CMD_H7 -> ESP32 -> UART -> G0 PID",
            "components_ms": {
                "periodo_ToF_15Hz": 66.67,
                "WCRT_H7_tof": _lookup_rta_ms(h7_norm, "task_tof"),
                "attesa_periodo_H7_sup": 20.0,
                h7_chain_key: h7_chain_ms,
                "WCRT_CAN_CMD_H7_0x020": _lookup_can_ms(can_res, "CMD_H7"),
                "ESP32_pacing_plus_WCRT_fwd": esp_fwd_ms,
                "UART_ESP32_G0_14B": uart_tx_ms,
                "WCRT_G0_tCommRx": g0_rx_ms,
                "G0_periodo_plus_WCRT_pid": g0_act_ms,
            },
        },
        {
            "name": "Catena 6 (E-Stop diretto, solo a G4 master): Pulsante/Emergenza G4 -> CAN ESTOP_G4 -> ESP32 E-Stop -> UART -> G0 Safety",
            "components_ms": {
                "WCRT_G4_task_stop": _lookup_rta_ms(g4_norm, "task_stop"),
                "WCRT_CAN_ESTOP_G4_0x011": _lookup_can_ms(can_res, "ESTOP_G4"),
                "WCRT_ESP32_task_estop": _lookup_rta_ms(esp_norm, "task_estop"),
                "UART_ESP32_G0_14B": uart_tx_ms,
                # Lo stop puo partire subito dietro un comando: aspetta che la UART finisca di trasmetterlo
                "UART_stop_dietro_un_comando": uart_tx_ms,
                "WCRT_G0_tCommRx": g0_rx_ms,
                "WCRT_G0_tSafety": _lookup_rta_ms(g0_norm, "tSafety"),
            },
        },
    ]

    output = []
    for chain in chains:
        total_ms = sum(chain["components_ms"].values())
        output.append(
            {
                "name": chain["name"],
                "components_ms": chain["components_ms"],
                "total_ms": total_ms,
                "limit_ms": limit_ms,
                "margin_ms": limit_ms - total_ms,
                "pass": total_ms <= limit_ms,
            }
        )
    return output


def import_rtsa_csv_overrides(model: dict[str, Any], csv_paths: list[Path]) -> int:
    """Aggiorna WCET e WCRT misurati del modello a partire da file CSV formato rtsa."""
    observed: dict[tuple[int, int], tuple[float, float]] = {}

    for path in csv_paths:
        with path.open("r", encoding="utf-8") as fh:
            filtered_lines = [ln for ln in fh if ln.strip() and not ln.lstrip().startswith("#")]
        reader = csv.DictReader(filtered_lines)
        for row in reader:
            board_id = int(row["board_id"])
            task_id = int(row["task_id"])
            exec_us = float(row["exec_us"])
            resp_us = float(row["resp_us"])
            key = (board_id, task_id)
            if key not in observed:
                observed[key] = (exec_us, resp_us)
            else:
                prev_exec, prev_resp = observed[key]
                observed[key] = (max(prev_exec, exec_us), max(prev_resp, resp_us))

    updated_count = 0
    for board in model["boards"]:
        b_id = int(board["id"])
        board_updated = False
        for task in board["tasks"]:
            key = (b_id, int(task["task_id"]))
            if key in observed:
                max_exec, max_resp = observed[key]
                task["wcet_us"] = max_exec
                task["measured_wcrt_us"] = max_resp
                updated_count += 1
                board_updated = True
        if board_updated:
            board["wcet_status"] = "MEASURED_CSV"

    return updated_count


def render_markdown_report(
    model: dict[str, Any],
    board_results: list[dict[str, Any]],
    can_res: dict[str, Any],
    e2e_res: list[dict[str, Any]],
) -> str:
    """Genera un report Markdown pulito (pronto per PDF, zero emoji) per il documento RTSA."""
    meta = model["meta"]
    lines: list[str] = [
        "# Analisi Preliminare di Schedulabilita Globale RTSA (T13)",
        "",
        f"**Progetto:** {meta['project']}  ",
        f"**Autore:** {meta['author']}  ",
        f"**Data:** {meta['date']}  ",
        "**Strumento:** `tools/rtsa_schedulability/analyze_schedulability.py` (modello `system_model.json`)",
        "",
        "---",
        "",
        "## 1. Riepilogo Globale delle 4 Board",
        "",
        "| Board | MCU | Origine WCET | Modalita | $U_T = \\sum C_i/T_i$ | $U_D = \\sum C_i/D_i$ | Bound $U_{LL}$ | Test $U_D$ | RTA | Esito |",
        "|---|---|---|---|---:|---:|---:|---|---|---|",
    ]

    for br in board_results:
        ud_str = "PASS" if br["ll_d_pass"] else "CHECK"
        rta_str = "PASS" if br["all_schedulable"] else "FAIL"
        lines.append(
            f"| `{br['board_name']}` | {br['mcu']} | `{br['wcet_status']}` | `{br['mode']}` "
            f"| {br['utilization'] * 100.0:.2f}% | {br['utilization_d'] * 100.0:.2f}% "
            f"| {br['ll_bound'] * 100.0:.2f}% | {ud_str} | {rta_str} | {rta_str} |"
        )

    if not all(br["ll_d_pass"] for br in board_results):
        lines.extend(
            [
                "",
                "`CHECK` nel test $U_D$: il criterio e solo sufficiente e, superato il bound, non conclude. "
                "Decide la RTA esatta. Succede dove le deadline sono molto piu corte dei periodi (H7) o dove un task a bassa "
                "priorita occupa a lungo la CPU (tDiag del G0, stampa bloccante su seriale).",
            ]
        )

    lines.extend(["", "---", "", "## 2. Dettaglio Response Time Analysis (RTA) per Board", ""])

    for br in board_results:
        lines.append(
            f"### {br['board_name']} – Modalita `{br['mode']}` (`{br['wcet_status']}`)"
        )
        lines.append("")
        lines.append(
            "| Task | Prio | $T$ [ms] | $D$ [us] | $C$ [us] | $J$ [us] | $R_{RTA}$ [us] | $WCRT_{mis}$ [us] | Margine [us] | Esito |"
        )
        lines.append("|---|---:|---:|---:|---:|---:|---:|---:|---:|---|")
        for t in br["tasks"]:
            meas_str = f"{t['measured_wcrt_us']:.0f}" if t["measured_wcrt_us"] is not None else "N/D"
            status_str = "PASS" if t["schedulable"] else "FAIL"
            lines.append(
                f"| `{t['name']}` | {t['priority']} | {t['period_us'] / 1000.0:.1f} "
                f"| {t['deadline_us']:.0f} | {t['wcet_us']:.0f} | {t['release_jitter_us']:.0f} | {t['rta_wcrt_us']:.0f} "
                f"| {meas_str} | {t['margin_us']:.0f} | {status_str} |"
            )
        lines.append("")

    lines.extend(
        [
            "---",
            "",
            "## 3. Analisi del Bus CAN 500 kbit/s (`firmware/common/rover.dbc`)",
            "",
            f"- **Bitrate:** `{can_res['bitrate_bps']} bit/s` · **Lunghezza peggiore (con bit stuffing):** `{can_res['frame_bits_worst_case']} bit` (`{can_res['frame_tx_ms']:.3f} ms/frame`)",
            f"- **Utilizzazione bus (solo frame periodici):** **{can_res['utilization_periodic'] * 100.0:.2f}%**",
            f"- **Utilizzazione bus (worst-case inclusi sporadici E-Stop/Isolate):** **{can_res['utilization_worst_all'] * 100.0:.2f}%**",
            f"- **Esito globale CAN RTA (Tindell / Davis 2007):** **{'PASS' if can_res['all_schedulable'] else 'FAIL'}**",
            "",
            "| ID | Messaggio | Mittente | Tipo | $T$ [ms] | $D$ [ms] | $R_{CAN}$ [ms] | Esito |",
            "|---|---|---|---|---:|---:|---:|---|",
        ]
    )

    for m in can_res["messages"]:
        kind = "Periodico" if m["periodic"] else "Sporadico"
        st = "PASS" if m["schedulable"] else "FAIL"
        lines.append(
            f"| `{m['can_id']}` | `{m['name']}` | `{m['sender']}` | {kind} "
            f"| {m['period_ms']:.1f} | {m['deadline_ms']:.1f} | {m['wcrt_ms']:.3f} | {st} |"
        )

    lines.extend(
        [
            "",
            "---",
            "",
            f"## 4. Analisi Latenza End-to-End Sensore -> Motore (Vincolo <= {meta['end_to_end_limit_ms']:.0f} ms)",
            "",
            "| Catena Critica | Latenza Totale [ms] | Limite [ms] | Margine [ms] | Esito |",
            "|---|---:|---:|---:|---|",
        ]
    )

    for ch in e2e_res:
        st = "PASS" if ch["pass"] else "FAIL"
        lines.append(
            f"| {ch['name']} | **{ch['total_ms']:.2f}** | {ch['limit_ms']:.0f} "
            f"| {ch['margin_ms']:.2f} | {st} |"
        )

    lines.append("")
    lines.append("### Scomposizione contributi end-to-end")
    lines.append("")
    for ch in e2e_res:
        lines.append(f"- **{ch['name']}** (`{ch['total_ms']:.2f} ms`):")
        for comp, val in ch["components_ms"].items():
            lines.append(f"  - `{comp}`: `{val:.3f} ms`")

    lines.append("")
    lines.append(
        "**Nota sulla Catena 2 (Sonar laterale in `NORMAL` via `H7`):** per un ostacolo critico/improvviso "
        "entro `75 cm` il tempo di volo dell'eco e `4.4 ms` e la catena rispetta il vincolo (`<= 250 ms`); "
        "inoltre, in caso di emergenza, `G4` emette direttamente `ESTOP_G4 (0x011)` senza attendere il ciclo "
        "di `H7` (Spec. Sez. 4.5), riducendo ulteriormente il ritardo di arresto. A `3 m` (tracking ostacolo "
        "in movimento `1.5-3 m`) il tempo di volo sale a `18 ms` (~`+13.6 ms`), senza vincolo di arresto immediato."
    )
    lines.append("")
    return "\n".join(lines)


def run_analysis(
    model_path: Path,
    csv_paths: list[Path] | None = None,
    output_md: Path | None = None,
) -> tuple[bool, str]:
    """Esegue l'analisi completa e restituisce (all_ok, report_markdown)."""
    model = json.loads(model_path.read_text(encoding="utf-8"))
    if csv_paths:
        import_rtsa_csv_overrides(model, csv_paths)

    board_results: list[dict[str, Any]] = []
    board_map: dict[tuple[str, str], dict[str, Any]] = {}
    all_ok = True

    for board in model["boards"]:
        for mode in board["modes"]:
            br = compute_board_rta(board, mode)
            board_results.append(br)
            board_map[(br["board_name"], mode)] = br
            if not br["all_schedulable"]:
                all_ok = False

    can_res = compute_can_rta(model["can_bus"])
    if not can_res["all_schedulable"]:
        all_ok = False

    e2e_res = compute_end_to_end_chains(
        board_map,
        can_res,
        model["uart_esp32_g0"],
        float(model["meta"]["end_to_end_limit_ms"]),
    )
    for ch in e2e_res:
        if not ch["pass"]:
            all_ok = False

    report = render_markdown_report(model, board_results, can_res, e2e_res)
    if output_md is not None:
        output_md.parent.mkdir(parents=True, exist_ok=True)
        output_md.write_text(report, encoding="utf-8")

    return all_ok, report


def main() -> int:
    """Entry point CLI."""
    default_model = Path(__file__).resolve().parent / "system_model.json"
    parser = argparse.ArgumentParser(
        description="Analisi globale di schedulabilita RTSA (H7, G4, ESP32, G0, CAN, End-to-End)."
    )
    parser.add_argument(
        "--model",
        type=Path,
        default=default_model,
        help="Percorso al file JSON del modello di sistema.",
    )
    parser.add_argument(
        "--import-csv",
        type=Path,
        nargs="*",
        default=[],
        help="Uno o piu file CSV formato rtsa (log_format.md) per aggiornare i WCET misurati.",
    )
    parser.add_argument(
        "--output-md",
        type=Path,
        default=None,
        help="Percorso opzionale su cui salvare il report Markdown.",
    )
    args = parser.parse_args()

    all_ok, report = run_analysis(args.model, args.import_csv, args.output_md)
    print(report)
    print(f"ESITO GLOBALE SCHEDULABILITA RTSA: {'PASS' if all_ok else 'FAIL'}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
