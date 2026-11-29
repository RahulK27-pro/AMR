#!/usr/bin/env python3
"""Benchmark CSV Analyzer for AMR run_logger.py telemetry logs.

Parses 38-column (and legacy 22/26-column) ``logs/navigation_run_<ts>.csv``
files produced by ``agv_navigation/run_logger.py``, skips empty/header-only
CSVs, computes kinematic, smoothness, safety-clearance, FSM, and ML inference
metrics, and formats human-readable A/B comparisons, JSON reports, and optional
LaTeX table rows.

Can be used both as a standalone CLI tool and imported by
``gazebo_rl_benchmark.py``.
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import sys
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

ACTIVE_NAV_STATES = frozenset({
    "NAVIGATING",
    "YIELDING",
    "PLANNING",
    "DETOURING",
    "RE_ROUTING",
    "RECOVERY",
    "BACKUP",
    "REROUTE",
})

MOTION_STATES = frozenset({"NAVIGATING", "YIELDING"})


def _default_workspace_root() -> str:
    env_ws = os.environ.get("AMR_WS", "").strip()
    if env_ws:
        return env_ws
    return os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


def _safe_float(row: Dict[str, str], key: str, default: float = 0.0) -> float:
    val = row.get(key)
    if val is None or val == "":
        return default
    try:
        parsed = float(val)
        return parsed if math.isfinite(parsed) else default
    except ValueError:
        return default


def _percentile(sorted_vals: Sequence[float], pct: float) -> Optional[float]:
    if not sorted_vals:
        return None
    if len(sorted_vals) == 1:
        return float(sorted_vals[0])
    rank = (pct / 100.0) * (len(sorted_vals) - 1)
    lo = int(math.floor(rank))
    hi = int(math.ceil(rank))
    if lo == hi:
        return float(sorted_vals[lo])
    frac = rank - lo
    return float(sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac)


def _mean(vals: Sequence[float]) -> float:
    return sum(vals) / len(vals) if vals else 0.0


def _rms(vals: Sequence[float]) -> float:
    if not vals:
        return 0.0
    return math.sqrt(sum(v * v for v in vals) / len(vals))


def load_csv_rows(csv_path: str, min_rows: int = 2) -> Tuple[List[Dict[str, str]], List[str]]:
    """Read a run_logger CSV file; return (rows, fieldnames) or ([], []) if empty."""
    if not os.path.isfile(csv_path) or os.path.getsize(csv_path) == 0:
        return [], []
    with open(csv_path, "r", newline="", encoding="utf-8", errors="replace") as f:
        reader = csv.DictReader(f)
        fieldnames = list(reader.fieldnames or [])
        if not fieldnames or "ros_time_sec" not in fieldnames:
            return [], fieldnames
        rows = [row for row in reader if row and any(v not in (None, "") for v in row.values())]
    if len(rows) < min_rows:
        return [], fieldnames
    return rows, fieldnames


def analyze_csv(
    csv_path: str,
    label: Optional[str] = None,
    min_rows: int = 2,
) -> Optional[Dict[str, Any]]:
    """Compute benchmark metrics from a single ``navigation_run_*.csv`` file.

    Returns ``None`` if the CSV is empty, header-only, or below ``min_rows``.
    """
    rows, fieldnames = load_csv_rows(csv_path, min_rows=min_rows)
    if not rows:
        return None

    parsed: List[Dict[str, Any]] = []
    for row in rows:
        t = _safe_float(row, "ros_time_sec", 0.0)
        state = (row.get("state") or "IDLE").strip().upper()
        parsed.append({
            "t": t,
            "state": state,
            "map_x": _safe_float(row, "map_x"),
            "map_y": _safe_float(row, "map_y"),
            "ekf_x": _safe_float(row, "ekf_x"),
            "ekf_y": _safe_float(row, "ekf_y"),
            "ekf_vx": _safe_float(row, "ekf_vx"),
            "cmd_v": _safe_float(row, "cmd_v"),
            "cmd_w": _safe_float(row, "cmd_w"),
            "dist_to_goal": _safe_float(row, "dist_to_goal"),
            "min_scan_dist_m": _safe_float(row, "min_scan_dist_m", 99.0),
            "ml_infer_ms": _safe_float(row, "ml_infer_ms"),
            "drift_score": _safe_float(row, "drift_score"),
        })

    # State counts
    nav_rows = [r for r in parsed if r["state"] == "NAVIGATING"]
    yield_rows = [r for r in parsed if r["state"] == "YIELDING"]
    recovery_rows = [
        r for r in parsed
        if ("RECOVERY" in r["state"] or r["state"] in ("BACKUP", "REROUTE"))
    ]
    motion_rows = [
        r for r in parsed
        if r["state"] in MOTION_STATES or "RECOVERY" in r["state"] or r["state"] in ("BACKUP", "REROUTE")
    ]
    active_rows = [r for r in parsed if r["state"] in ACTIVE_NAV_STATES or "RECOVERY" in r["state"]]

    # Duration: (t_end - t_start) over active navigating/yielding states, fallback to full CSV
    timed_motion = [r["t"] for r in motion_rows if r["t"] > 0.0]
    timed_all = [r["t"] for r in parsed if r["t"] > 0.0]
    if len(timed_motion) >= 2:
        duration_sec = max(0.0, timed_motion[-1] - timed_motion[0])
    elif len(timed_all) >= 2:
        duration_sec = max(0.0, timed_all[-1] - timed_all[0])
    else:
        duration_sec = 0.0

    # Cumulative Euclidean distance traveled (filter dt <= 0.5 and step < 0.5m to ignore TF jumps)
    dist_source = motion_rows if len(motion_rows) >= 2 else parsed
    total_distance_m = 0.0
    for i in range(1, len(dist_source)):
        prev_r = dist_source[i - 1]
        curr_r = dist_source[i]
        dt = curr_r["t"] - prev_r["t"]
        if 0.0 < dt <= 0.5:
            step = math.hypot(curr_r["map_x"] - prev_r["map_x"], curr_r["map_y"] - prev_r["map_y"])
            if step < 0.5:
                total_distance_m += step

    # Speed and angular rate during NAVIGATING (fallback to active_rows if no NAVIGATING rows)
    speed_rows = nav_rows if nav_rows else active_rows
    cmd_vs = [r["cmd_v"] for r in speed_rows]
    ekf_vxs = [r["ekf_vx"] for r in speed_rows]
    abs_ws = [abs(r["cmd_w"]) for r in speed_rows]

    mean_cmd_speed = _mean(cmd_vs)
    peak_cmd_speed = max(cmd_vs) if cmd_vs else 0.0
    mean_ekf_speed = _mean(ekf_vxs)
    peak_ekf_speed = max(ekf_vxs) if ekf_vxs else 0.0

    # Smoothness: RMS tick-to-tick delta cmd_v and delta cmd_w over consecutive NAVIGATING ticks
    dv_list: List[float] = []
    dw_list: List[float] = []
    for i in range(1, len(speed_rows)):
        dt = speed_rows[i]["t"] - speed_rows[i - 1]["t"]
        if 0.0 < dt <= 0.5:
            dv_list.append(speed_rows[i]["cmd_v"] - speed_rows[i - 1]["cmd_v"])
            dw_list.append(speed_rows[i]["cmd_w"] - speed_rows[i - 1]["cmd_w"])

    # Clearance metrics while moving (min_scan_dist_m < 90.0)
    moving_scan_rows = [
        r for r in parsed
        if r["min_scan_dist_m"] < 90.0
        and (abs(r["cmd_v"]) > 0.01 or abs(r["cmd_w"]) > 0.02 or abs(r["ekf_vx"]) > 0.01)
    ]
    if not moving_scan_rows:
        moving_scan_rows = [
            r for r in (motion_rows if motion_rows else parsed)
            if r["min_scan_dist_m"] < 90.0
        ]
    scan_dists = sorted(r["min_scan_dist_m"] for r in moving_scan_rows)
    min_scan_dist = scan_dists[0] if scan_dists else None
    p05_scan_dist = _percentile(scan_dists, 5.0)

    clearance_rows = [
        r for r in (active_rows if active_rows else parsed)
        if r["min_scan_dist_m"] < 90.0
    ]
    near_collision_ticks = sum(1 for r in clearance_rows if r["min_scan_dist_m"] < 0.16)
    tight_clearance_ticks = sum(1 for r in clearance_rows if r["min_scan_dist_m"] < 0.25)

    # ML inference latency
    infer_source = active_rows if active_rows else parsed
    infer_vals = [r["ml_infer_ms"] for r in infer_source]
    mean_ml_infer_ms = _mean(infer_vals)

    # Goal distance tracking
    goal_rows = [r for r in (motion_rows if motion_rows else parsed) if r["dist_to_goal"] > 0.0]
    if goal_rows:
        mean_goal_dist_m = _mean([r["dist_to_goal"] for r in goal_rows])
        final_goal_dist_m = goal_rows[-1]["dist_to_goal"]
    else:
        tail_rows = motion_rows if motion_rows else parsed
        mean_goal_dist_m = _mean([r["dist_to_goal"] for r in tail_rows])
        final_goal_dist_m = tail_rows[-1]["dist_to_goal"] if tail_rows else 0.0

    # Drift telemetry (38-column logs)
    drift_vals = [r["drift_score"] for r in (active_rows if active_rows else parsed)]
    mean_drift_score = _mean(drift_vals)

    return {
        "label": label or os.path.basename(csv_path),
        "csv_path": os.path.abspath(csv_path),
        "num_rows": len(parsed),
        "columns_count": len(fieldnames),
        "duration_sec": round(duration_sec, 3),
        "total_distance_m": round(total_distance_m, 3),
        "mean_speed_mps": round(mean_cmd_speed, 4),
        "peak_speed_mps": round(peak_cmd_speed, 4),
        "mean_ekf_speed_mps": round(mean_ekf_speed, 4),
        "peak_ekf_speed_mps": round(peak_ekf_speed, 4),
        "mean_abs_w_radps": round(_mean(abs_ws), 4),
        "linear_smoothness_dv": round(_rms(dv_list), 5),
        "angular_smoothness_dw": round(_rms(dw_list), 5),
        "min_scan_dist_m": round(min_scan_dist, 4) if min_scan_dist is not None else None,
        "p05_scan_dist_m": round(p05_scan_dist, 4) if p05_scan_dist is not None else None,
        "near_collision_ticks": int(near_collision_ticks),
        "tight_clearance_ticks": int(tight_clearance_ticks),
        "navigating_ticks": len(nav_rows),
        "yield_ticks": len(yield_rows),
        "recovery_ticks": len(recovery_rows),
        "mean_ml_infer_ms": round(mean_ml_infer_ms, 3),
        "mean_goal_dist_m": round(mean_goal_dist_m, 3),
        "final_goal_dist_m": round(final_goal_dist_m, 3),
        "mean_drift_score": round(mean_drift_score, 4),
    }


def _pct_delta(base_val: Optional[float], rl_val: Optional[float]) -> Optional[float]:
    if base_val is None or rl_val is None:
        return None
    if abs(base_val) < 1e-9:
        return None
    return ((rl_val - base_val) / abs(base_val)) * 100.0


def compare_runs(
    baseline_metrics: Dict[str, Any],
    rl_metrics: Dict[str, Any],
    extra: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Build structured A/B comparison payload between baseline and RL runs."""
    metric_keys = [
        "duration_sec",
        "total_distance_m",
        "mean_speed_mps",
        "peak_speed_mps",
        "mean_ekf_speed_mps",
        "peak_ekf_speed_mps",
        "mean_abs_w_radps",
        "linear_smoothness_dv",
        "angular_smoothness_dw",
        "min_scan_dist_m",
        "p05_scan_dist_m",
        "near_collision_ticks",
        "tight_clearance_ticks",
        "navigating_ticks",
        "yield_ticks",
        "recovery_ticks",
        "mean_ml_infer_ms",
        "mean_goal_dist_m",
        "final_goal_dist_m",
    ]
    deltas: Dict[str, Dict[str, Optional[float]]] = {}
    for k in metric_keys:
        b = baseline_metrics.get(k)
        r = rl_metrics.get(k)
        diff = (r - b) if (b is not None and r is not None) else None
        pct = _pct_delta(b, r)
        deltas[k] = {
            "baseline": b,
            "rl_adaptive": r,
            "diff": round(diff, 5) if diff is not None else None,
            "pct_change": round(pct, 2) if pct is not None else None,
        }

    report: Dict[str, Any] = {
        "baseline": baseline_metrics,
        "rl_adaptive": rl_metrics,
        "comparison": deltas,
    }
    if extra:
        report.update(extra)
    return report


_METRIC_DISPLAY_SPEC: List[Tuple[str, str, str, str]] = [
    ("duration_sec", "Mission Duration (s)", ".2f", "lower"),
    ("total_distance_m", "Path Distance (m)", ".3f", "neutral"),
    ("mean_speed_mps", "Mean Cmd Speed (m/s)", ".3f", "higher"),
    ("peak_speed_mps", "Peak Cmd Speed (m/s)", ".3f", "neutral"),
    ("mean_ekf_speed_mps", "Mean EKF Speed (m/s)", ".3f", "higher"),
    ("peak_ekf_speed_mps", "Peak EKF Speed (m/s)", ".3f", "neutral"),
    ("mean_abs_w_radps", "Mean |cmd_w| (rad/s)", ".3f", "lower"),
    ("linear_smoothness_dv", "RMS Δcmd_v (m/s)", ".4f", "lower"),
    ("angular_smoothness_dw", "RMS Δcmd_w (rad/s)", ".4f", "lower"),
    ("min_scan_dist_m", "Min Scan Dist (m)", ".3f", "higher"),
    ("p05_scan_dist_m", "P05 Scan Dist (m)", ".3f", "higher"),
    ("near_collision_ticks", "Near-Collision (<0.16m)", "d", "lower"),
    ("tight_clearance_ticks", "Tight Clear (<0.25m)", "d", "lower"),
    ("navigating_ticks", "NAVIGATING Ticks", "d", "neutral"),
    ("yield_ticks", "YIELDING Ticks", "d", "lower"),
    ("recovery_ticks", "RECOVERY Ticks", "d", "lower"),
    ("mean_ml_infer_ms", "Mean ML Infer (ms)", ".3f", "neutral"),
    ("mean_goal_dist_m", "Mean Goal Dist (m)", ".3f", "neutral"),
    ("final_goal_dist_m", "Final Goal Dist (m)", ".3f", "lower"),
]


def _fmt_val(val: Any, fmt: str) -> str:
    if val is None:
        return "N/A"
    if fmt == "d":
        return f"{int(val)}"
    return format(float(val), fmt)


def format_comparison_table(report: Dict[str, Any]) -> str:
    """Format a human-readable A/B comparison table."""
    base = report["baseline"]
    rl = report["rl_adaptive"]
    comp = report["comparison"]

    lines = [
        "=" * 82,
        "AMR Gazebo Closed-Loop A/B Benchmark: Classical MPPI vs RL-Adaptive MPPI",
        "=" * 82,
        f"Baseline CSV   : {base['csv_path']} ({base['num_rows']} rows)",
        f"RL-Adaptive CSV: {rl['csv_path']} ({rl['num_rows']} rows)",
        "-" * 82,
        f"{'Metric':<28} | {'Baseline':>12} | {'RL-Adaptive':>12} | {'Delta':>11} | {'% Chg':>8}",
        "-" * 82,
    ]
    for key, title, fmt, _ in _METRIC_DISPLAY_SPEC:
        entry = comp.get(key, {})
        b_str = _fmt_val(entry.get("baseline"), fmt)
        r_str = _fmt_val(entry.get("rl_adaptive"), fmt)
        diff = entry.get("diff")
        pct = entry.get("pct_change")
        if diff is None:
            d_str = "N/A"
        elif fmt == "d":
            d_str = f"{int(round(diff)):+d}"
        else:
            d_str = f"{diff:+{fmt}}"
        p_str = f"{pct:+.1f}%" if pct is not None else "N/A"
        lines.append(f"{title:<28} | {b_str:>12} | {r_str:>12} | {d_str:>11} | {p_str:>8}")
    lines.append("=" * 82)
    return "\n".join(lines)


def format_single_run_table(runs: Sequence[Dict[str, Any]]) -> str:
    """Format a compact summary table across one or more analyzed CSV runs."""
    if not runs:
        return "No non-empty navigation_run_*.csv files found."
    lines = [
        "=" * 116,
        f"{'Run CSV':<34} | {'Rows':>5} | {'Dur(s)':>7} | {'Dist(m)':>7} | {'v_mean':>6} | "
        f"{'dv_rms':>7} | {'dw_rms':>7} | {'MinScn':>6} | {'P05Scn':>6} | {'Coll':>4} | {'Yld':>4}",
        "-" * 116,
    ]
    for m in runs:
        lines.append(
            f"{m['label'][:34]:<34} | {m['num_rows']:>5d} | {m['duration_sec']:>7.2f} | "
            f"{m['total_distance_m']:>7.2f} | {m['mean_speed_mps']:>6.3f} | "
            f"{m['linear_smoothness_dv']:>7.4f} | {m['angular_smoothness_dw']:>7.4f} | "
            f"{_fmt_val(m['min_scan_dist_m'], '.3f'):>6} | "
            f"{_fmt_val(m['p05_scan_dist_m'], '.3f'):>6} | "
            f"{m['near_collision_ticks']:>4d} | {m['yield_ticks']:>4d}"
        )
    lines.append("=" * 116)
    return "\n".join(lines)


def format_latex_rows(report: Dict[str, Any]) -> str:
    """Format LaTeX tabular rows for the A/B comparison."""
    comp = report["comparison"]
    rows_out = [
        "% Metric & Baseline (Fixed MPPI) & RL-Adaptive MPPI & Delta (\\%) \\\\",
        "\\hline",
    ]
    for key, title, fmt, _ in _METRIC_DISPLAY_SPEC:
        entry = comp.get(key, {})
        b_str = _fmt_val(entry.get("baseline"), fmt)
        r_str = _fmt_val(entry.get("rl_adaptive"), fmt)
        pct = entry.get("pct_change")
        p_str = f"{pct:+.1f}\\%" if pct is not None else "--"
        safe_title = (
            title.replace("\\", "\\textbackslash{}")
            .replace("_", "\\_")
            .replace("|", "\\textbar{}")
            .replace("<", "$<$")
            .replace("%", "\\%")
            .replace("Δ", "$\\Delta$")
        )
        rows_out.append(f"{safe_title} & {b_str} & {r_str} & {p_str} \\\\")
    return "\n".join(rows_out)


def discover_csv_files(logs_dir: str) -> List[str]:
    pattern = os.path.join(logs_dir, "navigation_run_*.csv")
    return sorted(glob.glob(pattern))


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Analyze run_logger.py navigation_run_*.csv files and compare Baseline vs RL-Adaptive MPPI."
    )
    parser.add_argument(
        "--baseline-csv",
        type=str,
        default=None,
        help="Path to Baseline (Fixed MPPI) navigation_run_*.csv",
    )
    parser.add_argument(
        "--rl-csv",
        type=str,
        default=None,
        help="Path to RL-Adaptive MPPI navigation_run_*.csv",
    )
    parser.add_argument(
        "--csv",
        nargs="+",
        default=None,
        help="One or more specific CSV files to analyze (if 2 given without --baseline-csv/--rl-csv, compares them as A/B).",
    )
    parser.add_argument(
        "--logs-dir",
        type=str,
        default=os.path.join(_default_workspace_root(), "logs"),
        help="Directory containing navigation_run_*.csv files (default: <AMR_WS>/logs).",
    )
    parser.add_argument(
        "--min-rows",
        type=int,
        default=2,
        help="Minimum data rows required to analyze a CSV (skips empty/header-only files; default: 2).",
    )
    parser.add_argument(
        "--json-out",
        type=str,
        default=None,
        help="Optional output path for JSON metrics / comparison report.",
    )
    parser.add_argument(
        "--latex",
        action="store_true",
        help="Print LaTeX tabular rows for A/B comparison.",
    )
    parser.add_argument(
        "--latex-out",
        type=str,
        default=None,
        help="Optional file path to write LaTeX tabular rows.",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    # Mode 1: Explicit A/B comparison (--baseline-csv + --rl-csv, or 2 files via --csv)
    baseline_csv = args.baseline_csv
    rl_csv = args.rl_csv
    if not baseline_csv and not rl_csv and args.csv and len(args.csv) == 2:
        baseline_csv, rl_csv = args.csv[0], args.csv[1]

    if baseline_csv or rl_csv:
        if not (baseline_csv and rl_csv):
            parser.error("Provide both --baseline-csv and --rl-csv for A/B comparison.")
        base_m = analyze_csv(baseline_csv, label="baseline", min_rows=args.min_rows)
        rl_m = analyze_csv(rl_csv, label="rl_adaptive", min_rows=args.min_rows)
        if base_m is None:
            print(f"[ERROR] Baseline CSV is empty or unreadable: {baseline_csv}", file=sys.stderr)
            return 1
        if rl_m is None:
            print(f"[ERROR] RL-Adaptive CSV is empty or unreadable: {rl_csv}", file=sys.stderr)
            return 1
        report = compare_runs(base_m, rl_m)
        print(format_comparison_table(report))

        latex_str = format_latex_rows(report)
        if args.latex:
            print("\n% --- LaTeX Table Rows ---")
            print(latex_str)
        if args.latex_out:
            os.makedirs(os.path.dirname(os.path.abspath(args.latex_out)), exist_ok=True)
            with open(args.latex_out, "w", encoding="utf-8") as f:
                f.write(latex_str + "\n")
        if args.json_out:
            os.makedirs(os.path.dirname(os.path.abspath(args.json_out)), exist_ok=True)
            with open(args.json_out, "w", encoding="utf-8") as f:
                json.dump(report, f, indent=2)
            print(f"Wrote JSON report: {os.path.abspath(args.json_out)}")
        return 0

    # Mode 2: Batch analyze specified CSVs or scan logs_dir
    targets: Iterable[str] = args.csv if args.csv else discover_csv_files(args.logs_dir)
    results: List[Dict[str, Any]] = []
    skipped = 0
    for path in targets:
        metrics = analyze_csv(path, min_rows=args.min_rows)
        if metrics is None:
            skipped += 1
            continue
        results.append(metrics)

    print(format_single_run_table(results))
    print(f"Analyzed {len(results)} run(s), skipped {skipped} empty/header-only file(s).")

    if args.json_out:
        os.makedirs(os.path.dirname(os.path.abspath(args.json_out)), exist_ok=True)
        with open(args.json_out, "w", encoding="utf-8") as f:
            json.dump({"runs": results, "skipped": skipped}, f, indent=2)
        print(f"Wrote JSON report: {os.path.abspath(args.json_out)}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
