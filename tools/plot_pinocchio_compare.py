#!/usr/bin/env python3
"""Visualize Pinocchio-vs-Franka comparison CSV logs."""

from __future__ import annotations

import argparse
import csv
import os
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Sequence, Tuple

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np


MATRIX_RE = re.compile(r"^(?P<prefix>.+)_r(?P<row>\d+)c(?P<col>\d+)$")
ZERO_TOL = 1e-12

BACKGROUND = "#f6f1e8"
AXIS_FACE = "#ffffff"
GRID = "#d8d1c5"
FRANKA_COLOR = "#0b3954"
PINOCCHIO_COLOR = "#ff6b35"
MASS_COLOR = "#c81d25"
WORLD_COLOR = "#087e8b"
BODY_COLOR = "#f4a259"
ACCENT_COLORS = ["#0b3954", "#087e8b", "#bfd7ea", "#ff6b35", "#c81d25", "#f4a259", "#4d9078"]


@dataclass
class MatrixSummary:
    prefix: str
    title: str
    values: np.ndarray
    fro_norm: np.ndarray
    max_abs: np.ndarray
    mean_abs_map: np.ndarray
    max_abs_map: np.ndarray


def configure_matplotlib() -> None:
    plt.rcParams.update(
        {
            "figure.facecolor": BACKGROUND,
            "savefig.facecolor": BACKGROUND,
            "axes.facecolor": AXIS_FACE,
            "axes.edgecolor": "#5c677d",
            "axes.grid": True,
            "grid.color": GRID,
            "grid.alpha": 0.5,
            "grid.linewidth": 0.8,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "font.family": "DejaVu Sans",
            "axes.titleweight": "bold",
            "axes.labelcolor": "#1f2933",
            "xtick.color": "#1f2933",
            "ytick.color": "#1f2933",
        }
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "csv_path",
        nargs="?",
        default="imp_controller_pinocchio_compare.csv",
        help="Path to the comparison CSV file.",
    )
    parser.add_argument(
        "--out-dir",
        default=None,
        help="Directory for generated figures and reports. Defaults to the CSV directory.",
    )
    parser.add_argument(
        "--top-n",
        type=int,
        default=6,
        help="How many highest-error channels to show in the detail plots and summary.",
    )
    return parser.parse_args()


def load_numeric_csv(path: Path) -> Tuple[List[str], Dict[str, np.ndarray]]:
    with path.open(newline="") as handle:
        reader = csv.DictReader(handle)
        headers = list(reader.fieldnames or [])
        if not headers:
            raise ValueError(f"{path} does not contain a CSV header.")

        columns: Dict[str, List[float]] = {header: [] for header in headers}
        for row in reader:
            for header in headers:
                raw = (row.get(header) or "").strip()
                columns[header].append(float(raw) if raw else np.nan)

    if not columns[headers[0]]:
        raise ValueError(f"{path} does not contain any samples.")

    return headers, {name: np.asarray(values, dtype=float) for name, values in columns.items()}


def make_time_axis(data: Dict[str, np.ndarray]) -> np.ndarray:
    if "stamp" in data and np.isfinite(data["stamp"]).all():
        return data["stamp"] - data["stamp"][0]
    if "sequence" in data and np.isfinite(data["sequence"]).all():
        return data["sequence"] - data["sequence"][0]
    sample_count = len(next(iter(data.values())))
    return np.arange(sample_count, dtype=float)


def matrix_layout(headers: Sequence[str], prefix: str) -> Tuple[int, int, List[Tuple[int, int, str]]]:
    layout: List[Tuple[int, int, str]] = []
    for header in headers:
        match = MATRIX_RE.match(header)
        if match and match.group("prefix") == prefix:
            row = int(match.group("row")) - 1
            col = int(match.group("col")) - 1
            layout.append((row, col, header))

    if not layout:
        raise KeyError(f"No matrix columns found for prefix '{prefix}'.")

    layout.sort(key=lambda item: (item[0], item[1]))
    rows = max(item[0] for item in layout) + 1
    cols = max(item[1] for item in layout) + 1
    return rows, cols, layout


def stack_matrix(headers: Sequence[str], data: Dict[str, np.ndarray], prefix: str) -> np.ndarray:
    rows, cols, layout = matrix_layout(headers, prefix)
    sample_count = len(next(iter(data.values())))
    values = np.zeros((sample_count, rows, cols), dtype=float)
    for row, col, header in layout:
        values[:, row, col] = data[header]
    return values


def summarize_matrix(prefix: str, title: str, values: np.ndarray) -> MatrixSummary:
    flat = values.reshape(values.shape[0], -1)
    return MatrixSummary(
        prefix=prefix,
        title=title,
        values=values,
        fro_norm=np.linalg.norm(flat, axis=1),
        max_abs=np.max(np.abs(flat), axis=1),
        mean_abs_map=np.mean(np.abs(values), axis=0),
        max_abs_map=np.max(np.abs(values), axis=0),
    )


def top_channels(summary: MatrixSummary, top_n: int) -> List[Tuple[int, int, float, float]]:
    ranking = np.argsort(summary.max_abs_map, axis=None)[::-1]
    results: List[Tuple[int, int, float, float]] = []
    for flat_index in ranking[:top_n]:
        row, col = np.unravel_index(flat_index, summary.max_abs_map.shape)
        results.append(
            (
                row,
                col,
                float(summary.max_abs_map[row, col]),
                float(summary.mean_abs_map[row, col]),
            )
        )
    return results


def matrix_channel_label(prefix: str, row: int, col: int) -> str:
    return f"{prefix}_r{row + 1}c{col + 1}"


def is_all_zero(values: np.ndarray, tol: float = ZERO_TOL) -> bool:
    return bool(np.nanmax(np.abs(values)) <= tol)


def format_scalar(value: float) -> str:
    return f"{value:.3e}"


def add_common_axis_style(ax: plt.Axes, time_axis: np.ndarray) -> None:
    ax.set_xlim(float(time_axis[0]), float(time_axis[-1]) if len(time_axis) > 1 else float(time_axis[0] + 1.0))
    ax.set_xlabel("time [s]")


def plot_dashboard(
    path: Path,
    time_axis: np.ndarray,
    data: Dict[str, np.ndarray],
    mass_summary: MatrixSummary,
    world_summary: MatrixSummary,
    body_summary: MatrixSummary,
    output_path: Path,
) -> None:
    fig, axes = plt.subplots(3, 2, figsize=(18, 14), constrained_layout=True)

    position_ax = axes[0, 0]
    position_ax.plot(time_axis, data["pose_position_error_x"], label="dx", color="#0b3954", linewidth=1.6)
    position_ax.plot(time_axis, data["pose_position_error_y"], label="dy", color="#087e8b", linewidth=1.6)
    position_ax.plot(time_axis, data["pose_position_error_z"], label="dz", color="#4d9078", linewidth=1.6)
    position_ax.plot(
        time_axis,
        data["pose_position_error_norm"],
        label="norm",
        color=MASS_COLOR,
        linewidth=2.4,
    )
    position_ax.set_title("Pose Position Error")
    position_ax.set_ylabel("m")
    position_ax.legend(ncol=2, fontsize=9)
    add_common_axis_style(position_ax, time_axis)

    rotation_ax = axes[0, 1]
    rotation_ax.plot(time_axis, data["pose_rotation_error_x"], label="rx", color="#5c677d", linewidth=1.6)
    rotation_ax.plot(time_axis, data["pose_rotation_error_y"], label="ry", color="#7d8597", linewidth=1.6)
    rotation_ax.plot(time_axis, data["pose_rotation_error_z"], label="rz", color="#adb5bd", linewidth=1.6)
    rotation_ax.plot(
        time_axis,
        data["pose_rotation_error_angle_rad"],
        label="angle",
        color=PINOCCHIO_COLOR,
        linewidth=2.4,
    )
    rotation_ax.set_title("Pose Rotation Error")
    rotation_ax.set_ylabel("rad")
    rotation_ax.legend(ncol=2, fontsize=9)
    add_common_axis_style(rotation_ax, time_axis)

    norm_ax = axes[1, 0]
    norm_ax.plot(time_axis, mass_summary.fro_norm, label="mass", color=MASS_COLOR, linewidth=2.2)
    norm_ax.plot(time_axis, world_summary.fro_norm, label="world Jacobian", color=WORLD_COLOR, linewidth=2.0)
    norm_ax.plot(time_axis, body_summary.fro_norm, label="body Jacobian", color=BODY_COLOR, linewidth=2.0)
    norm_ax.set_title("Error Frobenius Norm")
    norm_ax.set_ylabel("norm")
    norm_ax.legend(fontsize=9)
    add_common_axis_style(norm_ax, time_axis)

    max_ax = axes[1, 1]
    max_ax.plot(time_axis, mass_summary.max_abs, label="mass", color=MASS_COLOR, linewidth=2.2)
    max_ax.plot(time_axis, world_summary.max_abs, label="world Jacobian", color=WORLD_COLOR, linewidth=2.0)
    max_ax.plot(time_axis, body_summary.max_abs, label="body Jacobian", color=BODY_COLOR, linewidth=2.0)
    max_ax.set_title("Max Absolute Element Error")
    max_ax.set_ylabel("max |error|")
    max_ax.legend(fontsize=9)
    add_common_axis_style(max_ax, time_axis)

    mass_diag_ax = axes[2, 0]
    selected_diagonals = [0, 3, 6]
    for color, diag_index in zip([ACCENT_COLORS[0], ACCENT_COLORS[3], ACCENT_COLORS[4]], selected_diagonals):
        franka_col = f"franka_mass_r{diag_index + 1}c{diag_index + 1}"
        pinocchio_col = f"pinocchio_mass_r{diag_index + 1}c{diag_index + 1}"
        mass_diag_ax.plot(
            time_axis,
            data[franka_col],
            color=color,
            linewidth=2.0,
            label=f"franka M{diag_index + 1}{diag_index + 1}",
        )
        mass_diag_ax.plot(
            time_axis,
            data[pinocchio_col],
            color=color,
            linewidth=1.6,
            linestyle="--",
            alpha=0.95,
            label=f"pinocchio M{diag_index + 1}{diag_index + 1}",
        )
    mass_diag_ax.set_title("Representative Mass Diagonal Entries")
    mass_diag_ax.set_ylabel("value")
    mass_diag_ax.legend(ncol=2, fontsize=8)
    add_common_axis_style(mass_diag_ax, time_axis)

    text_ax = axes[2, 1]
    text_ax.axis("off")
    sample_count = len(time_axis)
    duration = float(time_axis[-1]) if len(time_axis) else 0.0
    pin_mass_zero = is_all_zero(stack_matrix(list(data.keys()), data, "pinocchio_mass"))
    summary_lines = [
        f"source: {path.name}",
        f"samples: {sample_count}",
        f"duration: {duration:.3f} s",
        "",
        f"pose |dp| mean/max: {format_scalar(float(np.mean(np.abs(data['pose_position_error_norm']))))} / "
        f"{format_scalar(float(np.max(np.abs(data['pose_position_error_norm']))))}",
        f"pose angle mean/max: {format_scalar(float(np.mean(np.abs(data['pose_rotation_error_angle_rad']))))} / "
        f"{format_scalar(float(np.max(np.abs(data['pose_rotation_error_angle_rad']))))}",
        f"mass norm mean/max: {format_scalar(float(np.mean(mass_summary.fro_norm)))} / "
        f"{format_scalar(float(np.max(mass_summary.fro_norm)))}",
        f"mass max|e| mean/max: {format_scalar(float(np.mean(mass_summary.max_abs)))} / "
        f"{format_scalar(float(np.max(mass_summary.max_abs)))}",
        f"world J norm mean/max: {format_scalar(float(np.mean(world_summary.fro_norm)))} / "
        f"{format_scalar(float(np.max(world_summary.fro_norm)))}",
        f"body J norm mean/max: {format_scalar(float(np.mean(body_summary.fro_norm)))} / "
        f"{format_scalar(float(np.max(body_summary.fro_norm)))}",
        "",
        "observation:",
        "all pinocchio_mass_* columns are zero." if pin_mass_zero else "pinocchio_mass_* columns contain non-zero values.",
    ]
    text_ax.text(
        0.02,
        0.98,
        "\n".join(summary_lines),
        va="top",
        ha="left",
        family="monospace",
        fontsize=10,
        bbox={"boxstyle": "round,pad=0.6", "facecolor": "#fffaf0", "edgecolor": GRID},
    )

    fig.suptitle(f"Pinocchio Comparison Dashboard: {path.name}", fontsize=18, fontweight="bold")
    fig.savefig(output_path, dpi=180)
    plt.close(fig)


def annotate_heatmap(ax: plt.Axes, values: np.ndarray) -> None:
    vmax = float(np.max(values))
    threshold = vmax * 0.55 if vmax > ZERO_TOL else 0.0
    for row in range(values.shape[0]):
        for col in range(values.shape[1]):
            value = float(values[row, col])
            color = "white" if value > threshold and vmax > ZERO_TOL else "#111827"
            ax.text(col, row, f"{value:.1e}", ha="center", va="center", fontsize=7, color=color)


def plot_heatmaps(
    path: Path,
    summaries: Sequence[MatrixSummary],
    output_path: Path,
) -> None:
    fig, axes = plt.subplots(2, 3, figsize=(18, 11), constrained_layout=True)
    row_titles = ["Mean |error|", "Max |error|"]
    for col_index, summary in enumerate(summaries):
        for row_index, values in enumerate((summary.mean_abs_map, summary.max_abs_map)):
            ax = axes[row_index, col_index]
            image = ax.imshow(values, cmap="magma", aspect="auto")
            annotate_heatmap(ax, values)
            ax.set_title(f"{summary.title} - {row_titles[row_index]}")
            ax.set_xlabel("column")
            ax.set_ylabel("row")
            ax.set_xticks(range(values.shape[1]))
            ax.set_xticklabels(range(1, values.shape[1] + 1))
            ax.set_yticks(range(values.shape[0]))
            ax.set_yticklabels(range(1, values.shape[0] + 1))
            fig.colorbar(image, ax=ax, fraction=0.046, pad=0.04)

    fig.suptitle(f"Pinocchio Comparison Error Heatmaps: {path.name}", fontsize=18, fontweight="bold")
    fig.savefig(output_path, dpi=180)
    plt.close(fig)


def plot_top_channel_series(
    ax: plt.Axes,
    time_axis: np.ndarray,
    summary: MatrixSummary,
    top_n: int,
    color_offset: int = 0,
) -> None:
    ranked_channels = top_channels(summary, top_n)
    if all(max_abs <= ZERO_TOL for _, _, max_abs, _ in ranked_channels):
        ax.text(
            0.5,
            0.5,
            "All channels are zero\nwithin recorded precision.",
            ha="center",
            va="center",
            transform=ax.transAxes,
            fontsize=12,
            bbox={"boxstyle": "round,pad=0.5", "facecolor": "#fffaf0", "edgecolor": GRID},
        )
    else:
        for index, (row, col, max_abs, _) in enumerate(ranked_channels):
            channel = matrix_channel_label(summary.prefix, row, col)
            color = ACCENT_COLORS[(index + color_offset) % len(ACCENT_COLORS)]
            ax.plot(time_axis, summary.values[:, row, col], linewidth=1.8, color=color, label=f"r{row + 1}c{col + 1} ({max_abs:.2e})")

    ax.set_title(f"{summary.title}: top {top_n} error channels")
    ax.set_ylabel("error")
    add_common_axis_style(ax, time_axis)
    if ax.lines:
        ax.legend(fontsize=8, ncol=2)


def plot_channel_details(
    path: Path,
    time_axis: np.ndarray,
    data: Dict[str, np.ndarray],
    summaries: Sequence[MatrixSummary],
    top_n: int,
    output_path: Path,
) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(18, 12), constrained_layout=True)

    mass_diag_ax = axes[0, 0]
    for diag_index in range(7):
        color = ACCENT_COLORS[diag_index % len(ACCENT_COLORS)]
        franka_col = f"franka_mass_r{diag_index + 1}c{diag_index + 1}"
        pinocchio_col = f"pinocchio_mass_r{diag_index + 1}c{diag_index + 1}"
        mass_diag_ax.plot(
            time_axis,
            data[franka_col],
            color=color,
            linewidth=1.8,
            label=f"franka M{diag_index + 1}{diag_index + 1}",
        )
        mass_diag_ax.plot(
            time_axis,
            data[pinocchio_col],
            color=color,
            linewidth=1.4,
            linestyle="--",
            alpha=0.95,
            label=f"pinocchio M{diag_index + 1}{diag_index + 1}",
        )
    mass_diag_ax.set_title("All Mass Diagonal Entries")
    mass_diag_ax.set_ylabel("value")
    add_common_axis_style(mass_diag_ax, time_axis)
    mass_diag_ax.legend(fontsize=7, ncol=4)

    plot_top_channel_series(axes[0, 1], time_axis, summaries[0], top_n, color_offset=1)
    plot_top_channel_series(axes[1, 0], time_axis, summaries[1], top_n, color_offset=2)
    plot_top_channel_series(axes[1, 1], time_axis, summaries[2], top_n, color_offset=3)

    fig.suptitle(f"Pinocchio Comparison Channel Details: {path.name}", fontsize=18, fontweight="bold")
    fig.savefig(output_path, dpi=180)
    plt.close(fig)


def build_summary_markdown(
    csv_path: Path,
    time_axis: np.ndarray,
    data: Dict[str, np.ndarray],
    summaries: Sequence[MatrixSummary],
    top_n: int,
) -> str:
    lines: List[str] = []
    lines.append(f"# Pinocchio Comparison Summary: {csv_path.name}")
    lines.append("")
    lines.append(f"- Source CSV: `{csv_path}`")
    lines.append(f"- Samples: `{len(time_axis)}`")
    lines.append(f"- Duration: `{float(time_axis[-1]) if len(time_axis) else 0.0:.6f} s`")
    lines.append("")
    lines.append("## Scalar Metrics")
    lines.append("")
    lines.append(
        f"- Pose position error norm mean/max: `{float(np.mean(np.abs(data['pose_position_error_norm']))):.6e}` / "
        f"`{float(np.max(np.abs(data['pose_position_error_norm']))):.6e}`"
    )
    lines.append(
        f"- Pose rotation angle mean/max: `{float(np.mean(np.abs(data['pose_rotation_error_angle_rad']))):.6e}` / "
        f"`{float(np.max(np.abs(data['pose_rotation_error_angle_rad']))):.6e}`"
    )
    for summary in summaries:
        lines.append(
            f"- {summary.title} Frobenius norm mean/max: `{float(np.mean(summary.fro_norm)):.6e}` / "
            f"`{float(np.max(summary.fro_norm)):.6e}`"
        )
        lines.append(
            f"- {summary.title} max-abs element mean/max: `{float(np.mean(summary.max_abs)):.6e}` / "
            f"`{float(np.max(summary.max_abs)):.6e}`"
        )

    pin_mass = stack_matrix(list(data.keys()), data, "pinocchio_mass")
    pin_world = stack_matrix(list(data.keys()), data, "pinocchio_world_jacobian")
    pin_body = stack_matrix(list(data.keys()), data, "pinocchio_body_jacobian")

    lines.append("")
    lines.append("## Observations")
    lines.append("")
    lines.append(
        f"- `pinocchio_mass_*` all zero: `{str(is_all_zero(pin_mass)).lower()}`"
    )
    lines.append(
        f"- `pinocchio_world_jacobian_*` all zero: `{str(is_all_zero(pin_world)).lower()}`"
    )
    lines.append(
        f"- `pinocchio_body_jacobian_*` all zero: `{str(is_all_zero(pin_body)).lower()}`"
    )
    lines.append(
        f"- `world_jacobian_error_*` all zero: `{str(is_all_zero(summaries[1].values)).lower()}`"
    )
    lines.append(
        f"- `body_jacobian_error_*` all zero: `{str(is_all_zero(summaries[2].values)).lower()}`"
    )
    lines.append("")

    for summary in summaries:
        lines.append(f"## Top {top_n} Channels: {summary.title}")
        lines.append("")
        for row, col, max_abs, mean_abs in top_channels(summary, top_n):
            lines.append(
                f"- `{matrix_channel_label(summary.prefix, row, col)}` max|e|=`{max_abs:.6e}`, mean|e|=`{mean_abs:.6e}`"
            )
        lines.append("")

    return "\n".join(lines).rstrip() + "\n"


def main() -> None:
    configure_matplotlib()
    args = parse_args()

    csv_path = Path(args.csv_path).expanduser().resolve()
    if not csv_path.exists():
        raise FileNotFoundError(f"CSV not found: {csv_path}")

    out_dir = Path(args.out_dir).expanduser().resolve() if args.out_dir else csv_path.parent
    out_dir.mkdir(parents=True, exist_ok=True)

    headers, data = load_numeric_csv(csv_path)
    time_axis = make_time_axis(data)

    mass_summary = summarize_matrix("mass_error", "Mass Error", stack_matrix(headers, data, "mass_error"))
    world_summary = summarize_matrix(
        "world_jacobian_error",
        "World Jacobian Error",
        stack_matrix(headers, data, "world_jacobian_error"),
    )
    body_summary = summarize_matrix(
        "body_jacobian_error",
        "Body Jacobian Error",
        stack_matrix(headers, data, "body_jacobian_error"),
    )
    summaries = [mass_summary, world_summary, body_summary]

    stem = csv_path.stem
    dashboard_path = out_dir / f"{stem}_dashboard.png"
    heatmap_path = out_dir / f"{stem}_error_heatmaps.png"
    channels_path = out_dir / f"{stem}_channel_details.png"
    summary_path = out_dir / f"{stem}_summary.md"

    plot_dashboard(csv_path, time_axis, data, mass_summary, world_summary, body_summary, dashboard_path)
    plot_heatmaps(csv_path, summaries, heatmap_path)
    plot_channel_details(csv_path, time_axis, data, summaries, args.top_n, channels_path)
    summary_path.write_text(build_summary_markdown(csv_path, time_axis, data, summaries, args.top_n))

    print(f"dashboard: {dashboard_path}")
    print(f"heatmaps: {heatmap_path}")
    print(f"channels: {channels_path}")
    print(f"summary: {summary_path}")


if __name__ == "__main__":
    main()
