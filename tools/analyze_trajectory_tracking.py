#!/usr/bin/env python3
"""Analyze trajectory tracking CSV output.

The script reads one run directory produced by trajectory_tracking_recorder:

  desired_trajectory.csv
  actual_trajectory.csv
  tracking_error.csv
  joint_state_torque.csv (optional)

It always writes text/CSV summaries. If matplotlib is installed, it writes a
publication-oriented TCP overview PNG and, when joint data is available, a
joint-state and torque PNG into an analysis/ subdirectory. With --show, the
saved figures are also displayed together in the Matplotlib GUI.
"""

import argparse
import csv
import math
import sys
from pathlib import Path


FIELDS = ("x", "y", "z", "roll", "pitch", "yaw")
POSITION_FIELDS = ("x", "y", "z")
ORIENTATION_FIELDS = ("roll", "pitch", "yaw")
JOINT_POSITION_FIELDS = tuple(f"q{index}" for index in range(1, 8))
JOINT_VELOCITY_FIELDS = tuple(f"dq{index}" for index in range(1, 8))
JOINT_COMMANDED_TORQUE_FIELDS = tuple(
    f"tau_commanded_{index}" for index in range(1, 8)
)
JOINT_MEASURED_TORQUE_FIELDS = tuple(
    f"tau_measured_{index}" for index in range(1, 8)
)
JOINT_STATE_TORQUE_FIELDS = (
    ("t",)
    + JOINT_POSITION_FIELDS
    + JOINT_VELOCITY_FIELDS
    + JOINT_COMMANDED_TORQUE_FIELDS
    + JOINT_MEASURED_TORQUE_FIELDS
)
FIGURE_SIZE_IN = (7.16, 4.9)
PLOT_DPI = 600


def script_repo_root():
    return Path(__file__).resolve().parents[1]


def candidate_output_roots():
    repo_root = script_repo_root()
    cwd = Path.cwd()
    roots = [
        cwd / "output" / "trajectory_tracking",
        cwd / "output" / "output" / "trajectory_tracking",
        repo_root / "output" / "trajectory_tracking",
        repo_root / "output" / "output" / "trajectory_tracking",
        Path("/home/developer/catkin_ws/output/trajectory_tracking"),
    ]
    return list(dict.fromkeys(roots))


def find_default_output_root():
    for root in candidate_output_roots():
        if root.is_dir():
            return root
    return script_repo_root() / "output" / "trajectory_tracking"


def find_latest_run(output_root):
    if not output_root.is_dir():
        raise FileNotFoundError(f"output root does not exist: {output_root}")

    candidates = []
    for path in output_root.iterdir():
        if not path.is_dir():
            continue
        if (path / "desired_trajectory.csv").is_file() and (path / "actual_trajectory.csv").is_file() and (
            path / "tracking_error.csv"
        ).is_file():
            candidates.append(path)

    if not candidates:
        raise FileNotFoundError(f"no trajectory tracking run found under: {output_root}")
    return max(candidates, key=lambda path: path.stat().st_mtime)


def read_pose_csv(path):
    rows = []
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        required = ("t",) + FIELDS
        missing = [field for field in required if field not in (reader.fieldnames or [])]
        if missing:
            raise ValueError(f"{path} missing columns: {', '.join(missing)}")
        for raw_row in reader:
            row = {field: float(raw_row[field]) for field in required}
            rows.append(row)
    if not rows:
        raise ValueError(f"{path} has no data rows")
    return rows


def read_joint_state_torque_csv(path):
    rows = []
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        fieldnames = tuple(reader.fieldnames or ())
        duplicate_fields = sorted(
            {field for field in fieldnames if fieldnames.count(field) > 1}
        )
        if duplicate_fields:
            raise ValueError(f"{path} duplicate columns: {', '.join(duplicate_fields)}")
        if fieldnames != JOINT_STATE_TORQUE_FIELDS:
            missing = [field for field in JOINT_STATE_TORQUE_FIELDS if field not in fieldnames]
            unexpected = [field for field in fieldnames if field not in JOINT_STATE_TORQUE_FIELDS]
            details = []
            if missing:
                details.append(f"missing columns: {', '.join(missing)}")
            if unexpected:
                details.append(f"unexpected columns: {', '.join(unexpected)}")
            if not details:
                details.append("columns are not in the required order")
            raise ValueError(f"{path} {'; '.join(details)}")
        for row_number, raw_row in enumerate(reader, start=2):
            extra_values = raw_row.get(None, [])
            missing_fields = [
                field for field in JOINT_STATE_TORQUE_FIELDS if raw_row[field] is None
            ]
            if extra_values or missing_fields:
                row_width = (
                    len(JOINT_STATE_TORQUE_FIELDS)
                    + len(extra_values)
                    - len(missing_fields)
                )
                raise ValueError(
                    f"{path} row {row_number} has {row_width} columns; "
                    f"expected {len(JOINT_STATE_TORQUE_FIELDS)}"
                )
            rows.append({field: float(raw_row[field]) for field in JOINT_STATE_TORQUE_FIELDS})
    if not rows:
        raise ValueError(f"{path} has no data rows")
    return rows


def vector_norm(row, fields):
    return math.sqrt(sum(row[field] * row[field] for field in fields))


def rotation_matrix_zyx(row):
    """Build Rz(yaw) * Ry(pitch) * Rx(roll) from one pose row."""
    roll = row["roll"]
    pitch = row["pitch"]
    yaw = row["yaw"]
    cos_roll = math.cos(roll)
    sin_roll = math.sin(roll)
    cos_pitch = math.cos(pitch)
    sin_pitch = math.sin(pitch)
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return (
        (
            cos_yaw * cos_pitch,
            cos_yaw * sin_pitch * sin_roll - sin_yaw * cos_roll,
            cos_yaw * sin_pitch * cos_roll + sin_yaw * sin_roll,
        ),
        (
            sin_yaw * cos_pitch,
            sin_yaw * sin_pitch * sin_roll + cos_yaw * cos_roll,
            sin_yaw * sin_pitch * cos_roll - cos_yaw * sin_roll,
        ),
        (-sin_pitch, cos_pitch * sin_roll, cos_pitch * cos_roll),
    )


def so3_minimum_rotation_angle(desired_row, actual_row):
    """Return the geodesic angle of R_actual^T * R_desired in [0, pi]."""
    desired_rotation = rotation_matrix_zyx(desired_row)
    actual_rotation = rotation_matrix_zyx(actual_row)
    relative_trace = sum(
        actual_rotation[row][column] * desired_rotation[row][column]
        for row in range(3)
        for column in range(3)
    )
    cosine = max(-1.0, min(1.0, 0.5 * (relative_trace - 1.0)))
    return math.acos(cosine)


def rms(values):
    if not values:
        return 0.0
    return math.sqrt(sum(value * value for value in values) / len(values))


def mean_abs(values):
    if not values:
        return 0.0
    return sum(abs(value) for value in values) / len(values)


def max_abs(values):
    if not values:
        return 0.0
    return max(abs(value) for value in values)


def path_length(rows):
    if len(rows) < 2:
        return 0.0
    total = 0.0
    previous = rows[0]
    for row in rows[1:]:
        dx = row["x"] - previous["x"]
        dy = row["y"] - previous["y"]
        dz = row["z"] - previous["z"]
        total += math.sqrt(dx * dx + dy * dy + dz * dz)
        previous = row
    return total


def summarize(desired, actual, error):
    position_norms = [vector_norm(row, POSITION_FIELDS) for row in error]
    orientation_angles = [
        so3_minimum_rotation_angle(desired_row, actual_row)
        for desired_row, actual_row in zip(desired, actual)
    ]

    summary = {
        "samples": len(error),
        "start_time_s": error[0]["t"],
        "end_time_s": error[-1]["t"],
        "duration_s": error[-1]["t"] - error[0]["t"],
        "desired_path_length_m": path_length(desired),
        "actual_path_length_m": path_length(actual),
        "position_error_rms_m": rms(position_norms),
        "position_error_max_m": max(position_norms),
        "orientation_error_rms_rad": rms(orientation_angles),
        "orientation_error_max_rad": max(orientation_angles),
    }

    for field in FIELDS:
        values = [row[field] for row in error]
        summary[f"{field}_error_mean_abs"] = mean_abs(values)
        summary[f"{field}_error_rms"] = rms(values)
        summary[f"{field}_error_max_abs"] = max_abs(values)
        summary[f"{field}_error_final"] = values[-1]
    return summary


def format_summary(summary, run_dir):
    lines = []
    lines.append(f"run_dir: {run_dir}")
    lines.append(f"samples: {summary['samples']}")
    lines.append(f"duration_s: {summary['duration_s']:.6f}")
    lines.append(f"desired_path_length_m: {summary['desired_path_length_m']:.6f}")
    lines.append(f"actual_path_length_m: {summary['actual_path_length_m']:.6f}")
    lines.append("")
    lines.append("translation error:")
    lines.append(f"  rms: {summary['position_error_rms_m'] * 1000.0:.3f} mm")
    lines.append(f"  max: {summary['position_error_max_m'] * 1000.0:.3f} mm")
    for field in POSITION_FIELDS:
        lines.append(
            f"  {field}: mean_abs={summary[f'{field}_error_mean_abs'] * 1000.0:.3f} mm, "
            f"rms={summary[f'{field}_error_rms'] * 1000.0:.3f} mm, "
            f"max_abs={summary[f'{field}_error_max_abs'] * 1000.0:.3f} mm, "
            f"final={summary[f'{field}_error_final'] * 1000.0:.3f} mm"
        )
    lines.append("")
    lines.append("orientation error (SO(3) minimum rotation angle):")
    lines.append(f"  rms: {math.degrees(summary['orientation_error_rms_rad']):.4f} deg")
    lines.append(f"  max: {math.degrees(summary['orientation_error_max_rad']):.4f} deg")
    for field in ORIENTATION_FIELDS:
        lines.append(
            f"  {field}: mean_abs={math.degrees(summary[f'{field}_error_mean_abs']):.4f} deg, "
            f"rms={math.degrees(summary[f'{field}_error_rms']):.4f} deg, "
            f"max_abs={math.degrees(summary[f'{field}_error_max_abs']):.4f} deg, "
            f"final={math.degrees(summary[f'{field}_error_final']):.4f} deg"
        )
    return "\n".join(lines) + "\n"


def write_summary(summary, run_dir, analysis_dir):
    analysis_dir.mkdir(parents=True, exist_ok=True)
    text = format_summary(summary, run_dir)
    (analysis_dir / "tracking_summary.txt").write_text(text)

    with (analysis_dir / "tracking_summary.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["metric", "value"])
        for key in sorted(summary):
            writer.writerow([key, summary[key]])
    return text


def load_matplotlib(show=False):
    try:
        import matplotlib

        if not show:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        return plt
    except Exception as error:
        raise RuntimeError(
            "matplotlib is not available. Install it with `sudo apt install python3-matplotlib` "
            "or run with --no-plots for summary-only analysis."
        ) from error


def series(rows, field):
    return [row[field] for row in rows]


def unwrap_angles(values):
    """Unwrap one angular series while preserving its first value."""
    if not values:
        return []

    unwrapped = [values[0]]
    previous = values[0]
    for value in values[1:]:
        delta = (value - previous + math.pi) % (2.0 * math.pi) - math.pi
        if delta == -math.pi and value - previous > 0.0:
            delta = math.pi
        unwrapped.append(unwrapped[-1] + delta)
        previous = value
    return unwrapped


def align_angle_branch(values, reference):
    """Shift an unwrapped angular series to the branch nearest a reference."""
    if not values:
        return []
    branch_offset = round((reference - values[0]) / (2.0 * math.pi)) * 2.0 * math.pi
    return [value + branch_offset for value in values]


def prepare_plot_data(desired, actual, error):
    """Convert synchronized pose rows to paper-figure units and references."""
    sample_count = min(len(desired), len(actual), len(error))
    if sample_count == 0:
        raise ValueError("trajectory plot data is empty")

    desired = desired[:sample_count]
    actual = actual[:sample_count]
    error = error[:sample_count]
    start_time = desired[0]["t"]
    plot_data = {
        "time": [row["t"] - start_time for row in desired],
        "desired_position_mm": {},
        "actual_position_mm": {},
        "desired_orientation_deg": {},
        "actual_orientation_deg": {},
        "position_error_mm": {},
        "orientation_error_deg": {},
    }

    for field in POSITION_FIELDS:
        reference = desired[0][field]
        plot_data["desired_position_mm"][field] = [
            (row[field] - reference) * 1000.0 for row in desired
        ]
        plot_data["actual_position_mm"][field] = [
            (row[field] - reference) * 1000.0 for row in actual
        ]
        plot_data["position_error_mm"][field] = [row[field] * 1000.0 for row in error]

    for field in ORIENTATION_FIELDS:
        desired_angles = unwrap_angles(series(desired, field))
        actual_angles = unwrap_angles(series(actual, field))
        reference = desired_angles[0]
        actual_angles = align_angle_branch(actual_angles, reference)
        plot_data["desired_orientation_deg"][field] = [
            math.degrees(value - reference) for value in desired_angles
        ]
        plot_data["actual_orientation_deg"][field] = [
            math.degrees(value - reference) for value in actual_angles
        ]
        plot_data["orientation_error_deg"][field] = [math.degrees(row[field]) for row in error]

    plot_data["position_error_norm_mm"] = [
        vector_norm(row, POSITION_FIELDS) * 1000.0 for row in error
    ]
    plot_data["orientation_error_norm_deg"] = [
        math.degrees(so3_minimum_rotation_angle(desired_row, actual_row))
        for desired_row, actual_row in zip(desired, actual)
    ]
    return plot_data


PAPER_STYLE = {
    "font.family": "serif",
    "font.serif": ["Times New Roman", "Times", "DejaVu Serif"],
    "font.size": 8.0,
    "axes.labelsize": 8.0,
    "axes.linewidth": 0.7,
    "axes.titlesize": 8.0,
    "xtick.labelsize": 7.0,
    "ytick.labelsize": 7.0,
    "xtick.direction": "in",
    "ytick.direction": "in",
    "xtick.major.width": 0.6,
    "ytick.major.width": 0.6,
    "xtick.major.size": 3.0,
    "ytick.major.size": 3.0,
    "legend.fontsize": 6.8,
    "legend.frameon": False,
    "lines.linewidth": 1.1,
    "savefig.facecolor": "white",
    "figure.facecolor": "white",
    "mathtext.fontset": "dejavuserif",
}

COMPONENT_COLORS = {
    "x": "#0072B2",
    "y": "#D55E00",
    "z": "#009E73",
    "roll": "#0072B2",
    "pitch": "#D55E00",
    "yaw": "#009E73",
}
JOINT_COLORS = (
    "#0072B2",
    "#D55E00",
    "#009E73",
    "#CC79A7",
    "#E69F00",
    "#56B4E9",
    "#000000",
)


def style_axis(axis, panel_label, ylabel):
    axis.set_ylabel(ylabel)
    axis.grid(True, color="#D9D9D9", linewidth=0.45, alpha=0.75)
    axis.set_axisbelow(True)
    axis.spines["top"].set_visible(False)
    axis.spines["right"].set_visible(False)
    axis.tick_params(top=False, right=False)
    axis.locator_params(axis="x", nbins=6)
    axis.locator_params(axis="y", nbins=5)
    axis.text(
        0.015,
        0.965,
        panel_label,
        transform=axis.transAxes,
        ha="left",
        va="top",
        fontweight="bold",
    )


def format_error_metrics(norm_values, unit):
    return f"RMS = {rms(norm_values):.2f} {unit}  |  Peak = {max(norm_values):.2f} {unit}"


def create_tracking_overview_figure(plt, data):
    from matplotlib.lines import Line2D

    times = data["time"]
    fig, axes = plt.subplots(2, 2, figsize=FIGURE_SIZE_IN, sharex=True)

    position_axis = axes[0][0]
    for field in POSITION_FIELDS:
        position_axis.plot(
            times,
            data["desired_position_mm"][field],
            color=COMPONENT_COLORS[field],
        )
        position_axis.plot(
            times,
            data["actual_position_mm"][field],
            color=COMPONENT_COLORS[field],
            linestyle="--",
            linewidth=0.9,
        )
    style_axis(position_axis, "(a)", "Position relative to start [mm]")
    position_handles = [
        Line2D([], [], color=COMPONENT_COLORS[field], label=field) for field in POSITION_FIELDS
    ]
    position_handles.extend(
        [
            Line2D([], [], color="#202020", label="desired"),
            Line2D([], [], color="#202020", linestyle="--", label="actual"),
        ]
    )
    position_axis.legend(
        handles=position_handles,
        loc="lower center",
        bbox_to_anchor=(0.5, 1.025),
        ncol=5,
        borderaxespad=0.0,
        handlelength=1.5,
        columnspacing=0.9,
    )

    orientation_axis = axes[0][1]
    for field in ORIENTATION_FIELDS:
        orientation_axis.plot(
            times,
            data["desired_orientation_deg"][field],
            color=COMPONENT_COLORS[field],
        )
        orientation_axis.plot(
            times,
            data["actual_orientation_deg"][field],
            color=COMPONENT_COLORS[field],
            linestyle="--",
            linewidth=0.9,
        )
    style_axis(orientation_axis, "(b)", "Orientation relative to start [deg]")
    orientation_handles = [
        Line2D([], [], color=COMPONENT_COLORS[field], label=field) for field in ORIENTATION_FIELDS
    ]
    orientation_handles.extend(
        [
            Line2D([], [], color="#202020", label="desired"),
            Line2D([], [], color="#202020", linestyle="--", label="actual"),
        ]
    )
    orientation_axis.legend(
        handles=orientation_handles,
        loc="lower center",
        bbox_to_anchor=(0.5, 1.025),
        ncol=5,
        borderaxespad=0.0,
        handlelength=1.5,
        columnspacing=0.8,
    )

    position_error_axis = axes[1][0]
    position_error_axis.axhline(0.0, color="#8C8C8C", linewidth=0.55, zorder=0)
    for field in POSITION_FIELDS:
        position_error_axis.plot(
            times,
            data["position_error_mm"][field],
            color=COMPONENT_COLORS[field],
            label=f"e{field}",
        )
    position_error_axis.plot(
        times,
        data["position_error_norm_mm"],
        color="#202020",
        linewidth=1.4,
        label="norm",
    )
    style_axis(position_error_axis, "(c)", "Position error [mm]")
    position_error_axis.set_xlabel("Time [s]")
    position_error_legend = position_error_axis.legend(
        loc="lower center",
        bbox_to_anchor=(0.5, 1.025),
        ncol=4,
        borderaxespad=0.0,
        handlelength=1.4,
        columnspacing=0.8,
        title=format_error_metrics(data["position_error_norm_mm"], "mm"),
    )
    position_error_legend.get_title().set_fontsize(6.6)

    orientation_error_axis = axes[1][1]
    orientation_error_axis.axhline(0.0, color="#8C8C8C", linewidth=0.55, zorder=0)
    for field in ORIENTATION_FIELDS:
        orientation_error_axis.plot(
            times,
            data["orientation_error_deg"][field],
            color=COMPONENT_COLORS[field],
            label=f"e{field}",
        )
    orientation_error_axis.plot(
        times,
        data["orientation_error_norm_deg"],
        color="#202020",
        linewidth=1.4,
        label="SO(3) angle",
    )
    style_axis(orientation_error_axis, "(d)", "Orientation error [deg]")
    orientation_error_axis.set_xlabel("Time [s]")
    orientation_error_legend = orientation_error_axis.legend(
        loc="lower center",
        bbox_to_anchor=(0.5, 1.025),
        ncol=4,
        borderaxespad=0.0,
        handlelength=1.4,
        columnspacing=0.8,
        title=format_error_metrics(data["orientation_error_norm_deg"], "deg"),
    )
    orientation_error_legend.get_title().set_fontsize(6.6)

    if times[-1] > times[0]:
        for axis in axes.flat:
            axis.set_xlim(times[0], times[-1])

    fig.subplots_adjust(left=0.095, right=0.985, bottom=0.105, top=0.90, wspace=0.25, hspace=0.42)
    return fig, axes


def plot_tracking_overview(plt, desired, actual, error, analysis_dir):
    data = prepare_plot_data(desired, actual, error)

    with plt.rc_context(PAPER_STYLE):
        fig, _ = create_tracking_overview_figure(plt, data)
        output_path = analysis_dir / "trajectory_tracking_overview.png"
        fig.savefig(output_path, dpi=PLOT_DPI)
    return output_path, fig


def create_joint_state_torque_figure(plt, joint_rows):
    from matplotlib.lines import Line2D

    times = [row["t"] - joint_rows[0]["t"] for row in joint_rows]
    fig, axes = plt.subplots(3, 1, figsize=(FIGURE_SIZE_IN[0], 7.2), sharex=True)
    color_handles = [
        Line2D([], [], color=color, label=f"q{index}")
        for index, color in enumerate(JOINT_COLORS, start=1)
    ]

    position_axis = axes[0]
    for field, color in zip(JOINT_POSITION_FIELDS, JOINT_COLORS):
        position_axis.plot(times, series(joint_rows, field), color=color)
    style_axis(position_axis, "(a)", "q1...q7 [rad]")
    position_axis.legend(
        handles=color_handles,
        loc="lower center",
        bbox_to_anchor=(0.5, 1.025),
        ncol=7,
        borderaxespad=0.0,
        handlelength=1.4,
        columnspacing=0.8,
    )

    velocity_axis = axes[1]
    for field, color in zip(JOINT_VELOCITY_FIELDS, JOINT_COLORS):
        velocity_axis.plot(times, series(joint_rows, field), color=color)
    style_axis(velocity_axis, "(b)", "dq1...dq7 [rad/s]")
    velocity_axis.legend(
        handles=color_handles,
        loc="lower center",
        bbox_to_anchor=(0.5, 1.025),
        ncol=7,
        borderaxespad=0.0,
        handlelength=1.4,
        columnspacing=0.8,
    )

    torque_axis = axes[2]
    for commanded_field, measured_field, color in zip(
        JOINT_COMMANDED_TORQUE_FIELDS,
        JOINT_MEASURED_TORQUE_FIELDS,
        JOINT_COLORS,
    ):
        torque_axis.plot(times, series(joint_rows, commanded_field), color=color)
        torque_axis.plot(
            times,
            series(joint_rows, measured_field),
            color=color,
            linestyle="--",
            linewidth=0.9,
        )
    style_axis(torque_axis, "(c)", "tau_J_d solid, tau_J dashed [N m]")
    torque_axis.set_xlabel("Time [s]")
    torque_axis.legend(
        handles=[
            Line2D([], [], color="#202020", label="commanded"),
            Line2D([], [], color="#202020", linestyle="--", label="measured"),
        ]
        + color_handles,
        loc="lower center",
        bbox_to_anchor=(0.5, 1.025),
        ncol=9,
        borderaxespad=0.0,
        handlelength=1.2,
        columnspacing=0.55,
    )

    if times[-1] > times[0]:
        for axis in axes:
            axis.set_xlim(times[0], times[-1])

    fig.subplots_adjust(left=0.105, right=0.985, bottom=0.075, top=0.96, hspace=0.62)
    return fig, axes


def plot_joint_state_torque(plt, joint_rows, analysis_dir):
    with plt.rc_context(PAPER_STYLE):
        fig, _ = create_joint_state_torque_figure(plt, joint_rows)
        output_path = analysis_dir / "trajectory_tracking_joints.png"
        fig.savefig(output_path, dpi=PLOT_DPI)
    return output_path, fig


def write_plots(desired, actual, error, joint_rows, analysis_dir, show=False):
    plt = load_matplotlib(show=show)
    analysis_dir.mkdir(parents=True, exist_ok=True)
    figures = []
    try:
        output_path, figure = plot_tracking_overview(
            plt, desired, actual, error, analysis_dir
        )
        output_paths = [output_path]
        figures.append(figure)
        if joint_rows is not None:
            output_path, figure = plot_joint_state_torque(plt, joint_rows, analysis_dir)
            output_paths.append(output_path)
            figures.append(figure)
        if show:
            plt.show()
        return output_paths
    finally:
        for figure in figures:
            plt.close(figure)


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "run_dir",
        nargs="?",
        type=Path,
        help="Run directory containing desired_trajectory.csv, actual_trajectory.csv, and tracking_error.csv. "
        "Defaults to the newest run under output/trajectory_tracking.",
    )
    parser.add_argument(
        "--output-root",
        type=Path,
        default=None,
        help="Root directory used when run_dir is omitted. Defaults to output/trajectory_tracking.",
    )
    parser.add_argument(
        "--analysis-dir",
        type=Path,
        default=None,
        help="Directory for summaries and plots. Defaults to <run_dir>/analysis.",
    )
    parser.add_argument("--no-plots", action="store_true", help="Only write summary files, skip PNG plots.")
    parser.add_argument(
        "--show",
        action="store_true",
        help="Display all saved figures in the Matplotlib GUI and print the summary.",
    )
    return parser.parse_args(argv)


def main(argv):
    args = parse_args(argv)
    output_root = args.output_root or find_default_output_root()
    run_dir = args.run_dir or find_latest_run(output_root)
    run_dir = run_dir.resolve()
    analysis_dir = (args.analysis_dir or (run_dir / "analysis")).resolve()

    desired = read_pose_csv(run_dir / "desired_trajectory.csv")
    actual = read_pose_csv(run_dir / "actual_trajectory.csv")
    error = read_pose_csv(run_dir / "tracking_error.csv")
    joint_csv_path = run_dir / "joint_state_torque.csv"
    joint_rows = read_joint_state_torque_csv(joint_csv_path) if joint_csv_path.is_file() else None

    if not (len(desired) == len(actual) == len(error)):
        print(
            f"warning: row count mismatch desired={len(desired)}, actual={len(actual)}, error={len(error)}",
            file=sys.stderr,
        )

    summary = summarize(desired, actual, error)
    text = write_summary(summary, run_dir, analysis_dir)

    plot_paths = []
    if not args.no_plots:
        try:
            plot_paths = write_plots(
                desired, actual, error, joint_rows, analysis_dir, show=args.show
            )
        except RuntimeError as error_message:
            print(f"warning: {error_message}", file=sys.stderr)

    if args.show:
        print(text, end="")
    print(f"analysis directory: {analysis_dir}")
    print("summary: tracking_summary.txt, tracking_summary.csv")
    if any(path.name == "trajectory_tracking_overview.png" for path in plot_paths):
        print("plot: trajectory_tracking_overview.png")
    if any(path.name == "trajectory_tracking_joints.png" for path in plot_paths):
        print("plot: trajectory_tracking_joints.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
