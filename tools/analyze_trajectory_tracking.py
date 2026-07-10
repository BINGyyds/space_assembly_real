#!/usr/bin/env python3
"""Analyze trajectory tracking CSV output.

The script reads one run directory produced by trajectory_tracking_recorder:

  desired_trajectory.csv
  actual_trajectory.csv
  tracking_error.csv

It always writes text/CSV summaries. If matplotlib is installed, it also writes
PNG plots into an analysis/ subdirectory.
"""

import argparse
import csv
import math
import sys
from pathlib import Path


FIELDS = ("x", "y", "z", "roll", "pitch", "yaw")
POSITION_FIELDS = ("x", "y", "z")
ORIENTATION_FIELDS = ("roll", "pitch", "yaw")


def script_repo_root():
    return Path(__file__).resolve().parents[1]


def candidate_output_roots():
    repo_root = script_repo_root()
    cwd = Path.cwd()
    return [
        cwd / "output" / "trajectory_tracking",
        repo_root / "output" / "trajectory_tracking",
        Path("/home/developer/catkin_ws/output/trajectory_tracking"),
    ]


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


def vector_norm(row, fields):
    return math.sqrt(sum(row[field] * row[field] for field in fields))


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
    orientation_norms = [vector_norm(row, ORIENTATION_FIELDS) for row in error]

    summary = {
        "samples": len(error),
        "start_time_s": error[0]["t"],
        "end_time_s": error[-1]["t"],
        "duration_s": error[-1]["t"] - error[0]["t"],
        "desired_path_length_m": path_length(desired),
        "actual_path_length_m": path_length(actual),
        "position_error_rms_m": rms(position_norms),
        "position_error_max_m": max(position_norms),
        "orientation_error_rms_rad": rms(orientation_norms),
        "orientation_error_max_rad": max(orientation_norms),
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
    lines.append("orientation error:")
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


def load_matplotlib():
    try:
        import matplotlib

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


def plot_time_series(plt, desired, actual, analysis_dir):
    times = series(desired, "t")
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    for axis, field in zip(axes, POSITION_FIELDS):
        axis.plot(times, series(desired, field), label=f"desired {field}", linewidth=1.5)
        axis.plot(times, series(actual, field), label=f"actual {field}", linewidth=1.0)
        axis.set_ylabel(f"{field} [m]")
        axis.grid(True)
        axis.legend(loc="best")
    axes[-1].set_xlabel("time [s]")
    fig.tight_layout()
    fig.savefig(analysis_dir / "desired_vs_actual_xyz.png", dpi=160)
    plt.close(fig)


def plot_position_error(plt, error, analysis_dir):
    times = series(error, "t")
    norms_mm = [vector_norm(row, POSITION_FIELDS) * 1000.0 for row in error]
    fig, axis = plt.subplots(figsize=(10, 5))
    for field in POSITION_FIELDS:
        axis.plot(times, [value * 1000.0 for value in series(error, field)], label=f"{field} error")
    axis.plot(times, norms_mm, label="position norm", color="black", linewidth=1.5)
    axis.set_xlabel("time [s]")
    axis.set_ylabel("translation error [mm]")
    axis.grid(True)
    axis.legend(loc="best")
    fig.tight_layout()
    fig.savefig(analysis_dir / "tracking_error_xyz.png", dpi=160)
    plt.close(fig)


def plot_orientation_error(plt, error, analysis_dir):
    times = series(error, "t")
    norms_deg = [math.degrees(vector_norm(row, ORIENTATION_FIELDS)) for row in error]
    fig, axis = plt.subplots(figsize=(10, 5))
    for field in ORIENTATION_FIELDS:
        axis.plot(times, [math.degrees(value) for value in series(error, field)], label=f"{field} error")
    axis.plot(times, norms_deg, label="orientation norm", color="black", linewidth=1.5)
    axis.set_xlabel("time [s]")
    axis.set_ylabel("orientation error [deg]")
    axis.grid(True)
    axis.legend(loc="best")
    fig.tight_layout()
    fig.savefig(analysis_dir / "tracking_error_rpy.png", dpi=160)
    plt.close(fig)


def plot_xy_path(plt, desired, actual, analysis_dir):
    fig, axis = plt.subplots(figsize=(7, 7))
    axis.plot(series(desired, "x"), series(desired, "y"), label="desired", linewidth=1.5)
    axis.plot(series(actual, "x"), series(actual, "y"), label="actual", linewidth=1.0)
    axis.set_xlabel("x [m]")
    axis.set_ylabel("y [m]")
    axis.set_aspect("equal", adjustable="box")
    axis.grid(True)
    axis.legend(loc="best")
    fig.tight_layout()
    fig.savefig(analysis_dir / "path_xy.png", dpi=160)
    plt.close(fig)


def plot_z_over_xy(plt, desired, actual, analysis_dir):
    fig = plt.figure(figsize=(8, 6))
    axis = fig.add_subplot(111, projection="3d")
    axis.plot(series(desired, "x"), series(desired, "y"), series(desired, "z"), label="desired", linewidth=1.5)
    axis.plot(series(actual, "x"), series(actual, "y"), series(actual, "z"), label="actual", linewidth=1.0)
    axis.set_xlabel("x [m]")
    axis.set_ylabel("y [m]")
    axis.set_zlabel("z [m]")
    axis.legend(loc="best")
    fig.tight_layout()
    fig.savefig(analysis_dir / "path_xyz.png", dpi=160)
    plt.close(fig)


def write_plots(desired, actual, error, analysis_dir):
    plt = load_matplotlib()
    plot_time_series(plt, desired, actual, analysis_dir)
    plot_position_error(plt, error, analysis_dir)
    plot_orientation_error(plt, error, analysis_dir)
    plot_xy_path(plt, desired, actual, analysis_dir)
    plot_z_over_xy(plt, desired, actual, analysis_dir)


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
    parser.add_argument("--show", action="store_true", help="Print summary to stdout.")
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

    if not (len(desired) == len(actual) == len(error)):
        print(
            f"warning: row count mismatch desired={len(desired)}, actual={len(actual)}, error={len(error)}",
            file=sys.stderr,
        )

    summary = summarize(desired, actual, error)
    text = write_summary(summary, run_dir, analysis_dir)

    plots_written = False
    if not args.no_plots:
        try:
            write_plots(desired, actual, error, analysis_dir)
            plots_written = True
        except RuntimeError as error_message:
            print(f"warning: {error_message}", file=sys.stderr)

    if args.show:
        print(text, end="")
    print(f"analysis directory: {analysis_dir}")
    print("summary: tracking_summary.txt, tracking_summary.csv")
    if plots_written:
        print("plots: desired_vs_actual_xyz.png, tracking_error_xyz.png, tracking_error_rpy.png, path_xy.png, path_xyz.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
