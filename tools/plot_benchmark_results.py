#!/usr/bin/env python3
"""从 trajectory_tracking_recorder 的输出生成论文 benchmark 图。"""

import argparse
import csv
import math
import sys
from pathlib import Path


POSE_FIELDS = ("t", "x", "y", "z", "roll", "pitch", "yaw")
TARGET_FIELDS = ("frame_id", "x", "y", "z", "qx", "qy", "qz", "qw")
WRENCH_COMMON_FIELDS = (
    "t",
    "source_time",
    "source_frame_number",
    "valid",
    "fx",
    "fy",
    "fz",
)
MOMENT_FIELDS = ("nx", "ny", "nz")
LEGACY_MOMENT_FIELDS = ("tx", "ty", "tz")
FIGURE_SIZE_IN = (7.16, 4.65)
PLOT_DPI = 600
COLORS = ("#0072B2", "#D55E00", "#009E73", "#222222")
PAPER_STYLE = {
    "font.family": "serif",
    "font.serif": ["Times New Roman", "Times", "DejaVu Serif"],
    "font.size": 8.0,
    "axes.labelsize": 8.0,
    "axes.titlesize": 8.5,
    "axes.linewidth": 0.7,
    "axes.unicode_minus": False,
    "xtick.labelsize": 7.0,
    "ytick.labelsize": 7.0,
    "xtick.direction": "in",
    "ytick.direction": "in",
    "xtick.major.width": 0.6,
    "ytick.major.width": 0.6,
    "legend.fontsize": 7.0,
    "legend.frameon": False,
    "lines.linewidth": 1.0,
    "savefig.bbox": "tight",
    "savefig.pad_inches": 0.03,
}


def repo_root():
    return Path(__file__).resolve().parents[1]


def candidate_output_roots():
    cwd = Path.cwd()
    roots = (
        cwd / "output" / "trajectory_tracking",
        cwd / "output" / "output" / "trajectory_tracking",
        repo_root() / "output" / "trajectory_tracking",
        repo_root() / "output" / "output" / "trajectory_tracking",
        Path("/home/developer/catkin_ws/output/trajectory_tracking"),
    )
    return list(dict.fromkeys(roots))


def default_output_root():
    for root in candidate_output_roots():
        if root.is_dir():
            return root
    return repo_root() / "output" / "trajectory_tracking"


def latest_run(output_root):
    if not output_root.is_dir():
        raise FileNotFoundError(f"output root does not exist: {output_root}")
    candidates = [
        path
        for path in output_root.iterdir()
        if path.is_dir()
        and (path / "actual_trajectory.csv").is_file()
        and (path / "contact_wrench.csv").is_file()
        and (
            (path / "aligned_attachment_pose.csv").is_file()
            or (path / "ground_truth_target.csv").is_file()
        )
    ]
    if not candidates:
        raise FileNotFoundError(
            f"no benchmark trajectory run found under: {output_root}"
        )
    return max(candidates, key=lambda path: path.stat().st_mtime)


def read_rows(path, required_fields):
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        missing = [
            field for field in required_fields if field not in (reader.fieldnames or ())
        ]
        if missing:
            raise ValueError(f"{path} missing columns: {', '.join(missing)}")
        rows = list(reader)
    if not rows:
        raise ValueError(f"{path} has no data rows")
    return rows


def finite_float(raw_value, path, field):
    value = float(raw_value)
    if not math.isfinite(value):
        raise ValueError(f"{path} contains non-finite {field}")
    return value


def read_actual_pose(path):
    rows = read_rows(path, POSE_FIELDS)
    return [
        {field: finite_float(row[field], path, field) for field in POSE_FIELDS}
        for row in rows
    ]


def normalized_quaternion(values, path):
    norm = math.sqrt(sum(value * value for value in values))
    if not math.isfinite(norm) or norm < 1.0e-12:
        raise ValueError(f"{path} contains an invalid target quaternion")
    return tuple(value / norm for value in values)


def read_target(path):
    rows = read_rows(path, TARGET_FIELDS)
    if len(rows) != 1:
        raise ValueError(f"{path} must contain exactly one target row")
    row = rows[0]
    position = tuple(
        finite_float(row[field], path, field) for field in ("x", "y", "z")
    )
    quaternion = normalized_quaternion(
        tuple(
            finite_float(row[field], path, field)
            for field in ("qx", "qy", "qz", "qw")
        ),
        path,
    )
    if not row["frame_id"]:
        raise ValueError(f"{path} contains an empty frame_id")
    return {
        "frame_id": row["frame_id"],
        "position": position,
        "quaternion": quaternion,
    }


def read_wrench(path):
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        fieldnames = tuple(reader.fieldnames or ())
        missing = [
            field for field in WRENCH_COMMON_FIELDS if field not in fieldnames
        ]
        if missing:
            raise ValueError(f"{path} missing columns: {', '.join(missing)}")
        if all(field in fieldnames for field in MOMENT_FIELDS):
            source_moment_fields = MOMENT_FIELDS
        elif all(field in fieldnames for field in LEGACY_MOMENT_FIELDS):
            source_moment_fields = LEGACY_MOMENT_FIELDS
        else:
            raise ValueError(
                f"{path} must contain nx,ny,nz or legacy tx,ty,tz columns"
            )
        raw_rows = list(reader)
    if not raw_rows:
        raise ValueError(f"{path} has no data rows")
    rows = []
    for row in raw_rows:
        time = finite_float(row["t"], path, "t")
        valid = int(float(row["valid"])) == 1
        values = {}
        for field in ("fx", "fy", "fz"):
            value = float(row[field])
            values[field] = value if valid and math.isfinite(value) else math.nan
        for target_field, source_field in zip(
            MOMENT_FIELDS, source_moment_fields
        ):
            value = float(row[source_field])
            values[target_field] = (
                value if valid and math.isfinite(value) else math.nan
            )
        valid = valid and all(math.isfinite(value) for value in values.values())
        rows.append({"t": time, "valid": valid, **values})
    if not any(row["valid"] for row in rows):
        raise ValueError(
            f"{path} has no valid contact wrench samples; check the publisher and frame"
        )
    return rows


def quaternion_matrix(quaternion):
    x, y, z, w = quaternion
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )


def rpy_quaternion(roll, pitch, yaw):
    half_roll = 0.5 * roll
    half_pitch = 0.5 * pitch
    half_yaw = 0.5 * yaw
    cr, sr = math.cos(half_roll), math.sin(half_roll)
    cp, sp = math.cos(half_pitch), math.sin(half_pitch)
    cy, sy = math.cos(half_yaw), math.sin(half_yaw)
    return normalized_quaternion(
        (
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        ),
        "actual_trajectory.csv",
    )


def quaternion_conjugate(quaternion):
    x, y, z, w = quaternion
    return (-x, -y, -z, w)


def quaternion_product(left, right):
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return normalized_quaternion(
        (
            lw * rx + lx * rw + ly * rz - lz * ry,
            lw * ry - lx * rz + ly * rw + lz * rx,
            lw * rz + lx * ry - ly * rx + lz * rw,
            lw * rw - lx * rx - ly * ry - lz * rz,
        ),
        "relative orientation",
    )


def quaternion_rpy(quaternion):
    x, y, z, w = quaternion
    roll = math.atan2(
        2.0 * (w * x + y * z),
        1.0 - 2.0 * (x * x + y * y),
    )
    pitch_sine = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(pitch_sine)
    yaw = math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )
    return (roll, pitch, yaw)


def rotation_vector(quaternion):
    x, y, z, w = quaternion
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    vector_norm = math.sqrt(x * x + y * y + z * z)
    if vector_norm < 1.0e-12:
        return (2.0 * x, 2.0 * y, 2.0 * z)
    angle = 2.0 * math.atan2(vector_norm, max(0.0, w))
    scale = angle / vector_norm
    return (scale * x, scale * y, scale * z)


def transpose_matrix_vector(matrix, vector):
    return tuple(
        sum(matrix[row][column] * vector[row] for row in range(3))
        for column in range(3)
    )


def target_deviations(actual_rows, target, interface=None):
    if interface is not None:
        import interface_metrics
        offset, fixed_rotation = interface
        target = dict(target)
        rotation = quaternion_matrix(target['quaternion'])
        target['position'] = interface_metrics.point(target['position'], rotation, offset)
        target['quaternion'] = interface_metrics.quaternion(interface_metrics.multiply(rotation, fixed_rotation))
        converted=[]
        for source in actual_rows:
            row=dict(source)
            rotation=quaternion_matrix(rpy_quaternion(row['roll'],row['pitch'],row['yaw']))
            p=interface_metrics.point(tuple(row[k] for k in ('x','y','z')),rotation,offset)
            angles=quaternion_rpy(interface_metrics.quaternion(interface_metrics.multiply(rotation,fixed_rotation)))
            row.update(zip(('x','y','z'),p));row.update(zip(('roll','pitch','yaw'),angles));converted.append(row)
        actual_rows=converted
    target_rotation = quaternion_matrix(target["quaternion"])
    target_inverse_quaternion = quaternion_conjugate(target["quaternion"])
    deviations = []
    for row in actual_rows:
        base_delta = tuple(
            row[field] - target["position"][index]
            for index, field in enumerate(("x", "y", "z"))
        )
        translation = transpose_matrix_vector(target_rotation, base_delta)
        actual_quaternion = rpy_quaternion(row["roll"], row["pitch"], row["yaw"])
        relative_orientation = quaternion_product(
            target_inverse_quaternion,
            actual_quaternion,
        )
        orientation = rotation_vector(relative_orientation)
        relative_rpy = quaternion_rpy(relative_orientation)
        deviations.append(
            {
                "t": row["t"],
                "ex": translation[0],
                "ey": translation[1],
                "ez": translation[2],
                "erx": orientation[0],
                "ery": orientation[1],
                "erz": orientation[2],
                "eroll": relative_rpy[0],
                "epitch": relative_rpy[1],
                "eyaw": relative_rpy[2],
            }
        )
    return deviations


def vector_norm(row, fields):
    values = [row[field] for field in fields]
    if not all(math.isfinite(value) for value in values):
        return math.nan
    return math.sqrt(sum(value * value for value in values))


def rms(values):
    finite_values = [value for value in values if math.isfinite(value)]
    return math.sqrt(
        sum(value * value for value in finite_values) / len(finite_values)
    )


def summarize(deviations, wrench_rows):
    translation_norms = [
        vector_norm(row, ("ex", "ey", "ez")) for row in deviations
    ]
    rotation_norms = [
        vector_norm(row, ("erx", "ery", "erz")) for row in deviations
    ]
    force_norms = [vector_norm(row, ("fx", "fy", "fz")) for row in wrench_rows]
    moment_norms = [vector_norm(row, MOMENT_FIELDS) for row in wrench_rows]
    valid_force_norms = [value for value in force_norms if math.isfinite(value)]
    valid_moment_norms = [
        value for value in moment_norms if math.isfinite(value)
    ]
    return {
        "samples": len(deviations),
        "duration_s": deviations[-1]["t"] - deviations[0]["t"],
        "translation_deviation_rms_mm": 1000.0 * rms(translation_norms),
        "translation_deviation_max_mm": 1000.0 * max(translation_norms),
        "rotation_deviation_rms_deg": math.degrees(rms(rotation_norms)),
        "rotation_deviation_max_deg": math.degrees(max(rotation_norms)),
        "valid_wrench_samples": len(valid_force_norms),
        "valid_wrench_fraction": len(valid_force_norms) / len(wrench_rows),
        "force_norm_max_n": max(valid_force_norms),
        "moment_norm_max_nm": max(valid_moment_norms),
    }


def write_summary(summary, run_dir, analysis_dir, target):
    analysis_dir.mkdir(parents=True, exist_ok=True)
    text_path = analysis_dir / "benchmark_summary.txt"
    csv_path = analysis_dir / "benchmark_summary.csv"
    lines = [
        f"run_dir: {run_dir}",
        f"aligned_attachment_frame: {target['frame_id']}",
        f"evaluation_origin: {target.get('evaluation_origin', 'attachment')}",
        f"samples: {summary['samples']}",
        f"duration: {summary['duration_s']:.3f} s",
        f"translation deviation RMS: {summary['translation_deviation_rms_mm']:.3f} mm",
        f"translation deviation max: {summary['translation_deviation_max_mm']:.3f} mm",
        f"rotation deviation RMS: {summary['rotation_deviation_rms_deg']:.4f} deg",
        f"rotation deviation max: {summary['rotation_deviation_max_deg']:.4f} deg",
        f"valid wrench samples: {summary['valid_wrench_samples']} "
        f"({100.0 * summary['valid_wrench_fraction']:.1f}%)",
        f"maximum force norm: {summary['force_norm_max_n']:.3f} N",
        f"maximum moment norm: {summary['moment_norm_max_nm']:.4f} N m",
    ]
    text_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    with csv_path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("metric", "value"))
        for key, value in summary.items():
            writer.writerow((key, value))
    return text_path, csv_path


def configure_axis(axis):
    axis.grid(True, color="#D9D9D9", linewidth=0.45, alpha=0.8)
    axis.tick_params(top=True, right=True)
    axis.axhline(0.0, color="#777777", linewidth=0.55, alpha=0.7)


def save_figure(figure, analysis_dir, stem):
    png_path = analysis_dir / f"{stem}.png"
    figure.savefig(png_path, dpi=PLOT_DPI)
    return png_path


def plot_pose_deviation(
    plt,
    deviations,
    analysis_dir,
    *,
    start_time=None,
    stem="benchmark_pose_deviation",
):
    plotted_deviations = (
        deviations
        if start_time is None
        else [row for row in deviations if row["t"] >= start_time]
    )
    if not plotted_deviations:
        raise ValueError(f"no pose deviation samples at or after {start_time:g} s")

    time = [row["t"] for row in plotted_deviations]
    labels = (("ex", r"$e_x$"), ("ey", r"$e_y$"), ("ez", r"$e_z$"))
    rpy_labels = (
        ("eroll", r"$e_{roll}$"),
        ("epitch", r"$e_{pitch}$"),
        ("eyaw", r"$e_{yaw}$"),
    )
    figure, axes = plt.subplots(2, 1, figsize=FIGURE_SIZE_IN, sharex=True)
    for color, (field, label) in zip(COLORS, labels):
        axes[0].plot(
            time,
            [1000.0 * row[field] for row in plotted_deviations],
            color=color,
            label=label,
        )
    for color, (field, label) in zip(COLORS, rpy_labels):
        axes[1].plot(
            time,
            [math.degrees(row[field]) for row in plotted_deviations],
            color=color,
            label=label,
        )
    axes[0].set_ylabel("Translation deviation (mm)")
    axes[1].set_ylabel("Relative RPY deviation (deg)")
    axes[1].set_xlabel("Time (s)")
    for axis in axes:
        configure_axis(axis)
        axis.legend(loc="best", ncol=3)
    figure.align_ylabels(axes)
    figure.subplots_adjust(left=0.12, right=0.985, bottom=0.105, top=0.975, hspace=0.13)
    return save_figure(figure, analysis_dir, stem), figure


def plot_contact_wrench(plt, wrench_rows, analysis_dir):
    time = [row["t"] for row in wrench_rows]
    force_labels = (("fx", r"$F_x$"), ("fy", r"$F_y$"), ("fz", r"$F_z$"))
    moment_labels = (("nx", r"$n_x$"), ("ny", r"$n_y$"), ("nz", r"$n_z$"))
    force_norms = [vector_norm(row, ("fx", "fy", "fz")) for row in wrench_rows]
    moment_norms = [vector_norm(row, MOMENT_FIELDS) for row in wrench_rows]
    figure, axes = plt.subplots(2, 1, figsize=FIGURE_SIZE_IN, sharex=True)
    for color, (field, label) in zip(COLORS, force_labels):
        axes[0].plot(time, [row[field] for row in wrench_rows], color=color, label=label)
    axes[0].plot(time, force_norms, color=COLORS[3], linewidth=1.15, label=r"$\|F\|$")
    for color, (field, label) in zip(COLORS, moment_labels):
        axes[1].plot(time, [row[field] for row in wrench_rows], color=color, label=label)
    axes[1].plot(time, moment_norms, color=COLORS[3], linewidth=1.15, label=r"$\|n\|$")
    axes[0].set_ylabel("Contact force (N)")
    axes[1].set_ylabel("Contact moment (N m)")
    axes[1].set_xlabel("Time (s)")
    for axis in axes:
        configure_axis(axis)
        axis.legend(loc="best", ncol=4)
    figure.align_ylabels(axes)
    figure.subplots_adjust(left=0.12, right=0.985, bottom=0.105, top=0.975, hspace=0.13)
    return save_figure(figure, analysis_dir, "benchmark_contact_wrench"), figure


def load_matplotlib(show):
    try:
        import matplotlib
    except ImportError as error:
        raise RuntimeError("matplotlib is required to generate benchmark plots") from error
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    return plt


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "run_dir",
        nargs="?",
        type=Path,
        help="trajectory_tracking_recorder run directory; defaults to the newest complete run",
    )
    parser.add_argument("--output-root", type=Path, default=None)
    parser.add_argument("--analysis-dir", type=Path, default=None)
    parser.add_argument(
        "--pose-detail-start",
        type=float,
        default=40.0,
        help="start time in seconds for the detailed pose-deviation plot (default: 40)",
    )
    parser.add_argument("--show", action="store_true")
    return parser.parse_args(argv)


def main(argv):
    args = parse_args(argv)
    if not math.isfinite(args.pose_detail_start) or args.pose_detail_start < 0.0:
        raise ValueError("--pose-detail-start must be a finite non-negative time")
    output_root = args.output_root or default_output_root()
    run_dir = (args.run_dir or latest_run(output_root)).resolve()
    analysis_dir = (args.analysis_dir or (run_dir / "analysis")).resolve()

    actual_rows = read_actual_pose(run_dir / "actual_trajectory.csv")
    aligned_pose_path = run_dir / "aligned_attachment_pose.csv"
    if not aligned_pose_path.is_file():
        aligned_pose_path = run_dir / "ground_truth_target.csv"
    target = read_target(aligned_pose_path)
    wrench_rows = read_wrench(run_dir / "contact_wrench.csv")
    import interface_metrics
    interface = interface_metrics.load_interface(run_dir)
    deviations = target_deviations(actual_rows, target, interface)
    target['evaluation_origin'] = 'male_interface'
    summary = summarize(deviations, wrench_rows)
    text_path, csv_path = write_summary(summary, run_dir, analysis_dir, target)

    plt = load_matplotlib(args.show)
    figures = []
    output_paths = []
    try:
        with plt.rc_context(PAPER_STYLE):
            path, figure = plot_pose_deviation(plt, deviations, analysis_dir)
            output_paths.append(path)
            figures.append(figure)
            detail_start = args.pose_detail_start
            if deviations[-1]["t"] >= detail_start:
                detail_stem_time = f"{detail_start:g}".replace(".", "p")
                path, figure = plot_pose_deviation(
                    plt,
                    deviations,
                    analysis_dir,
                    start_time=detail_start,
                    stem=f"benchmark_pose_deviation_after_{detail_stem_time}s",
                )
                output_paths.append(path)
                figures.append(figure)
            else:
                print(
                    f"warning: pose detail plot skipped because the run ends at "
                    f"{deviations[-1]['t']:.3f} s, before {detail_start:g} s",
                    file=sys.stderr,
                )
            path, figure = plot_contact_wrench(plt, wrench_rows, analysis_dir)
            output_paths.append(path)
            figures.append(figure)
            if args.show:
                plt.show()
    finally:
        for figure in figures:
            plt.close(figure)

    print(f"analysis directory: {analysis_dir}")
    print(f"summary: {text_path.name}, {csv_path.name}")
    print("figures:")
    for path in output_paths:
        print(f"  {path.name}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main(sys.argv[1:]))
    except (FileNotFoundError, ValueError, RuntimeError) as error:
        print(f"error: {error}", file=sys.stderr)
        raise SystemExit(1)
