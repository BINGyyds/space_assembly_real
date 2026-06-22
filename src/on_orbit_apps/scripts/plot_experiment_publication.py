#!/usr/bin/env python3
"""
Publication-Quality Comparison Plot — Journal Style

Two 1×2 figures using cleaned experiment series:
  Figure 1: environmental force comparison
    (a) |Fz| comparison
    (b) 6-D wrench norm comparison

  Figure 2: tracking-error comparison
    (a) XY tracking error
    (b) orientation axis-angle error
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Sequence

import numpy as np
import matplotlib

matplotlib.use("Agg")

import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import matplotlib.ticker as mticker
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.font_manager import FontProperties


DEFAULT_COMPARE_SESSIONS = [
    Path("/workspace/closed/imp_decoupled/latest"),
    Path("/workspace/closed/hqp_se3/latest"),
]

DEFAULT_OUTPUT_ROOT = Path("/workspace/closed/publication")
FONT_RELATIVE_PATH = Path("fonts") / "uming_local" / "uming_face_0.ttf"

PHASE_COLORS = ("#F0F4FA", "#FDF5F0")
PHASE_LABELS = ("阶段 I", "阶段 II")

METHOD_STYLES = {
    "imp_decoupled": {
        "label": "S1",
        "color": "#4393C3",
        "ls": "-",
        "lw": 0.95,
        "alpha": 0.70,
        "zorder": 2,
    },
    "hqp_se3": {
        "label": "S3",
        "color": "#1A7A4A",
        "ls": "-",
        "lw": 1.80,
        "alpha": 1.00,
        "zorder": 10,
    },
}


@dataclass
class CleanSeries:
    key: str
    label: str
    color: str
    ls: str
    lw: float
    alpha: float
    zorder: int
    session_dir: Path
    time: np.ndarray
    force_z_abs: np.ndarray
    wrench_norm: np.ndarray
    xy_error_mm: np.ndarray
    ori_error_deg: np.ndarray


def _candidate_script_dirs() -> List[Path]:
    script_dir = Path(__file__).resolve().parent
    candidates = [script_dir]

    source_scripts_dir = Path("/workspace/src/on_orbit_apps/scripts")
    if source_scripts_dir.exists():
        candidates.append(source_scripts_dir)

    unique: List[Path] = []
    seen = set()
    for path in candidates:
        resolved = path.resolve()
        if resolved not in seen:
            unique.append(resolved)
            seen.add(resolved)
    return unique


def _resolve_font_path() -> Optional[Path]:
    candidates: List[Path] = []
    for script_dir in _candidate_script_dirs():
        candidates.append(script_dir / FONT_RELATIVE_PATH)

    script_dir = Path(__file__).resolve().parent
    for parent in script_dir.parents:
        candidates.append(parent / "share" / "on_orbit_apps" / FONT_RELATIVE_PATH)

    for candidate in candidates:
        if candidate.exists():
            return candidate
    return None


def _resolve_clean_script_path() -> Path:
    for script_dir in _candidate_script_dirs():
        candidate = script_dir / "clean_experiment_series.py"
        if candidate.exists():
            return candidate
    raise FileNotFoundError("could not locate clean_experiment_series.py next to the plotting script")


def setup_journal_style() -> None:
    """IEEE / TRO-grade matplotlib configuration."""
    journal_cjk_font = _resolve_font_path()
    if journal_cjk_font is not None:
        cjk_font_name = FontProperties(fname=str(journal_cjk_font)).get_name()
        addfont = getattr(font_manager.fontManager, "addfont", None)
        if callable(addfont):
            addfont(str(journal_cjk_font))
        else:
            font_path = str(journal_cjk_font)
            if not any(getattr(entry, "fname", "") == font_path for entry in font_manager.fontManager.ttflist):
                font_manager.fontManager.ttflist.insert(
                    0,
                    font_manager.FontEntry(
                        fname=font_path,
                        name=cjk_font_name,
                        style="normal",
                        variant="normal",
                        weight="normal",
                        stretch="normal",
                        size="scalable",
                    ),
                )
    available_fonts = {f.name for f in font_manager.fontManager.ttflist}
    ui_font_candidates = [
        "Microsoft YaHei",
        "微软雅黑",
        "AR PL UMing CN",
        "AR PL SungtiL GB",
        "Droid Sans Fallback",
        "DejaVu Sans",
    ]
    ui_font = next((name for name in ui_font_candidates if name in available_fonts), "DejaVu Sans")

    plt.rcParams.update(
        {
            "font.family": [ui_font],
            "mathtext.fontset": "stix",
            "text.usetex": False,
            "axes.unicode_minus": False,
            "font.weight": "normal",
            "font.size": 8,
            "axes.labelsize": 9,
            "axes.titleweight": "normal",
            "axes.titlesize": 9,
            "legend.fontsize": 7,
            "xtick.labelsize": 7.5,
            "ytick.labelsize": 7.5,
            "lines.linewidth": 1.1,
            "axes.linewidth": 0.5,
            "axes.grid": True,
            "axes.grid.which": "major",
            "grid.alpha": 0.22,
            "grid.linewidth": 0.3,
            "grid.linestyle": "-",
            "axes.axisbelow": True,
            "axes.spines.top": True,
            "axes.spines.right": True,
            "xtick.direction": "in",
            "ytick.direction": "in",
            "xtick.major.size": 3.0,
            "ytick.major.size": 3.0,
            "xtick.minor.size": 1.5,
            "ytick.minor.size": 1.5,
            "xtick.major.width": 0.4,
            "ytick.major.width": 0.4,
            "xtick.minor.width": 0.25,
            "ytick.minor.width": 0.25,
            "xtick.minor.visible": True,
            "ytick.minor.visible": True,
            "xtick.top": True,
            "ytick.right": True,
            "legend.framealpha": 0.92,
            "legend.edgecolor": "0.65",
            "legend.fancybox": False,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
            "savefig.dpi": 600,
            "savefig.bbox": "tight",
            "savefig.pad_inches": 0.02,
            "figure.dpi": 150,
        }
    )


def _resolve_sessions(args_sessions: Sequence[str]) -> List[Path]:
    if args_sessions:
        return [Path(item).resolve() for item in args_sessions]
    resolved = [path.resolve() for path in DEFAULT_COMPARE_SESSIONS if path.exists()]
    if resolved:
        return resolved
    raise FileNotFoundError("no session paths provided and default closed-loop latest sessions were not found")


def _resolve_key(session_dir: Path) -> str:
    metadata_path = session_dir / "metadata.json"
    if metadata_path.exists():
        try:
            metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
            group = str(metadata.get("session_group", "")).strip()
            if group:
                return group.replace("closed/", "")
        except Exception:
            pass
    return session_dir.name


def _load_clean_series(session_dir: Path, align_to: str) -> CleanSeries:
    csv_path = session_dir / "processed" / f"cleaned_series_{align_to}.csv"
    if not csv_path.exists():
        raise FileNotFoundError(
            f"missing cleaned CSV for align_to={align_to}: {csv_path}. "
            f"Run clean_experiment_series.py --align-to {align_to} first."
        )

    key = _resolve_key(session_dir)
    style = METHOD_STYLES.get(
        key,
        {
            "label": key.replace("_", " "),
            "color": "#444444",
            "ls": "-",
            "lw": 1.1,
            "alpha": 0.9,
            "zorder": 5,
        },
    )

    time: List[float] = []
    force_z_abs: List[float] = []
    wrench_norm: List[float] = []
    xy_error_mm: List[float] = []
    ori_error_deg: List[float] = []

    with csv_path.open("r", encoding="utf-8", newline="") as fp:
        reader = csv.DictReader(fp)
        for row in reader:
            required = [
                row.get("time_s", ""),
                row.get("raw_wrench_abs_fz_N", ""),
                row.get("raw_wrench_norm_N", ""),
                row.get("position_error_xy_m", ""),
                row.get("orientation_error_rad", ""),
            ]
            if any(value == "" for value in required):
                continue

            time.append(float(row["time_s"]))
            force_z_abs.append(float(row["raw_wrench_abs_fz_N"]))
            wrench_norm.append(float(row["raw_wrench_norm_N"]))
            xy_error_mm.append(1000.0 * float(row["position_error_xy_m"]))
            ori_error_deg.append(math.degrees(float(row["orientation_error_rad"])))

    if not time:
        raise RuntimeError(f"no plottable rows found in {csv_path}")

    return CleanSeries(
        key=key,
        label=str(style["label"]),
        color=str(style["color"]),
        ls=str(style["ls"]),
        lw=float(style["lw"]),
        alpha=float(style["alpha"]),
        zorder=int(style["zorder"]),
        session_dir=session_dir,
        time=np.asarray(time, dtype=float),
        force_z_abs=np.asarray(force_z_abs, dtype=float),
        wrench_norm=np.asarray(wrench_norm, dtype=float),
        xy_error_mm=np.asarray(xy_error_mm, dtype=float),
        ori_error_deg=np.asarray(ori_error_deg, dtype=float),
    )


def _ensure_clean_series(
    session_dirs: Sequence[Path],
    align_to: str,
    motion_position_threshold_mm: float,
    motion_orientation_threshold_deg: float,
    motion_min_streak: int,
) -> None:
    clean_script = _resolve_clean_script_path()
    command = [
        sys.executable,
        str(clean_script),
        "--align-to",
        align_to,
        "--motion-position-threshold-mm",
        str(motion_position_threshold_mm),
        "--motion-orientation-threshold-deg",
        str(motion_orientation_threshold_deg),
        "--motion-min-streak",
        str(motion_min_streak),
    ]
    command.extend(str(session_dir) for session_dir in session_dirs)

    print("[plot_experiment_publication] cleaning aligned series:")
    print("  " + " ".join(command))
    subprocess.run(command, check=True)


def _common_time_horizon(series_list: Sequence[CleanSeries]) -> float:
    return min(float(series.time[-1]) for series in series_list)


def _clip_series(series: CleanSeries, t_end: float) -> CleanSeries:
    mask = series.time <= t_end + 1e-12
    return CleanSeries(
        key=series.key,
        label=series.label,
        color=series.color,
        ls=series.ls,
        lw=series.lw,
        alpha=series.alpha,
        zorder=series.zorder,
        session_dir=series.session_dir,
        time=series.time[mask],
        force_z_abs=series.force_z_abs[mask],
        wrench_norm=series.wrench_norm[mask],
        xy_error_mm=series.xy_error_mm[mask],
        ori_error_deg=series.ori_error_deg[mask],
    )


def _add_phase_shading(ax: plt.Axes, phase_boundary_s: Optional[float], contact_time_s: Optional[float]) -> None:
    if phase_boundary_s is None:
        return
    t_start, t_end = (float(value) for value in ax.get_xlim())
    boundary = max(t_start, min(float(phase_boundary_s), t_end))
    ylim = ax.get_ylim()
    ax.axvspan(t_start, boundary, color=PHASE_COLORS[0], alpha=0.55, zorder=-10, lw=0)
    ax.axvspan(boundary, t_end, color=PHASE_COLORS[1], alpha=0.55, zorder=-10, lw=0)
    ax.axvline(x=boundary, color="#888888", ls=(0, (5, 4)), lw=0.7, zorder=5)
    if contact_time_s is not None and t_start <= float(contact_time_s) <= t_end:
        ax.axvline(x=float(contact_time_s), color="#C0392B", ls=":", lw=1.2, zorder=6)
    ax.set_ylim(ylim)


def _add_phase_labels(ax: plt.Axes, phase_boundary_s: Optional[float], y_frac: float = 0.94) -> None:
    if phase_boundary_s is None:
        return
    x_min, x_max = ax.get_xlim()
    boundary = max(x_min, min(float(phase_boundary_s), x_max))
    trans = ax.get_xaxis_transform()
    ax.text(
        boundary - 0.2,
        y_frac,
        PHASE_LABELS[0],
        transform=trans,
        ha="right",
        va="top",
        fontsize=6.0,
        fontstyle="italic",
        color="#333333",
    )
    ax.text(
        boundary + 0.2,
        y_frac,
        PHASE_LABELS[1],
        transform=trans,
        ha="left",
        va="top",
        fontsize=6.0,
        fontstyle="italic",
        color="#333333",
    )


def _plot_curves(ax: plt.Axes, series_list: Sequence[CleanSeries], y_key: str) -> None:
    for series in series_list:
        y = getattr(series, y_key)
        ax.plot(
            series.time,
            y,
            color=series.color,
            ls=series.ls,
            lw=series.lw,
            alpha=series.alpha,
            solid_capstyle="round",
            dash_capstyle="round",
            antialiased=True,
            label=series.label,
            zorder=series.zorder,
        )


def _apply_standard_axes(ax: plt.Axes) -> None:
    ax.xaxis.set_minor_locator(mticker.AutoMinorLocator(2))
    ax.yaxis.set_minor_locator(mticker.AutoMinorLocator(2))


def _add_shared_legend(
    legend_ax: plt.Axes,
    series_list: Sequence[CleanSeries],
    phase_boundary_s: Optional[float],
    contact_time_s: Optional[float],
    ncol: int,
) -> None:
    method_handles = [
        Line2D(
            [0],
            [0],
            color=series.color,
            ls=series.ls,
            lw=series.lw,
            solid_capstyle="round",
            label=series.label,
        )
        for series in series_list
    ]

    extra_handles: List[object] = []
    if phase_boundary_s is not None:
        extra_handles.extend(
            [
                mpatches.Patch(facecolor=PHASE_COLORS[0], edgecolor="0.7", lw=0.5, label=PHASE_LABELS[0]),
                mpatches.Patch(facecolor=PHASE_COLORS[1], edgecolor="0.7", lw=0.5, label=PHASE_LABELS[1]),
            ]
        )
    if contact_time_s is not None:
        extra_handles.append(Line2D([0], [0], color="#C0392B", ls=":", lw=1.2, label="接触时刻"))

    legend_ax.axis("off")
    legend_ax.legend(
        handles=method_handles + extra_handles,
        loc="center",
        ncol=ncol,
        frameon=True,
        fontsize=7,
        handlelength=2.2,
        handletextpad=0.4,
        columnspacing=1.2,
        borderpad=0.25,
        borderaxespad=0.15,
    )


def plot_force_comparison(
    series_list: Sequence[CleanSeries],
    save_dir: Path,
    align_to: str,
    time_end_s: float,
    phase_boundary_s: Optional[float],
    contact_time_s: Optional[float],
) -> None:
    setup_journal_style()

    fig = plt.figure(figsize=(7.0, 2.95))
    grid = fig.add_gridspec(2, 2, height_ratios=[0.19, 1.0])
    legend_ax = fig.add_subplot(grid[0, :])
    axes = [fig.add_subplot(grid[1, 0]), fig.add_subplot(grid[1, 1])]
    fig.subplots_adjust(left=0.09, right=0.975, top=0.97, bottom=0.165, hspace=0.05, wspace=0.30)

    t_ref = series_list[0].time

    ax = axes[0]
    _plot_curves(ax, series_list, "force_z_abs")
    ax.set_xlim(float(t_ref[0]), float(time_end_s))
    ax.set_ylim(bottom=0.0)
    _add_phase_shading(ax, phase_boundary_s, contact_time_s)
    _add_phase_labels(ax, phase_boundary_s)
    ax.axhline(y=0.0, color="0.5", lw=0.4, ls="-", zorder=0)
    ax.set_ylabel(r"$(\mathrm{N})$")
    ax.set_xlabel(r"时间 $(\mathrm{s})$")
    ax.set_title(r"$\bf{(a)}$  Z轴接触力绝对值", loc="left", pad=3)
    _apply_standard_axes(ax)

    ax = axes[1]
    _plot_curves(ax, series_list, "wrench_norm")
    ax.set_xlim(float(t_ref[0]), float(time_end_s))
    ax.set_ylim(bottom=0.0)
    _add_phase_shading(ax, phase_boundary_s, contact_time_s)
    _add_phase_labels(ax, phase_boundary_s)
    ax.set_ylabel(r"$(\mathrm{N}/(\mathrm{N}\cdot\mathrm{m}))$")
    ax.set_xlabel(r"时间 $(\mathrm{s})$")
    ax.set_title(r"$\bf{(b)}$  六维广义力范数", loc="left", pad=3)
    _apply_standard_axes(ax)

    legend_ncol = len(series_list) + (2 if phase_boundary_s is not None else 0) + (1 if contact_time_s is not None else 0)
    _add_shared_legend(
        legend_ax,
        series_list,
        phase_boundary_s=phase_boundary_s,
        contact_time_s=contact_time_s,
        ncol=max(1, legend_ncol),
    )

    save_dir.mkdir(parents=True, exist_ok=True)
    for fmt in ("pdf", "png"):
        out = save_dir / f"fig_force_comparison_{align_to}.{fmt}"
        fig.savefig(str(out), format=fmt, bbox_inches=None)
        print(f"  ✓ {out}")
    plt.close(fig)


def plot_error_comparison(
    series_list: Sequence[CleanSeries],
    save_dir: Path,
    align_to: str,
    time_end_s: float,
    phase_boundary_s: Optional[float],
    contact_time_s: Optional[float],
    add_inset: bool,
) -> None:
    setup_journal_style()

    fig = plt.figure(figsize=(7.0, 2.95))
    grid = fig.add_gridspec(2, 2, height_ratios=[0.19, 1.0])
    legend_ax = fig.add_subplot(grid[0, :])
    axes = [fig.add_subplot(grid[1, 0]), fig.add_subplot(grid[1, 1])]
    fig.subplots_adjust(left=0.09, right=0.975, top=0.97, bottom=0.165, hspace=0.05, wspace=0.30)

    t_ref = series_list[0].time

    ax = axes[0]
    _plot_curves(ax, series_list, "xy_error_mm")
    ax.set_xlim(float(t_ref[0]), float(time_end_s))
    ax.set_ylim(bottom=0.0)
    _add_phase_shading(ax, phase_boundary_s, contact_time_s)
    _add_phase_labels(ax, phase_boundary_s)
    ax.set_ylabel(r"$(\mathrm{mm})$")
    ax.set_xlabel(r"时间 $(\mathrm{s})$")
    ax.set_title(r"$\bf{(a)}$  XY跟踪误差", loc="left", pad=3)
    _apply_standard_axes(ax)

    ax = axes[1]
    _plot_curves(ax, series_list, "ori_error_deg")
    ax.set_xlim(float(t_ref[0]), float(time_end_s))
    ax.set_ylim(bottom=0.0)
    _add_phase_shading(ax, phase_boundary_s, contact_time_s)
    _add_phase_labels(ax, phase_boundary_s)
    ax.set_ylabel(r"$(^\circ)$")
    ax.set_xlabel(r"时间 $(\mathrm{s})$")
    ax.set_title(r"$\bf{(b)}$  姿态轴角误差", loc="left", pad=3)
    _apply_standard_axes(ax)

    legend_ncol = len(series_list) + (2 if phase_boundary_s is not None else 0) + (1 if contact_time_s is not None else 0)
    _add_shared_legend(
        legend_ax,
        series_list,
        phase_boundary_s=phase_boundary_s,
        contact_time_s=contact_time_s,
        ncol=max(1, legend_ncol),
    )

    save_dir.mkdir(parents=True, exist_ok=True)
    for fmt in ("pdf", "png"):
        out = save_dir / f"fig_error_comparison_{align_to}.{fmt}"
        fig.savefig(str(out), format=fmt, bbox_inches=None)
        print(f"  ✓ {out}")
    plt.close(fig)


def build_argparser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Plot journal-style 1x2 comparison figures for force and tracking error "
            "from cleaned experiment CSV files."
        )
    )
    parser.add_argument(
        "sessions",
        nargs="*",
        help=(
            "Experiment session directories. If omitted, the script compares the latest "
            "closed/imp_decoupled and closed/hqp_se3 sessions when available."
        ),
    )
    parser.add_argument(
        "--align-to",
        choices=["motion", "execution", "reference", "planner_ready", "command"],
        default="motion",
        help="Which cleaned CSV alignment to visualize.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=DEFAULT_OUTPUT_ROOT,
        help="Output directory for the generated PDF/PNG figures.",
    )
    parser.add_argument(
        "--skip-clean",
        action="store_true",
        help="Reuse existing cleaned CSV files instead of regenerating them before plotting.",
    )
    parser.add_argument(
        "--motion-position-threshold-mm",
        type=float,
        default=0.5,
        help="Measured-position threshold for motion-start detection, in millimeters.",
    )
    parser.add_argument(
        "--motion-orientation-threshold-deg",
        type=float,
        default=0.25,
        help="Measured-orientation threshold for motion-start detection, in degrees.",
    )
    parser.add_argument(
        "--motion-min-streak",
        type=int,
        default=3,
        help="Number of consecutive controller samples required to confirm motion onset.",
    )
    parser.add_argument(
        "--phase-boundary-s",
        type=float,
        default=20.0,
        help="Boundary between Phase I and Phase II. Use a negative value to disable phase shading.",
    )
    parser.add_argument(
        "--contact-time-s",
        type=float,
        default=27.0,
        help="Vertical event line for contact timing. Use a negative value to disable it.",
    )
    parser.add_argument(
        "--time-end-s",
        type=float,
        default=40.0,
        help="Final time shown in the figure. Use a negative value to keep the full common horizon.",
    )
    parser.add_argument(
        "--no-inset",
        action="store_true",
        help="Disable the inset on the XY tracking-error subplot.",
    )
    return parser


def main() -> None:
    parser = build_argparser()
    args = parser.parse_args()

    session_dirs = _resolve_sessions(args.sessions)
    if not args.skip_clean:
        _ensure_clean_series(
            session_dirs=session_dirs,
            align_to=args.align_to,
            motion_position_threshold_mm=float(args.motion_position_threshold_mm),
            motion_orientation_threshold_deg=float(args.motion_orientation_threshold_deg),
            motion_min_streak=max(1, int(args.motion_min_streak)),
        )
    raw_series = [_load_clean_series(session_dir, align_to=args.align_to) for session_dir in session_dirs]

    common_t_end = _common_time_horizon(raw_series)
    if float(args.time_end_s) >= 0.0:
        common_t_end = min(common_t_end, float(args.time_end_s))
    series_list = [_clip_series(series, common_t_end) for series in raw_series]

    phase_boundary_s = None if float(args.phase_boundary_s) < 0.0 else float(args.phase_boundary_s)
    contact_time_s = None if float(args.contact_time_s) < 0.0 else float(args.contact_time_s)
    output_dir = args.output_dir.resolve()

    print("[plot_experiment_publication] plotting sessions:")
    for series in series_list:
        print(f"  - {series.label}: {series.session_dir}")

    print("\nFigure 1 — Environmental forces …")
    plot_force_comparison(
        series_list,
        save_dir=output_dir,
        align_to=args.align_to,
        time_end_s=common_t_end,
        phase_boundary_s=phase_boundary_s,
        contact_time_s=contact_time_s,
    )

    print("\nFigure 2 — Tracking errors …")
    plot_error_comparison(
        series_list,
        save_dir=output_dir,
        align_to=args.align_to,
        time_end_s=common_t_end,
        phase_boundary_s=phase_boundary_s,
        contact_time_s=contact_time_s,
        add_inset=not args.no_inset,
    )

    print("\nAll done.")


if __name__ == "__main__":
    main()
