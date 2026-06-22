#!/usr/bin/env python3
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import statistics
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple


DEFAULT_COMPARE_SESSIONS = [
    Path("/workspace/closed/imp_decoupled/latest"),
    Path("/workspace/closed/hqp_se3/latest"),
]

SUMMARY_ROOT = Path("/workspace/closed/processed")


@dataclass
class StartMarkers:
    command_time: Optional[float]
    planner_ready_time: Optional[float]
    execution_start_time: Optional[float]
    reference_stream_start_time: Optional[float]
    motion_start_time: Optional[float]
    selected_start_time: float
    selected_start_source: str
    motion_position_threshold_m: float
    motion_orientation_threshold_rad: float
    motion_min_streak: int


def _load_jsonl(path: Path) -> List[Dict[str, Any]]:
    records: List[Dict[str, Any]] = []
    with path.open("r", encoding="utf-8") as fp:
        for line in fp:
            line = line.strip()
            if not line:
                continue
            records.append(json.loads(line))
    return records


def _vector_norm(values: Sequence[float]) -> float:
    return math.sqrt(sum(float(v) * float(v) for v in values))


def _quat_xyzw(pose: Dict[str, Any]) -> Tuple[float, float, float, float]:
    q = pose.get("orientation_xyzw", {})
    x = float(q.get("x", 0.0))
    y = float(q.get("y", 0.0))
    z = float(q.get("z", 0.0))
    w = float(q.get("w", 1.0))
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        return 0.0, 0.0, 0.0, 1.0
    x /= norm
    y /= norm
    z /= norm
    w /= norm
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return x, y, z, w


def _pose_position(pose: Dict[str, Any]) -> Tuple[float, float, float]:
    p = pose.get("position", {})
    return float(p.get("x", 0.0)), float(p.get("y", 0.0)), float(p.get("z", 0.0))


def _quaternion_angle(reference_pose: Dict[str, Any], measured_pose: Dict[str, Any]) -> float:
    q_ref = _quat_xyzw(reference_pose)
    q_meas = _quat_xyzw(measured_pose)
    dot = sum(a * b for a, b in zip(q_ref, q_meas))
    dot = max(-1.0, min(1.0, abs(dot)))
    return 2.0 * math.acos(dot)


def _position_error_xy(reference_pose: Dict[str, Any], measured_pose: Dict[str, Any]) -> float:
    ref = _pose_position(reference_pose)
    meas = _pose_position(measured_pose)
    dx = ref[0] - meas[0]
    dy = ref[1] - meas[1]
    return math.sqrt(dx * dx + dy * dy)


def _position_distance(reference_pose: Dict[str, Any], measured_pose: Dict[str, Any]) -> float:
    ref = _pose_position(reference_pose)
    meas = _pose_position(measured_pose)
    dx = ref[0] - meas[0]
    dy = ref[1] - meas[1]
    dz = ref[2] - meas[2]
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _nearest_pose(times: Sequence[float], poses: Sequence[Dict[str, Any]], stamp: float) -> Optional[Dict[str, Any]]:
    if not times:
        return None
    idx = bisect.bisect_left(times, stamp)
    candidates: List[int] = []
    if idx < len(times):
        candidates.append(idx)
    if idx > 0:
        candidates.append(idx - 1)
    if not candidates:
        return None
    best_idx = min(candidates, key=lambda i: abs(times[i] - stamp))
    return poses[best_idx]


def _resolve_label(session_dir: Path) -> str:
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


def _resolve_raw_wrench(debug: Dict[str, Any]) -> Tuple[Optional[Tuple[float, float, float, float, float, float]], str]:
    if debug.get("has_raw_eef_force"):
        wrench = debug.get("raw_eef_force", [0.0] * 6)
        return tuple(float(value) for value in wrench[:6]), "raw_eef_force"
    if debug.get("has_contact_wrench"):
        wrench = debug.get("contact_wrench", [0.0] * 6)
        return tuple(float(value) for value in wrench[:6]), "contact_wrench"
    return None, "unavailable"


def _dedupe_sorted_records(
    records: Sequence[Dict[str, Any]],
    stamp_resolver,
) -> List[Dict[str, Any]]:
    deduped: List[Dict[str, Any]] = []
    for record in records:
        stamp = float(stamp_resolver(record))
        if deduped and math.isclose(stamp, float(stamp_resolver(deduped[-1])), rel_tol=0.0, abs_tol=1e-12):
            deduped[-1] = record
        else:
            deduped.append(record)
    return deduped


def _load_shared_controller_debug(session_dir: Path) -> List[Dict[str, Any]]:
    path = session_dir / "controller_debug.jsonl"
    if not path.exists():
        raise FileNotFoundError(f"missing controller_debug.jsonl in {session_dir}")
    records = _load_jsonl(path)
    shared = [record for record in records if record.get("payload", {}).get("scope") == "shared"]
    selected = shared if shared else records
    selected = sorted(selected, key=lambda record: float(record.get("payload", {}).get("debug", {}).get("stamp", record.get("ros_time", 0.0))))
    return _dedupe_sorted_records(
        selected,
        lambda record: record.get("payload", {}).get("debug", {}).get("stamp", record.get("ros_time", 0.0)),
    )


def _load_shared_active_reference_poses(session_dir: Path) -> Tuple[List[float], List[Dict[str, Any]]]:
    path = session_dir / "active_reference_pose.jsonl"
    if not path.exists():
        return [], []

    records = _load_jsonl(path)
    shared = [record for record in records if record.get("payload", {}).get("scope") == "shared"]
    selected = shared if shared else records
    selected = sorted(selected, key=lambda record: float(record.get("payload", {}).get("pose", {}).get("stamp", record.get("ros_time", 0.0))))
    selected = _dedupe_sorted_records(
        selected,
        lambda record: record.get("payload", {}).get("pose", {}).get("stamp", record.get("ros_time", 0.0)),
    )

    times: List[float] = []
    poses: List[Dict[str, Any]] = []
    for record in selected:
        payload = record.get("payload", {})
        pose = payload.get("pose")
        if not pose:
            continue
        stamp = float(pose.get("stamp", record.get("ros_time", 0.0)))
        times.append(stamp)
        poses.append(pose)
    return times, poses


def _load_events(session_dir: Path) -> List[Dict[str, Any]]:
    path = session_dir / "events.jsonl"
    if not path.exists():
        return []
    return _load_jsonl(path)


def _find_command_time(events: Sequence[Dict[str, Any]]) -> Optional[float]:
    return next((float(record.get("ros_time", 0.0)) for record in events if record.get("type") == "planner_command"), None)


def _find_planner_ready_time(events: Sequence[Dict[str, Any]]) -> Optional[float]:
    return next(
        (
            float(record.get("ros_time", 0.0))
            for record in events
            if record.get("type") == "planner_status" and str(record.get("payload", {}).get("state", "")).strip().lower() == "ready"
        ),
        None,
    )


def _find_execution_start_time(debug_records: Sequence[Dict[str, Any]], command_time: Optional[float]) -> Optional[float]:
    search_start = command_time if command_time is not None else -float("inf")
    for record in debug_records:
        debug = record.get("payload", {}).get("debug", {})
        stamp = float(debug.get("stamp", record.get("ros_time", 0.0)))
        if stamp < search_start:
            continue
        if debug.get("has_active_point"):
            return stamp
        if float(debug.get("sample_time_from_start", 0.0)) > 1e-9:
            return stamp
        if debug.get("has_trajectory"):
            return stamp
        if str(debug.get("active_trajectory_id", "")).strip():
            return stamp
        if str(debug.get("detail", "")).strip() and str(debug.get("detail", "")).strip() != "waiting_reference":
            return stamp
    return None


def _find_reference_stream_start_time(reference_times: Sequence[float], command_time: Optional[float]) -> Optional[float]:
    if not reference_times:
        return None
    if command_time is None:
        return float(reference_times[0])
    return next((float(stamp) for stamp in reference_times if float(stamp) >= command_time), None)


def _median_position(poses: Sequence[Dict[str, Any]]) -> Tuple[float, float, float]:
    xs = [float(pose.get("position", {}).get("x", 0.0)) for pose in poses]
    ys = [float(pose.get("position", {}).get("y", 0.0)) for pose in poses]
    zs = [float(pose.get("position", {}).get("z", 0.0)) for pose in poses]
    return statistics.median(xs), statistics.median(ys), statistics.median(zs)


def _pose_from_position_orientation(position: Tuple[float, float, float], orientation_pose: Dict[str, Any]) -> Dict[str, Any]:
    ox, oy, oz, ow = _quat_xyzw(orientation_pose)
    return {
        "position": {
            "x": position[0],
            "y": position[1],
            "z": position[2],
        },
        "orientation_xyzw": {
            "x": ox,
            "y": oy,
            "z": oz,
            "w": ow,
        },
    }


def _build_measured_baseline(
    debug_records: Sequence[Dict[str, Any]],
    execution_start_time: Optional[float],
) -> Optional[Dict[str, Any]]:
    measured = [
        (
            float(record.get("payload", {}).get("debug", {}).get("stamp", record.get("ros_time", 0.0))),
            record.get("payload", {}).get("debug", {}).get("measured_pose"),
        )
        for record in debug_records
        if record.get("payload", {}).get("debug", {}).get("has_measured_pose")
        and record.get("payload", {}).get("debug", {}).get("measured_pose")
    ]
    if not measured:
        return None

    if execution_start_time is None:
        baseline_samples = [pose for _stamp, pose in measured[: min(25, len(measured))]]
        return _pose_from_position_orientation(_median_position(baseline_samples), baseline_samples[-1])

    pre_execution = [(stamp, pose) for stamp, pose in measured if stamp < execution_start_time]
    if not pre_execution:
        first_pose = measured[0][1]
        return _pose_from_position_orientation(_pose_position(first_pose), first_pose)

    baseline_samples = [pose for _stamp, pose in pre_execution[-25:]]
    return _pose_from_position_orientation(_median_position(baseline_samples), baseline_samples[-1])


def _detect_motion_start_time(
    debug_records: Sequence[Dict[str, Any]],
    execution_start_time: Optional[float],
    position_threshold_m: float,
    orientation_threshold_rad: float,
    min_streak: int,
) -> Optional[float]:
    baseline_pose = _build_measured_baseline(debug_records, execution_start_time)
    if baseline_pose is None:
        return None

    search_start = execution_start_time if execution_start_time is not None else -float("inf")
    streak = 0
    first_stamp_in_streak: Optional[float] = None

    for record in debug_records:
        debug = record.get("payload", {}).get("debug", {})
        if not debug.get("has_measured_pose"):
            continue
        measured_pose = debug.get("measured_pose")
        if not measured_pose:
            continue
        stamp = float(debug.get("stamp", record.get("ros_time", 0.0)))
        if stamp < search_start:
            continue

        position_delta = _position_distance(baseline_pose, measured_pose)
        orientation_delta = _quaternion_angle(baseline_pose, measured_pose)
        if position_delta >= position_threshold_m or orientation_delta >= orientation_threshold_rad:
            if streak == 0:
                first_stamp_in_streak = stamp
            streak += 1
            if streak >= min_streak:
                return first_stamp_in_streak
        else:
            streak = 0
            first_stamp_in_streak = None

    return None


def _select_start_time(
    align_to: str,
    command_time: Optional[float],
    planner_ready_time: Optional[float],
    execution_start_time: Optional[float],
    reference_stream_start_time: Optional[float],
    motion_start_time: Optional[float],
    debug_records: Sequence[Dict[str, Any]],
) -> Tuple[float, str]:
    candidates: Dict[str, Optional[float]] = {
        "command": command_time,
        "planner_ready": planner_ready_time,
        "execution": execution_start_time,
        "reference": reference_stream_start_time,
        "motion": motion_start_time,
    }

    preferences: Dict[str, List[str]] = {
        "execution": ["execution", "reference", "motion", "planner_ready", "command"],
        "motion": ["motion", "execution", "reference", "planner_ready", "command"],
        "reference": ["reference", "execution", "motion", "planner_ready", "command"],
        "command": ["command", "planner_ready", "execution", "reference", "motion"],
        "planner_ready": ["planner_ready", "execution", "reference", "motion", "command"],
    }

    for key in preferences[align_to]:
        stamp = candidates.get(key)
        if stamp is not None:
            return float(stamp), key

    if not debug_records:
        raise RuntimeError("no controller_debug records available to determine a start time")

    first_debug = float(debug_records[0].get("payload", {}).get("debug", {}).get("stamp", debug_records[0].get("ros_time", 0.0)))
    return first_debug, "first_debug"


def _build_start_markers(
    session_dir: Path,
    align_to: str,
    position_threshold_m: float,
    orientation_threshold_rad: float,
    min_streak: int,
) -> StartMarkers:
    events = _load_events(session_dir)
    debug_records = _load_shared_controller_debug(session_dir)
    reference_times, _reference_poses = _load_shared_active_reference_poses(session_dir)

    command_time = _find_command_time(events)
    planner_ready_time = _find_planner_ready_time(events)
    execution_start_time = _find_execution_start_time(debug_records, command_time)
    reference_stream_start_time = _find_reference_stream_start_time(reference_times, command_time)
    motion_start_time = _detect_motion_start_time(
        debug_records,
        execution_start_time,
        position_threshold_m=position_threshold_m,
        orientation_threshold_rad=orientation_threshold_rad,
        min_streak=min_streak,
    )
    selected_start_time, selected_start_source = _select_start_time(
        align_to=align_to,
        command_time=command_time,
        planner_ready_time=planner_ready_time,
        execution_start_time=execution_start_time,
        reference_stream_start_time=reference_stream_start_time,
        motion_start_time=motion_start_time,
        debug_records=debug_records,
    )
    return StartMarkers(
        command_time=command_time,
        planner_ready_time=planner_ready_time,
        execution_start_time=execution_start_time,
        reference_stream_start_time=reference_stream_start_time,
        motion_start_time=motion_start_time,
        selected_start_time=selected_start_time,
        selected_start_source=selected_start_source,
        motion_position_threshold_m=position_threshold_m,
        motion_orientation_threshold_rad=orientation_threshold_rad,
        motion_min_streak=min_streak,
    )


def _relative_time(stamp: float, anchor: Optional[float]) -> Optional[float]:
    if anchor is None:
        return None
    return stamp - anchor


def _stringify(value: Any) -> str:
    if value is None:
        return ""
    if isinstance(value, float):
        return f"{value:.9f}"
    return str(value)


def _session_output_dir(session_dir: Path) -> Path:
    return session_dir / "processed"


def _build_clean_rows(
    session_dir: Path,
    markers: StartMarkers,
) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    debug_records = _load_shared_controller_debug(session_dir)
    reference_times, reference_poses = _load_shared_active_reference_poses(session_dir)

    measured_baseline = _build_measured_baseline(debug_records, markers.execution_start_time)
    reference_baseline = _nearest_pose(reference_times, reference_poses, markers.execution_start_time or markers.selected_start_time)
    if reference_baseline is None and reference_poses:
        reference_baseline = reference_poses[0]

    rows: List[Dict[str, Any]] = []
    wrench_source_counts: Dict[str, int] = {}

    for record in debug_records:
        debug = record.get("payload", {}).get("debug", {})
        stamp = float(debug.get("stamp", record.get("ros_time", 0.0)))
        if stamp < markers.selected_start_time:
            continue

        measured_pose = debug.get("measured_pose") if debug.get("has_measured_pose") else None
        reference_pose = debug.get("reference_pose") if debug.get("has_reference_pose") else None
        if reference_pose is None and measured_pose is not None:
            reference_pose = _nearest_pose(reference_times, reference_poses, stamp)

        position_error_xy: Optional[float] = None
        orientation_error_rad: Optional[float] = None
        if debug.get("has_pose_error"):
            position_error = debug.get("position_error", [0.0, 0.0, 0.0])
            position_error_xy = math.sqrt(float(position_error[0]) ** 2 + float(position_error[1]) ** 2)
            orientation_error_rad = float(debug.get("orientation_error_norm", 0.0))
        elif reference_pose is not None and measured_pose is not None:
            position_error_xy = _position_error_xy(reference_pose, measured_pose)
            orientation_error_rad = _quaternion_angle(reference_pose, measured_pose)

        raw_wrench, wrench_source = _resolve_raw_wrench(debug)
        wrench_source_counts[wrench_source] = wrench_source_counts.get(wrench_source, 0) + 1

        measured_position_delta: Optional[float] = None
        measured_orientation_delta: Optional[float] = None
        if measured_baseline is not None and measured_pose is not None:
            measured_position_delta = _position_distance(measured_baseline, measured_pose)
            measured_orientation_delta = _quaternion_angle(measured_baseline, measured_pose)

        reference_position_delta: Optional[float] = None
        reference_orientation_delta: Optional[float] = None
        if reference_baseline is not None and reference_pose is not None:
            reference_position_delta = _position_distance(reference_baseline, reference_pose)
            reference_orientation_delta = _quaternion_angle(reference_baseline, reference_pose)

        row = {
            "time_s": stamp - markers.selected_start_time,
            "time_from_command_s": _relative_time(stamp, markers.command_time),
            "time_from_planner_ready_s": _relative_time(stamp, markers.planner_ready_time),
            "time_from_execution_start_s": _relative_time(stamp, markers.execution_start_time),
            "time_from_reference_start_s": _relative_time(stamp, markers.reference_stream_start_time),
            "time_from_motion_start_s": _relative_time(stamp, markers.motion_start_time),
            "ros_time": stamp,
            "sample_time_from_start_s": float(debug.get("sample_time_from_start", 0.0)),
            "position_error_xy_m": position_error_xy,
            "orientation_error_rad": orientation_error_rad,
            "raw_wrench_abs_fz_N": abs(raw_wrench[2]) if raw_wrench is not None else None,
            "raw_wrench_norm_N": _vector_norm(raw_wrench) if raw_wrench is not None else None,
            "raw_wrench_source": wrench_source,
            "measured_position_delta_m": measured_position_delta,
            "measured_orientation_delta_rad": measured_orientation_delta,
            "reference_position_delta_m": reference_position_delta,
            "reference_orientation_delta_rad": reference_orientation_delta,
            "has_active_point": int(bool(debug.get("has_active_point"))),
            "has_trajectory": int(bool(debug.get("has_trajectory"))),
            "detail": str(debug.get("detail", "")),
        }
        rows.append(row)

    rows.sort(key=lambda row: float(row["time_s"]))
    best_wrench_source = max(wrench_source_counts.items(), key=lambda item: item[1])[0] if wrench_source_counts else "unavailable"
    extras = {
        "wrench_source": best_wrench_source,
        "measured_baseline_pose": measured_baseline,
        "reference_baseline_pose": reference_baseline,
        "row_count": len(rows),
    }
    return rows, extras


def _write_csv(path: Path, rows: Sequence[Dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        raise RuntimeError(f"no cleaned rows to write for {path}")

    fieldnames = list(rows[0].keys())
    with path.open("w", encoding="utf-8", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: _stringify(value) for key, value in row.items()})


def _write_json(path: Path, payload: Dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def _resolve_sessions(args_sessions: Sequence[str]) -> List[Path]:
    if args_sessions:
        return [Path(item).resolve() for item in args_sessions]
    resolved = [path.resolve() for path in DEFAULT_COMPARE_SESSIONS if path.exists()]
    if resolved:
        return resolved
    raise FileNotFoundError("no session paths provided and default closed-loop latest sessions were not found")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Clean experiment time series, detect command / execution / motion start markers, "
            "and export aligned CSV files for publication-grade plotting."
        )
    )
    parser.add_argument(
        "sessions",
        nargs="*",
        help=(
            "Experiment session directories. If omitted, the script processes the latest "
            "closed/imp_decoupled and closed/hqp_se3 sessions when available."
        ),
    )
    parser.add_argument(
        "--align-to",
        choices=["execution", "motion", "reference", "planner_ready", "command"],
        default="execution",
        help="Which anchor defines t=0 and the clipping point of the cleaned CSV.",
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
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    session_dirs = _resolve_sessions(args.sessions)
    position_threshold_m = max(0.0, float(args.motion_position_threshold_mm)) / 1000.0
    orientation_threshold_rad = math.radians(max(0.0, float(args.motion_orientation_threshold_deg)))
    motion_min_streak = max(1, int(args.motion_min_streak))

    summary_payload = {
        "align_to": args.align_to,
        "motion_position_threshold_m": position_threshold_m,
        "motion_orientation_threshold_rad": orientation_threshold_rad,
        "motion_min_streak": motion_min_streak,
        "sessions": [],
    }

    for session_dir in session_dirs:
        label = _resolve_label(session_dir)
        markers = _build_start_markers(
            session_dir=session_dir,
            align_to=args.align_to,
            position_threshold_m=position_threshold_m,
            orientation_threshold_rad=orientation_threshold_rad,
            min_streak=motion_min_streak,
        )
        rows, extras = _build_clean_rows(session_dir, markers)

        output_dir = _session_output_dir(session_dir)
        csv_path = output_dir / f"cleaned_series_{args.align_to}.csv"
        summary_path = output_dir / f"cleaning_summary_{args.align_to}.json"

        session_summary = {
            "label": label,
            "session_dir": str(session_dir),
            "csv_path": str(csv_path),
            "summary_path": str(summary_path),
            "wrench_source": extras["wrench_source"],
            "row_count": extras["row_count"],
            "start_markers": asdict(markers),
            "motion_delay_from_execution_s": (
                None
                if markers.motion_start_time is None or markers.execution_start_time is None
                else markers.motion_start_time - markers.execution_start_time
            ),
        }

        _write_csv(csv_path, rows)
        _write_json(summary_path, session_summary)

        summary_payload["sessions"].append(session_summary)
        print(f"[clean_experiment_series] {label}: wrote {len(rows)} rows to {csv_path}")
        print(
            "[clean_experiment_series] "
            f"{label}: command={markers.command_time}, planner_ready={markers.planner_ready_time}, "
            f"execution={markers.execution_start_time}, motion={markers.motion_start_time}, "
            f"selected={markers.selected_start_time} ({markers.selected_start_source})"
        )

    combined_summary_path = SUMMARY_ROOT / f"alignment_summary_{args.align_to}.json"
    _write_json(combined_summary_path, summary_payload)
    print(f"[clean_experiment_series] wrote combined summary to {combined_summary_path}")


if __name__ == "__main__":
    main()
