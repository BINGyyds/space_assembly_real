#!/usr/bin/env python3
"""Collect online observations for offline registration comparisons.

Each trial explores once around the taught target from the partially inserted
start, saves observations without loading a model or solving, and retracts. Rounds run
all cases of the interface's bias set in order; a failed, timed-out or
interrupted trial stops the batch, and resume_dir:= continues the same plan.

  tools/run_test.sh test:=registration rounds:=5 [cases:=H01,H07] [dry_run:=true]
  tools/run_test.sh test:=registration resume_dir:=<suite>
"""

import csv
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import threading
import time

import numpy as np

import run_target_matrix as matrix

VARIANT = "registration"
DEFAULTS = dict(test="registration", rounds="5", cases="", dry_run="false", confirm="true",
                output_root=str(matrix.DEFAULT_OUTPUT_ROOT), trial_timeout="180", inter_trial_delay="3",
                resume_dir="")
FIELDS = ["round", "case", "status", "terminal_phase", "run_directory", "detail"]


def parse(arguments):
    options = dict(DEFAULTS)
    for argument in arguments:
        key, _, value = argument.partition(":=")
        if key not in DEFAULTS:
            raise ValueError(f"未知参数 {key}；可用：{', '.join(DEFAULTS)}")
        options[key] = value
    return options


def plan_for(options, config):
    benchmark = config["benchmark"]
    bias_set = benchmark["default_bias_set"]
    profiles = benchmark["bias_sets"][bias_set]["bias_profiles"]
    zero = benchmark["bias_sets"][bias_set]["default_bias_id"]
    cases = [c for c in options["cases"].split(",") if c] or [c for c in profiles if c != zero]
    unknown = [c for c in cases if c not in profiles]
    if unknown:
        raise ValueError(f"{bias_set} 中没有工况 {', '.join(unknown)}")
    rounds = int(options["rounds"])
    if rounds < 1:
        raise ValueError("rounds 至少为 1")
    return dict(interface=config["interface"], bias_set=bias_set,
                trials=[[r, c] for r in range(1, rounds + 1) for c in cases])


def pose_error(truth, estimate):
    rotation = truth[:3, :3].T @ estimate[:3, :3]
    angle = math.acos(max(-1.0, min(1.0, 0.5 * (np.trace(rotation) - 1.0))))
    return 1000.0 * float(np.linalg.norm(estimate[:3, 3] - truth[:3, 3])), math.degrees(angle)


def write_summary(suite, rows):
    """Errors of the prior, PCF and CMR targets against the taught target."""
    records = []
    for row in rows:
        if row["status"] != "completed":
            continue
        metadata = matrix.read_flat_yaml(Path(row["run_directory"]) / "online_contact_points_metadata.yaml")
        if not metadata.get("registration_performed", False):
            records.append(dict(round=row["round"], case=row["case"],
                                observations=metadata.get("registration_processed_observations"),
                                quality_warning=metadata.get("registration_error", ""),
                                run_directory=row["run_directory"]))
            continue
        matrices = {}
        for name, key in (("taught", "taught_target_base_row_major"),
                          ("prior", "registration_prior_base_target_row_major"),
                          ("pcf", "registration_pcf_target_row_major"),
                          ("cmr", "registration_cmr_target_row_major")):
            matrices[name] = np.array(metadata[key], float).reshape(4, 4)
        record = dict(round=row["round"], case=row["case"],
                      observations=metadata.get("registration_processed_observations"),
                      run_directory=row["run_directory"])
        for name in ("prior", "pcf", "cmr"):
            record[f"{name}_position_mm"], record[f"{name}_angle_deg"] = pose_error(matrices["taught"], matrices[name])
        records.append(record)
    if not records:
        return
    fields = list(dict.fromkeys(key for record in records for key in record))
    with (suite / "registration_summary.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(records)
    print(f"汇总 {len(records)} 次（{suite / 'registration_summary.csv'}）：")
    for name in ("prior", "pcf", "cmr"):
        solved = [r for r in records if f"{name}_position_mm" in r]
        if not solved:
            continue
        position = np.array([r[f"{name}_position_mm"] for r in solved])
        angle = np.array([r[f"{name}_angle_deg"] for r in solved])
        print(f"  {name:5s} 位置 均值 {position.mean():.3f} / 中位 {np.median(position):.3f} mm；"
              f"姿态 均值 {angle.mean():.3f} / 中位 {np.median(angle):.3f} deg")


def run_trial(suite, interface, bias_set, case, monitor, interrupted, timeout):
    """Returns (status, terminal_phase, run_directory, detail)."""
    log_path = suite / "logs" / f"{case}_{int(time.time())}.log"
    status, terminal, detail = "process_error", "", ""
    monitor.begin()
    started = time.monotonic()
    with log_path.open("w", encoding="utf-8") as log:
        process = subprocess.Popen(
            [str(matrix.SCRIPT_DIRECTORY / "run_experiment.sh"), f"interface:={interface}",
             f"experiment_variant:={VARIANT}", f"bias_set:={bias_set}", f"bias_id:={case}",
             f"recording_output_root:={suite / 'runs'}"],
            cwd=str(matrix.WORKSPACE), stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            while True:
                snapshot = monitor.snapshot()
                if interrupted.is_set():
                    status, detail = "interrupted", "用户中断"
                    break
                if snapshot["terminal_phase"]:
                    terminal = snapshot["terminal_phase"]
                    status = "completed" if terminal == "prepared" else "failed"
                    deadline = time.monotonic() + 10.0
                    while status == "completed":
                        directory = monitor.snapshot()["output_directory"]
                        marker = Path(directory) / "recording_complete.yaml" if directory else None
                        if marker is not None and marker.is_file():
                            if matrix.read_flat_yaml(marker).get("status") != "complete":
                                status, detail = "incomplete", "记录器未正常完成"
                            break
                        if time.monotonic() >= deadline:
                            status, detail = "incomplete", "等待记录完成标记超时"
                            break
                        time.sleep(0.05)
                    break
                if process.poll() is not None:
                    detail = f"实验进程在终态前退出（{process.returncode}）"
                    break
                if time.monotonic() - started >= timeout:
                    status, detail = "timeout", f"超过单次上限 {timeout:.0f} s"
                    break
                time.sleep(0.1)
        finally:
            matrix.stop_process(process, cancel=status != "completed")
            directory = monitor.snapshot()["output_directory"] or ""
            monitor.end()
    return status, terminal, directory, detail


def main(arguments):
    try:
        options = parse(arguments)
        resume = Path(options["resume_dir"]) if options["resume_dir"] else None
        if resume:
            plan = json.loads((resume / "plan.json").read_text(encoding="utf-8"))
            trials = resume / "trials.csv"
            rows = []
            if trials.is_file():
                with trials.open(newline="", encoding="utf-8") as stream:
                    rows = list(csv.DictReader(stream))
        else:
            plan = plan_for(options, matrix.repository_experiment_config())
            rows = []
    except (OSError, ValueError, KeyError) as error:
        print(f"错误：{error}", file=sys.stderr)
        return 2
    done = {(int(r["round"]), r["case"]) for r in rows if r["status"] == "completed"}
    pending = [t for t in plan["trials"] if tuple(t) not in done]
    print(f"纯采集（不执行配准）：接口 {plan['interface']}，{plan['bias_set']}，待执行 {len(pending)}/{len(plan['trials'])} 次")
    if pending:
        print("  " + "，".join(f"轮{r} {c}" for r, c in pending[:12]) + (" …" if len(pending) > 12 else ""))
    if matrix.parse_bool(options["dry_run"]) or not pending:
        return 0

    import rospy
    rospy.init_node("registration_runner", anonymous=True, disable_signals=True)
    matrix.preflight()
    if matrix.active_interface() != plan["interface"]:
        raise RuntimeError(f"控制栈运行的接口为 {matrix.active_interface()}，计划为 {plan['interface']}")
    if matrix.parse_bool(options["confirm"]) and input("确认现场监护与急停就绪，输入 RUN 开始：").strip() != "RUN":
        print("已取消")
        return 0
    if resume:
        suite = resume
    else:
        root = Path(options["output_root"])
        suite = root / f"{matrix.timestamp()}_registration_{plan['interface']}"
        (suite / "runs").mkdir(parents=True)
        (suite / "logs").mkdir()
        config = matrix.WORKSPACE / "src/space_assembly_bringup/config"
        snapshot = suite / "config_snapshot"
        snapshot.mkdir()
        for name in ("robot.yaml", "experiment.yaml", "control.yaml"):
            shutil.copy2(str(config / name), str(snapshot / name))
        shutil.copytree(str(config / "interfaces" / plan["interface"]), str(snapshot / "interfaces" / plan["interface"]))
        matrix.atomic_write_text(suite / "plan.json", json.dumps(plan, indent=1) + "\n")

    interrupted = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: interrupted.set())
    signal.signal(signal.SIGTERM, lambda *_: interrupted.set())
    monitor = matrix.RunMonitor(suite / "runs")
    exit_code = 0
    for index, (round_index, case) in enumerate(pending):
        if index:
            time.sleep(float(options["inter_trial_delay"]))
        matrix.preflight()
        print(f"[{index + 1}/{len(pending)}] 轮{round_index} {case}", flush=True)
        status, terminal, directory, detail = run_trial(suite, plan["interface"], plan["bias_set"], case, monitor,
                                                        interrupted, float(options["trial_timeout"]))
        rows.append(dict(round=round_index, case=case, status=status, terminal_phase=terminal,
                         run_directory=directory, detail=detail))
        with (suite / "trials.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(rows)
        if status != "completed":
            print(f"  {status}：{detail or terminal}；批次停止。续跑：tools/run_test.sh test:=registration "
                  f"resume_dir:={suite}", file=sys.stderr)
            exit_code = 130 if status == "interrupted" else 6
            break
    write_summary(suite, rows)
    return exit_code


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
