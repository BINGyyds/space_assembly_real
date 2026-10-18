#!/usr/bin/env python3
"""Exploration trials of an auxiliary interface, aligned with the simulation registration inputs.

Each trial starts from the partially inserted state on the taught axis, explores
once with the spiral phase, three rotation phases and radius scale that the
simulation collector draws from the trial's seed, records the observations and
retracts. Trial ids and seeds are those of the simulation manifest
(registration_trials in the interface overlay). A failed, timed-out or
interrupted trial stops the batch, and resume_dir:= continues the same plan.
PCF and CMR are compared offline in the simulation repository
(scripts/interfaces/import_hardware.py online, scripts/replay_interface_local.py).

  tools/run_test.sh test:=registration [trials:=H01_r1,H02_r3] [dry_run:=true]
  tools/run_test.sh test:=registration resume_dir:=<suite>
"""

import csv
import json
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import threading
import time

from run_offline_collection import episode_parameters
import run_target_matrix as matrix

VARIANT = "registration"
DEFAULTS = dict(test="registration", trials="", dry_run="false", confirm="true",
                output_root=str(matrix.DEFAULT_OUTPUT_ROOT), trial_timeout="180", inter_trial_delay="3",
                resume_dir="")
FIELDS = ["id", "seed", "status", "terminal_phase", "observations", "run_directory", "detail"]


def parse(arguments):
    options = dict(DEFAULTS)
    for argument in arguments:
        key, _, value = argument.partition(":=")
        if key not in DEFAULTS:
            raise ValueError(f"未知参数 {key}；可用：{', '.join(DEFAULTS)}")
        options[key] = value
    return options


def plan_for(options, config):
    section = config.get("registration_trials")
    if section is None:
        raise ValueError(f"接口 {config['interface']} 没有 registration_trials，配准探索只用于六边形和十字接口")
    seeds = {trial: section["seed_base"] + index for index, trial in enumerate(section["ids"])}
    chosen = [t for t in options["trials"].split(",") if t] or list(seeds)
    unknown = [t for t in chosen if t not in seeds]
    if unknown:
        raise ValueError(f"registration_trials 中没有试验 {', '.join(unknown)}")
    return dict(interface=config["interface"], bias_set=config["benchmark"]["default_bias_set"],
                trials=[dict(id=t, seed=seeds[t], exploration=episode_parameters(seeds[t])) for t in chosen])


def write_summary(suite, rows):
    completed = [r for r in rows if r["status"] == "completed"]
    if not completed:
        return
    counts = [int(r["observations"]) for r in completed]
    print(f"完成 {len(completed)} 次，观测数 最少 {min(counts)} / 中位 {sorted(counts)[len(counts) // 2]} / 最多 {max(counts)}。")
    print("全部完成后在仿真仓库打包并回放：\n"
          f"  python scripts/interfaces/import_hardware.py online --suite {suite} --output <inputs>\n"
          "  python scripts/replay_interface_local.py --model <模型> --data <inputs> --output <结果>")


def run_trial(suite, plan, trial, monitor, interrupted, timeout):
    """Returns (status, terminal_phase, run_directory, detail)."""
    log_path = suite / "logs" / f"{trial['id'].replace('/', '_')}_{int(time.time())}.log"
    status, terminal, detail = "process_error", "", ""
    monitor.begin()
    started = time.monotonic()
    with log_path.open("w", encoding="utf-8") as log:
        process = subprocess.Popen(
            [str(matrix.SCRIPT_DIRECTORY / "run_experiment.sh"), f"interface:={plan['interface']}",
             f"experiment_variant:={VARIANT}", f"bias_set:={plan['bias_set']}",
             "exploration_parameters:=[" + ",".join(repr(v) for v in trial["exploration"]) + "]",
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
    done = {r["id"] for r in rows if r["status"] == "completed"}
    pending = [t for t in plan["trials"] if t["id"] not in done]
    print(f"配准探索：接口 {plan['interface']}，待执行 {len(pending)}/{len(plan['trials'])} 次")
    if pending:
        print("  " + "，".join(t["id"] for t in pending[:12]) + (" …" if len(pending) > 12 else ""))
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
    for index, trial in enumerate(pending):
        if index:
            time.sleep(float(options["inter_trial_delay"]))
        matrix.preflight()
        print(f"[{index + 1}/{len(pending)}] {trial['id']}（种子 {trial['seed']}）", flush=True)
        status, terminal, directory, detail = run_trial(suite, plan, trial, monitor, interrupted,
                                                        float(options["trial_timeout"]))
        observations = ""
        if status == "completed":
            metadata = matrix.read_flat_yaml(Path(directory) / "online_contact_points_metadata.yaml")
            observations = metadata.get("registration_processed_observations", "")
        rows.append(dict(id=trial["id"], seed=trial["seed"], status=status, terminal_phase=terminal,
                         observations=observations, run_directory=directory, detail=detail))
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
