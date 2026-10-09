#!/usr/bin/env python3
"""默认顺序运行论文的 B01--B12（显式 B00 调试及旧批次续跑仍支持），并把每轮结果归档到同一个批次目录。"""

import ast
import csv
import datetime as dt
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import shlex
import signal
import subprocess
import sys
import threading
import time
sys.path.insert(0, str(Path(__file__).resolve().parent))
import interface_metrics


VARIANT_ORDER = ("compliance", "pcf_compliance", "rac_only", "pcf_rac")
CAMERA_SCALES = (0.75, 1.25, 1.5, 1.75, 2.0)
ACTIVE_CAPTURE_PROTOCOL = "preapproach_fixed_18s_execute_2s_hold_v6"
# Retain historical deadlines when replaying archived trials.
PREAPPROACH_EXECUTION_DURATIONS = {
    "preapproach_fixed_13s_execute_2s_hold_v5": 13.0,
    ACTIVE_CAPTURE_PROTOCOL: 18.0,
}
VALID_VARIANTS = {
    "compliance",
    "pcf_compliance",
    "rac_only",
    "pcf_rac",
    "cmr_rac",
}
BIAS_IDS = [f"B{index:02d}" for index in range(13)]
NONTERMINAL_PHASES = {
    "waiting",
    "reset_retract",
    "approach",
    "contact_probe",
    "explore",
    "register",
    "pre_capture_align",
    "direct_insert",
    "wrench_guide",
}
TERMINAL_PHASES = {"hold", "failed", "prepared"}
DEFAULT_OUTPUT_ROOT = Path("/home/developer/catkin_ws/output/test")
WORKSPACE = Path("/home/developer/catkin_ws")
SCRIPT_DIRECTORY = Path(__file__).resolve().parent


def parse_bool(value):
    normalized = value.strip().lower()
    if normalized in {"true", "1", "yes"}:
        return True
    if normalized in {"false", "0", "no"}:
        return False
    raise ValueError(f"布尔值必须为 true 或 false，收到：{value}")


def parse_arguments(arguments):
    values = {
        "experiment_variant": "",
        "test": "matrix",
        "rounds": "1",
        "resume_round": "1",
        "resume_method": "",
        "resume_bias": "",
        "resume_scale": "",
        "start_bias": "B01",
        "end_bias": "B12",
        "trial_timeout": "150",
        "post_terminal_duration": "2.2",
        "inter_trial_delay": "2.0",
        "batch_output_root": str(DEFAULT_OUTPUT_ROOT),
        "confirm": "true",
        "dry_run": "false",
        "contact_field_python": os.environ.get("CONTACT_FIELD_PYTHON", "/opt/contact_field_env/bin/python"),
        "contact_field_backend_root": "",

    }
    allowed = set(values)
    seen = set()
    for argument in arguments:
        if ":=" not in argument:
            raise ValueError(f"参数必须使用 key:=value 格式：{argument}")
        key, value = argument.split(":=", 1)
        if key not in allowed:
            raise ValueError(f"未知参数：{key}")
        if key in seen:
            raise ValueError(f"参数只能指定一次：{key}")
        seen.add(key)
        values[key] = value

    scenario = values['test']
    if scenario not in {'matrix','camera','camera_scale'}:
        raise ValueError('test 必须是 matrix、camera 或 camera_scale')
    rounds = int(values['rounds'])
    if not 1 <= rounds <= 5:
        raise ValueError('rounds 必须是 1--5 的整数')
    if scenario != 'matrix' and ('start_bias' in seen or 'end_bias' in seen):
        raise ValueError('camera 测试不使用 start_bias/end_bias')
    resume_round = int(values['resume_round'])
    if not 1 <= resume_round <= rounds:
        raise ValueError('resume_round 必须在 1 到 rounds 之间；rounds 是原计划总轮数')
    resume_method = values['resume_method']
    if resume_method and resume_method not in VALID_VARIANTS:
        raise ValueError('resume_method 必须是四种正式方法之一')
    resume_bias = values['resume_bias']
    if resume_bias and (scenario != 'matrix' or resume_bias not in BIAS_IDS):
        raise ValueError('resume_bias 仅用于 matrix，取 B00--B12')
    resume_scale = float(values['resume_scale']) if values['resume_scale'] else None
    if resume_scale is not None and (scenario != 'camera_scale' or resume_scale not in CAMERA_SCALES):
        raise ValueError('resume_scale 仅用于 camera_scale，取 ' + '、'.join(f'{s:g}' for s in CAMERA_SCALES))
    variant = values["experiment_variant"] or 'all'

    if variant not in VALID_VARIANTS and variant != "all":
        raise ValueError(
            "experiment_variant 必须是 compliance、"
            "pcf_compliance、rac_only、cmr_rac（共享矩阵）或 pcf_rac / all"
        )
    if values["start_bias"] not in BIAS_IDS or values["end_bias"] not in BIAS_IDS:
        raise ValueError("start_bias/end_bias 只允许 B00--B12")
    start_index = BIAS_IDS.index(values["start_bias"])
    end_index = BIAS_IDS.index(values["end_bias"])
    if start_index > end_index:
        raise ValueError("start_bias 不能晚于 end_bias")

    field = variant != "compliance"
    controller = "registration_anchor" if variant in {"rac_only","cmr_rac","pcf_rac"} else "none"
    research_arguments = []
    if field:
        research_arguments += ["contact_field_python:=" + values["contact_field_python"]]
        if values["contact_field_backend_root"]:
            research_arguments.append("contact_field_backend_root:=" + values["contact_field_backend_root"])
    run_suffix = ""
    trial_timeout = float(values["trial_timeout"])
    post_terminal_duration = float(values["post_terminal_duration"])
    inter_trial_delay = float(values["inter_trial_delay"])
    if not 30.0 <= trial_timeout <= 600.0:
        raise ValueError("trial_timeout 必须在 30--600 s")
    if not 2.2 <= post_terminal_duration <= 10.0:
        raise ValueError("post_terminal_duration 必须在 2.2--10 s（覆盖两秒保持评价窗）")
    if not 1.0 <= inter_trial_delay <= 30.0:
        raise ValueError("inter_trial_delay 必须在 1--30 s")
    output_root = Path(values["batch_output_root"])
    if not output_root.is_absolute():
        raise ValueError("batch_output_root 必须是绝对路径")
    return {
        "variant": variant,
        "scenario": scenario,
        "rounds": rounds,
        "resume_round": resume_round,
        "resume_method": resume_method,
        "resume_bias": resume_bias,
        "resume_scale": resume_scale,
        "bias_set": "target_matrix" if scenario == "matrix" else "camera_conjugated",
        "camera_scale": 1.0,
        "research_arguments": research_arguments,
        "run_suffix": run_suffix,
        "contact_field_k60": field,
        "capture_controller": controller,
        "capture_protocol": ACTIVE_CAPTURE_PROTOCOL,

        "bias_ids": BIAS_IDS[start_index : end_index + 1] if scenario == "matrix" else [""],
        "trial_timeout": trial_timeout,
        "post_terminal_duration": post_terminal_duration,
        "inter_trial_delay": inter_trial_delay,
        "output_root": output_root,
        "confirm": parse_bool(values["confirm"]),
        "dry_run": parse_bool(values["dry_run"]),
    }


def timestamp():
    return dt.datetime.now().astimezone().strftime("%Y%m%d_%H%M%S")


def iso_now():
    return dt.datetime.now().astimezone().isoformat(timespec="seconds")


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def atomic_write_text(path, content):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(content, encoding="utf-8")
    os.replace(str(temporary), str(path))


def create_batch_directory(options):
    root = options["output_root"]
    root.mkdir(parents=True, exist_ok=True)
    base_name = f"{timestamp()}_{options['variant']}{options['run_suffix']}_{options['scenario']}_round{options.get('round',1):02d}_scale{options['camera_scale']:g}_batch"
    batch = root / base_name
    suffix = 1
    while batch.exists():
        batch = root / f"{base_name}_{suffix:02d}"
        suffix += 1
    (batch / "runs").mkdir(parents=True)
    (batch / "logs").mkdir()
    snapshot = batch / "config_snapshot"
    snapshot.mkdir()

    config_paths = [
        WORKSPACE / "src/space_assembly_bringup/config/experiment.yaml",
        WORKSPACE / "src/space_assembly_bringup/config/control.yaml",
        WORKSPACE / "src/space_assembly_bringup/config/robot.yaml",
    ]
    hashes = {}
    for source in config_paths:
        if source.is_file():
            destination = snapshot / source.name
            shutil.copy2(str(source), str(destination))
            hashes[source.name] = sha256(source)

    manifold = WORKSPACE / "src/space_assembly_estimation/lib/offline_data.csv"
    manifold_hash = ("not_loaded_precomputed_capture" if options.get("precomputed_capture_path")
                     else sha256(manifold) if manifold.is_file() else "unavailable")
    metadata = [
        "schema_version: 1",
        f"created_at: {json.dumps(iso_now())}",
        f"experiment_variant: {options['variant']}",
        "research_arguments: " + json.dumps(options["research_arguments"]),
        "capture_controller: " + options["capture_controller"],
        "capture_protocol: " + options["capture_protocol"],
        f"bias_set: {options['bias_set']}",
        f"test: {options['scenario']}",
        f"round: {options.get('round',1)}",
        f"camera_bias_scale: {options['camera_scale']}",
        "bias_ids: " + json.dumps(options["bias_ids"]),
        f"trial_timeout_s: {options['trial_timeout']}",
        f"post_terminal_duration_s: {options['post_terminal_duration']}",
        f"inter_trial_delay_s: {options['inter_trial_delay']}",
        "terminal_policy: stop_batch_on_failed_timeout_or_process_error",
        "accuracy_policy: terminal_hold_is_not_an_accuracy_result",
        f"manifold_sha256: {manifold_hash}",
        "config_sha256:",
    ]
    if options.get('precomputed_capture_path'):
        # Keep these scalar fields before the nested config_sha256 mapping.
        metadata[-1:-1] = [
            'registration_source: precomputed',
            'registration_model_id: hardware_b07_add157_20000_unbalanced',
            'precomputed_capture_block: ' + options['precomputed_capture_block'],
            'precomputed_input_sha256: ' + sha256(Path(options['precomputed_capture_path'])),
        ]
    for name, digest in sorted(hashes.items()):
        metadata.append(f"  {name}: {digest}")
    atomic_write_text(batch / "batch_metadata.yaml", "\n".join(metadata) + "\n")
    return batch


class RunMonitor:
    def __init__(self, runs_root):
        import rospy
        from std_msgs.msg import String

        self._lock = threading.Lock()
        self._runs_root = os.path.realpath(str(runs_root))
        self._active = False
        self._saw_nonterminal = False
        self._terminal_phase = None
        self._last_phase = None
        self._output_directory = None
        self._phase_subscriber = rospy.Subscriber(
            "/space_assembly/estimation/state", String, self._phase_callback,
            queue_size=10,
        )
        self._output_subscriber = rospy.Subscriber(
            "/space_assembly/data/trajectory_tracking_output_directory",
            String,
            self._output_callback,
            queue_size=10,
        )

    def begin(self):
        with self._lock:
            self._active = True
            self._saw_nonterminal = False
            self._terminal_phase = None
            self._last_phase = None
            self._output_directory = None

    def end(self):
        with self._lock:
            self._active = False

    def _phase_callback(self, message):
        phase = message.data.strip()
        should_print = False
        with self._lock:
            if not self._active:
                return
            if phase in NONTERMINAL_PHASES:
                self._saw_nonterminal = True
            if phase in TERMINAL_PHASES and self._saw_nonterminal:
                self._terminal_phase = phase
            if phase != self._last_phase:
                self._last_phase = phase
                should_print = True
        if should_print:
            print(f"    阶段：{phase}", flush=True)

    def _output_callback(self, message):
        candidate = os.path.realpath(message.data.strip())
        with self._lock:
            if not self._active:
                return
            try:
                contained = os.path.commonpath([candidate, self._runs_root]) == self._runs_root
            except ValueError:
                contained = False
            if contained:
                self._output_directory = candidate

    def snapshot(self):
        with self._lock:
            return {
                "terminal_phase": self._terminal_phase,
                "output_directory": self._output_directory,
            }


def validate_active_protocol(active, expected):
    # The control stack loads YAML once. Editing the file does not update ROS.
    for key in ('benchmark', 'online_contact_manifold'):
        if active is None or active.get(key) != expected.get(key):
            raise RuntimeError(f"运行中的 {key} 配置与仓库不一致；请结束当前实验并重启终端3控制栈后再运行")


def print_active_protocol(config):
    camera = config['benchmark']['bias_sets']['camera_conjugated']
    online = config['online_contact_manifold']
    gains = online['wrench_guided']
    print(f"  相机基准：距离 {camera['camera']['distance_m']:g} m，平移(m) {camera['bias']['translation_camera']}，XYZ RPY(°) {camera['bias']['rpy_camera_deg']}")
    print(f"  RAC增益：{gains['force_velocity_gain'] + gains['moment_velocity_gain']}；探索 {online['common']['observation_duration']:g} s（Compliance除外）")
    execute = online["common"]["capture_execution_duration"]
    print(f"  捕获：共同先验上方30 mm出发计时；5 s名义运动，接触即调整、最晚5 s启动；{execute:g} s冻结＋2 s保持；RMS窗口{execute:g}–{execute + 2:g} s")


def preflight():
    import rosnode
    import rospy
    from controller_manager_msgs.srv import ListControllers
    from franka_msgs.msg import FrankaState
    from space_assembly_msgs.msg import FtWrenchStamped, PlannerStatus
    from space_assembly_msgs.srv import HardwareSafetyStatus

    import yaml
    expected = yaml.safe_load((WORKSPACE / 'src/space_assembly_bringup/config/experiment.yaml').read_text())
    validate_active_protocol(rospy.get_param('/space_assembly/config/experiment', None), expected)

    active_nodes = set(rosnode.get_node_names())
    forbidden = {
        "/contact_manifold_task",
        "/trajectory_tracking_recorder",
        "/contact_detector",
        "/planner_command_sender",
    }
    conflicts = sorted(active_nodes & forbidden)
    if conflicts:
        raise RuntimeError("以下单次实验节点仍在运行：" + ", ".join(conflicts))

    rospy.wait_for_message(
        "/franka_state_controller/franka_states", FrankaState, timeout=5.0
    )
    rospy.wait_for_message(
        "/space_assembly/ft_sensor/contact_wrench", FtWrenchStamped, timeout=5.0
    )
    rospy.wait_for_message(
        "/space_assembly/planner/status", PlannerStatus, timeout=5.0
    )

    rospy.wait_for_service("/space_assembly/hardware/safety_status", timeout=5.0)
    hardware = rospy.ServiceProxy(
        "/space_assembly/hardware/safety_status", HardwareSafetyStatus
    )()
    if not hardware.ready:
        raise RuntimeError("硬件 ready 检查失败：" + hardware.detail)

    rospy.wait_for_service("/controller_manager/list_controllers", timeout=5.0)
    controllers = rospy.ServiceProxy(
        "/controller_manager/list_controllers", ListControllers
    )()
    running = {
        controller.name
        for controller in controllers.controller
        if controller.state == "running"
    }
    if "space_assembly_controller" not in running:
        raise RuntimeError("space_assembly_controller 未处于 running 状态")


def publish_cancel():
    try:
        subprocess.run(
            [
                "rostopic",
                "pub",
                "-1",
                "/space_assembly/control/cancel",
                "std_msgs/Empty",
                "{}",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=2.0,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        pass


def stop_process(process, cancel):
    if process.poll() is not None:
        return process.returncode, False
    if cancel:
        publish_cancel()
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        return process.poll(), False
    try:
        return process.wait(timeout=15.0), False
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            return process.wait(timeout=5.0), True
        except subprocess.TimeoutExpired:
            publish_cancel()
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            return process.wait(timeout=5.0), True


def find_run_directory(runs_root, variant, bias_id, observed, earliest_mtime, run_suffix="", bias_set="target_matrix", camera_scale=1.0):
    run_id = f"{variant}_{bias_set}" + (f"_{bias_id}" if bias_id else "")
    expected_suffix = "_" + run_id + run_suffix

    def matches(path):
        try:
            correct_parent = path.resolve().parent == runs_root.resolve()
            recent = path.stat().st_mtime >= earliest_mtime - 1.0
        except OSError:
            return False
        if not path.is_dir() or not correct_parent or not recent:
            return False
        if not path.name.endswith(expected_suffix):
            return False
        metadata = read_flat_yaml(path / "metadata.yaml")
        return (
            metadata.get("experiment_variant") == variant
            and metadata.get("bias_set") == bias_set
            and metadata.get("bias_id") == bias_id
            and (bias_set == "target_matrix" or metadata.get("camera_bias_scale") == camera_scale)
        )

    if observed:
        path = Path(observed)
        if matches(path):
            return path
    candidates = [
        path
        for path in runs_root.iterdir()
        if matches(path)
    ]
    return max(candidates, key=lambda path: path.stat().st_mtime) if candidates else None


def validate_run_files(run_directory, variant, options=None):
    common = {
        "actual_trajectory.csv",
        "aligned_attachment_pose.csv",
        "contact_wrench.csv",
        "desired_trajectory.csv",
        "metadata.yaml",
    }
    if variant in VALID_VARIANTS:
        common.update(
            {
                "online_contact_points_metadata.yaml",
                "online_spiral_contact_data.csv",
                "registration_used_observations.csv",
                "task_events.csv",
                "trajectory_segments.csv",
            }
        )

    def has_payload(path):
        if not path.is_file() or path.stat().st_size == 0:
            return False
        if path.suffix != ".csv":
            return True
        with path.open(encoding="utf-8", errors="replace") as stream:
            return bool(stream.readline()) and bool(stream.readline())

    def exists_nonempty(path):
        return path.is_file() and path.stat().st_size > 0

    header_only_allowed = (
        {"online_spiral_contact_data.csv", "registration_used_observations.csv"}
        if variant == "compliance" or (options and options.get("precomputed_capture_path"))
        else {"online_spiral_contact_data.csv"} if options and options.get("shared_probe_mode") == "reuse"
        else set()
    )
    problems = sorted(
        name
        for name in common
        if not (
            exists_nonempty(run_directory / name)
            if name in header_only_allowed
            else has_payload(run_directory / name)
        )
    )
    if options and options.get("capture_protocol"):
        md = read_flat_yaml(run_directory / "online_contact_points_metadata.yaml")
        if md.get("capture_protocol") != options["capture_protocol"]:
            problems.append("online_contact_points_metadata.yaml(wrong_capture_protocol_rebuild_required)")
    if options and (options.get("contact_field_k60") or options.get("precomputed_capture_path")):
        md = read_flat_yaml(run_directory / "online_contact_points_metadata.yaml")
        expected_backend = ("symmetric_cmr_nearest_group6_single60" if variant == "cmr_rac"
            else "none_prior_information_k60" if variant == "rac_only" else "contact_field_k60")
        # Fixed replay does not activate the online worker; older PCF nodes retain
        # the local_normal backend label. Verify the actual frozen solver below.
        replay_backend = (options.get('precomputed_capture_path') and variant == 'pcf_rac'
            and md.get('registration_source') == 'precomputed'
            and md.get('registration_backend') == 'local_normal'
            and md.get('registration_method') == expected_backend)
        if md.get("registration_backend") != expected_backend and not replay_backend:
            problems.append("online_contact_points_metadata.yaml(wrong_registration_backend)")
        if md.get("capture_controller") != options["capture_controller"] and variant in {"rac_only", "cmr_rac", "pcf_rac"}:
            problems.append("online_contact_points_metadata.yaml(wrong_capture_controller)")
        if options["capture_controller"] == "registration_anchor":
            if md.get("capture_anchor_model") != "registration_shaped_damping_v1":
                problems.append("online_contact_points_metadata.yaml(expected_shaped_damping_rebuild_estimation)")
            try:
                relaxation = float(md.get("capture_shape_time_s", "nan"))
            except (TypeError, ValueError):
                relaxation = math.nan
            if not math.isfinite(relaxation) or relaxation <= 0.:
                problems.append("online_contact_points_metadata.yaml(invalid_capture_shape_time)")
            if not has_payload(run_directory / "capture_anchor_steps.csv"):
                problems.append("capture_anchor_steps.csv")
            else:
                with (run_directory / "capture_anchor_steps.csv").open(encoding="utf-8") as stream:
                    header = next(csv.reader(stream), [])
                if "reference_dissipation_j" not in header:
                    problems.append("capture_anchor_steps.csv(missing_viscous_dissipation)")
            if md.get("capture_anchor_steps_schema_version") != 5:
                problems.append("online_contact_points_metadata.yaml(expected_damping_schema_5)")
            damping = md.get("capture_damping_row_major", [])
            if not isinstance(damping, list) or len(damping) != 25:
                problems.append("online_contact_points_metadata.yaml(missing_damping_matrix)")
            if str(md.get("capture_anchor_bound")).lower() != "true":
                problems.append("online_contact_points_metadata.yaml(anchor_not_bound)")
    if options and options.get('precomputed_capture_path'):
        md = read_flat_yaml(run_directory / 'online_contact_points_metadata.yaml')
        if (md.get('registration_source') != 'precomputed'
                or md.get('precomputed_capture_path') != options['precomputed_capture_path']
                or md.get('precomputed_capture_block') != options['precomputed_capture_block']
                or md.get('registration_model_id') != 'hardware_b07_add157_20000_unbalanced'
                or md.get('exploration_performed') is not False
                or md.get('registration_executed') is not False
                or md.get('runtime_manifold_loaded') is not False):
            problems.append('precomputed_capture_metadata_mismatch')
        try:
            fixed = json.loads(Path(options['precomputed_capture_path']).read_text())['records'][options['precomputed_capture_block']]
            target = fixed['methods'][variant]
            expected_method = ('symmetric_cmr_nearest_group6_single60'
                               if variant == 'cmr_rac' else 'contact_field_k60')
            if (md.get('registration_method') != expected_method
                    or md.get('registration_solver_version') != target['solver_version']):
                problems.append('precomputed_capture_solver_mismatch')
            for field, expected in (
                ('registration_raw_estimate_base_target_row_major', target['target_row_major']),
                ('registration_limited_target_row_major', target['target_row_major']),
                ('capture_anchor_applied_target_row_major', target['target_row_major']),
                ('capture_anchor_information_target6_row_major', target['information_target6_row_major'])):
                actual = md[field]
                if len(actual) != len(expected) or any(
                        not math.isfinite(float(a)) or abs(float(a) - b) > 1e-12 * max(1., abs(b))
                        for a, b in zip(actual, expected)):
                    problems.append('precomputed_capture_target_or_information_mismatch')
                    break
            if (md.get('precomputed_source_content_digest') != fixed['source_content_digest']
                    or md.get('precomputed_observation_count') != fixed['observations']
                    or md.get('model_training_source_overlap') != fixed['training_overlap']):
                problems.append('precomputed_capture_source_mismatch')
        except (OSError, KeyError, TypeError, ValueError):
            problems.append('precomputed_capture_missing_result_evidence')
    if options and options.get('shared_probe_mode'):
        md = read_flat_yaml(run_directory / 'online_contact_points_metadata.yaml')
        if any(md.get(key) != options[key] for key in ('shared_probe_mode','shared_probe_path','shared_block_id')):
            problems.append('shared_probe_metadata_mismatch')
        if options['shared_probe_mode'] != 'direct':
            try:
                diag = json.loads(md['registration_diagnostics_json'])
                if (diag['shared_block_id'] != options['shared_block_id']
                        or diag['shared_probe_path'] != options['shared_probe_path']
                        or not diag['shared_observations']
                        or diag['registration_recomputed'] != (options['shared_probe_mode'] == 'collect')):
                    problems.append('shared_solver_provenance_mismatch')
            except (KeyError, TypeError, ValueError):
                problems.append('missing_shared_solver_provenance')
    if problems:
        return problems

    try:
        with (run_directory / "task_events.csv").open(
            newline="", encoding="utf-8"
        ) as stream:
            events = list(csv.DictReader(stream))
        if variant == "compliance" and any(
            r.get("task_phase") in {"explore", "register"}
            or r.get("registration_backend") != "none"
            or int(r.get("raw_observations", "0")) != 0
            or r.get("registration_completed") == "1"
            for r in events
        ):
            problems.append("task_events.csv(direct_capture_used_registration)")
        if variant == "rac_only" and any(
            r.get("registration_completed") == "1" or r.get("registration_correction_applied") == "1"
            or r.get("registration_backend") != "none_prior_information_k60" for r in events):
            problems.append("task_events.csv(rac_only_performed_registration)")
        if any(row.get("task_phase") == "failed" for row in events):
            problems.append("task_events.csv(task_entered_failed)")
        if options and options.get('shared_probe_mode') == 'collect':
            if not any(r.get('task_phase') == 'prepared' for r in events) or any(
                    r.get('task_phase') in {'contact_probe','direct_insert','wrench_guide','hold'} for r in events):
                problems.append('collection_only_must_finish_prepared_without_capture')
            return problems
        if options and options.get('shared_probe_mode') == 'reuse' and any(r.get('task_phase') == 'explore' for r in events):
            problems.append('shared_capture_must_not_explore')
        if options and options.get('precomputed_capture_path') and any(
                r.get('task_phase') in {'explore', 'register'} for r in events):
            problems.append('precomputed_capture_must_not_explore_or_register')
        hold_events = [
            row for row in events
            if row.get("task_phase") == "hold"
            and (
                variant in {"compliance", "rac_only"}
                or row.get("registration_completed") == "1"
            )
        ]
        if not hold_events:
            problems.append("task_events.csv(no_completed_hold_event)")
            return problems
        hold_time = float(hold_events[0]["t"])
        with (run_directory / "actual_trajectory.csv").open(
            newline="", encoding="utf-8"
        ) as stream:
            actual_rows = list(csv.DictReader(stream))
        if not actual_rows or float(actual_rows[-1]["t"]) + 1e-6 < hold_time:
            problems.append("actual_trajectory.csv(does_not_reach_hold)")
        capture_events = [r for r in events if r.get("task_phase") in {"direct_insert", "wrench_guide"}]
        if not capture_events or not actual_rows:
            problems.append("task_events.csv(missing_capture_start)")
        else:
            capture_start = float(capture_events[0]["t"])
            protocol = read_flat_yaml(run_directory / "online_contact_points_metadata.yaml").get("capture_protocol")
            if protocol in PREAPPROACH_EXECUTION_DURATIONS:
                execute = PREAPPROACH_EXECUTION_DURATIONS[protocol]
                starts = [float(r["t"]) for r in events if r.get("task_phase") == "contact_probe"]
                if not starts or not execute - 0.15 <= hold_time - starts[0] <= execute + 0.15 or not starts[0] <= capture_start < hold_time:
                    problems.append("task_events.csv(capture_deadline_mismatch)")
            else:
                latest_hold = 20.15 if protocol == "contact_relative_10s_execute_2s_hold_v2" else 10.15
                if not 9.85 <= hold_time - capture_start <= latest_hold:
                    problems.append("task_events.csv(capture_deadline_mismatch)")
            if float(actual_rows[-1]["t"]) < hold_time + 2.0 - 1e-6:
                problems.append("actual_trajectory.csv(incomplete_fixed_evaluation_window)")
    except (KeyError, OSError, TypeError, ValueError):
        problems.append("run_data(invalid_completion_evidence)")
    return problems


def read_flat_yaml(path):
    values = {}
    if not path.is_file():
        return values
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        if not raw_line or raw_line[0].isspace() or ":" not in raw_line:
            continue
        key, raw_value = raw_line.split(":", 1)
        value = raw_value.strip()
        if not value:
            continue
        if value.lower() in {"true", "false"}:
            values[key] = value.lower() == "true"
            continue
        try:
            values[key] = ast.literal_eval(value)
        except (SyntaxError, ValueError):
            values[key] = value
    return values


def rotation_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def rotation_from_quaternion(x, y, z, w):
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def rotation_error(first, second):
    trace_relative = sum(
        first[row][column] * second[row][column]
        for row in range(3)
        for column in range(3)
    )
    cosine = max(-1.0, min(1.0, 0.5 * (trace_relative - 1.0)))
    return math.acos(cosine)


def final_pose_rms(run_directory):
    metadata = read_flat_yaml(run_directory / "online_contact_points_metadata.yaml")
    if metadata.get("capture_protocol") not in {
        "fixed_10s_execute_2s_hold_v1", "contact_relative_10s_execute_2s_hold_v2",
        "capture_entry_10s_execute_2s_hold_v3", "final_contact_10s_execute_2s_hold_v4",
        *PREAPPROACH_EXECUTION_DURATIONS
    }:
        return None, None
    aligned_path = run_directory / "aligned_attachment_pose.csv"
    actual_path = run_directory / "actual_trajectory.csv"
    if not aligned_path.is_file() or not actual_path.is_file():
        return None, None
    with aligned_path.open(newline="", encoding="utf-8") as stream:
        aligned_rows = list(csv.DictReader(stream))
    with actual_path.open(newline="", encoding="utf-8") as stream:
        actual_rows = list(csv.DictReader(stream))
    if not aligned_rows or not actual_rows:
        return None, None
    try:
        offset, interface_rotation = interface_metrics.load_interface(run_directory)
    except (OSError, ValueError, KeyError, TypeError):
        return None, None
    target = aligned_rows[-1]
    target_position = tuple(float(target[axis]) for axis in ("x", "y", "z"))
    target_rotation = rotation_from_quaternion(
        float(target["qx"]), float(target["qy"]),
        float(target["qz"]), float(target["qw"]),
    )
    target_position = interface_metrics.point(target_position, target_rotation, offset)
    # Score the frozen hold, never an arbitrary recording tail.
    event_path = run_directory / "task_events.csv"
    if not event_path.is_file():
        return None, None
    with event_path.open(newline="", encoding="utf-8") as stream:
        events = list(csv.DictReader(stream))
    capture = [float(r["t"]) for r in events
               if r.get("task_phase") in {"direct_insert", "wrench_guide"}]
    if not capture:
        return None, None
    holds = [float(r["t"]) for r in events if r.get("task_phase") == "hold"]
    if not holds:
        return None, None
    entry_clock = metadata.get("capture_protocol") in {
        "fixed_10s_execute_2s_hold_v1", "capture_entry_10s_execute_2s_hold_v3", "final_contact_10s_execute_2s_hold_v4"
    }
    if entry_clock and not 9.85 <= holds[0] - capture[0] <= 10.15:
        return None, None
    # The v4 capture event is confirmed contact. Check its 10 s deadline above,
    # then score two complete seconds of the actual frozen hold (timer jitter
    # must not replace the first hold samples with the last moving samples).
    if metadata.get("capture_protocol") in PREAPPROACH_EXECUTION_DURATIONS:
        execute = PREAPPROACH_EXECUTION_DURATIONS[metadata["capture_protocol"]]
        starts = [float(r["t"]) for r in events if r.get("task_phase") == "contact_probe"]
        if not starts or not execute - 0.15 <= holds[0] - starts[0] <= execute + 0.15 or not starts[0] <= capture[0] < holds[0]:
            return None, None
    start_time = (holds[0] if metadata.get("capture_protocol") in {
                      "final_contact_10s_execute_2s_hold_v4", *PREAPPROACH_EXECUTION_DURATIONS}
                  else capture[0] + 10.0 if entry_clock else holds[0])
    end_time = start_time + 2.0
    if float(actual_rows[-1]["t"]) < end_time - 1e-6:
        return None, None
    # Require samples bracketing both endpoints, with no duplicates or long gaps.
    times = [float(r["t"]) for r in actual_rows]
    if not all(math.isfinite(t) for t in times) or any(b <= a for a,b in zip(times,times[1:])):
        return None, None
    import bisect
    left = bisect.bisect_right(times,start_time)-1
    right = bisect.bisect_left(times,end_time)
    if left < 0 or right >= len(times):return None,None
    window = actual_rows[left:right+1];ts=times[left:right+1]
    if len(ts)<2 or any(b-a>0.025+1e-9 for a,b in zip(ts,ts[1:])):return None,None
    position_errors=[];rotation_errors=[]
    for row in window:
        position = tuple(float(row[axis]) for axis in ("x", "y", "z"))
        actual_rotation = rotation_from_rpy(float(row["roll"]),float(row["pitch"]),float(row["yaw"]))
        position = interface_metrics.point(position,actual_rotation,offset)
        position_errors.append(math.sqrt(sum((v-t)**2 for v,t in zip(position,target_position))))
        rotation_errors.append(rotation_error(target_rotation,actual_rotation))
    def integral_rms(values):
        if not all(math.isfinite(v) for v in values):return None
        def at(t):
            i=bisect.bisect_right(ts,t)-1
            if i==len(ts)-1:return values[i]
            f=(t-ts[i])/(ts[i+1]-ts[i]);return values[i]*(1-f)+values[i+1]*f
        tt=[start_time]+[t for t in ts if start_time<t<end_time]+[end_time]
        vv=[at(t) for t in tt]
        integral=sum((b-a)*(x*x+y*y)/2. for a,b,x,y in zip(tt,tt[1:],vv,vv[1:]))
        return math.sqrt(integral/2.)
    p=integral_rms(position_errors);r=integral_rms(rotation_errors)
    if p is None or r is None:return None,None
    position_rms_mm=1000.*p;rotation_rms_deg=math.degrees(r)
    return position_rms_mm, rotation_rms_deg


def maximum_force(run_directory):
    path = run_directory / "contact_wrench.csv"
    if not path.is_file():
        return None
    maximum = None
    with path.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            try:
                if int(row["valid"]) == 0:
                    continue
                norm = math.sqrt(sum(float(row[axis]) ** 2 for axis in ("fx", "fy", "fz")))
            except (KeyError, TypeError, ValueError):
                continue
            maximum = norm if maximum is None else max(maximum, norm)
    return maximum


def registration_metrics(run_directory):
    path = run_directory / "task_events.csv"
    if not path.is_file():
        return {}
    result = {}
    with path.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            if row.get("registration_completed") == "1":
                result = row
    return result


def registration_pose_metrics(run_directory, metadata):
    # No truth enters the estimator: this runs only during post-run summarization.
    if not (metadata.get("registration_performed") is True
            or metadata.get("registration_executed") is True
            or metadata.get("registration_source") == "precomputed"):
        return {}
    try:
        truth = interface_metrics.aligned_target(run_directory)
        result = {}
        for kind, key in (("raw", "registration_raw_estimate_base_target_row_major"),
                          ("limited", "registration_limited_target_row_major")):
            flat = metadata[key]
            if len(flat) != 16:
                raise ValueError("Invalid saved registration pose")
            pose = [flat[i:i+4] for i in range(0,16,4)]
            result.update({"registration_"+kind+"_"+k:v
                           for k,v in interface_metrics.pose_errors(pose,truth).items()})
        return result
    except (OSError, ValueError, KeyError, TypeError, IndexError):
        return {}  # Missing calibration/estimate is never scored as zero error.


def vector_norm(values, scale=1.0):
    if not isinstance(values, (list, tuple)) or len(values) != 3:
        return None
    return scale * math.sqrt(sum(float(value) ** 2 for value in values))


def format_number(value, digits=6):
    if value is None or not math.isfinite(float(value)):
        return ""
    return f"{float(value):.{digits}f}"


def write_summary(batch, manifest_rows):
    fields = [
        "test", "round", "camera_bias_scale",
        "bias_id",
        "experiment_variant",
        "registration_backend",
        "capture_controller",
        "capture_anchor_model",
        "capture_shape_time_s",
        "registration_executed",
        "process_status",
        "terminal_phase",
        "mechanical_completion",
        "accuracy_within_0p5mm_0p5deg",
        "initial_translation_norm_mm",
        "initial_rotation_norm_deg",
        "registration_raw_observations",
        "registration_processed_observations",
        "registration_selected_observations",
        "quality_observations",
        "inlier_observations",
        "registration_solver_version",
        "registration_dof",
        "registration_initial_guesses",
        "registration_raw_x_mm",
        "registration_raw_y_mm",
        "registration_raw_z_mm",
        "registration_raw_xy_mm",
        "registration_raw_position_mm",
        "registration_raw_rotation_deg",
        "registration_limited_x_mm",
        "registration_limited_y_mm",
        "registration_limited_z_mm",
        "registration_limited_xy_mm",
        "registration_limited_position_mm",
        "registration_limited_rotation_deg",
        "registration_compute_time_s",
        "capture_information_time_s",
        "field_preparation_total_time_s",
        "registration_quality_sufficient",
        "registration_correction_applied",
        "final_male_position_rms_hold_0_2s_mm",
        "final_rotation_rms_hold_0_2s_deg",
        "maximum_force_norm_N",
        "run_directory",
    ]
    rows = []
    for manifest in manifest_rows:
        run_directory_text = manifest.get("run_directory", "")
        run_directory = Path(run_directory_text) if run_directory_text else None
        metadata = (
            read_flat_yaml(run_directory / "online_contact_points_metadata.yaml")
            if run_directory else {}
        )
        registration = registration_metrics(run_directory) if run_directory else {}
        position_rms, rotation_rms = (
            final_pose_rms(run_directory) if run_directory else (None, None)
        )
        max_force = maximum_force(run_directory) if run_directory else None
        mechanical_completion = (
            manifest.get("terminal_phase") == "hold"
            and metadata.get("final_contact_established") is True
        )
        accuracy = (
            manifest.get("status") == "completed"
            and mechanical_completion
            and position_rms is not None
            and rotation_rms is not None
            and position_rms <= 0.5
            and rotation_rms <= 0.5
        )
        rows.append(
            {
                "test": read_flat_yaml(batch / "batch_metadata.yaml").get("test", "matrix"),
                "round": read_flat_yaml(batch / "batch_metadata.yaml").get("round", 1),
                "camera_bias_scale": read_flat_yaml(batch / "batch_metadata.yaml").get("camera_bias_scale", 1.0),
                "bias_id": manifest.get("bias_id", ""),
                "experiment_variant": metadata.get("experiment_variant", ""),
                "registration_backend": metadata.get("registration_backend", ""),
                "capture_controller": metadata.get("capture_controller", ""),
                "capture_anchor_model": metadata.get("capture_anchor_model", ""),
                "capture_shape_time_s": metadata.get("capture_shape_time_s", ""),
                "registration_executed": metadata.get("registration_executed", ""),
                "process_status": manifest.get("status", ""),
                "terminal_phase": manifest.get("terminal_phase", ""),
                "mechanical_completion": (
                    "1" if mechanical_completion else "0"
                    if metadata else ""
                ),
                "accuracy_within_0p5mm_0p5deg": (
                    "1" if accuracy else "0" if position_rms is not None else ""
                ),
                "initial_translation_norm_mm": format_number(
                    vector_norm(metadata.get("bias_translation_target_m"), 1000.0)
                ),
                "initial_rotation_norm_deg": format_number(
                    vector_norm(metadata.get("bias_rotation_vector_target_rad"), 180.0 / math.pi)
                ),
                "registration_raw_observations": metadata.get(
                    "registration_raw_observations", ""
                ),
                "registration_processed_observations": metadata.get(
                    "registration_processed_observations", ""
                ),
                "registration_selected_observations": metadata.get(
                    "registration_selected_observations", ""
                ),
                "quality_observations": registration.get("quality_observations", ""),
                "inlier_observations": registration.get("inlier_observations", ""),
                "registration_solver_version": metadata.get("registration_solver_version", ""),
                "registration_dof": metadata.get("registration_dof", ""),
                "registration_initial_guesses": metadata.get("registration_initial_guesses", ""),
                **{key: format_number(value) for key, value in
                   (registration_pose_metrics(run_directory, metadata) if run_directory else {}).items()},
                "registration_compute_time_s": metadata.get("registration_solver_seconds",
                    registration.get("registration_compute_time", "")),
                "capture_information_time_s": metadata.get("capture_anchor_information_seconds", ""),
                "field_preparation_total_time_s": metadata.get("registration_request_round_trip_seconds", ""),
                "registration_quality_sufficient": (
                    "1" if metadata.get("registration_quality_sufficient") is True
                    else "0" if "registration_quality_sufficient" in metadata
                    else ""
                ),
                "registration_correction_applied": (
                    "1" if metadata.get("registration_correction_applied") is True
                    else "0" if "registration_correction_applied" in metadata
                    else ""
                ),
                "final_male_position_rms_hold_0_2s_mm": format_number(position_rms),
                "final_rotation_rms_hold_0_2s_deg": format_number(rotation_rms),
                "maximum_force_norm_N": format_number(max_force),
                "run_directory": run_directory_text,
            }
        )
    temporary = batch / "matrix_summary.csv.tmp"
    with temporary.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    os.replace(str(temporary), str(batch / "matrix_summary.csv"))


def write_batch_status(batch, state, manifest_rows, detail=""):
    completed = sum(row["status"] == "completed" for row in manifest_rows)
    content = (
        "schema_version: 1\n"
        f"updated_at: {json.dumps(iso_now())}\n"
        f"state: {state}\n"
        f"completed_trials: {completed}\n"
        f"recorded_trials: {len(manifest_rows)}\n"
        f"detail: {json.dumps(detail)}\n"
    )
    atomic_write_text(batch / "batch_status.yaml", content)


def run_command(variant, bias_id, runs_root, log_stream, research_arguments=(), bias_set="target_matrix", camera_scale=1.0):
    command = [
        str(SCRIPT_DIRECTORY / "run_experiment.sh"),
        f"experiment_variant:={variant}",
        f"bias_set:={bias_set}",
        f"recording_output_root:={runs_root}",
    ]
    if bias_set == "target_matrix":
        command.append(f"bias_id:={bias_id}")
    else:
        command.append(f"camera_bias_scale:={camera_scale:g}")
    command.extend(research_arguments)
    return subprocess.Popen(
        command,
        cwd=str(WORKSPACE),
        stdout=log_stream,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )


def expand_batches(arguments):
    """Validate once and resolve every method through the single-method parser."""
    options = parse_arguments(arguments)
    defaults = ('rac_only','pcf_rac') if options['scenario'] == 'camera_scale' else VARIANT_ORDER
    variants = defaults if options['variant'] == 'all' else [options['variant']]
    if any(v not in defaults for v in variants):
        raise ValueError('camera_scale 只比较 rac_only 和 pcf_rac')
    shared = [a for a in arguments if not a.startswith('experiment_variant:=')]
    batches=[]
    for repeat in range(1,options['rounds']+1):
        # Scale 1 is evaluated by the camera suite, never executed again here.
        for scale in (CAMERA_SCALES if options['scenario']=='camera_scale' else [1.]):
            for variant in variants:
                batch=parse_arguments(shared + ['experiment_variant:=' + variant])
                batch.update(round=repeat,camera_scale=scale)
                batches.append(batch)
    # Slice the original ordered plan; only the first remaining batch loses biases.
    method = options['resume_method'] or variants[0]
    if method not in variants:
        raise ValueError('resume_method 不在当前测试的方法列表中')
    scale = options['resume_scale'] if options['resume_scale'] is not None else (CAMERA_SCALES[0] if options['scenario']=='camera_scale' else 1.)
    first = next(i for i,o in enumerate(batches)
                 if o['round']==options['resume_round'] and o['variant']==method and o['camera_scale']==scale)
    batches = batches[first:]
    if options['resume_bias']:
        ids=batches[0]['bias_ids']
        if options['resume_bias'] not in ids:
            raise ValueError('resume_bias 不在 start_bias/end_bias 定义的原计划中')
        batches[0]['bias_ids']=ids[ids.index(options['resume_bias']):]
    for batch in batches:
        batch["resume_arguments"] = [a for a in arguments if not a.startswith("resume_") and not a.startswith("dry_run:=")]
    return batches


def run_batches(batches, interrupted):
    for index, options in enumerate(batches):
        if interrupted.is_set():
            return 130
        print(f"批次 [{index + 1}/{len(batches)}] 轮 {options.get('round',1)}：{options['variant']}，相机倍率 {options['camera_scale']:g}", flush=True)
        result = run_batch(options, interrupted)
        if options.get('suite_root'):
            progress = options['suite_root'] / 'progress.csv'
            new = not progress.exists()
            with progress.open('a', newline='', encoding='utf-8') as stream:
                writer=csv.writer(stream)
                if new: writer.writerow(['round','method','camera_scale','exit_code','batch_directory'])
                writer.writerow([options['round'],options['variant'],options['camera_scale'],result,options.get('batch_directory','')])
                stream.flush(); os.fsync(stream.fileno())
        if result != 0:
            print(f"已停止整个计划，后续方法不会运行。当前方法：{options['variant']}", file=sys.stderr)
            return result
        if index + 1 < len(batches) and interrupted.wait(options['inter_trial_delay']):
            return 130
    return 0


def estimated_duration(batches, config):
    """Nominal schedule using minimum adaptive approach times, not trial timeouts."""
    common = config['online_contact_manifold']['common']
    profiles = config['trajectory']['profiles']
    approach = profiles[common['approach_profile']]
    initial = approach.get('approach_min_duration', approach.get('approach_duration'))
    start_delay = config['trajectory']['planner']['trajectory_start_delay']
    by_method = {}
    total = 0.0
    for batch_index, options in enumerate(batches):
        method = options['variant']
        mode = 'precomputed' if options.get('precomputed_capture_path') else options.get('shared_probe_mode','')
        exploring = method != 'compliance' and mode not in {'reuse', 'precomputed'}
        spiral = profiles[common['exploration_profile']]['spiral']
        final_probe = profiles[common['contact_probe_profile']]['spiral']
        seconds = float(initial) + common['approach_settle_duration'] + start_delay
        if exploring:
            seconds += start_delay
            if not spiral.get('start_from_current_pose', False):
                seconds += spiral['transfer_min_duration'] + spiral['approach_duration']
            seconds += spiral['contact_establish_duration'] + common['observation_duration']
            # Lift to the original preapproach plane before lateral/attitude
            # alignment; use the same quintic peak-speed duration as the task.
            nominal_lift = spiral['preapproach_z'] - min(spiral['stage1']['z'], spiral['stage2']['z'])
            lift_time = min(spiral['transfer_max_duration'], max(spiral['retract_duration'],
                1.875 * nominal_lift / spiral['transfer_max_translation_speed']))
            seconds += lift_time + spiral['recenter_duration'] + 2 * (start_delay + spiral['settle_duration'])
        else:
            seconds += spiral['settle_duration']
        # The final motion and any early-contact adjustment share the configured execution budget.
        # post_terminal_duration covers the 2s hold; do not count hold twice.
        if mode != 'collect':
            seconds += common['capture_execution_duration'] + options['post_terminal_duration']
        else:
            seconds += options['post_terminal_duration']
        if mode:
            seconds += spiral['retract_duration'] + spiral['settle_duration'] + start_delay
        if mode == 'reuse':
            seconds += spiral['recenter_duration'] + spiral['settle_duration'] + start_delay
        count = len(options['bias_ids'])
        total += seconds * count + options['inter_trial_delay'] * (count - 1)
        if batch_index + 1 < len(batches):
            total += options['inter_trial_delay']
        by_method["shared_probe" if mode == "collect" else method] = seconds
    return total, by_method


def print_estimated_duration(batches, config=None):
    try:
        if config is None:
            import yaml
            path = SCRIPT_DIRECTORY.parent / 'src/space_assembly_bringup/config/experiment.yaml'
            config = yaml.safe_load(path.read_text(encoding='utf-8'))
        print_active_protocol(config)
        seconds, per_method = estimated_duration(batches, config)
        minutes = math.ceil(seconds / 60)
        hours, minutes = divmod(minutes, 60)
        print(f"  预计总时长：约 {hours} 小时 {minutes} 分钟")
        print("  单次参考耗时：" + "；".join(f"{k} {v:.1f}s" for k,v in per_method.items()))
        print("  已计探索、恢复等待、捕获、保持及实验间隔；不含启动/计算/写盘和额外接触等待，实际可能更长。")
    except (ImportError, OSError, KeyError, TypeError, ValueError) as error:
        print(f"  预计总时长：无法从配置计算（{error}）")


def main():
    supplied = dict(a.split(':=',1) for a in sys.argv[1:] if ':=' in a)
    if supplied.get('test','matrix') == 'matrix' and (supplied.get('experiment_variant','all') == 'all' or 'resume_dir' in supplied):
        import run_shared_matrix
        return run_shared_matrix.main(sys.argv[1:])
    try:
        batches = expand_batches(sys.argv[1:])
        options = batches[0]
    except ValueError as error:
        print(f"错误：{error}", file=sys.stderr)
        return 2

    print(f"测试计划：{options['scenario']}，共 {options['rounds']} 轮")
    if options["scenario"] == "camera_scale":
        print("  倍率：" + '、'.join(f'{s:g}' for s in CAMERA_SCALES) + "；1倍复用 camera 测试，不重复运行")
    print(f"  从第 {options['round']} 轮开始：{options['variant']}，工况 {options['bias_ids'][0] or 'camera'}，倍率 {options['camera_scale']:g}")
    print("  方法顺序：" + " → ".join(dict.fromkeys(o["variant"] for o in batches)))
    total = sum(len(o["bias_ids"]) for o in batches)
    print(f"  共 {total} 次实验，每种方法独立归档")
    print(f"  工况：{', '.join(options['bias_ids']) or '固定 camera bias'}")
    print(f"  每轮超时：{options['trial_timeout']:.0f} s")
    print("  安全策略：任务 failed、超时或进程异常时立即停止整个批次")
    if options["research_arguments"]:
        print("  模型环境参数：" + " ".join(options["research_arguments"]))
    if options["dry_run"]:
        print_estimated_duration(batches)
        return 0

    lock_stream = Path("/tmp/space_assembly_target_matrix.lock").open("w")
    try:
        fcntl.flock(lock_stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print("错误：已有目标偏差矩阵批次正在运行。", file=sys.stderr)
        return 3
    lock_stream.write(str(os.getpid()))
    lock_stream.flush()

    try:
        import rospy
        rospy.init_node("target_matrix_batch_runner", anonymous=True, disable_signals=True)
        preflight()
    except Exception as error:  # ROS 异常类型分散，统一给出可读的启动诊断。
        print(f"预检失败：{error}", file=sys.stderr)
        return 4

    # Use the active control-stack snapshot for actual runs, local YAML for previews.
    print_estimated_duration(batches, rospy.get_param("/space_assembly/config/experiment", None))
    if options["confirm"]:
        print()
        answer = input(
            f"机器人将自动连续执行 {total} 轮。"
            "请确认现场有人监护且急停可用，输入 RUN 开始："
        ).strip()
        if answer != "RUN":
            print("已取消，机器人未执行矩阵实验。")
            return 0

    # One parent directory ties all repeats/methods to this invocation.
    parent = options['output_root']
    parent.mkdir(parents=True, exist_ok=True)
    base = f"{timestamp()}_{options['scenario']}_{options['rounds']}rounds"
    suite_root = parent / base
    suffix=1
    while True:
        try:
            suite_root.mkdir()
            break
        except FileExistsError:
            suite_root=parent / f"{base}_{suffix:02d}";suffix+=1
    plan=[dict(round=o['round'],method=o['variant'],bias_ids=o['bias_ids'],camera_scale=o['camera_scale']) for o in batches]
    atomic_write_text(suite_root/'plan.json',json.dumps(dict(test=options['scenario'],runs=plan,nominal_scale_source='camera suite' if options['scenario']=='camera_scale' else None),indent=2)+'\n')
    for batch_options in batches:
        batch_options['output_root']=suite_root
        batch_options['suite_root']=suite_root
    print(f"本次测试总目录：{suite_root}",flush=True)
    interrupted = threading.Event()
    def handle_signal(_signum, _frame):
        interrupted.set()
    previous = {sig: signal.signal(sig, handle_signal) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        result = run_batches(batches, interrupted)
        atomic_write_text(suite_root / "status.json", json.dumps(dict(status="completed" if result == 0 else "stopped", exit_code=result))+"\n")
        return result
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
        lock_stream.close()


def run_batch(options, interrupted):
    batch = create_batch_directory(options)
    options["batch_directory"] = str(batch)
    if options.get('batch_created_callback'):
        options['batch_created_callback'](str(batch))
    runs_root = batch / "runs"
    manifest_path = batch / "manifest.csv"
    manifest_fields = [
        "bias_id",
        "status",
        "terminal_phase",
        "started_at",
        "ended_at",
        "duration_s",
        "exit_code",
        "run_directory",
        "log_file",
        "detail",
    ]
    manifest_rows = []
    with manifest_path.open("w", newline="", encoding="utf-8") as stream:
        csv.DictWriter(stream, fieldnames=manifest_fields).writeheader()
        stream.flush()
        os.fsync(stream.fileno())
    write_batch_status(batch, "running", manifest_rows)
    print(f"批次目录：{batch}", flush=True)

    monitor = RunMonitor(runs_root)
    try:
        return run_trials(options, interrupted, batch, runs_root, manifest_path,
                          manifest_fields, manifest_rows, monitor)
    finally:
        monitor.end()
        monitor._phase_subscriber.unregister()
        monitor._output_subscriber.unregister()


def continuation_command(options, bias_id):
    if options.get('capture_replay'):
        return 'tools/run_capture_replay.sh'
    if options.get('shared_suite_root'):
        return shlex.join(['tools/run_test.sh', 'test:=matrix', 'resume_dir:=' + str(options['shared_suite_root'])])
    args = list(options.get('resume_arguments', [f"test:={options['scenario']}", f"rounds:={options['rounds']}"]))
    args += [f"resume_round:={options['round']}", f"resume_method:={options['variant']}"]
    if options['scenario']=='matrix':
        args.append(f"resume_bias:={bias_id}")
    elif options['scenario']=='camera_scale':
        args.append(f"resume_scale:={options['camera_scale']:g}")
    return shlex.join(['tools/run_test.sh'] + args)


def run_trials(options, interrupted, batch, runs_root, manifest_path,
               manifest_fields, manifest_rows, monitor):
    for index, bias_id in enumerate(options["bias_ids"]):
        if interrupted.is_set():
            write_batch_status(batch, "interrupted", manifest_rows, "用户中断")
            return 130
        try:
            preflight()
        except Exception as error:
            detail = f"运行前预检失败：{error}"
            print(detail, file=sys.stderr)
            write_batch_status(batch, "stopped", manifest_rows, detail)
            return 5
        if interrupted.is_set():
            write_batch_status(batch, "interrupted", manifest_rows, "用户中断")
            return 130

        print(f"[{index + 1}/{len(options['bias_ids'])}] 开始 {bias_id}", flush=True)
        log_path = batch / "logs" / f"{bias_id or 'camera'}.log"
        started_at = iso_now()
        started_epoch = time.time()
        started_monotonic = time.monotonic()
        status = "running"
        terminal_phase = ""
        detail = ""
        exit_code = None
        forced_shutdown = False
        process = None
        monitor.begin()
        try:
            with log_path.open("w", encoding="utf-8") as log_stream:
                process = run_command(options["variant"], bias_id, runs_root, log_stream, options["research_arguments"], options["bias_set"], options["camera_scale"])
                while True:
                    snapshot = monitor.snapshot()
                    if interrupted.is_set():
                        status = "interrupted"
                        detail = "用户中断"
                        exit_code, forced_shutdown = stop_process(process, cancel=True)
                        break
                    if snapshot["terminal_phase"]:
                        terminal_phase = snapshot["terminal_phase"]
                        expected_terminal = "prepared" if options.get("shared_probe_mode") == "collect" else "hold"
                        status = "completed" if terminal_phase == expected_terminal else "failed"
                        if terminal_phase == "failed":
                            publish_cancel()
                        hold_deadline = time.monotonic() + options["post_terminal_duration"]
                        recording_deadline = hold_deadline + 10.0
                        while status == "completed":
                            if monitor.snapshot()["terminal_phase"] == "failed":
                                status, detail = "failed", "保持阶段进入failed"
                                break
                            if interrupted.is_set():
                                status, detail = "interrupted", "保持阶段用户中断"
                                break
                            if process.poll() is not None:
                                status, detail = "process_error", "保持记录完成前实验进程退出"
                                break
                            directory = monitor.snapshot()["output_directory"]
                            marker = Path(directory) / "recording_complete.yaml" if directory else None
                            if marker is not None and marker.is_file():
                                completion = read_flat_yaml(marker)
                                if completion.get("status") != "complete":
                                    status, detail = "incomplete", "记录器未正常完成"
                                    break
                                if time.monotonic() >= hold_deadline:
                                    break
                            if time.monotonic() >= recording_deadline:
                                status, detail = "incomplete", "等待记录完成标记超时"
                                break
                            time.sleep(0.05)
                        exit_code, forced_shutdown = stop_process(
                            process, cancel=status != "completed"
                        )
                        break
                    process_status = process.poll()
                    if process_status is not None:
                        exit_code = process_status
                        status = "process_error"
                        detail = f"实验进程在终态前退出（{process_status}）"
                        publish_cancel()
                        break
                    if time.monotonic() - started_monotonic >= options["trial_timeout"]:
                        status = "timeout"
                        detail = f"超过单轮上限 {options['trial_timeout']:.0f} s"
                        exit_code, forced_shutdown = stop_process(process, cancel=True)
                        break
                    time.sleep(0.1)
        except Exception as error:  # 确保编排异常也能取消独立控制栈中的活动轨迹。
            status = "process_error"
            detail = f"批处理器异常：{error}"
            publish_cancel()
            if process is not None and process.poll() is None:
                try:
                    exit_code, forced_shutdown = stop_process(process, cancel=False)
                except Exception as stop_error:
                    detail += f"；关闭实验进程失败：{stop_error}"
        finally:
            final_snapshot = monitor.snapshot()
            monitor.end()
        run_directory = find_run_directory(
            runs_root, options["variant"], bias_id,
            final_snapshot["output_directory"], started_epoch, options["run_suffix"], options["bias_set"], options["camera_scale"]
        )
        if run_directory is not None:
            missing = validate_run_files(run_directory, options["variant"], options)
            if missing and status == "completed":
                status = "incomplete"
                detail = "缺少文件：" + ", ".join(missing)
        elif status == "completed":
            status = "incomplete"
            detail = "未找到本轮输出目录"
        if forced_shutdown and status == "completed":
            status = "incomplete"
            detail = "实验进程未能优雅退出，数据可能未完整写盘"

        ended_at = iso_now()
        row = {
            "bias_id": bias_id,
            "status": status,
            "terminal_phase": terminal_phase,
            "started_at": started_at,
            "ended_at": ended_at,
            "duration_s": f"{time.monotonic() - started_monotonic:.3f}",
            "exit_code": "" if exit_code is None else exit_code,
            "run_directory": "" if run_directory is None else str(run_directory),
            "log_file": str(log_path),
            "detail": detail,
        }
        manifest_rows.append(row)
        with manifest_path.open("a", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=manifest_fields)
            writer.writerow(row)
            stream.flush()
            os.fsync(stream.fileno())
        try:
            if options.get("shared_probe_mode") != "collect":
                write_summary(batch, manifest_rows)
        except Exception as error:
            detail = f"实验数据汇总失败：{error}"
            write_batch_status(batch, "stopped", manifest_rows, detail)
            print(detail, file=sys.stderr)
            return 7
        print(
            f"    结果：{status}；目录："
            f"{run_directory if run_directory is not None else '未生成'}",
            flush=True,
        )

        if status != "completed":
            write_batch_status(batch, "stopped", manifest_rows, detail or status)
            print(
                f"计划已停止：轮 {options.get('round',1)}，方法 {options['variant']}，工况 {bias_id or 'camera'}，倍率 {options['camera_scale']:g}。已完成数据保留，请勿盲目重跑整套。",
                file=sys.stderr,
            )
            print("重新开始该次实验并继续后续计划：\n" + continuation_command(options, bias_id), file=sys.stderr)
            return 6 if status != "interrupted" else 130
        write_batch_status(batch, "running", manifest_rows)
        if index + 1 < len(options["bias_ids"]):
            time.sleep(options["inter_trial_delay"])

    write_batch_status(batch, "completed", manifest_rows, "全部工况完成")
    if options.get('shared_probe_mode') == 'collect':
        print(f"共享探索完成。冻结数据：{options['shared_probe_path']}")
    else:
        print(f"全部工况完成。批次汇总：{batch / 'matrix_summary.csv'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
