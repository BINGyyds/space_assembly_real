#!/usr/bin/env python3
"""Move the arm to a target joint posture using Franka's position_joint_trajectory_controller."""

from __future__ import annotations

import sys
import time
from pathlib import Path
from urllib.parse import urlparse
from typing import Dict, List, Sequence

import rospy
import rosgraph
import yaml
from controller_manager_msgs.srv import ListControllers, LoadController, SwitchController, SwitchControllerRequest
from franka_msgs.msg import FrankaState
from on_orbit_msgs.msg import ModeState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


JOINT_DOF = 7
DEFAULT_RESTORE_CONTROLLER_PROFILES = {
    "imp": ["imp_controller"],
    "hqp": ["hqp_controller"],
}


def _announce(message: str) -> None:
    print(message, flush=True)
    if rospy.core.is_initialized():
        rospy.loginfo(message)


def _ensure_ros_master_available() -> None:
    master_uri = rosgraph.get_master_uri()
    parsed = urlparse(master_uri)
    try:
        rosgraph.Master('/joint_posture_demo').getPid()
    except Exception as exc:
        host = parsed.hostname or 'unknown-host'
        port = parsed.port or 'unknown-port'
        raise RuntimeError(
            f"cannot reach ROS master at {master_uri} ({host}:{port}). "
            "Please make sure roscore/manual_experiment/closed_loop_experiment is still running, "
            "and that this terminal uses the same ROS_MASTER_URI / ROS_IP / ROS_HOSTNAME."
        ) from exc


def _read_message(topic: str, msg_type, timeout: float, label: str):
    _announce(f"[joint_posture_demo] waiting for {label} on {topic}")
    try:
        return rospy.wait_for_message(topic, msg_type, timeout=timeout)
    except rospy.ROSException as exc:
        raise RuntimeError(f"failed to read {label} from {topic}: {exc}") from exc


def _wait_for_subscribers(pub, topic: str, timeout: float) -> None:
    if timeout <= 0.0:
        return
    deadline = time.monotonic() + timeout
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        connections = pub.get_num_connections()
        if connections > 0:
            _announce(f"[joint_posture_demo] subscribers ready on {topic}: {connections}")
            return
        rospy.sleep(0.1)
    raise RuntimeError(f"no subscribers connected to {topic}")


def _normalize_joint_position(values: Sequence[float]) -> List[float]:
    if len(values) != JOINT_DOF:
        raise RuntimeError(f"expected {JOINT_DOF} joint values, got {len(values)}")
    return [float(value) for value in values]


def _load_joint_position() -> List[float]:
    if rospy.has_param("~joint_position"):
        return _normalize_joint_position(rospy.get_param("~joint_position"))
    if rospy.has_param("~joint_positions"):
        return _normalize_joint_position(rospy.get_param("~joint_positions"))
    if rospy.has_param("~joint_position_file"):
        path = Path(str(rospy.get_param("~joint_position_file"))).expanduser()
        data = yaml.safe_load(path.read_text())
        if isinstance(data, dict):
            if "joint_position" in data:
                data = data["joint_position"]
            elif "joint_positions" in data:
                data = data["joint_positions"]
        return _normalize_joint_position(data)
    raise RuntimeError("missing required parameter `~joint_position` or `~joint_position_file`")


def _normalize_controller_id(controller_id: str) -> str:
    aliases = {
        "safe_impedance": "imp",
        "impedance": "imp",
    }
    normalized = str(controller_id).strip()
    return aliases.get(normalized, normalized)


def _resolve_restore_controller_id(mode_state_topic: str, timeout: float) -> str:
    configured = _normalize_controller_id(str(rospy.get_param("~restore_controller_id", "")))
    if configured:
        return configured
    if not bool(rospy.get_param("~restore_previous_controller", True)):
        return ""

    mode_state = _read_message(mode_state_topic, ModeState, timeout, "mode state")
    controller_id = _normalize_controller_id(mode_state.active_controller)
    if controller_id in DEFAULT_RESTORE_CONTROLLER_PROFILES:
        return controller_id
    _announce(
        f"[joint_posture_demo] mode_state active_controller={mode_state.active_controller!r} is not restorable; "
        "the position controller will stay active"
    )
    return ""


def _joint_names_from_param_or_arm_id() -> List[str]:
    if rospy.has_param("~joint_names"):
        joint_names = [str(name) for name in rospy.get_param("~joint_names")]
        if len(joint_names) != JOINT_DOF:
            raise RuntimeError(f"expected {JOINT_DOF} joint names, got {len(joint_names)}")
        return joint_names
    arm_id = str(rospy.get_param("~arm_id", "panda"))
    return [f"{arm_id}_joint{i}" for i in range(1, JOINT_DOF + 1)]


def _create_service_proxy(service_name: str, service_type, timeout: float):
    rospy.wait_for_service(service_name, timeout=timeout)
    return rospy.ServiceProxy(service_name, service_type)


def _list_controller_states(list_proxy) -> Dict[str, str]:
    response = list_proxy()
    return {controller.name: controller.state for controller in response.controller}


def _load_controller_if_needed(controller_name: str, list_proxy, load_proxy) -> None:
    states = _list_controller_states(list_proxy)
    if controller_name in states:
        _announce(f"[joint_posture_demo] controller already known: {controller_name} ({states[controller_name]})")
        return
    response = load_proxy(controller_name)
    if not response.ok:
        raise RuntimeError(f"load_controller({controller_name}) returned ok=false")
    _announce(f"[joint_posture_demo] loaded controller {controller_name}")


def _resolve_stop_controllers(start_controllers: Sequence[str], keep_running: Sequence[str], list_proxy) -> List[str]:
    states = _list_controller_states(list_proxy)
    start_set = set(start_controllers)
    keep_set = set(keep_running)
    stop = []
    for name, state in states.items():
        if state != "running":
            continue
        if name in start_set or name in keep_set:
            continue
        stop.append(name)
    return stop


def _switch_controllers(start_controllers: Sequence[str], keep_running: Sequence[str], list_proxy, switch_proxy, timeout: float) -> None:
    stop_controllers = _resolve_stop_controllers(start_controllers, keep_running, list_proxy)
    _announce(
        f"[joint_posture_demo] switch_controller start={list(start_controllers)} stop={stop_controllers} keep={list(keep_running)}"
    )
    response = switch_proxy(list(start_controllers), stop_controllers, SwitchControllerRequest.STRICT, False, timeout)
    if not response.ok:
        raise RuntimeError(
            f"switch_controller failed for start={list(start_controllers)} stop={stop_controllers}"
        )


def _wait_until_running(controller_name: str, list_proxy, timeout: float) -> None:
    deadline = time.monotonic() + timeout
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        states = _list_controller_states(list_proxy)
        if states.get(controller_name) == "running":
            _announce(f"[joint_posture_demo] controller running: {controller_name}")
            return
        rospy.sleep(0.1)
    raise RuntimeError(f"controller `{controller_name}` is not running after {timeout:.2f}s")


def _build_trajectory(joint_names: Sequence[str], current_joint_position: Sequence[float], target_joint_position: Sequence[float], duration: float) -> JointTrajectory:
    trajectory = JointTrajectory()
    trajectory.header.stamp = rospy.Time(0)
    trajectory.joint_names = list(joint_names)

    start_point = JointTrajectoryPoint()
    start_point.positions = [float(value) for value in current_joint_position]
    start_point.velocities = [0.0] * JOINT_DOF
    start_point.time_from_start = rospy.Duration(0.0)

    target_point = JointTrajectoryPoint()
    target_point.positions = [float(value) for value in target_joint_position]
    target_point.velocities = [0.0] * JOINT_DOF
    target_point.time_from_start = rospy.Duration(duration)

    trajectory.points = [start_point, target_point]
    return trajectory


def main() -> None:
    _ensure_ros_master_available()
    rospy.init_node("joint_posture_demo_sender", anonymous=True)

    controller_manager_ns = str(rospy.get_param("~controller_manager_ns", "/controller_manager"))
    position_controller_name = str(rospy.get_param("~position_controller_name", "position_joint_trajectory_controller"))
    command_topic = str(rospy.get_param("~command_topic", f"/{position_controller_name}/command"))
    franka_state_topic = str(rospy.get_param("~franka_state_topic", "/franka_state_controller/franka_states"))
    mode_state_topic = str(rospy.get_param("~mode_state_topic", "/on_orbit/mode_state"))
    controller_keep_running = [str(name) for name in rospy.get_param(
        "~controller_keep_running", ["franka_state_controller", "joint_state_controller"]
    )]
    restore_controller_profiles = {
        str(key): [str(name) for name in value]
        for key, value in rospy.get_param("~restore_controller_profiles", DEFAULT_RESTORE_CONTROLLER_PROFILES).items()
    }

    duration = float(rospy.get_param("~duration", 5.0))
    startup_delay = float(rospy.get_param("~startup_delay", 0.0))
    settle_time = float(rospy.get_param("~settle_time", 0.5))
    controller_manager_wait_timeout = float(rospy.get_param("~controller_manager_wait_timeout", 10.0))
    controller_switch_timeout = float(rospy.get_param("~controller_switch_timeout", 5.0))
    controller_running_timeout = float(rospy.get_param("~controller_running_timeout", 5.0))
    subscriber_wait_timeout = float(rospy.get_param("~subscriber_wait_timeout", 3.0))
    state_wait_timeout = float(rospy.get_param("~state_wait_timeout", 2.0))
    mode_state_timeout = float(rospy.get_param("~mode_state_timeout", 2.0))

    if duration <= 0.0:
        raise RuntimeError("~duration must be > 0")
    if controller_switch_timeout < 0.0:
        raise RuntimeError("~controller_switch_timeout must be >= 0")
    if controller_running_timeout <= 0.0:
        raise RuntimeError("~controller_running_timeout must be > 0")

    if startup_delay > 0.0:
        _announce(f"[joint_posture_demo] startup_delay={startup_delay:.2f}s before switching controllers")
        rospy.sleep(startup_delay)

    restore_controller_id = _resolve_restore_controller_id(mode_state_topic, mode_state_timeout)
    restore_controller_names = restore_controller_profiles.get(restore_controller_id, [])
    target_joint_position = _load_joint_position()
    franka_state = _read_message(franka_state_topic, FrankaState, state_wait_timeout, "FrankaState")
    current_joint_position = _normalize_joint_position(franka_state.q)
    joint_names = _joint_names_from_param_or_arm_id()

    switch_proxy = _create_service_proxy(
        f"{controller_manager_ns}/switch_controller", SwitchController, controller_manager_wait_timeout
    )
    load_proxy = _create_service_proxy(
        f"{controller_manager_ns}/load_controller", LoadController, controller_manager_wait_timeout
    )
    list_proxy = _create_service_proxy(
        f"{controller_manager_ns}/list_controllers", ListControllers, controller_manager_wait_timeout
    )

    position_controller_active = False
    try:
        _load_controller_if_needed(position_controller_name, list_proxy, load_proxy)
        _switch_controllers([position_controller_name], controller_keep_running, list_proxy, switch_proxy, controller_switch_timeout)
        _wait_until_running(position_controller_name, list_proxy, controller_running_timeout)
        position_controller_active = True

        pub = rospy.Publisher(command_topic, JointTrajectory, queue_size=1)
        rospy.sleep(0.2)
        _wait_for_subscribers(pub, command_topic, subscriber_wait_timeout)

        trajectory = _build_trajectory(joint_names, current_joint_position, target_joint_position, duration)
        _announce(
            f"[joint_posture_demo] publishing JointTrajectory duration={duration:.2f}s controller={position_controller_name} "
            f"target={target_joint_position}"
        )
        pub.publish(trajectory)
        rospy.sleep(0.2)
        _announce(f"[joint_posture_demo] command published on {command_topic}")

        if not restore_controller_names:
            _announce("[joint_posture_demo] no restore controller configured; leaving position controller active")
            position_controller_active = False
            return

        wait_time = max(0.0, duration + settle_time)
        if wait_time > 0.0:
            _announce(
                f"[joint_posture_demo] waiting {wait_time:.2f}s before restoring controller `{restore_controller_id}`"
            )
            rospy.sleep(wait_time)
    finally:
        if position_controller_active and restore_controller_names and not rospy.is_shutdown():
            for controller_name in restore_controller_names:
                _load_controller_if_needed(controller_name, list_proxy, load_proxy)
            _switch_controllers(restore_controller_names, controller_keep_running, list_proxy, switch_proxy, controller_switch_timeout)
            for controller_name in restore_controller_names:
                _wait_until_running(controller_name, list_proxy, controller_running_timeout)
            _announce(f"[joint_posture_demo] restored controller `{restore_controller_id}`")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        _announce(f"[joint_posture_demo] ERROR: {exc}")
        sys.exit(1)
