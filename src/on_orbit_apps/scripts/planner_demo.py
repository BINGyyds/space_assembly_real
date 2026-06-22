#!/usr/bin/env python3
"""Send manual planner commands for absolute, relative, or hold-current-pose experiments."""

import math
import time

import threading

import rospy
import yaml

from franka_msgs.msg import FrankaState
from on_orbit_msgs.msg import PlannerCommand, PlannerStatus


def _announce(message: str) -> None:
    print(message, flush=True)
    if rospy.core.is_initialized():
        rospy.loginfo(message)


def _resolve_target_type(name: str) -> int:
    mapping = {
        "absolute": PlannerCommand.TARGET_TYPE_ABSOLUTE,
        "relative_to_current_ee": PlannerCommand.TARGET_TYPE_RELATIVE_TO_CURRENT_EE,
        "hold_current_ee": PlannerCommand.TARGET_TYPE_HOLD_CURRENT_EE,
    }
    normalized = str(name).strip().lower()
    if normalized not in mapping:
        raise RuntimeError(
            f"unsupported target_type '{name}', expected one of {sorted(mapping.keys())}"
        )
    return mapping[normalized]


def _default_waypoints(relative_mode: bool = False):
    if relative_mode:
        return [
            {
                "position": [0.05, 0.0, 0.0],
                "orientation": [0.0, 0.0, 0.0],
            },
            {
                "position": [0.0, 0.05, 0.0],
                "orientation": [0.0, 0.0, 0.0],
            },
            {
                "position": [-0.05, -0.05, 0.0],
                "orientation": [0.0, 0.0, 0.0],
            },
        ]

    return [
        {
            "position": [0.4, 0.0, 0.4],
            "orientation": [0.0, 0.0, 0.0, 1.0],
        },
        {
            "position": [0.5, 0.2, 0.3],
            "orientation": [0.0, 0.0, 0.7071068, 0.7071068],
        },
        {
            "position": [0.4, 0.0, 0.4],
            "orientation": [0.0, 0.0, 0.0, 1.0],
        },
    ]


def _format_vector(values) -> str:
    return "[" + ", ".join(f"{float(value):.4f}" for value in values) + "]"


def _canonicalize_quaternion_xyzw(values):
    x, y, z, w = [float(value) for value in values]
    if w < 0.0:
        return [-x, -y, -z, -w]
    return [x, y, z, w]


def _rotation_matrix_to_quaternion_xyzw(rotation):
    r00, r01, r02 = rotation[0]
    r10, r11, r12 = rotation[1]
    r20, r21, r22 = rotation[2]
    trace = r00 + r11 + r22

    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (r21 - r12) / s
        y = (r02 - r20) / s
        z = (r10 - r01) / s
    elif r00 > r11 and r00 > r22:
        s = math.sqrt(1.0 + r00 - r11 - r22) * 2.0
        w = (r21 - r12) / s
        x = 0.25 * s
        y = (r01 + r10) / s
        z = (r02 + r20) / s
    elif r11 > r22:
        s = math.sqrt(1.0 + r11 - r00 - r22) * 2.0
        w = (r02 - r20) / s
        x = (r01 + r10) / s
        y = 0.25 * s
        z = (r12 + r21) / s
    else:
        s = math.sqrt(1.0 + r22 - r00 - r11) * 2.0
        w = (r10 - r01) / s
        x = (r02 + r20) / s
        y = (r12 + r21) / s
        z = 0.25 * s

    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-9:
        raise RuntimeError("invalid rotation matrix: cannot build quaternion")
    return _canonicalize_quaternion_xyzw([x / norm, y / norm, z / norm, w / norm])


def _so3_exponential_to_quaternion_xyzw(values):
    rx, ry, rz = [float(value) for value in values]
    theta = math.sqrt(rx * rx + ry * ry + rz * rz)
    if theta <= 1e-9:
        return [0.0, 0.0, 0.0, 1.0]

    half_theta = 0.5 * theta
    scale = math.sin(half_theta) / theta
    return _canonicalize_quaternion_xyzw([
        rx * scale,
        ry * scale,
        rz * scale,
        math.cos(half_theta),
    ])


def _franka_state_to_pose(state: FrankaState):
    transform = list(state.O_T_EE)
    if len(transform) != 16:
        raise RuntimeError("FrankaState.O_T_EE must contain 16 elements")

    matrix = [[transform[row + 4 * col] for col in range(4)] for row in range(4)]
    rotation = [[matrix[row][col] for col in range(3)] for row in range(3)]
    position = [float(matrix[0][3]), float(matrix[1][3]), float(matrix[2][3])]
    orientation = _rotation_matrix_to_quaternion_xyzw(rotation)
    return position, orientation, rotation


def _wait_for_subscribers(pub, topic: str, timeout: float) -> None:
    if timeout <= 0.0:
        return

    deadline = time.monotonic() + timeout
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        connections = pub.get_num_connections()
        if connections > 0:
            _announce(f"[planner_demo] planner command subscribers ready on {topic}: {connections}")
            return
        rospy.sleep(0.1)
    raise RuntimeError(f"no planner subscribers connected to {topic}")


def _wait_for_planner_response(planner_id: str, timeout: float = 3.0) -> bool:
    """Subscribe to the planner's status topic and wait for an acknowledgement.

    The planner node publishes ``PlannerStatus(state='received')`` immediately
    upon receiving a ``PlannerCommand``.  We treat any of ``received``,
    ``ready``, or ``error`` as proof that the command was delivered and
    processed.

    To avoid false positives from the planner heartbeat repeating a previous
    ``state='ready'``, we use a two-phase approach:

    1. **Drain phase** (brief): ignore any messages that arrive within the
       first ``drain_seconds`` after subscribing — these are stale heartbeats.
    2. **Wait phase**: only messages arriving after the drain window are
       considered genuine acknowledgements.
    """
    status_topic = f"/on_orbit/planners/{planner_id}/status"
    event = threading.Event()
    result = {"state": None}
    drain_until = time.monotonic() + 0.5  # ignore stale heartbeats for 0.5s

    def _cb(msg: PlannerStatus) -> None:
        if time.monotonic() < drain_until:
            return  # skip stale heartbeat messages
        if msg.state in ("received", "ready", "error"):
            result["state"] = msg.state
            event.set()

    sub = rospy.Subscriber(status_topic, PlannerStatus, _cb, queue_size=5)
    try:
        acknowledged = event.wait(timeout=timeout)
    finally:
        sub.unregister()

    if acknowledged:
        _announce(
            f"[planner_demo] planner acknowledged command "
            f"(state={result['state']}, topic={status_topic})"
        )
    else:
        _announce(
            f"[planner_demo] no acknowledgement from planner within {timeout:.1f}s "
            f"(topic={status_topic})"
        )
    return acknowledged


def _publish_with_confirmation(pub, cmd, planner_id: str, command_topic: str, ack_timeout: float) -> None:
    """Publish a PlannerCommand with acknowledgement confirmation and retry."""
    _announce(
        "[planner_demo] publishing PlannerCommand "
        f"task_id={cmd.task_id}"
    )
    pub.publish(cmd)
    rospy.sleep(0.3)

    confirmed = _wait_for_planner_response(planner_id, timeout=ack_timeout)
    if not confirmed:
        _announce("[planner_demo] no acknowledgement, re-publishing command")
        pub.publish(cmd)
        rospy.sleep(0.3)
        confirmed = _wait_for_planner_response(planner_id, timeout=ack_timeout)

    if confirmed:
        _announce(f"[planner_demo] command delivered successfully on {command_topic}")
    else:
        _announce(
            f"[planner_demo] WARNING: command sent on {command_topic} but no planner acknowledgement received. "
            "Check that the planner node is running and subscribed."
        )
    rospy.sleep(0.3)


def _read_current_pose(topic: str, timeout: float, required: bool):
    if timeout <= 0.0:
        return None

    _announce(f"[planner_demo] waiting for current robot state on {topic}")
    try:
        state = rospy.wait_for_message(topic, FrankaState, timeout=timeout)
    except rospy.ROSException as exc:
        if required:
            raise RuntimeError(f"failed to read current robot state from {topic}: {exc}") from exc
        _announce(f"[planner_demo] current robot state unavailable on {topic}: {exc}")
        return None

    position, orientation, rotation = _franka_state_to_pose(state)
    _announce(
        f"[planner_demo] current EE pose position={_format_vector(position)} orientation_xyzw={_format_vector(orientation)}"
    )
    return position, orientation, rotation


def _summarize_waypoints(waypoints) -> str:
    if not waypoints:
        return "0 waypoints"
    first = waypoints[0]
    last = waypoints[-1]
    return (
        f"{len(waypoints)} waypoints, first_pos={_format_vector(first['position'])}, "
        f"last_pos={_format_vector(last['position'])}"
    )


def main():
    rospy.init_node("planner_demo_sender", anonymous=True)
    pub = rospy.Publisher("/on_orbit/planner/command", PlannerCommand, queue_size=10)
    startup_delay = float(rospy.get_param("~startup_delay", 0.0))
    if startup_delay > 0.0:
        _announce(f"[planner_demo] startup_delay={startup_delay:.2f}s before publishing PlannerCommand")
        rospy.sleep(startup_delay)
    rospy.sleep(0.5)

    command_topic = rospy.resolve_name("/on_orbit/planner/command")
    franka_state_topic = rospy.get_param("~franka_state_topic", "/franka_state_controller/franka_states")
    subscriber_wait_timeout = float(rospy.get_param("~subscriber_wait_timeout", 3.0))
    state_wait_timeout = float(rospy.get_param("~state_wait_timeout", 2.0))

    planner_id = rospy.get_param("~planner_id", "se3")
    preferred_controller = rospy.get_param(
        "~preferred_controller", "hqp" if planner_id == "se3" else "imp"
    )
    target_type_name = rospy.get_param("~target_type", "absolute")
    target_type = _resolve_target_type(target_type_name)
    hold_position = bool(rospy.get_param("~hold_position", True))

    _announce(
        f"[planner_demo] planner={planner_id} target_type={target_type_name} preferred_controller={preferred_controller}"
    )
    _announce(f"[planner_demo] command_topic={command_topic}")

    _wait_for_subscribers(pub, command_topic, subscriber_wait_timeout)

    options = {
        "prepend_current_pose": bool(rospy.get_param("~prepend_current_pose", True)),
    }
    option_overrides = {}
    for key in ("v_max", "w_max", "a_max", "alpha_max", "trajectory_dt"):
        param_name = f"~{key}"
        if rospy.has_param(param_name):
            raw_value = rospy.get_param(param_name)
            if isinstance(raw_value, list):
                value = [float(item) for item in raw_value]
            else:
                value = float(raw_value)
            options[key] = value
            option_overrides[key] = value
    if option_overrides:
        _announce(f"[planner_demo] explicit planner option overrides: {option_overrides}")
    else:
        _announce("[planner_demo] no explicit planner option overrides provided; planner node defaults remain in effect")
    if rospy.has_param("~segment_durations"):
        options["segment_durations"] = rospy.get_param("~segment_durations")

    use_waypoints = bool(rospy.get_param("~use_waypoints", False))
    if target_type == PlannerCommand.TARGET_TYPE_HOLD_CURRENT_EE:
        use_waypoints = False

    has_target_position = rospy.has_param("~target_position")
    has_target_orientation = rospy.has_param("~target_orientation")
    absolute_target_needs_current_pose = (
        target_type == PlannerCommand.TARGET_TYPE_ABSOLUTE
        and not use_waypoints
        and (not has_target_position or not has_target_orientation)
    )
    should_read_current_pose = (
        absolute_target_needs_current_pose
        or bool(rospy.get_param("~print_current_pose", True))
    )
    current_pose = None
    if should_read_current_pose:
        current_pose = _read_current_pose(
            franka_state_topic,
            state_wait_timeout,
            absolute_target_needs_current_pose,
        )

    cmd = PlannerCommand()
    cmd.header.stamp = rospy.Time.now()
    cmd.planner_id = planner_id
    cmd.task_id = rospy.get_param("~task_id", "demo_task_001")
    cmd.target_type = target_type
    cmd.preferred_controller = preferred_controller
    cmd.hold_position = hold_position

    if use_waypoints:
        options["waypoints"] = rospy.get_param(
            "~waypoints",
            _default_waypoints(target_type == PlannerCommand.TARGET_TYPE_RELATIVE_TO_CURRENT_EE),
        )
        _announce(f"[planner_demo] using waypoint mode: {_summarize_waypoints(options['waypoints'])}")
    elif target_type != PlannerCommand.TARGET_TYPE_HOLD_CURRENT_EE:
        if target_type == PlannerCommand.TARGET_TYPE_ABSOLUTE:
            if current_pose is not None:
                current_position, current_orientation, _ = current_pose
            else:
                current_position, current_orientation = None, None

            if has_target_position:
                position = list(rospy.get_param("~target_position"))
            else:
                if current_position is None:
                    raise RuntimeError("absolute target_position omitted but current robot state is unavailable")
                position = list(current_position)
                _announce("[planner_demo] absolute target_position omitted; keeping current EE position")

            if has_target_orientation:
                orientation = _canonicalize_quaternion_xyzw(rospy.get_param("~target_orientation"))
            else:
                if current_orientation is None:
                    raise RuntimeError("absolute target_orientation omitted but current robot state is unavailable")
                orientation = _canonicalize_quaternion_xyzw(current_orientation)
                _announce("[planner_demo] absolute target_orientation omitted; keeping current EE orientation")
        else:
            position = list(rospy.get_param("~target_position", [0.0, 0.0, 0.0]))
            if has_target_orientation:
                orientation_so3 = [float(value) for value in rospy.get_param("~target_orientation")]
                if len(orientation_so3) != 3:
                    raise RuntimeError(
                        "relative target_orientation must be a 3D so3 vector [rx, ry, rz] in radians"
                    )
                _announce(
                    "[planner_demo] relative_to_current_ee uses base/world-frame translation offsets "
                    "and a right-multiplied so3 orientation increment"
                )
            else:
                orientation_so3 = [0.0, 0.0, 0.0]
                options["relative_orientation_defaulted_to_zero_so3"] = True
                _announce(
                    "[planner_demo] relative target_orientation omitted; using zero so3 increment "
                    "so the planner keeps the anchor orientation unchanged"
                )
            orientation = _so3_exponential_to_quaternion_xyzw(orientation_so3)
            options["relative_orientation_so3"] = list(orientation_so3)
        orientation = _canonicalize_quaternion_xyzw(orientation)
        frame_id_default = "panda_link0"
        cmd.target_pose.header.stamp = cmd.header.stamp
        cmd.target_pose.header.frame_id = rospy.get_param("~target_frame", frame_id_default)
        cmd.target_pose.pose.position.x = float(position[0])
        cmd.target_pose.pose.position.y = float(position[1])
        cmd.target_pose.pose.position.z = float(position[2])
        cmd.target_pose.pose.orientation.x = float(orientation[0])
        cmd.target_pose.pose.orientation.y = float(orientation[1])
        cmd.target_pose.pose.orientation.z = float(orientation[2])
        cmd.target_pose.pose.orientation.w = float(orientation[3])

        if target_type == PlannerCommand.TARGET_TYPE_RELATIVE_TO_CURRENT_EE:
            _announce(
                "[planner_demo] requested relative target "
                f"position={_format_vector(position)} "
                f"orientation_so3={_format_vector(orientation_so3)} "
                f"orientation_increment_xyzw={_format_vector(orientation)}"
            )
        else:
            _announce(
                f"[planner_demo] requested target position={_format_vector(position)} "
                f"orientation_xyzw={_format_vector(orientation)}"
            )

        if target_type == PlannerCommand.TARGET_TYPE_RELATIVE_TO_CURRENT_EE:
            _announce(
                "[planner_demo] planner will anchor this relative command to the previous planned endpoint "
                "when available; otherwise it will fall back to the current EE pose"
            )
    else:
        _announce("[planner_demo] hold_current_ee command: planner will publish a hold trajectory at current pose")

    cmd.options_yaml = yaml.safe_dump(options, sort_keys=False)

    ack_timeout = float(rospy.get_param("~ack_timeout", 3.0))
    _publish_with_confirmation(pub, cmd, planner_id, command_topic, ack_timeout)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"[planner_demo] failed: {exc}", flush=True)
        raise
