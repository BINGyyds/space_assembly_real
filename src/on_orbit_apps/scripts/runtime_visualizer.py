#!/usr/bin/env python3
"""Publish RViz-friendly runtime markers and paths for the on-orbit stack."""

from __future__ import annotations

from collections import deque
from typing import Deque, Dict, List, Optional, Tuple

import math

import rospy
from franka_msgs.msg import FrankaState
from geometry_msgs.msg import Point, Pose, PoseStamped
from sensor_msgs.msg import JointState
from nav_msgs.msg import Path
from on_orbit_msgs.msg import ControllerDebug, ModeState, PlannerStatus, ReferenceTrajectory
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray


def _make_color(r: float, g: float, b: float, a: float = 1.0) -> ColorRGBA:
    return ColorRGBA(r=r, g=g, b=b, a=a)


def _format_bool(value: bool) -> str:
    return "yes" if value else "no"


def _format_xyz(values) -> str:
    return "[" + ", ".join(f"{float(v):.3f}" for v in values) + "]"


def _canonicalize_quaternion_xyzw(values: Tuple[float, float, float, float]) -> Tuple[float, float, float, float]:
    x, y, z, w = [float(value) for value in values]
    if w < 0.0:
        return -x, -y, -z, -w
    return x, y, z, w


def _rotation_matrix_from_quaternion_xyzw(
    quaternion: Tuple[float, float, float, float]
) -> List[List[float]]:
    x, y, z, w = _canonicalize_quaternion_xyzw(quaternion)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        return [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]
    x /= norm
    y /= norm
    z /= norm
    w /= norm
    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z
    return [
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ]


def _transform_axis(
    pose: Pose,
    axis: Tuple[float, float, float],
    length: float,
) -> Point:
    rotation = _rotation_matrix_from_quaternion_xyzw(
        (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )
    )
    endpoint = Point()
    endpoint.x = pose.position.x + length * (
        rotation[0][0] * axis[0] + rotation[0][1] * axis[1] + rotation[0][2] * axis[2]
    )
    endpoint.y = pose.position.y + length * (
        rotation[1][0] * axis[0] + rotation[1][1] * axis[1] + rotation[1][2] * axis[2]
    )
    endpoint.z = pose.position.z + length * (
        rotation[2][0] * axis[0] + rotation[2][1] * axis[1] + rotation[2][2] * axis[2]
    )
    return endpoint


def _quaternion_from_rotation(rotation: List[List[float]]) -> Tuple[float, float, float, float]:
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
    if norm <= 1e-12:
        raise RuntimeError("invalid rotation matrix")
    return _canonicalize_quaternion_xyzw((x / norm, y / norm, z / norm, w / norm))


def _pose_from_franka_state(state: FrankaState) -> Pose:
    transform = list(state.O_T_EE)
    matrix = [[transform[row + 4 * col] for col in range(4)] for row in range(4)]
    rotation = [[matrix[row][col] for col in range(3)] for row in range(3)]
    x, y, z, w = _quaternion_from_rotation(rotation)

    pose = Pose()
    pose.position.x = float(matrix[0][3])
    pose.position.y = float(matrix[1][3])
    pose.position.z = float(matrix[2][3])
    pose.orientation.x = x
    pose.orientation.y = y
    pose.orientation.z = z
    pose.orientation.w = w
    return pose


class RuntimeVisualizer:
    def __init__(self) -> None:
        self.base_frame = str(rospy.get_param("~base_frame", "panda_link0"))
        self.arm_id = str(rospy.get_param("~arm_id", "panda"))
        self.mode_state_topic = str(rospy.get_param("~mode_state_topic", "/on_orbit/mode_state"))
        self.reference_topic = str(rospy.get_param("~reference_topic", "/on_orbit/reference"))
        self.franka_state_topic = str(
            rospy.get_param("~franka_state_topic", "/franka_state_controller/franka_states")
        )
        self.marker_topic = str(rospy.get_param("~marker_topic", "/on_orbit/visualization/markers"))
        self.reference_path_topic = str(
            rospy.get_param("~reference_path_topic", "/on_orbit/visualization/reference_path")
        )
        self.current_ee_path_topic = str(
            rospy.get_param("~current_ee_path_topic", "/on_orbit/visualization/current_ee_path")
        )
        self.publish_rate = float(rospy.get_param("~publish_rate", 10.0))
        self.current_ee_history_length = int(rospy.get_param("~current_ee_history_length", 200))
        self.current_ee_history_period = float(rospy.get_param("~current_ee_history_period", 0.1))
        self.show_runtime_text = bool(rospy.get_param("~show_runtime_text", True))
        self.show_base_frame = bool(rospy.get_param("~show_base_frame", False))
        self.show_current_ee_frame = bool(rospy.get_param("~show_current_ee_frame", True))
        self.show_current_ee_arrow = bool(rospy.get_param("~show_current_ee_arrow", True))
        self.show_current_ee_label = bool(rospy.get_param("~show_current_ee_label", True))
        self.show_reference_target = bool(rospy.get_param("~show_reference_target", True))
        self.show_reference_target_label = bool(rospy.get_param("~show_reference_target_label", True))
        self.current_ee_frame_axis_length = float(rospy.get_param("~current_ee_frame_axis_length", 0.12))
        self.current_ee_frame_axis_width = float(rospy.get_param("~current_ee_frame_axis_width", 0.01))

        # 从 FrankaState.q 提取关节角并发布 JointState。
        # 这使得 RViz RobotModel 能在没有 joint_state_controller 的场景下也跟踪关节运动。
        # 当主栈已经提供了 /joint_states 时，可把此选项关掉以避免重复发布。
        self.publish_joint_states = bool(rospy.get_param("~publish_joint_states", True))
        self.joint_state_output_topic = str(rospy.get_param("~joint_state_output_topic", "/joint_states"))
        self.joint_names = [f"{self.arm_id}_joint{i}" for i in range(1, 8)]
        self.text_scale = float(rospy.get_param("~text_scale", 0.05))

        self.planner_status_topics = rospy.get_param(
            "~planner_status_topics",
            {
                "decoupled": "/on_orbit/planners/decoupled/status",
                "se3": "/on_orbit/planners/se3/status",
            },
        )
        self.controller_debug_topics = rospy.get_param(
            "~controller_debug_topics",
            {},
        )
        self.shared_controller_debug_topic = str(
            rospy.get_param("~shared_controller_debug_topic", "/on_orbit/controller_debug/state")
        )
        self.controller_active_reference_pose_topics = rospy.get_param(
            "~controller_active_reference_pose_topics",
            {},
        )
        self.shared_controller_active_reference_pose_topic = str(
            rospy.get_param(
                "~shared_controller_active_reference_pose_topic",
                "/on_orbit/controller_debug/active_reference_pose",
            )
        )

        self.mode_state: Optional[ModeState] = None
        self.reference: Optional[ReferenceTrajectory] = None
        self.current_ee_pose: Optional[Pose] = None
        self.current_ee_history: Deque[PoseStamped] = deque(maxlen=max(1, self.current_ee_history_length))
        self.last_current_ee_history_stamp = rospy.Time(0)
        self.planner_status: Dict[str, PlannerStatus] = {}
        self.controller_debug: Dict[str, ControllerDebug] = {}
        self.controller_active_reference_pose: Dict[str, PoseStamped] = {}
        self.shared_controller_debug: Optional[ControllerDebug] = None
        self.shared_controller_active_reference_pose: Optional[PoseStamped] = None

        self.marker_pub = rospy.Publisher(self.marker_topic, MarkerArray, queue_size=5)
        self.reference_path_pub = rospy.Publisher(self.reference_path_topic, Path, queue_size=5)
        self.current_ee_path_pub = rospy.Publisher(self.current_ee_path_topic, Path, queue_size=5)
        if self.publish_joint_states:
            self.joint_state_pub = rospy.Publisher(self.joint_state_output_topic, JointState, queue_size=5)
        else:
            self.joint_state_pub = None

        self.mode_state_sub = rospy.Subscriber(self.mode_state_topic, ModeState, self._mode_state_cb, queue_size=5)
        self.reference_sub = rospy.Subscriber(
            self.reference_topic, ReferenceTrajectory, self._reference_cb, queue_size=5
        )
        self.franka_state_sub = rospy.Subscriber(
            self.franka_state_topic, FrankaState, self._franka_state_cb, queue_size=5
        )

        self.planner_status_subs = []
        for planner_id, topic in dict(self.planner_status_topics).items():
            self.planner_status_subs.append(
                rospy.Subscriber(topic, PlannerStatus, self._make_planner_status_cb(str(planner_id)), queue_size=5)
            )

        self.controller_debug_subs = []
        for controller_id, topic in dict(self.controller_debug_topics).items():
            self.controller_debug_subs.append(
                rospy.Subscriber(topic, ControllerDebug, self._make_controller_debug_cb(str(controller_id)), queue_size=5)
            )
        self.shared_controller_debug_sub = None
        if self.shared_controller_debug_topic:
            self.shared_controller_debug_sub = rospy.Subscriber(
                self.shared_controller_debug_topic,
                ControllerDebug,
                self._shared_controller_debug_cb,
                queue_size=5,
            )

        self.controller_active_reference_pose_subs = []
        for controller_id, topic in dict(self.controller_active_reference_pose_topics).items():
            self.controller_active_reference_pose_subs.append(
                rospy.Subscriber(topic, PoseStamped, self._make_controller_active_reference_pose_cb(str(controller_id)), queue_size=5)
            )
        self.shared_controller_active_reference_pose_sub = None
        if self.shared_controller_active_reference_pose_topic:
            self.shared_controller_active_reference_pose_sub = rospy.Subscriber(
                self.shared_controller_active_reference_pose_topic,
                PoseStamped,
                self._shared_controller_active_reference_pose_cb,
                queue_size=5,
            )

        rospy.Timer(rospy.Duration(1.0 / max(self.publish_rate, 1e-3)), self._publish)

    def _mode_state_cb(self, msg: ModeState) -> None:
        self.mode_state = msg

    def _reference_cb(self, msg: ReferenceTrajectory) -> None:
        self.reference = msg

    def _franka_state_cb(self, msg: FrankaState) -> None:
        pose = _pose_from_franka_state(msg)
        self.current_ee_pose = pose
        now = rospy.Time.now()
        if self.last_current_ee_history_stamp.is_zero() or (
            now - self.last_current_ee_history_stamp
        ).to_sec() >= self.current_ee_history_period:
            stamped = PoseStamped()
            stamped.header = Header(stamp=now, frame_id=self.base_frame)
            stamped.pose = pose
            self.current_ee_history.append(stamped)
            self.last_current_ee_history_stamp = now

        # 从 FrankaState.q 提取关节角并发布 JointState，驱动 RViz RobotModel。
        if self.joint_state_pub is not None and len(msg.q) >= 7:
            js = JointState()
            js.header = Header(stamp=now, frame_id="")
            js.name = self.joint_names
            js.position = list(msg.q[:7])
            if len(msg.dq) >= 7:
                js.velocity = list(msg.dq[:7])
            if len(msg.tau_J) >= 7:
                js.effort = list(msg.tau_J[:7])
            self.joint_state_pub.publish(js)

    def _make_planner_status_cb(self, planner_id: str):
        def _cb(msg: PlannerStatus) -> None:
            self.planner_status[planner_id] = msg

        return _cb

    def _make_controller_debug_cb(self, controller_id: str):
        def _cb(msg: ControllerDebug) -> None:
            self.controller_debug[controller_id] = msg

        return _cb

    def _shared_controller_debug_cb(self, msg: ControllerDebug) -> None:
        self.shared_controller_debug = msg

    def _make_controller_active_reference_pose_cb(self, controller_id: str):
        def _cb(msg: PoseStamped) -> None:
            self.controller_active_reference_pose[controller_id] = msg

        return _cb

    def _shared_controller_active_reference_pose_cb(self, msg: PoseStamped) -> None:
        self.shared_controller_active_reference_pose = msg

    def _publish(self, _event) -> None:
        self.marker_pub.publish(self._build_markers())
        self.reference_path_pub.publish(self._build_reference_path())
        self.current_ee_path_pub.publish(self._build_current_ee_path())

    def _build_reference_path(self) -> Path:
        path = Path()
        path.header = Header(stamp=rospy.Time.now(), frame_id=self.base_frame)
        if self.reference is None:
            return path

        for point in self.reference.points:
            if not point.has_pose:
                continue
            pose = PoseStamped()
            pose.header = Header(stamp=rospy.Time.now(), frame_id=point.frame_id or self.base_frame)
            pose.pose = point.pose
            path.poses.append(pose)
        return path

    def _build_current_ee_path(self) -> Path:
        path = Path()
        path.header = Header(stamp=rospy.Time.now(), frame_id=self.base_frame)
        path.poses = list(self.current_ee_history)
        return path

    def _build_markers(self) -> MarkerArray:
        markers = MarkerArray()
        if self.show_runtime_text:
            markers.markers.append(
                self._make_text_marker(
                    1,
                    "system",
                    self._mode_text(),
                    (0.0, -0.55, 0.80),
                    _make_color(0.95, 0.95, 0.95),
                )
            )
            markers.markers.append(
                self._make_text_marker(
                    2,
                    "planner",
                    self._planner_text(),
                    (0.0, -0.55, 0.62),
                    _make_color(0.40, 0.85, 1.00),
                )
            )
            markers.markers.append(
                self._make_text_marker(
                    3,
                    "controller",
                    self._controller_text(),
                    (0.0, -0.55, 0.44),
                    _make_color(0.55, 1.00, 0.55),
                )
            )
            markers.markers.append(
                self._make_text_marker(
                    4,
                    "reference",
                    self._reference_text(),
                    (0.0, -0.55, 0.26),
                    _make_color(1.00, 0.75, 0.35),
                )
            )

        if self.show_base_frame:
            base_pose = Pose()
            base_pose.orientation.w = 1.0
            markers.markers.extend(
                [
                    self._make_axis_marker(
                        5,
                        "base_frame",
                        base_pose,
                        (1.0, 0.0, 0.0),
                        self.current_ee_frame_axis_length,
                        _make_color(1.0, 0.15, 0.15),
                    ),
                    self._make_axis_marker(
                        6,
                        "base_frame",
                        base_pose,
                        (0.0, 1.0, 0.0),
                        self.current_ee_frame_axis_length,
                        _make_color(0.15, 1.0, 0.15),
                    ),
                    self._make_axis_marker(
                        7,
                        "base_frame",
                        base_pose,
                        (0.0, 0.0, 1.0),
                        self.current_ee_frame_axis_length,
                        _make_color(0.20, 0.45, 1.0),
                    ),
                ]
            )

        if self.show_current_ee_arrow:
            current_marker = self._make_pose_arrow_marker(
                10, "current_ee", self.current_ee_pose, _make_color(0.20, 0.95, 0.35)
            )
            markers.markers.append(current_marker)
        if self.show_current_ee_frame:
            markers.markers.extend(
                [
                    self._make_axis_marker(
                        12,
                        "current_ee_frame",
                        self.current_ee_pose,
                        (1.0, 0.0, 0.0),
                        self.current_ee_frame_axis_length,
                        _make_color(1.0, 0.15, 0.15),
                    ),
                    self._make_axis_marker(
                        13,
                        "current_ee_frame",
                        self.current_ee_pose,
                        (0.0, 1.0, 0.0),
                        self.current_ee_frame_axis_length,
                        _make_color(0.15, 1.0, 0.15),
                    ),
                    self._make_axis_marker(
                        14,
                        "current_ee_frame",
                        self.current_ee_pose,
                        (0.0, 0.0, 1.0),
                        self.current_ee_frame_axis_length,
                        _make_color(0.20, 0.45, 1.0),
                    ),
                ]
            )
        if self.show_current_ee_label:
            markers.markers.append(
                self._make_text_marker(
                    11,
                    "current_ee_label",
                    self._current_ee_label(),
                    (0.35, 0.35, 0.75),
                    _make_color(0.20, 0.95, 0.35),
                )
            )

        target_pose = self._active_reference_pose()
        if self.show_reference_target:
            markers.markers.append(
                self._make_pose_arrow_marker(20, "reference_target", target_pose, _make_color(1.00, 0.55, 0.05))
            )
        if self.show_reference_target_label:
            markers.markers.append(
                self._make_text_marker(
                    21,
                    "reference_target_label",
                    self._reference_target_label(),
                    (0.35, -0.35, 0.75),
                    _make_color(1.00, 0.55, 0.05),
                )
            )
        return markers

    def _mode_text(self) -> str:
        if self.mode_state is None:
            return "Mode: unavailable"
        return (
            f"Mode: {self.mode_state.mode}\n"
            f"Planner: {self.mode_state.active_planner} ({_format_bool(self.mode_state.planner_ready)})\n"
            f"Controller: {self.mode_state.active_controller} ({_format_bool(self.mode_state.controller_ready)})\n"
            f"Detail: {self.mode_state.detail or '-'}"
        )

    def _planner_text(self) -> str:
        if not self.planner_status:
            return "Planner status: unavailable"
        lines = ["Planner Status:"]
        for planner_id in sorted(self.planner_status.keys()):
            status = self.planner_status[planner_id]
            lines.append(f"{planner_id}: {status.state} ({status.progress:.2f})")
        return "\n".join(lines)

    def _active_controller_id(self) -> Optional[str]:
        if self.mode_state is not None and self.mode_state.active_controller:
            return self.mode_state.active_controller
        if self.shared_controller_debug is not None and self.shared_controller_debug.expected_mode:
            return self.shared_controller_debug.expected_mode
        if self.controller_debug:
            return next(iter(self.controller_debug.keys()))
        if self.controller_active_reference_pose:
            return next(iter(self.controller_active_reference_pose.keys()))
        return None

    def _active_controller_debug(self) -> Optional[ControllerDebug]:
        if self.shared_controller_debug is not None:
            return self.shared_controller_debug
        controller_id = self._active_controller_id()
        if controller_id is not None and controller_id in self.controller_debug:
            return self.controller_debug[controller_id]
        if self.controller_debug:
            return next(iter(self.controller_debug.values()))
        return None

    def _controller_text(self) -> str:
        debug = self._active_controller_debug()
        if debug is None:
            return "Controller debug: unavailable"
        error_line = "pose_err=unavailable"
        if debug.has_pose_error:
            error_line = (
                f"pos_err={_format_xyz(debug.position_error)} |e_p|={debug.position_error_norm:.4f}\n"
                f"ori_err={_format_xyz(debug.orientation_error_axis_angle)} |e_r|={debug.orientation_error_norm:.4f}"
            )
        contact_line = "contact=unavailable"
        if debug.has_contact_wrench:
            contact_line = (
                f"contact_f={_format_xyz(debug.contact_wrench[:3])} "
                f"contact_tau={_format_xyz(debug.contact_wrench[3:])}"
            )
        if debug.has_contact_alpha:
            contact_line += f" alpha={debug.contact_alpha:.4f}"
        hqp_line = ""
        if debug.has_hqp_solver_state:
            hqp_line = (
                f"HQP: {debug.hqp_solve_status_text or '-'} "
                f"(code={debug.hqp_solve_status}, degraded={_format_bool(debug.hqp_degraded)}, "
                f"solver={_format_bool(debug.hqp_solver_available)}, "
                f"l0={debug.hqp_level0_qp_status}, l1={debug.hqp_level1_qp_status})\n"
            )
        return (
            f"Controller Debug: {debug.controller_name or '-'}\n"
            f"traj={debug.active_trajectory_id or '-'} mode_ok={_format_bool(debug.mode_matches)} "
            f"active_point={_format_bool(debug.has_active_point)}\n"
            f"ref_age={debug.reference_age:.3f}s vel_norm={debug.command_velocity_norm:.3f} "
            f"tau_norm={debug.command_torque_norm:.3f}\n"
            f"{error_line}\n"
            f"{contact_line}\n"
            f"{hqp_line}"
            f"detail={debug.detail or '-'}"
        )

    def _reference_text(self) -> str:
        if self.reference is None:
            return "Reference: unavailable"
        return (
            f"Reference: {self.reference.trajectory_id or '-'}\n"
            f"mode={self.reference.control_mode or '-'} points={len(self.reference.points)} "
            f"hold={_format_bool(self.reference.hold_last_point)}\n"
            f"detail={self.reference.detail or '-'}"
        )

    def _current_ee_label(self) -> str:
        if self.current_ee_pose is None:
            return "Current EE: unavailable"
        p = self.current_ee_pose.position
        return f"Current EE (O_T_EE)\n[{p.x:.3f}, {p.y:.3f}, {p.z:.3f}]"

    def _reference_target_label(self) -> str:
        pose = self._active_reference_pose()
        if pose is None:
            return "Active Ref: unavailable"
        p = pose.position
        return f"Active Ref\n[{p.x:.3f}, {p.y:.3f}, {p.z:.3f}]"

    def _active_reference_pose(self) -> Optional[Pose]:
        if self.shared_controller_active_reference_pose is not None:
            debug = self.shared_controller_debug
            if debug is None or (debug.has_active_point and debug.has_reference_pose):
                return self.shared_controller_active_reference_pose.pose

        controller_id = self._active_controller_id()
        if controller_id is None:
            return None

        debug = self.controller_debug.get(controller_id)
        if debug is not None and (not debug.has_active_point or not debug.has_reference_pose):
            return None

        pose_msg = self.controller_active_reference_pose.get(controller_id)
        if pose_msg is not None:
            return pose_msg.pose

        return None

    def _latest_reference_pose(self) -> Optional[Pose]:
        if self.reference is None:
            return None
        for point in reversed(self.reference.points):
            if point.has_pose:
                return point.pose
        return None

    def _make_text_marker(
        self,
        marker_id: int,
        namespace: str,
        text: str,
        position: Tuple[float, float, float],
        color: ColorRGBA,
    ) -> Marker:
        marker = Marker()
        marker.header = Header(stamp=rospy.Time.now(), frame_id=self.base_frame)
        marker.ns = namespace
        marker.id = marker_id
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = position[0]
        marker.pose.position.y = position[1]
        marker.pose.position.z = position[2]
        marker.pose.orientation.w = 1.0
        marker.scale.z = self.text_scale
        marker.color = color
        marker.text = text
        return marker

    def _make_pose_arrow_marker(
        self,
        marker_id: int,
        namespace: str,
        pose: Optional[Pose],
        color: ColorRGBA,
    ) -> Marker:
        marker = Marker()
        marker.header = Header(stamp=rospy.Time.now(), frame_id=self.base_frame)
        marker.ns = namespace
        marker.id = marker_id
        if pose is None:
            marker.action = Marker.DELETE
            return marker
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose = pose
        marker.scale.x = 0.18
        marker.scale.y = 0.03
        marker.scale.z = 0.03
        marker.color = color
        return marker

    def _make_axis_marker(
        self,
        marker_id: int,
        namespace: str,
        pose: Optional[Pose],
        axis: Tuple[float, float, float],
        length: float,
        color: ColorRGBA,
    ) -> Marker:
        marker = Marker()
        marker.header = Header(stamp=rospy.Time.now(), frame_id=self.base_frame)
        marker.ns = namespace
        marker.id = marker_id
        if pose is None:
            marker.action = Marker.DELETE
            return marker
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.scale.x = self.current_ee_frame_axis_width
        marker.color = color
        start = Point()
        start.x = pose.position.x
        start.y = pose.position.y
        start.z = pose.position.z
        marker.points = [
            start,
            _transform_axis(pose, axis, length),
        ]
        return marker


def main() -> None:
    rospy.init_node("on_orbit_runtime_visualizer")
    RuntimeVisualizer()
    rospy.loginfo("%s started", rospy.get_name())
    rospy.spin()


if __name__ == "__main__":
    main()
