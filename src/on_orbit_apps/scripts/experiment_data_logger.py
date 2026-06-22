#!/usr/bin/env python3
from __future__ import annotations

"""Persist experiment-related ROS data into structured files under the configured log root."""

import json
import os
import socket
import threading
import time
import uuid
from typing import Any, Dict, Optional

import rospy
from franka_msgs.msg import FrankaState
from geometry_msgs.msg import PoseStamped
from on_orbit_msgs.msg import ControllerDebug, ModeState, PlannerCommand, PlannerStatus, ReferenceTrajectory
from std_msgs.msg import String


def _ros_time_to_float(stamp) -> float:
    return float(stamp.to_sec()) if stamp is not None else 0.0


def _now_wall_time() -> float:
    return time.time()


def _wall_time_iso(ts: Optional[float] = None) -> str:
    if ts is None:
        ts = _now_wall_time()
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(ts))


def _safe_name(name: str, fallback: str) -> str:
    text = str(name or "").strip()
    if not text:
        return fallback
    sanitized = "".join(ch if ch.isalnum() or ch in ("-", "_", ".") else "_" for ch in text)
    return sanitized or fallback


def _safe_path_segments(path_like: str) -> list[str]:
    raw = str(path_like or "").replace("\\", "/")
    segments = []
    for part in raw.split("/"):
        part = part.strip()
        if not part or part in (".", ".."):
            continue
        segments.append(_safe_name(part, "group"))
    return segments


def _canonicalize_quaternion_xyzw(x: float, y: float, z: float, w: float) -> Dict[str, float]:
    if float(w) < 0.0:
        return {"x": -float(x), "y": -float(y), "z": -float(z), "w": -float(w)}
    return {"x": float(x), "y": float(y), "z": float(z), "w": float(w)}


def _rotation_matrix_to_quaternion_xyzw(rotation) -> Dict[str, float]:
    r00, r01, r02 = rotation[0]
    r10, r11, r12 = rotation[1]
    r20, r21, r22 = rotation[2]
    trace = r00 + r11 + r22

    if trace > 0.0:
        s = (trace + 1.0) ** 0.5 * 2.0
        w = 0.25 * s
        x = (r21 - r12) / s
        y = (r02 - r20) / s
        z = (r10 - r01) / s
    elif r00 > r11 and r00 > r22:
        s = (1.0 + r00 - r11 - r22) ** 0.5 * 2.0
        w = (r21 - r12) / s
        x = 0.25 * s
        y = (r01 + r10) / s
        z = (r02 + r20) / s
    elif r11 > r22:
        s = (1.0 + r11 - r00 - r22) ** 0.5 * 2.0
        w = (r02 - r20) / s
        x = (r01 + r10) / s
        y = 0.25 * s
        z = (r12 + r21) / s
    else:
        s = (1.0 + r22 - r00 - r11) ** 0.5 * 2.0
        w = (r10 - r01) / s
        x = (r02 + r20) / s
        y = (r12 + r21) / s
        z = 0.25 * s

    norm = max((x * x + y * y + z * z + w * w) ** 0.5, 1e-12)
    return _canonicalize_quaternion_xyzw(x / norm, y / norm, z / norm, w / norm)


def _franka_state_to_pose(state: FrankaState) -> Dict[str, Any]:
    transform = list(state.O_T_EE)
    if len(transform) != 16:
        return {}

    matrix = [[transform[row + 4 * col] for col in range(4)] for row in range(4)]
    rotation = [[matrix[row][col] for col in range(3)] for row in range(3)]
    return {
        "frame_id": "",
        "position": {
            "x": float(matrix[0][3]),
            "y": float(matrix[1][3]),
            "z": float(matrix[2][3]),
        },
        "orientation_xyzw": _rotation_matrix_to_quaternion_xyzw(rotation),
    }


def _mode_state_to_dict(msg: Optional[ModeState]) -> Optional[Dict[str, Any]]:
    if msg is None:
        return None
    return {
        "stamp": _ros_time_to_float(msg.header.stamp),
        "mode": msg.mode,
        "active_planner": msg.active_planner,
        "active_controller": msg.active_controller,
        "planner_ready": bool(msg.planner_ready),
        "controller_ready": bool(msg.controller_ready),
        "detail": msg.detail,
    }


def _planner_status_to_dict(msg: PlannerStatus) -> Dict[str, Any]:
    return {
        "stamp": _ros_time_to_float(msg.header.stamp),
        "planner_id": msg.planner_id,
        "state": msg.state,
        "progress": float(msg.progress),
        "detail": msg.detail,
    }


def _planner_command_to_dict(msg: PlannerCommand) -> Dict[str, Any]:
    return {
        "stamp": _ros_time_to_float(msg.header.stamp),
        "planner_id": msg.planner_id,
        "task_id": msg.task_id,
        "target_type": int(msg.target_type),
        "hold_position": bool(msg.hold_position),
        "preferred_controller": msg.preferred_controller,
        "target_pose": {
            "frame_id": msg.target_pose.header.frame_id,
            "position": {
                "x": float(msg.target_pose.pose.position.x),
                "y": float(msg.target_pose.pose.position.y),
                "z": float(msg.target_pose.pose.position.z),
            },
            "orientation_xyzw": {
                **_canonicalize_quaternion_xyzw(
                    msg.target_pose.pose.orientation.x,
                    msg.target_pose.pose.orientation.y,
                    msg.target_pose.pose.orientation.z,
                    msg.target_pose.pose.orientation.w,
                )
            },
        },
        "options_yaml": msg.options_yaml,
    }


def _reference_point_to_dict(point) -> Dict[str, Any]:
    data: Dict[str, Any] = {
        "time_from_start": float(point.time_from_start.to_sec()),
        "frame_id": point.frame_id,
        "detail": point.detail,
        "has_pose": bool(point.has_pose),
        "has_twist": bool(point.has_twist),
        "has_acceleration": bool(point.has_acceleration),
        "has_body_twist": bool(point.has_body_twist),
        "has_body_acceleration": bool(point.has_body_acceleration),
        "has_wrench": bool(point.has_wrench),
        "has_joint_position": bool(point.has_joint_position),
        "has_joint_velocity": bool(point.has_joint_velocity),
    }

    if point.has_pose:
        data["pose"] = {
            "position": {
                "x": float(point.pose.position.x),
                "y": float(point.pose.position.y),
                "z": float(point.pose.position.z),
            },
            "orientation_xyzw": {
                **_canonicalize_quaternion_xyzw(
                    point.pose.orientation.x,
                    point.pose.orientation.y,
                    point.pose.orientation.z,
                    point.pose.orientation.w,
                )
            },
        }

    if point.has_twist:
        data["twist"] = {
            "linear": [float(point.twist.linear.x), float(point.twist.linear.y), float(point.twist.linear.z)],
            "angular": [float(point.twist.angular.x), float(point.twist.angular.y), float(point.twist.angular.z)],
        }

    if point.has_acceleration:
        data["acceleration"] = {
            "linear": [
                float(point.acceleration.linear.x),
                float(point.acceleration.linear.y),
                float(point.acceleration.linear.z),
            ],
            "angular": [
                float(point.acceleration.angular.x),
                float(point.acceleration.angular.y),
                float(point.acceleration.angular.z),
            ],
        }

    if point.has_body_twist:
        data["body_twist"] = {
            "linear": [
                float(point.body_twist.linear.x),
                float(point.body_twist.linear.y),
                float(point.body_twist.linear.z),
            ],
            "angular": [
                float(point.body_twist.angular.x),
                float(point.body_twist.angular.y),
                float(point.body_twist.angular.z),
            ],
        }

    if point.has_body_acceleration:
        data["body_acceleration"] = {
            "linear": [
                float(point.body_acceleration.linear.x),
                float(point.body_acceleration.linear.y),
                float(point.body_acceleration.linear.z),
            ],
            "angular": [
                float(point.body_acceleration.angular.x),
                float(point.body_acceleration.angular.y),
                float(point.body_acceleration.angular.z),
            ],
        }

    if point.has_wrench:
        data["wrench"] = {
            "force": [float(point.wrench.force.x), float(point.wrench.force.y), float(point.wrench.force.z)],
            "torque": [float(point.wrench.torque.x), float(point.wrench.torque.y), float(point.wrench.torque.z)],
        }

    if point.has_joint_position:
        data["joint_position"] = {
            "name": list(point.joint_position.name),
            "position": [float(v) for v in point.joint_position.position],
        }

    if point.has_joint_velocity:
        data["joint_velocity"] = {
            "name": list(point.joint_velocity.name),
            "velocity": [float(v) for v in point.joint_velocity.velocity],
        }

    return data


def _reference_to_dict(msg: ReferenceTrajectory) -> Dict[str, Any]:
    return {
        "stamp": _ros_time_to_float(msg.header.stamp),
        "source": msg.source,
        "control_mode": msg.control_mode,
        "trajectory_id": msg.trajectory_id,
        "hold_last_point": bool(msg.hold_last_point),
        "detail": msg.detail,
        "point_count": len(msg.points),
        "points": [_reference_point_to_dict(point) for point in msg.points],
    }


def _reference_summary_to_dict(msg: Optional[ReferenceTrajectory]) -> Optional[Dict[str, Any]]:
    if msg is None:
        return None
    return {
        "stamp": _ros_time_to_float(msg.header.stamp),
        "source": msg.source,
        "control_mode": msg.control_mode,
        "trajectory_id": msg.trajectory_id,
        "hold_last_point": bool(msg.hold_last_point),
        "detail": msg.detail,
        "point_count": len(msg.points),
        "nominal_duration": float(msg.points[-1].time_from_start.to_sec()) if msg.points else 0.0,
    }


def _controller_debug_to_dict(msg: ControllerDebug) -> Dict[str, Any]:
    data: Dict[str, Any] = {
        "stamp": _ros_time_to_float(msg.header.stamp),
        "controller_name": msg.controller_name,
        "expected_mode": msg.expected_mode,
        "received_mode": msg.received_mode,
        "active_trajectory_id": msg.active_trajectory_id,
        "has_trajectory": bool(msg.has_trajectory),
        "mode_matches": bool(msg.mode_matches),
        "has_active_point": bool(msg.has_active_point),
        "hold_last_point": bool(msg.hold_last_point),
        "reference_age": float(msg.reference_age),
        "sample_time_from_start": float(msg.sample_time_from_start),
        "last_point_time": float(msg.last_point_time),
        "command_timeout": float(msg.command_timeout),
        "max_joint_velocity": float(msg.max_joint_velocity),
        "max_delta_torque": float(msg.max_delta_torque),
        "command_velocity_norm": float(msg.command_velocity_norm),
        "command_torque_norm": float(msg.command_torque_norm),
        "desired_joint_velocity": [float(v) for v in msg.desired_joint_velocity],
        "commanded_joint_torque": [float(v) for v in msg.commanded_joint_torque],
        "measured_joint_velocity": [float(v) for v in msg.measured_joint_velocity],
        "measured_joint_torque_external": [float(v) for v in msg.measured_joint_torque_external],
        "has_reference_pose": bool(msg.has_reference_pose),
        "has_measured_pose": bool(msg.has_measured_pose),
        "has_pose_error": bool(msg.has_pose_error),
        "position_error": [float(v) for v in msg.position_error],
        "orientation_error_axis_angle": [float(v) for v in msg.orientation_error_axis_angle],
        "position_error_norm": float(msg.position_error_norm),
        "orientation_error_norm": float(msg.orientation_error_norm),
        "has_contact_wrench": bool(msg.has_contact_wrench),
        "contact_wrench": [float(v) for v in msg.contact_wrench],
        "has_raw_eef_force": bool(msg.has_raw_eef_force),
        "raw_eef_force": [float(v) for v in msg.raw_eef_force],
        "has_contact_alpha": bool(msg.has_contact_alpha),
        "contact_alpha": float(msg.contact_alpha),
        "has_hqp_solver_state": bool(msg.has_hqp_solver_state),
        "hqp_solver_available": bool(msg.hqp_solver_available),
        "hqp_solve_status": int(msg.hqp_solve_status),
        "hqp_solve_status_text": str(msg.hqp_solve_status_text),
        "hqp_degraded": bool(msg.hqp_degraded),
        "hqp_level0_qp_status": int(msg.hqp_level0_qp_status),
        "hqp_level1_qp_status": int(msg.hqp_level1_qp_status),
        "detail": msg.detail,
    }

    if msg.has_reference_pose:
        data["reference_pose"] = {
            "position": {
                "x": float(msg.reference_pose.position.x),
                "y": float(msg.reference_pose.position.y),
                "z": float(msg.reference_pose.position.z),
            },
            "orientation_xyzw": {
                **_canonicalize_quaternion_xyzw(
                    msg.reference_pose.orientation.x,
                    msg.reference_pose.orientation.y,
                    msg.reference_pose.orientation.z,
                    msg.reference_pose.orientation.w,
                )
            },
        }

    if msg.has_measured_pose:
        data["measured_pose"] = {
            "position": {
                "x": float(msg.measured_pose.position.x),
                "y": float(msg.measured_pose.position.y),
                "z": float(msg.measured_pose.position.z),
            },
            "orientation_xyzw": {
                **_canonicalize_quaternion_xyzw(
                    msg.measured_pose.orientation.x,
                    msg.measured_pose.orientation.y,
                    msg.measured_pose.orientation.z,
                    msg.measured_pose.orientation.w,
                )
            },
        }

    return data


def _franka_state_summary_to_dict(msg: Optional[FrankaState]) -> Optional[Dict[str, Any]]:
    if msg is None:
        return None
    return {
        "stamp": _ros_time_to_float(msg.header.stamp),
        "ee_pose": _franka_state_to_pose(msg),
        "q": [float(v) for v in msg.q],
        "dq": [float(v) for v in msg.dq],
        "tau_ext_hat_filtered": [float(v) for v in msg.tau_ext_hat_filtered],
    }


def _pose_stamped_to_dict(msg: Optional[PoseStamped]) -> Optional[Dict[str, Any]]:
    if msg is None:
        return None
    return {
        "stamp": _ros_time_to_float(msg.header.stamp),
        "frame_id": msg.header.frame_id,
        "position": {
            "x": float(msg.pose.position.x),
            "y": float(msg.pose.position.y),
            "z": float(msg.pose.position.z),
        },
        "orientation_xyzw": {
            **_canonicalize_quaternion_xyzw(
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            )
        },
    }


class ExperimentDataLogger:
    def __init__(self) -> None:
        self.node_name = rospy.get_name()
        self.lock = threading.Lock()

        self.log_root = str(rospy.get_param("~log_root", "/workspace/closed"))
        self.session_prefix = str(rospy.get_param("~session_prefix", "experiment"))
        self.session_group = str(rospy.get_param("~session_group", "")).strip()
        self.sample_rate = float(rospy.get_param("~sample_rate", 10.0))
        self.base_frame = str(rospy.get_param("~base_frame", "panda_link0"))
        self.session_duration = max(0.0, float(rospy.get_param("~session_duration", 0.0)))
        self.duration_start_event = str(rospy.get_param("~duration_start_event", "planner_command")).strip() or "planner_command"
        self.shutdown_on_duration = bool(rospy.get_param("~shutdown_on_duration", False))

        self.mode_state_topic = str(rospy.get_param("~mode_state_topic", "/on_orbit/mode_state"))
        self.reference_topic = str(rospy.get_param("~reference_topic", "/on_orbit/reference"))
        self.franka_state_topic = str(rospy.get_param("~franka_state_topic", "/franka_state_controller/franka_states"))
        self.planner_command_topic = str(rospy.get_param("~planner_command_topic", "/on_orbit/planner/command"))
        self.supervisor_events_topic = str(
            rospy.get_param("~supervisor_events_topic", "/on_orbit_supervisor/debug/events")
        )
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
        self.last_planner_command: Optional[PlannerCommand] = None
        self.last_reference: Optional[ReferenceTrajectory] = None
        self.last_franka_state: Optional[FrankaState] = None
        self.planner_status: Dict[str, PlannerStatus] = {}
        self.controller_debug: Dict[str, ControllerDebug] = {}
        self.shared_controller_debug: Optional[ControllerDebug] = None
        self.controller_active_reference_pose: Dict[str, PoseStamped] = {}
        self.shared_controller_active_reference_pose: Optional[PoseStamped] = None
        self.last_mode_signature: Optional[str] = None
        self.command_dump_index = 0
        self.reference_dump_index = 0
        self.session_finished = False
        self.session_duration_started = False
        self.session_duration_started_wall_time: Optional[float] = None
        self.session_duration_timer = None

        self.session_dir, self.group_dir, self.commands_dir, self.references_dir = self._prepare_session_directories()
        self.events_path = os.path.join(self.session_dir, "events.jsonl")
        self.samples_path = os.path.join(self.session_dir, "samples.jsonl")
        self.metadata_path = os.path.join(self.session_dir, "metadata.json")
        self.controller_debug_stream_path = os.path.join(self.session_dir, "controller_debug.jsonl")
        self.active_reference_pose_stream_path = os.path.join(self.session_dir, "active_reference_pose.jsonl")
        self.events_fp = open(self.events_path, "a", encoding="utf-8", buffering=1)
        self.samples_fp = open(self.samples_path, "a", encoding="utf-8", buffering=1)
        self.controller_debug_stream_fp = open(self.controller_debug_stream_path, "a", encoding="utf-8", buffering=1)
        self.active_reference_pose_stream_fp = open(self.active_reference_pose_stream_path, "a", encoding="utf-8", buffering=1)

        self._write_metadata()

        self.mode_state_sub = rospy.Subscriber(self.mode_state_topic, ModeState, self._mode_state_cb, queue_size=20)
        self.reference_sub = rospy.Subscriber(
            self.reference_topic, ReferenceTrajectory, self._reference_cb, queue_size=20
        )
        self.franka_state_sub = rospy.Subscriber(
            self.franka_state_topic, FrankaState, self._franka_state_cb, queue_size=20
        )
        self.planner_command_sub = rospy.Subscriber(
            self.planner_command_topic, PlannerCommand, self._planner_command_cb, queue_size=20
        )
        self.supervisor_events_sub = rospy.Subscriber(
            self.supervisor_events_topic, String, self._make_text_event_cb("supervisor_event"), queue_size=100
        )

        self.planner_status_subs = []
        for planner_id, topic in dict(self.planner_status_topics).items():
            self.planner_status_subs.append(
                rospy.Subscriber(topic, PlannerStatus, self._make_planner_status_cb(str(planner_id)), queue_size=20)
            )

        self.controller_debug_subs = []
        for controller_id, topic in dict(self.controller_debug_topics).items():
            self.controller_debug_subs.append(
                rospy.Subscriber(topic, ControllerDebug, self._make_controller_debug_cb(str(controller_id)), queue_size=20)
            )
        self.shared_controller_debug_sub = None
        if self.shared_controller_debug_topic:
            self.shared_controller_debug_sub = rospy.Subscriber(
                self.shared_controller_debug_topic,
                ControllerDebug,
                self._shared_controller_debug_cb,
                queue_size=20,
            )

        self.controller_active_reference_pose_subs = []
        for controller_id, topic in dict(self.controller_active_reference_pose_topics).items():
            self.controller_active_reference_pose_subs.append(
                rospy.Subscriber(topic, PoseStamped, self._make_controller_active_reference_pose_cb(str(controller_id)), queue_size=20)
            )
        self.shared_controller_active_reference_pose_sub = None
        if self.shared_controller_active_reference_pose_topic:
            self.shared_controller_active_reference_pose_sub = rospy.Subscriber(
                self.shared_controller_active_reference_pose_topic,
                PoseStamped,
                self._shared_controller_active_reference_pose_cb,
                queue_size=20,
            )

        if self.sample_rate > 0.0:
            self.sample_timer = rospy.Timer(rospy.Duration(1.0 / self.sample_rate), self._sample_timer_cb)
        else:
            self.sample_timer = None

        rospy.on_shutdown(self._on_shutdown)
        self._log_event(
            "session_started",
            {
                "session_dir": self.session_dir,
                "group_dir": self.group_dir,
                "session_group": self.session_group,
                "base_frame": self.base_frame,
                "sample_rate": self.sample_rate,
                "session_duration": self.session_duration,
                "duration_start_event": self.duration_start_event,
                "shutdown_on_duration": self.shutdown_on_duration,
            },
        )
        self._maybe_start_session_duration("session_started")

    def _prepare_latest_link(self, directory: str, session_dir: str) -> None:
        latest_link = os.path.join(directory, "latest")
        tmp_link = latest_link + ".tmp"
        link_target = os.path.relpath(session_dir, directory)
        try:
            if os.path.lexists(tmp_link):
                os.unlink(tmp_link)
            os.symlink(link_target, tmp_link)
            os.replace(tmp_link, latest_link)
        except OSError:
            pass

    def _prepare_session_directories(self):
        os.makedirs(self.log_root, exist_ok=True)
        group_segments = _safe_path_segments(self.session_group)
        group_dir = os.path.join(self.log_root, *group_segments) if group_segments else self.log_root
        os.makedirs(group_dir, exist_ok=True)

        session_name = f"{self.session_prefix}_{time.strftime('%Y%m%d_%H%M%S', time.localtime())}_{uuid.uuid4().hex[:8]}"
        session_dir = os.path.join(group_dir, session_name)
        commands_dir = os.path.join(session_dir, "commands")
        references_dir = os.path.join(session_dir, "references")
        os.makedirs(commands_dir, exist_ok=True)
        os.makedirs(references_dir, exist_ok=True)

        self._prepare_latest_link(group_dir, session_dir)
        if group_dir != self.log_root:
            self._prepare_latest_link(self.log_root, session_dir)

        return session_dir, group_dir, commands_dir, references_dir

    def _write_metadata(self) -> None:
        metadata = {
            "node_name": self.node_name,
            "session_dir": self.session_dir,
            "group_dir": self.group_dir,
            "log_root": self.log_root,
            "session_prefix": self.session_prefix,
            "session_group": self.session_group,
            "hostname": socket.gethostname(),
            "pid": os.getpid(),
            "started_wall_time": _now_wall_time(),
            "started_wall_time_iso": _wall_time_iso(),
            "mode_state_topic": self.mode_state_topic,
            "planner_command_topic": self.planner_command_topic,
            "reference_topic": self.reference_topic,
            "franka_state_topic": self.franka_state_topic,
            "supervisor_events_topic": self.supervisor_events_topic,
            "planner_status_topics": self.planner_status_topics,
            "controller_debug_topics": self.controller_debug_topics,
            "shared_controller_debug_topic": self.shared_controller_debug_topic,
            "controller_active_reference_pose_topics": self.controller_active_reference_pose_topics,
            "shared_controller_active_reference_pose_topic": self.shared_controller_active_reference_pose_topic,
            "controller_debug_stream_path": self.controller_debug_stream_path,
            "active_reference_pose_stream_path": self.active_reference_pose_stream_path,
            "sample_rate": self.sample_rate,
            "base_frame": self.base_frame,
            "session_duration": self.session_duration,
            "duration_start_event": self.duration_start_event,
            "shutdown_on_duration": self.shutdown_on_duration,
        }
        with open(self.metadata_path, "w", encoding="utf-8") as fp:
            json.dump(metadata, fp, ensure_ascii=False, indent=2)
            fp.write("\n")

    def _maybe_start_session_duration(self, trigger: str) -> None:
        if self.session_duration <= 0.0 or self.session_finished or self.session_duration_started:
            return
        if trigger != self.duration_start_event:
            return

        self.session_duration_started = True
        self.session_duration_started_wall_time = _now_wall_time()
        self.session_duration_timer = rospy.Timer(
            rospy.Duration(self.session_duration), self._session_duration_timer_cb, oneshot=True
        )
        self._log_event(
            "session_duration_armed",
            {
                "trigger": trigger,
                "session_duration": self.session_duration,
                "shutdown_on_duration": self.shutdown_on_duration,
            },
        )

    def _session_duration_timer_cb(self, _event) -> None:
        self._finish_session("duration_elapsed", shutdown_node=self.shutdown_on_duration)

    def _finish_session(self, reason: str, shutdown_node: bool = False) -> None:
        should_shutdown = False
        with self.lock:
            if self.session_finished:
                return
            self.session_finished = True
            if self.sample_timer is not None:
                self.sample_timer.shutdown()
                self.sample_timer = None
            self._write_jsonl(self.events_fp, self._jsonl_record("session_stopped", {"reason": reason}))
            self.events_fp.flush()
            self.samples_fp.flush()
            self.controller_debug_stream_fp.flush()
            self.active_reference_pose_stream_fp.flush()
            should_shutdown = shutdown_node
        if should_shutdown and not rospy.is_shutdown():
            rospy.signal_shutdown(reason)

    def _jsonl_record(self, record_type: str, payload: Dict[str, Any]) -> Dict[str, Any]:
        return {
            "type": record_type,
            "wall_time": _now_wall_time(),
            "wall_time_iso": _wall_time_iso(),
            "ros_time": _ros_time_to_float(rospy.Time.now()),
            "payload": payload,
        }

    def _write_jsonl(self, fp, record: Dict[str, Any]) -> None:
        fp.write(json.dumps(record, ensure_ascii=False) + "\n")

    def _log_event(self, event_type: str, payload: Dict[str, Any]) -> None:
        with self.lock:
            if self.session_finished and event_type != "session_stopped":
                return
            self._write_jsonl(self.events_fp, self._jsonl_record(event_type, payload))

    def _log_stream_record(self, fp, record_type: str, payload: Dict[str, Any]) -> None:
        with self.lock:
            if self.session_finished:
                return
            self._write_jsonl(fp, self._jsonl_record(record_type, payload))

    def _write_snapshot_file(self, directory: str, index: int, prefix: str, name: str, payload: Dict[str, Any]) -> str:
        filename = f"{prefix}_{index:04d}_{_safe_name(name, prefix)}.json"
        path = os.path.join(directory, filename)
        with open(path, "w", encoding="utf-8") as fp:
            json.dump(payload, fp, ensure_ascii=False, indent=2)
            fp.write("\n")
        return path

    def _mode_state_cb(self, msg: ModeState) -> None:
        with self.lock:
            if self.session_finished:
                return
            self.mode_state = msg
            signature = "|".join(
                [
                    msg.mode,
                    msg.active_planner,
                    msg.active_controller,
                    str(bool(msg.planner_ready)),
                    str(bool(msg.controller_ready)),
                    msg.detail,
                ]
            )
            if signature != self.last_mode_signature:
                self.last_mode_signature = signature
                self._write_jsonl(self.events_fp, self._jsonl_record("mode_state", _mode_state_to_dict(msg)))

    def _planner_command_cb(self, msg: PlannerCommand) -> None:
        payload = _planner_command_to_dict(msg)
        with self.lock:
            if self.session_finished:
                return
            self.last_planner_command = msg
            self.command_dump_index += 1
            file_path = self._write_snapshot_file(
                self.commands_dir,
                self.command_dump_index,
                "command",
                msg.task_id or msg.planner_id or "planner_command",
                payload,
            )
            self._write_jsonl(
                self.events_fp,
                self._jsonl_record(
                    "planner_command",
                    {
                        "task_id": msg.task_id,
                        "planner_id": msg.planner_id,
                        "preferred_controller": msg.preferred_controller,
                        "target_type": int(msg.target_type),
                        "snapshot_file": file_path,
                    },
                ),
            )
        self._maybe_start_session_duration("planner_command")

    def _reference_cb(self, msg: ReferenceTrajectory) -> None:
        payload = _reference_to_dict(msg)
        with self.lock:
            if self.session_finished:
                return
            self.last_reference = msg
            self.reference_dump_index += 1
            file_path = self._write_snapshot_file(
                self.references_dir,
                self.reference_dump_index,
                "reference",
                msg.trajectory_id or "trajectory",
                payload,
            )
            self._write_jsonl(
                self.events_fp,
                self._jsonl_record(
                    "reference_received",
                    {
                        "trajectory_id": msg.trajectory_id,
                        "control_mode": msg.control_mode,
                        "point_count": len(msg.points),
                        "nominal_duration": float(msg.points[-1].time_from_start.to_sec()) if msg.points else 0.0,
                        "snapshot_file": file_path,
                    },
                ),
            )
        self._maybe_start_session_duration("reference_received")

    def _franka_state_cb(self, msg: FrankaState) -> None:
        with self.lock:
            if self.session_finished:
                return
            self.last_franka_state = msg

    def _make_planner_status_cb(self, planner_id: str):
        def _cb(msg: PlannerStatus) -> None:
            with self.lock:
                if self.session_finished:
                    return
                self.planner_status[planner_id] = msg
                self._write_jsonl(
                    self.events_fp,
                    self._jsonl_record(
                        "planner_status",
                        {
                            "planner_id": planner_id,
                            "state": msg.state,
                            "progress": float(msg.progress),
                            "detail": msg.detail,
                        },
                    ),
                )

        return _cb

    def _make_controller_debug_cb(self, controller_id: str):
        def _cb(msg: ControllerDebug) -> None:
            payload = {
                "controller_id": controller_id,
                "scope": "private",
                "debug": _controller_debug_to_dict(msg),
            }
            with self.lock:
                if self.session_finished:
                    return
                self.controller_debug[controller_id] = msg
                self._write_jsonl(self.controller_debug_stream_fp, self._jsonl_record("controller_debug", payload))

        return _cb

    def _shared_controller_debug_cb(self, msg: ControllerDebug) -> None:
        payload = {
            "controller_id": msg.controller_name or msg.expected_mode or "shared",
            "scope": "shared",
            "debug": _controller_debug_to_dict(msg),
        }
        with self.lock:
            if self.session_finished:
                return
            self.shared_controller_debug = msg
            self._write_jsonl(self.controller_debug_stream_fp, self._jsonl_record("controller_debug", payload))

    def _make_controller_active_reference_pose_cb(self, controller_id: str):
        def _cb(msg: PoseStamped) -> None:
            payload = {
                "controller_id": controller_id,
                "scope": "private",
                "pose": _pose_stamped_to_dict(msg),
            }
            with self.lock:
                if self.session_finished:
                    return
                self.controller_active_reference_pose[controller_id] = msg
                self._write_jsonl(
                    self.active_reference_pose_stream_fp,
                    self._jsonl_record("active_reference_pose", payload),
                )

        return _cb

    def _shared_controller_active_reference_pose_cb(self, msg: PoseStamped) -> None:
        payload = {
            "controller_id": "shared",
            "scope": "shared",
            "pose": _pose_stamped_to_dict(msg),
        }
        with self.lock:
            if self.session_finished:
                return
            self.shared_controller_active_reference_pose = msg
            self._write_jsonl(
                self.active_reference_pose_stream_fp,
                self._jsonl_record("active_reference_pose", payload),
            )

    def _make_text_event_cb(self, event_type: str):
        def _cb(msg: String) -> None:
            with self.lock:
                if self.session_finished:
                    return
                self._write_jsonl(
                    self.events_fp,
                    self._jsonl_record(event_type, {"message": msg.data}),
                )

        return _cb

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

    def _sample_timer_cb(self, _event) -> None:
        with self.lock:
            if self.session_finished:
                return
            active_controller_id = self._active_controller_id()
            if self.shared_controller_debug is not None:
                active_controller_debug = _controller_debug_to_dict(self.shared_controller_debug)
            else:
                active_controller_debug = (
                    _controller_debug_to_dict(self.controller_debug[active_controller_id])
                    if active_controller_id in self.controller_debug
                    else None
                )
            if self.shared_controller_active_reference_pose is not None:
                active_reference_pose = _pose_stamped_to_dict(self.shared_controller_active_reference_pose)
            else:
                active_reference_pose = (
                    _pose_stamped_to_dict(self.controller_active_reference_pose[active_controller_id])
                    if active_controller_id in self.controller_active_reference_pose
                    else None
                )
            sample = {
                "mode_state": _mode_state_to_dict(self.mode_state),
                "last_planner_command": (
                    {
                        "task_id": self.last_planner_command.task_id,
                        "planner_id": self.last_planner_command.planner_id,
                        "preferred_controller": self.last_planner_command.preferred_controller,
                        "target_type": int(self.last_planner_command.target_type),
                    }
                    if self.last_planner_command is not None
                    else None
                ),
                "last_reference": _reference_summary_to_dict(self.last_reference),
                "franka_state": _franka_state_summary_to_dict(self.last_franka_state),
                "planner_status": {
                    planner_id: _planner_status_to_dict(msg)
                    for planner_id, msg in self.planner_status.items()
                },
                "active_controller_debug": active_controller_debug,
                "shared_controller_debug": (
                    _controller_debug_to_dict(self.shared_controller_debug)
                    if self.shared_controller_debug is not None
                    else None
                ),
                "controller_debug": {
                    controller_id: _controller_debug_to_dict(msg)
                    for controller_id, msg in self.controller_debug.items()
                },
                "active_reference_pose": active_reference_pose,
                "shared_active_reference_pose": (
                    _pose_stamped_to_dict(self.shared_controller_active_reference_pose)
                    if self.shared_controller_active_reference_pose is not None
                    else None
                ),
                "controller_active_reference_pose": {
                    controller_id: _pose_stamped_to_dict(msg)
                    for controller_id, msg in self.controller_active_reference_pose.items()
                },
            }
            self._write_jsonl(self.samples_fp, self._jsonl_record("sample", sample))

    def _on_shutdown(self) -> None:
        try:
            self._finish_session("shutdown")
        except Exception:
            pass

        with self.lock:
            for fp in (
                self.events_fp,
                self.samples_fp,
                self.controller_debug_stream_fp,
                self.active_reference_pose_stream_fp,
            ):
                try:
                    fp.close()
                except Exception:
                    pass


def main() -> None:
    rospy.init_node("on_orbit_experiment_data_logger")
    ExperimentDataLogger()
    rospy.loginfo("%s started", rospy.get_name())
    rospy.spin()


if __name__ == "__main__":
    main()
