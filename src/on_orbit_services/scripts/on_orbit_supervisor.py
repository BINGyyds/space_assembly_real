#!/usr/bin/env python3
from __future__ import annotations

"""
on_orbit_supervisor 的职责是把“多规划器 + 多控制器”组织成一个统一入口。

它本身不做轨迹规划，也不直接计算控制量，而是负责三件事：

1. 订阅多个规划器各自输出的 reference/status。
2. 根据当前模式选择“哪个规划器是激活的”“哪个控制器应该接管”。
3. 把激活规划器的 ReferenceTrajectory 转发到统一话题 /on_orbit/reference，
   并在需要时通过 controller_manager 切换底层 ros_control 控制器。

因此，这个节点更像是一个轻量级“任务调度/路由层”：

- 向上承接规划层：多个 planner 都可以工作。
- 向下对接控制层：控制器只需要听统一入口 /on_orbit/reference。
- 对外暴露服务：方便实验时切模式、切规划器、切控制器、重发当前轨迹。
"""

import copy
import math
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import rospy
from controller_manager_msgs.srv import ListControllers, LoadController, SwitchController
from franka_msgs.msg import FrankaState
from on_orbit_msgs.msg import ModeState, PlannerStatus, ReferenceTrajectory, ReferenceTrajectoryPoint
from on_orbit_msgs.srv import SelectController, SelectControllerResponse
from on_orbit_msgs.srv import SelectPlanner, SelectPlannerResponse
from on_orbit_msgs.srv import SetMissionMode, SetMissionModeResponse
from std_msgs.msg import Header
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse


@dataclass(frozen=True)
class ModeProfile:
    """模式配置表中的单项。

    每个 mission mode 最终会映射到：
    - 一个激活的 planner
    - 一个激活的 controller

    supervisor 启动时会先读取模式，再把模式展开成这两个具体选择。
    """

    planner_id: str
    controller_id: str


def _canonicalize_quaternion_xyzw(values: List[float]) -> List[float]:
    x, y, z, w = [float(value) for value in values]
    if w < 0.0:
        return [-x, -y, -z, -w]
    return [x, y, z, w]


def _rotation_matrix_to_quaternion_xyzw(rotation: List[List[float]]) -> List[float]:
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
        raise RuntimeError("invalid rotation matrix: cannot build quaternion")
    return _canonicalize_quaternion_xyzw([x / norm, y / norm, z / norm, w / norm])


class OnOrbitSupervisor:
    """统一管理规划层与控制层的 supervisor 节点。"""

    def __init__(self) -> None:
        self.node_name = rospy.get_name()

        # mission mode -> (planner, controller) 的静态映射表。
        # 统一采用“控制器_规划器”的组合式命名，让 mode 名直接反映运行配置。
        self.mode_profiles: Dict[str, ModeProfile] = {
            "IMP_DECOUPLED": ModeProfile("decoupled", "imp"),
            "HQP_DECOUPLED": ModeProfile("decoupled", "hqp"),
            "HQP_SE3": ModeProfile("se3", "hqp"),
        }

        # 参数读取优先级：
        #   1. 私有参数 ~name
        #   2. 全局参数 /name
        #   3. 代码默认值
        #
        # 这样做的目的是兼容：
        # - launch 中的 <param name="...">
        # - yaml 中的全局配置
        # - 代码默认值兜底
        self.mode = self._get_param("initial_mode", "IMP_DECOUPLED")
        self.mode = self.mode if self.mode in self.mode_profiles else "IMP_DECOUPLED"
        self.active_planner = self._get_param("initial_planner", self.mode_profiles[self.mode].planner_id)
        self.active_controller = self._normalize_controller_id(
            self._get_param("initial_controller", self.mode_profiles[self.mode].controller_id)
        )

        # reference/status 的“新鲜度”超时判据。
        # 它们不会阻止消息转发，但会影响 /on_orbit/mode_state 里的 ready 标志。
        self.reference_timeout = self._get_param("reference_timeout", 1.0)
        self.status_timeout = self._get_param("status_timeout", 2.0)

        # 是否真的去操作 ros_control/controller_manager。
        # 在纯规划调试场景中可以关掉，只做 reference 路由。
        self.use_controller_manager = self._get_param("use_controller_manager", False)
        self.controller_manager_ns = self._get_param("controller_manager_ns", "/controller_manager")
        self.controller_manager_wait_timeout = self._get_param("controller_manager_wait_timeout", 10.0)
        self.controller_switch_timeout = max(0.0, float(self._get_param("controller_switch_timeout", 5.0)))
        self.controller_switch_start_asap = bool(self._get_param("controller_switch_start_asap", False))

        # 当切换后的目标 planner 没有可复用的 reference 时，自动生成一条当前末端 hold。
        self.hold_missing_reference_on_switch = bool(self._get_param("hold_missing_reference_on_switch", True))
        self.hold_command_duration = max(0.0, float(self._get_param("hold_command_duration", 0.25)))
        self.franka_state_topic = str(self._get_param("franka_state_topic", "/franka_state_controller/franka_states"))
        self.franka_state_timeout = max(0.0, float(self._get_param("franka_state_timeout", 1.0)))

        # 规划器输出话题表。
        # supervisor 会对每个 planner 同时订阅两类消息：
        # - reference：整条参考轨迹
        # - status：规划器状态/进度
        #
        # 这样一来，无论当前激活哪个 planner，supervisor 都能随时切换并重发它最近一次结果。
        self.planner_topics = self._get_param(
            "planner_topics",
            {
                "decoupled": {
                    "reference": "/on_orbit/planners/decoupled/reference",
                    "status": "/on_orbit/planners/decoupled/status",
                },
                "se3": {
                    "reference": "/on_orbit/planners/se3/reference",
                    "status": "/on_orbit/planners/se3/status",
                },
            },
        )

        # 控制器 profile：
        # controller_id -> 需要启动的 ros_control 控制器名列表
        #
        # 这里的 key 是“逻辑名字”，例如 imp / hqp；
        # 真正传给 controller_manager 的是 start 里的插件控制器实例名。
        self.controller_profiles = self._normalize_controller_profiles(
            self._get_param(
                "controller_profiles",
                {
                    "imp": {"start": ["imp_controller"]},
                    "hqp": {"start": ["hqp_controller"]},
                },
            )
        )

        # 逻辑控制器名 -> ReferenceTrajectory.control_mode 的映射。
        #
        # 规划器可以给出 preferred_controller，但真正发给控制器侧的话题时，
        # supervisor 会根据当前 active_controller 重写 control_mode，
        # 让控制器只需要根据统一字段做过滤。
        self.controller_command_modes = self._normalize_controller_command_modes(
            self._get_param(
                "controller_command_modes",
                {
                    "imp": "imp",
                    "hqp": "hqp",
                },
            )
        )

        # controller_manager 切换策略：
        # - controller_keep_running: 永远不主动 stop 的基础控制器
        # - controller_stop_candidates: 允许 supervisor 额外接管并停止的控制器
        #
        # 这样可以把 imp/hqp 的互斥切换与底层状态发布器解耦开，
        # 避免 supervisor 在切换时误停掉系统级常驻控制器。
        self.controller_keep_running = self._normalize_controller_name_list(
            self._get_param(
                "controller_keep_running",
                [
                    "franka_state_controller",
                    "joint_state_controller",
                ],
            )
        )
        self.controller_stop_candidates = self._normalize_controller_name_list(
            self._get_param("controller_stop_candidates", [])
        )

        # 缓存每个 planner 最近一次 reference/status。
        # 这使得 supervisor 在切模式/切规划器时，不必要求规划器重新计算，
        # 可以直接把“最近一次轨迹”重新路由到统一控制话题。
        self.last_trajectories: Dict[str, ReferenceTrajectory] = {}
        self.last_status: Dict[str, PlannerStatus] = {}
        self.last_trajectory_time: Dict[str, rospy.Time] = {}
        self.last_status_time: Dict[str, rospy.Time] = {}
        # controller_ready 表示“当前激活控制器已经处于可运行状态”。
        # 当 use_controller_manager=true 时，它会通过 list_controllers 做实际校验；
        # 只有在纯规划模式下，才退化成“最近转发过一条非空 reference”。
        self.controller_ready = False
        self.soft_controller_selected = False
        self.active_reference_trajectory_id = ""
        self.active_reference_planner = ""
        self.last_franka_state: Optional[FrankaState] = None
        self.last_franka_state_walltime: float = 0.0

        # 对控制层暴露统一 reference 出口。
        # latch=True 的意义是：后启动的控制器/调试工具也能立即拿到最近一条轨迹。
        self.reference_pub = rospy.Publisher("/on_orbit/reference", ReferenceTrajectory, queue_size=1, latch=True)

        # 对外暴露系统模式状态。
        # 上层可以通过它观察：
        # - 当前模式
        # - 当前使用哪个 planner/controller
        # - planner/controller 是否 ready
        self.mode_state_pub = rospy.Publisher("/on_orbit/mode_state", ModeState, queue_size=1, latch=True)
        self.debug_events_topic = str(self._get_param("debug_events_topic", "~debug/events"))
        self.debug_pub = rospy.Publisher(self.debug_events_topic, String, queue_size=50, latch=True)
        self.franka_state_sub = rospy.Subscriber(
            self.franka_state_topic, FrankaState, self._franka_state_cb, queue_size=5
        )

        self.reference_subs = []
        self.status_subs = []

        # 同时订阅所有 planner 的输出。
        # 注意：订阅所有，不等于全部转发。
        # 真正转发时只会转发 active_planner 对应的 reference。
        for planner_id, topic_cfg in self.planner_topics.items():
            reference_topic = topic_cfg.get("reference", f"/on_orbit/planners/{planner_id}/reference")
            status_topic = topic_cfg.get("status", f"/on_orbit/planners/{planner_id}/status")
            self.reference_subs.append(
                rospy.Subscriber(reference_topic, ReferenceTrajectory, self._make_reference_cb(planner_id), queue_size=5)
            )
            self.status_subs.append(
                rospy.Subscriber(status_topic, PlannerStatus, self._make_status_cb(planner_id), queue_size=5)
            )

        # 对外服务接口：
        # - set_mission_mode：按预定义模式切 planner/controller
        # - select_planner：直接切激活 planner
        # - select_controller：直接切激活 controller
        # - republish_current_reference：把当前 planner 最近一条轨迹重新发一次
        self.set_mode_srv = rospy.Service("~set_mission_mode", SetMissionMode, self.handle_set_mode)
        self.select_planner_srv = rospy.Service("~select_planner", SelectPlanner, self.handle_select_planner)
        self.select_controller_srv = rospy.Service("~select_controller", SelectController, self.handle_select_controller)
        self.republish_srv = rospy.Service("~republish_current_reference", Trigger, self.handle_republish_reference)

        # controller_manager 的服务代理。
        # 注意 controller_manager 往往是嵌在 franka_control 这类硬件节点内部的，
        # 它不是独立 ROS node，但会暴露 /load_controller /switch_controller 等服务。
        self.switch_controller_proxy = None
        self.load_controller_proxy = None
        self.list_controllers_proxy = None
        if self.use_controller_manager:
            self._init_controller_manager_clients()

        # 启动顺序：
        # 1. 先发布一次 mode_state，表明 supervisor 已经起来。
        # 2. 再按初始模式应用 profile，这一步可能触发 controller_manager 切换。
        # 3. 再启动 heartbeat 定时器，周期性刷新 mode_state。
        self.publish_mode_state("supervisor ready")
        self._publish_debug_event("startup", "supervisor ready")
        self._apply_mode_profile(self.mode, reason="startup")
        rospy.Timer(rospy.Duration(0.5), self._publish_heartbeat)

    def _get_param(self, name: str, default):
        """按私有参数优先的方式读取参数。"""

        private_name = f"~{name}"
        if rospy.has_param(private_name):
            return rospy.get_param(private_name)
        if rospy.has_param(name):
            return rospy.get_param(name)
        return default

    def _publish_debug_event(self, event: str, detail: str = "") -> None:
        msg = String()
        msg.data = (
            f"event={event}; mode={self.mode}; planner={self.active_planner}; "
            f"controller={self.active_controller}; detail={detail}"
        )
        self.debug_pub.publish(msg)

    def _init_controller_manager_clients(self) -> None:
        """尝试连接 controller_manager 的关键服务。

        这里不会抛异常终止节点，而是尽量记录 warning 并继续运行。
        原因是：
        - 纯规划调试时，底层控制器可能本来就还没起来。
        - 真机 bringup 早期，franka_control 可能需要一段时间才会把服务挂出来。
        """

        switch_service = f"{self.controller_manager_ns}/switch_controller"
        load_service = f"{self.controller_manager_ns}/load_controller"
        list_service = f"{self.controller_manager_ns}/list_controllers"
        try:
            rospy.wait_for_service(switch_service, timeout=self.controller_manager_wait_timeout)
            self.switch_controller_proxy = rospy.ServiceProxy(switch_service, SwitchController)
        except Exception as exc:
            rospy.logwarn("%s: switch_controller unavailable: %s", self.node_name, exc)
            self.switch_controller_proxy = None
        try:
            rospy.wait_for_service(load_service, timeout=self.controller_manager_wait_timeout)
            self.load_controller_proxy = rospy.ServiceProxy(load_service, LoadController)
        except Exception as exc:
            rospy.logwarn("%s: load_controller unavailable: %s", self.node_name, exc)
            self.load_controller_proxy = None
        try:
            rospy.wait_for_service(list_service, timeout=self.controller_manager_wait_timeout)
            self.list_controllers_proxy = rospy.ServiceProxy(list_service, ListControllers)
        except Exception as exc:
            rospy.logwarn("%s: list_controllers unavailable: %s", self.node_name, exc)
            self.list_controllers_proxy = None

    def _normalize_controller_id(self, controller_id: str) -> str:
        """把历史控制器名字归一化到当前主名。"""

        aliases = {
            "safe_impedance": "imp",
            "impedance": "imp",
        }
        return aliases.get(controller_id, controller_id)

    def _normalize_controller_profiles(self, profiles: Dict[str, Dict]) -> Dict[str, Dict]:
        """归一化 controller profile 的 key，并合并别名条目。"""

        normalized: Dict[str, Dict] = {}
        for raw_controller_id, cfg in profiles.items():
            controller_id = self._normalize_controller_id(str(raw_controller_id))
            start = list(cfg.get("start", [])) if isinstance(cfg, dict) else []
            if controller_id not in normalized:
                normalized[controller_id] = {"start": []}
            normalized[controller_id]["start"].extend(start)

        for cfg in normalized.values():
            seen = set()
            deduplicated = []
            for name in cfg.get("start", []):
                if name in seen:
                    continue
                deduplicated.append(name)
                seen.add(name)
            cfg["start"] = deduplicated

        return normalized

    def _normalize_controller_command_modes(self, command_modes: Dict[str, str]) -> Dict[str, str]:
        """归一化 controller_command_modes 的 key。"""

        normalized: Dict[str, str] = {}
        for raw_controller_id, mode in command_modes.items():
            controller_id = self._normalize_controller_id(str(raw_controller_id))
            normalized[controller_id] = str(mode)
        return normalized

    def _normalize_controller_name_list(self, names) -> List[str]:
        """把控制器名字列表清洗成去重后的字符串数组。"""

        if names is None:
            return []
        if isinstance(names, (str, bytes)):
            raw_names = [names]
        else:
            raw_names = list(names)

        normalized: List[str] = []
        seen = set()
        for raw_name in raw_names:
            name = str(raw_name).strip()
            if not name or name in seen:
                continue
            normalized.append(name)
            seen.add(name)
        return normalized

    def _franka_state_cb(self, msg: FrankaState) -> None:
        self.last_franka_state = msg
        self.last_franka_state_walltime = time.monotonic()

    def _has_fresh_franka_state(self) -> bool:
        if self.last_franka_state is None:
            return False
        if self.franka_state_timeout <= 0.0:
            return True
        return (time.monotonic() - self.last_franka_state_walltime) <= self.franka_state_timeout

    def _has_reusable_reference(self, planner_id: str) -> bool:
        return self.last_trajectories.get(planner_id) is not None and self._reference_is_fresh(planner_id)

    def _franka_state_to_pose(self, state: FrankaState) -> Tuple[List[float], List[float]]:
        transform = list(state.O_T_EE)
        if len(transform) != 16:
            raise RuntimeError("FrankaState.O_T_EE must contain 16 elements")

        matrix = [[transform[row + 4 * col] for col in range(4)] for row in range(4)]
        rotation = [[matrix[row][col] for col in range(3)] for row in range(3)]
        position = [float(matrix[0][3]), float(matrix[1][3]), float(matrix[2][3])]
        orientation = _rotation_matrix_to_quaternion_xyzw(rotation)
        return position, orientation

    def _build_hold_current_reference(self, planner_id: str, reason: str) -> Tuple[Optional[ReferenceTrajectory], str]:
        if self.last_franka_state is None:
            return None, (
                f"planner `{planner_id}` has no reusable trajectory and current EE pose is unavailable "
                f"on {self.franka_state_topic}"
            )
        if not self._has_fresh_franka_state():
            age = max(0.0, time.monotonic() - self.last_franka_state_walltime)
            return None, (
                f"planner `{planner_id}` has no reusable trajectory and current EE pose is stale "
                f"({age:.2f}s > {self.franka_state_timeout:.2f}s)"
            )

        try:
            position, orientation = self._franka_state_to_pose(self.last_franka_state)
        except Exception as exc:
            return None, f"failed to build current-EE hold reference: {exc}"

        trajectory = ReferenceTrajectory()
        trajectory.header = Header(stamp=rospy.Time.now(), frame_id="")
        trajectory.source = "supervisor"
        trajectory.control_mode = self.controller_command_modes.get(self.active_controller, self.active_controller)
        trajectory.trajectory_id = f"supervisor_hold_{planner_id}_{trajectory.header.stamp.to_nsec()}"
        trajectory.hold_last_point = True
        trajectory.detail = f"target_type=hold_current_ee; generated_by=supervisor; reason={reason}"

        point = ReferenceTrajectoryPoint()
        point.time_from_start = rospy.Duration(0.0)
        point.has_pose = True
        point.pose.position.x = position[0]
        point.pose.position.y = position[1]
        point.pose.position.z = position[2]
        point.pose.orientation.x = orientation[0]
        point.pose.orientation.y = orientation[1]
        point.pose.orientation.z = orientation[2]
        point.pose.orientation.w = orientation[3]
        point.detail = "target_type=hold_current_ee"

        joint_positions = list(self.last_franka_state.q)
        if len(joint_positions) >= 7:
            point.has_joint_position = True
            point.joint_position.position = [float(value) for value in joint_positions[:7]]

        trajectory.points.append(point)
        if self.hold_command_duration > 0.0:
            delayed_point = copy.deepcopy(point)
            delayed_point.time_from_start = rospy.Duration(self.hold_command_duration)
            trajectory.points.append(delayed_point)
        return trajectory, ""

    def _prepare_switch_reference(self, planner_id: str, reason: str) -> Tuple[Optional[ReferenceTrajectory], str]:
        if self._has_reusable_reference(planner_id):
            return None, ""
        if not self.hold_missing_reference_on_switch:
            if self.last_trajectories.get(planner_id) is not None:
                return None, f"cached trajectory for planner `{planner_id}` is stale and hold fallback is disabled"
            return None, f"planner `{planner_id}` has no cached trajectory and hold fallback is disabled"
        return self._build_hold_current_reference(planner_id, reason)

    def _route_reference_after_switch(
        self,
        planner_id: str,
        prepared_reference: Optional[ReferenceTrajectory] = None,
        reason: str = "",
    ) -> Tuple[bool, str]:
        source = ""
        msg = None
        if self._has_reusable_reference(planner_id):
            msg = self.last_trajectories.get(planner_id)
            source = "cached"
        elif prepared_reference is not None:
            msg = prepared_reference
            source = "generated_hold"

        if msg is None:
            if self.last_trajectories.get(planner_id) is not None:
                message = f"cached trajectory for planner `{planner_id}` is stale and no hold-current fallback is available"
            else:
                message = f"planner `{planner_id}` has no cached trajectory and no hold-current fallback is available"
            self._publish_debug_event("reference_route_failed", message)
            return False, message

        forwarded, _ = self._publish_forwarded_reference(planner_id, msg)
        event_name = "reference_republished" if source == "cached" else "reference_hold_generated"
        self._publish_debug_event(
            event_name,
            f"planner={planner_id}, reason={reason}, source={source}, trajectory_id={forwarded.trajectory_id}, points={len(forwarded.points)}",
        )
        return True, forwarded.trajectory_id

    def _make_reference_cb(self, planner_id: str):
        """为某个 planner 生成 reference 回调。

        设计成闭包的好处是：同一套处理逻辑可以绑定到不同 planner_id，
        同时不需要写多份几乎重复的 callback。
        """

        def _cb(msg: ReferenceTrajectory) -> None:
            # 缓存该 planner 最近一次整条轨迹，供后续切换/重发使用。
            self.last_trajectories[planner_id] = msg
            self.last_trajectory_time[planner_id] = rospy.Time.now()
            # 只有当前激活的 planner 才会被路由到统一控制侧出口。
            # 非激活 planner 的结果只缓存，不转发。
            if planner_id == self.active_planner:
                forwarded, preempted_trajectory_id = self._publish_forwarded_reference(
                    planner_id,
                    msg,
                    allow_preempt=True,
                )
                if preempted_trajectory_id:
                    detail = f"preempted trajectory {preempted_trajectory_id} with {forwarded.trajectory_id}"
                    self.publish_mode_state(detail)
                    self._publish_debug_event(
                        "trajectory_preempted",
                        f"planner={planner_id}, previous={preempted_trajectory_id}, new={forwarded.trajectory_id}",
                    )
                else:
                    self.publish_mode_state(f"forwarded trajectory from {planner_id}")
                self._publish_debug_event(
                    "reference_forwarded",
                    f"planner={planner_id}, trajectory_id={forwarded.trajectory_id}, points={len(forwarded.points)}",
                )

        return _cb

    def _make_status_cb(self, planner_id: str):
        """为某个 planner 生成 status 回调。"""

        def _cb(msg: PlannerStatus) -> None:
            self.last_status[planner_id] = msg
            self.last_status_time[planner_id] = rospy.Time.now()
            # status 不会直接影响 reference 路由，但会更新 mode_state，
            # 便于上层观察 planner 是否还活着、最近是否有状态输出。
            self.publish_mode_state(f"planner status updated: {planner_id}")
            self._publish_debug_event(
                "planner_status",
                f"planner={planner_id}, state={msg.state}, progress={msg.progress:.2f}",
            )

        return _cb

    def _update_controller_ready_from_reference(self, planner_id: str, msg: ReferenceTrajectory) -> None:
        """在纯规划模式下，用 reference 粗略更新 controller_ready。"""

        if not self.use_controller_manager:
            self.controller_ready = self._soft_controller_ready(planner_id)

    def _reference_is_fresh(self, planner_id: str) -> bool:
        """判断当前 planner 最近一次 routed reference 是否仍然新鲜。"""

        if self.reference_timeout <= 0.0:
            return True

        now = rospy.Time.now()
        reference_time = self.last_trajectory_time.get(planner_id)
        return bool(reference_time) and (now - reference_time).to_sec() <= self.reference_timeout

    def _soft_controller_ready(self, planner_id: str) -> bool:
        """无 controller_manager 时的软 ready 判据。"""

        if not self.soft_controller_selected:
            return False

        msg = self.last_trajectories.get(planner_id)
        if msg is None:
            return True

        return len(msg.points) > 0 and self._reference_is_fresh(planner_id)

    def _publish_forwarded_reference(
        self,
        planner_id: str,
        msg: ReferenceTrajectory,
        allow_preempt: bool = False,
    ) -> Tuple[ReferenceTrajectory, str]:
        """把 reference 路由到统一控制出口，并刷新控制侧起始时间。"""

        preempted_trajectory_id = ""
        if allow_preempt and self.active_reference_trajectory_id and msg.trajectory_id != self.active_reference_trajectory_id:
            preempted_trajectory_id = self.active_reference_trajectory_id

        forwarded = self._prepare_reference_for_controller(planner_id, msg, preempted_trajectory_id)
        self.reference_pub.publish(forwarded)
        self.last_trajectory_time[planner_id] = forwarded.header.stamp
        self.active_reference_trajectory_id = forwarded.trajectory_id
        self.active_reference_planner = planner_id
        self._update_controller_ready_from_reference(planner_id, forwarded)
        return forwarded, preempted_trajectory_id

    def _prepare_reference_for_controller(
        self,
        planner_id: str,
        msg: ReferenceTrajectory,
        preempted_trajectory_id: str = "",
    ) -> ReferenceTrajectory:
        """把 planner 输出改写成控制层需要的统一 reference。

        当前主要做两件事：
        1. 重写 control_mode，让控制器过滤逻辑与当前 active_controller 对齐。
        2. 在 detail 里附加 routed_to 信息，方便调试时追踪路由结果。
        3. 刷新 header.stamp，让控制器从“真正被转发到控制层”的时刻起算。

        注意：这里不会修改轨迹点本身，也不会重采样/插值。
        """

        forwarded = copy.deepcopy(msg)
        forwarded.header.stamp = rospy.Time.now()
        forwarded.control_mode = self.controller_command_modes.get(
            self.active_controller, self.active_controller
        )
        routed_parts = [
            f"routed_to={self.active_controller}",
            f"planner={planner_id}",
            "preempt_mode=immediate",
        ]
        if preempted_trajectory_id:
            routed_parts.append(f"preempted_trajectory={preempted_trajectory_id}")
        routed_detail = "; ".join(routed_parts)
        forwarded.detail = f"{msg.detail}; {routed_detail}" if msg.detail else routed_detail
        return forwarded

    def _apply_mode_profile(self, mode: str, reason: str = "") -> Tuple[bool, str]:
        """按 mode profile 同时切换 planner 与 controller。"""

        profile = self.mode_profiles.get(mode)
        if profile is None:
            return False, f"unknown mode: {mode}"

        target_controller = self._normalize_controller_id(profile.controller_id)
        prepared_reference = None
        if reason != "startup":
            prepared_reference, message = self._prepare_switch_reference(
                profile.planner_id,
                reason or f"mode switch to {mode}",
            )
            if message:
                self.publish_mode_state(f"mode switch rejected: {message}")
                self._publish_debug_event("mode_switch_rejected", message)
                return False, message

        ok, message = self._maybe_switch_controller(target_controller)
        if not ok:
            self.publish_mode_state(f"mode switch rejected: {message}")
            self._publish_debug_event("mode_switch_rejected", message)
            return False, message

        # 只有底层控制器切换通过后，才更新 supervisor 视角下的当前模式。
        self.mode = mode
        self.active_planner = profile.planner_id
        self.active_controller = target_controller
        routed_ok = True
        routed_message = ""
        if reason != "startup":
            routed_ok, routed_message = self._route_reference_after_switch(
                profile.planner_id,
                prepared_reference,
                reason or f"mode switch to {mode}",
            )
            if not routed_ok:
                self.publish_mode_state(f"mode switch reference rejected: {routed_message}")
                self._publish_debug_event("mode_switch_rejected", routed_message)
                return False, routed_message
        self.publish_mode_state(reason or f"mode set to {mode}")
        self._publish_debug_event("mode_switched", f"mode={mode}, reason={reason}")
        return True, "ok"

    def _maybe_switch_controller(self, controller_id: str) -> Tuple[bool, str]:
        """如果启用了 controller_manager，则尝试切换到底层控制器。

        这里的切换流程是：
        1. 根据 controller_id 查到需要启动哪些控制器实例。
        2. 先调用 load_controller，确保插件实例已加载。
        3. 再调用 switch_controller，把目标控制器启动，
           并仅停止“当前正在运行且不在保留名单中的控制器”。

        stop 列表的来源分两类：
        - controller_manager 当前报告为 running 的控制器
        - supervisor.yaml 里显式声明的 controller_stop_candidates

        同时，controller_keep_running 中的基础控制器永远不会被 supervisor 主动停止。
        """

        controller_id = self._normalize_controller_id(controller_id)

        if not self.use_controller_manager:
            rospy.loginfo("%s: controller_manager disabled, selected controller=%s", self.node_name, controller_id)
            self.soft_controller_selected = True
            self.controller_ready = True
            self._publish_debug_event("controller_selected_soft", f"controller={controller_id}")
            return True, "controller_manager disabled"

        # 如果启动阶段没连上 controller_manager，这里会在真正切换前再试一次。
        if self.switch_controller_proxy is None or self.load_controller_proxy is None or self.list_controllers_proxy is None:
            self._init_controller_manager_clients()
        if self.switch_controller_proxy is None or self.load_controller_proxy is None or self.list_controllers_proxy is None:
            self.controller_ready = False
            message = f"controller_manager unavailable, cannot switch to {controller_id}"
            rospy.logwarn("%s: %s", self.node_name, message)
            self._publish_debug_event("controller_switch_failed", message)
            return False, message

        controller_cfg = self.controller_profiles.get(controller_id, {})
        start_controllers = list(controller_cfg.get("start", []))
        if not start_controllers:
            self.controller_ready = False
            message = f"controller profile `{controller_id}` has no start controllers"
            rospy.logwarn("%s: %s", self.node_name, message)
            self._publish_debug_event("controller_switch_failed", message)
            return False, message
        for controller_name in start_controllers:
            try:
                response = self.load_controller_proxy(controller_name)
                if not response.ok:
                    self.controller_ready = False
                    message = f"load_controller({controller_name}) returned ok=false"
                    rospy.logwarn("%s: %s", self.node_name, message)
                    self._publish_debug_event("controller_switch_failed", message)
                    return False, message
            except Exception as exc:
                self.controller_ready = False
                message = f"load_controller({controller_name}) failed: {exc}"
                rospy.logwarn("%s: %s", self.node_name, message)
                self._publish_debug_event("controller_switch_failed", message)
                return False, message

        controller_states = self._list_controller_states()
        if controller_states is None:
            self.controller_ready = False
            message = f"list_controllers unavailable, cannot switch to {controller_id}"
            rospy.logwarn("%s: %s", self.node_name, message)
            self._publish_debug_event("controller_switch_failed", message)
            return False, message

        stop_controllers = self._resolve_stop_controllers(start_controllers, controller_states)
        switch_detail = (
            f"controller={controller_id}, start={start_controllers}, stop={stop_controllers}, "
            f"keep={self.controller_keep_running}, start_asap={self.controller_switch_start_asap}, "
            f"timeout={self.controller_switch_timeout:.2f}s"
        )
        rospy.loginfo("%s: %s", self.node_name, switch_detail)
        self._publish_debug_event("controller_switch_requested", switch_detail)

        try:
            response = self.switch_controller_proxy(
                start_controllers,
                stop_controllers,
                2,
                self.controller_switch_start_asap,
                self.controller_switch_timeout,
            )
            if not response.ok:
                self.controller_ready = False
                message = f"switch_controller to `{controller_id}` returned ok=false"
                rospy.logwarn("%s: %s", self.node_name, message)
                self._publish_debug_event("controller_switch_failed", message)
                return False, message
        except Exception as exc:
            self.controller_ready = False
            message = f"switch_controller failed: {exc}"
            rospy.logwarn("%s: %s", self.node_name, message)
            self._publish_debug_event("controller_switch_failed", message)
            return False, message

        if not self._refresh_controller_ready(controller_id):
            message = f"controller `{controller_id}` is not running after switch"
            rospy.logwarn("%s: %s", self.node_name, message)
            self._publish_debug_event("controller_switch_failed", message)
            return False, message

        rospy.loginfo("%s: controller switched to %s", self.node_name, controller_id)
        self._publish_debug_event("controller_switched", f"controller={controller_id}")
        return True, "ok"

    def _list_controller_states(self) -> Optional[Dict[str, str]]:
        """读取 controller_manager 当前已知控制器状态。"""

        if self.list_controllers_proxy is None:
            self._init_controller_manager_clients()
        if self.list_controllers_proxy is None:
            return None

        try:
            response = self.list_controllers_proxy()
        except Exception as exc:
            rospy.logwarn("%s: list_controllers failed: %s", self.node_name, exc)
            return None

        return {controller.name: controller.state for controller in response.controller}

    def _resolve_stop_controllers(self,
                                  start_controllers: List[str],
                                  controller_states: Dict[str, str]) -> List[str]:
        """为一次切换解析 stop 列表。"""

        start_set = set(start_controllers)
        keep_running = set(self.controller_keep_running)
        stop_controllers: List[str] = []

        for name, state in controller_states.items():
            if state != "running":
                continue
            if name in start_set or name in keep_running:
                continue
            stop_controllers.append(name)

        for name in self.controller_stop_candidates:
            if name in start_set or name in keep_running:
                continue
            if name not in controller_states or name in stop_controllers:
                continue
            stop_controllers.append(name)

        return stop_controllers

    def _refresh_controller_ready(self, controller_id: str = "") -> bool:
        """从 controller_manager 实际刷新当前控制器 ready 状态。"""

        if not self.use_controller_manager:
            return self.controller_ready

        target_controller = self._normalize_controller_id(controller_id or self.active_controller)
        target_names = list(self.controller_profiles.get(target_controller, {}).get("start", []))
        if not target_names:
            self.controller_ready = False
            return False

        states = self._list_controller_states()
        if states is None:
            self.controller_ready = False
            return False

        self.controller_ready = all(states.get(name) == "running" for name in target_names)
        return self.controller_ready

    def _republish_latest_reference(self, planner_id: str) -> Tuple[bool, str]:
        """把某个 planner 最近一次轨迹重新路由到统一输出。"""

        msg = self.last_trajectories.get(planner_id)
        if msg is None:
            message = f"planner `{planner_id}` has no cached trajectory"
            self._publish_debug_event("reference_republish_skipped", message)
            return False, message

        forwarded, _ = self._publish_forwarded_reference(planner_id, msg)
        self._publish_debug_event(
            "reference_republished",
            f"planner={planner_id}, trajectory_id={forwarded.trajectory_id}, points={len(forwarded.points)}",
        )
        return True, forwarded.trajectory_id

    def handle_set_mode(self, req: SetMissionMode.Request) -> SetMissionModeResponse:
        """服务：按预定义 mission mode 切换系统。"""

        ok, message = self._apply_mode_profile(req.mode, reason="service set_mission_mode")
        self._publish_debug_event("service_set_mode", f"requested={req.mode}, accepted={ok}, message={message}")
        response = SetMissionModeResponse()
        response.accepted = ok
        response.message = message
        return response

    def handle_select_planner(self, req: SelectPlanner.Request) -> SelectPlannerResponse:
        """服务：直接切换当前激活的 planner。"""

        if req.planner_id not in self.planner_topics:
            response = SelectPlannerResponse()
            response.accepted = False
            response.message = f"unknown planner: {req.planner_id}"
            self._publish_debug_event("service_select_planner", response.message)
            return response

        prepared_reference, message = self._prepare_switch_reference(
            req.planner_id,
            f"planner switch to {req.planner_id}",
        )
        if message:
            response = SelectPlannerResponse()
            response.accepted = False
            response.message = message
            self.publish_mode_state(f"planner switch rejected: {message}")
            self._publish_debug_event("service_select_planner", f"planner={req.planner_id}, accepted=False")
            return response

        self.active_planner = req.planner_id
        routed_ok, routed_message = self._route_reference_after_switch(
            req.planner_id,
            prepared_reference,
            f"planner switch to {req.planner_id}",
        )
        if not routed_ok:
            response = SelectPlannerResponse()
            response.accepted = False
            response.message = routed_message
            self.publish_mode_state(f"planner switch rejected: {routed_message}")
            self._publish_debug_event("service_select_planner", f"planner={req.planner_id}, accepted=False")
            return response

        self.publish_mode_state(f"planner selected: {req.planner_id}")
        self._publish_debug_event("service_select_planner", f"planner={req.planner_id}, accepted=True")
        response = SelectPlannerResponse()
        response.accepted = True
        response.message = "planner selected"
        return response

    def handle_select_controller(self, req: SelectController.Request) -> SelectControllerResponse:
        """服务：直接切换当前激活的 controller。"""

        requested_controller = req.controller_id
        controller_id = self._normalize_controller_id(requested_controller)
        if controller_id not in self.controller_profiles:
            response = SelectControllerResponse()
            response.accepted = False
            response.message = f"unknown controller: {requested_controller}"
            self._publish_debug_event("service_select_controller", response.message)
            return response

        prepared_reference, message = self._prepare_switch_reference(
            self.active_planner,
            f"controller switch to {controller_id}",
        )
        if message:
            response = SelectControllerResponse()
            response.accepted = False
            response.message = message
            self.publish_mode_state(f"controller switch rejected: {message}")
            self._publish_debug_event("service_select_controller", f"controller={controller_id}, accepted=False")
            return response

        ok, message = self._maybe_switch_controller(controller_id)
        if not ok:
            response = SelectControllerResponse()
            response.accepted = False
            response.message = message
            self.publish_mode_state(f"controller switch rejected: {message}")
            self._publish_debug_event("service_select_controller", f"controller={controller_id}, accepted=False")
            return response
        self.active_controller = controller_id
        routed_ok, routed_message = self._route_reference_after_switch(
            self.active_planner,
            prepared_reference,
            f"controller switch to {controller_id}",
        )
        if not routed_ok:
            response = SelectControllerResponse()
            response.accepted = False
            response.message = routed_message
            self.publish_mode_state(f"controller switch rejected: {routed_message}")
            self._publish_debug_event("service_select_controller", f"controller={controller_id}, accepted=False")
            return response
        self.publish_mode_state(f"controller selected: {controller_id}")
        self._publish_debug_event("service_select_controller", f"controller={controller_id}, accepted=True")
        response = SelectControllerResponse()
        response.accepted = True
        response.message = "controller selected"
        return response

    def handle_republish_reference(self, _req: Trigger.Request) -> TriggerResponse:
        """服务：把当前激活 planner 的最近一条 reference 再发一次。"""

        success, message = self._republish_latest_reference(self.active_planner)
        response = TriggerResponse()
        response.success = success
        response.message = "trajectory republished" if success else message
        self._publish_debug_event("service_republish", response.message)
        return response

    def _publish_heartbeat(self, _event) -> None:
        """定时 heartbeat，只负责刷新 mode_state。"""

        self.publish_mode_state("heartbeat")

    def publish_mode_state(self, detail: str = "") -> None:
        """发布当前 supervisor 视角下的系统状态快照。"""

        if self.use_controller_manager:
            self._refresh_controller_ready()
        else:
            self.controller_ready = self._soft_controller_ready(self.active_planner)

        msg = ModeState()
        msg.header = Header(stamp=rospy.Time.now(), frame_id="")
        msg.mode = self.mode
        msg.active_planner = self.active_planner
        msg.active_controller = self.active_controller
        msg.planner_ready = self._planner_is_ready(self.active_planner)
        msg.controller_ready = self.controller_ready
        msg.detail = detail
        self.mode_state_pub.publish(msg)

    def _planner_is_ready(self, planner_id: str) -> bool:
        """判断 planner 是否“还活着且未报错”。

        ready 的核心判据是新鲜 status heartbeat，而不是历史轨迹缓存：
        - 没有新鲜 status，直接认为 not ready
        - 最近 status 为 error，认为 not ready
        - 其余新鲜状态（idle/received/done 等）认为 ready

        这样 planner 失联后，不会因为旧 reference 仍被缓存而长期看起来可用。
        """

        now = rospy.Time.now()
        status_time = self.last_status_time.get(planner_id)
        status_fresh = bool(status_time) and (now - status_time).to_sec() <= self.status_timeout
        if not status_fresh:
            return False

        status = self.last_status.get(planner_id)
        if status is None:
            return False
        return status.state.strip().lower() != "error"


def main() -> None:
    """节点入口。"""

    rospy.init_node("on_orbit_supervisor")
    OnOrbitSupervisor()
    rospy.loginfo("%s started", rospy.get_name())
    rospy.spin()


if __name__ == "__main__":
    main()
