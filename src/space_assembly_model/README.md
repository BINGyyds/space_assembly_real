# space_assembly_model

本包放置非实时机器人模型工具，包括 Franka 7 轴关节映射、正运动学和阻尼最小二乘 IK。

当前包用于 FT sensor 自动标定和后续 planner 的离线/非实时计算，不进入 `space_assembly_control` 的 1 kHz torque control update。

默认模型来源与真机链路保持一致：launch 中通过 `franka_description` 生成 `pinocchio_robot_description`，`RobotModel` 从该 URDF XML 构建 Pinocchio 模型。

Pinocchio 模型使用 `panda_link0`、`panda_link7` 和 `panda_joint1` 到 `panda_joint7`。`attachment` 仍是本仓库的正式任务 TCP，但不要求出现在 URDF 内；需要 IK 时，先用 `T_EE_attachment` 将 `attachment` 目标转换为 `panda_link7` 目标，再调用 `RobotModel::inverseKinematics()`。
