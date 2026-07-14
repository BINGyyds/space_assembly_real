# 阻抗算法拆分与柔顺坐标语义收口设计

## 目标

本次重构解决两个相互关联的问题：

1. 将当前集中在 `impedance_controller.h/.cpp` 中的传统阻抗和 SE(3) 阻抗重新拆为独立算法文件，恢复清晰、连续的中文分阶段注释。
2. 删除 `force_frame:=base|tool` 的外部选择，只保留一种确定的柔顺参数语义，避免配置、状态消息和运行时适配链路继续膨胀。

控制器仍支持两种算法：

```text
controller:=classical
controller:=se3
```

本次不改变轨迹 topic、控制器插件名、FCI 链路、力矩限幅逻辑和 FT sensor 数据链路。

## 方案比较与选择

### 方案 A：固定期望 attachment 轴语义（采用）

刚度、阻尼和轨迹前馈 wrench 始终表达在期望 `attachment` 坐标轴下。传统阻抗在进入算法前将其旋转到 base；SE(3) 阻抗在进入算法前将其旋转到当前 TCP body frame。

优点：

- 插入方向和柔顺方向始终跟随任务指定的目标工具轴，不会因实际 TCP 偏转而漂移。
- 保留现有 `force_frame=tool` 的有效控制行为，真机参数不需要因本次结构重构重新标定。
- 删除用户可选分支后，仍允许两种算法使用各自最自然的内部数学表达。

### 方案 B：固定当前实际 TCP body 轴

刚度、阻尼和 wrench 随当前实际 TCP 姿态变化。该方案更符合“所有参数直接在当前 body frame 表达”的字面定义，但各向异性刚度轴会随着跟踪误差和接触偏转一起转动，插入任务中的轴向柔顺语义不稳定，而且会改变现有真机行为。

### 方案 C：仅把 `force_frame` 硬编码为 tool

保留 `ComplianceFrame` 枚举、适配器和消息字段，仅删除 launch 参数。改动最少，但死分支和概念负担仍然存在，不满足本次梳理链路的目标。

因此采用方案 A。

## 坐标语义

### 对用户和轨迹层

以下量统一表达在**期望 attachment 坐标轴**下，六维顺序均为：

```text
[x, y, z, rx, ry, rz]
[force_x, force_y, force_z, torque_x, torque_y, torque_z]
```

- `stiffness`
- `damping`
- `ReferenceTrajectoryPoint.wrench`

其中 wrench 是轨迹命令中的前馈 wrench，不是 FT sensor 测量值。

### 传统阻抗内部

传统阻抗继续使用 base/world 几何误差、Jacobian 和 twist。设期望 TCP 旋转为 `R_O_Td`，输入构造阶段执行：

```text
K_base = blockdiag(R_O_Td, R_O_Td) * K_tool * blockdiag(R_O_Td, R_O_Td)^T
D_base = blockdiag(R_O_Td, R_O_Td) * D_tool * blockdiag(R_O_Td, R_O_Td)^T
F_base = blockdiag(R_O_Td, R_O_Td) * F_tool
```

传统算法只接收已经适配到其原生 base 表达的 `native_*` 数据。

### SE(3) 阻抗内部

SE(3) 阻抗继续使用当前 TCP body frame 下的误差、body Jacobian 和 body twist。设当前 TCP 旋转为 `R_O_Tc`，输入构造阶段执行：

```text
R_Tc_Td = R_O_Tc^T * R_O_Td
K_body = blockdiag(R_Tc_Td, R_Tc_Td) * K_tool * blockdiag(R_Tc_Td, R_Tc_Td)^T
D_body = blockdiag(R_Tc_Td, R_Tc_Td) * D_tool * blockdiag(R_Tc_Td, R_Tc_Td)^T
F_body = blockdiag(R_Tc_Td, R_Tc_Td) * F_tool
```

这意味着“用户配置轴”固定在期望 attachment，而“算法误差坐标”仍是当前 body。两者不是可选控制模式，而是同一任务语义在不同算法内部的必要坐标变换。

## 文件结构

`space_assembly_control` 调整为：

```text
include/space_assembly_control/
  impedance_algorithm.h
  classical_impedance_algorithm.h
  se3_impedance_algorithm.h
  impedance_controller.h

src/
  classical_impedance_algorithm.cpp
  se3_impedance_algorithm.cpp
  impedance_controller.cpp
```

职责如下：

- `impedance_algorithm.h`
  - `ControllerType`
  - `ImpedanceInput/ImpedanceOutput`
  - `ImpedanceAlgorithm` 抽象接口
  - 两种算法配置结构和固定尺寸求解检查
- `classical_impedance_algorithm.*`
  - 仅包含传统笛卡尔阻抗算法对象和实现
  - `update()` 按“状态与误差 -> Jdot -> 操作空间动力学 -> 任务力矩 -> 零空间 -> 输出”连续展开
- `se3_impedance_algorithm.*`
  - 仅包含 SE(3) 李群阻抗算法对象和实现
  - `update()` 按现有 11 个数学阶段连续展开
- `impedance_controller.*`
  - 算法工厂
  - 将固定的期望 attachment 轴参数适配到所选算法原生坐标
  - 构造 `ImpedanceInput`

不再存在：

```text
ComplianceFrame
ComplianceFrameAdapter
force_frame
base/tool 运行时分支
```

## 注释规范

两个算法头文件为公开类、配置和状态写中文 Doxygen。两个 `update()` 内使用简短中文阶段注释，说明“当前在算什么量”，不把每个代数表达式再拆成小 helper。

传统阻抗至少包含：

```text
// 当前状态和目标状态
// 位置误差
// 姿态误差 so(3)
// 速度误差
// Jacobian 导数低通滤波
// 操作空间惯量与动力学前馈
// 任务空间阻抗 wrench
// 任务力矩
// 零空间力矩
// 最终控制力矩
```

SE(3) 阻抗至少包含：

```text
// 当前和目标 TCP 状态
// SE(3) body error
// twist error 与误差导数
// dexp、dexp_inv 和 dexp_dot
// 误差空间惯量和阻尼
// 误差参考加速度
// 目标 body 加速度
// 操作空间惯量与动力学逆
// 任务力矩
// 零空间力矩
// 最终控制力矩
```

## 控制器与消息清理

### 启动和配置

- `control.launch` 删除 `force_frame` 参数及校验。
- controller 初始化只读取 `controller:=classical|se3`。
- `ControllerConfiguration` 删除 `compliance_frame`。
- `control.yaml` 中刚度和阻尼注释明确为期望 attachment 轴，不修改用户当前数值。

### 轨迹与 common

- `ReferenceTrajectoryPoint.wrench` 注释改为固定表达在期望 attachment 轴。
- `feedforward_wrench_compliance_frame` 重命名为 `feedforward_wrench_desired_tcp`。
- `ReferenceTrajectorySampler` 只负责该固定语义 wrench 的插值，不再提及可选 frame。

### 状态和诊断消息

删除以下字段和常量：

```text
COMPLIANCE_FRAME_BASE
COMPLIANCE_FRAME_TOOL
ERROR_FRAME_BASE
ERROR_FRAME_CURRENT_TCP
compliance_frame
error_frame
```

`ControllerStatus.feedforward_wrench_compliance_frame` 重命名为：

```text
feedforward_wrench_desired_tcp
```

算法类型已经能确定内部误差坐标，不再逐周期重复发布 `error_frame`。

## 数据流

```text
ReferenceTrajectoryPoint
  pose/body_twist/body_acceleration
  wrench (期望 attachment 轴)
        |
        v
ReferenceTrajectorySampler
        |
        v
Controller 选择 classical 或 se3
        |
        v
固定 DesiredTcpFrame 适配
  classical: desired attachment -> base
  se3:       desired attachment -> current body
        |
        v
ImpedanceAlgorithm::update()
        |
        v
绝对力矩/力矩变化率限幅 -> Franka joint handles
```

不存在运行时 frame 切换，也不增加独立 ROS node。

## 错误处理和实时性

- 输入旋转、刚度、阻尼、wrench 或模型量非有限时，输入构造返回失败，沿用现有 fault hold 链路。
- 坐标适配使用固定尺寸 Eigen 矩阵，不分配堆内存。
- 算法工厂只在 controller 初始化时选择类型，1 kHz `update()` 中不做字符串比较。
- 两种算法继续遵守 `EIGEN_RUNTIME_NO_MALLOC`。

## 测试

### Characterization tests

先补测试锁定当前 `force_frame=tool` 行为：

- classical 的期望工具轴刚度/wrench 正确旋转到 base。
- SE(3) 的期望工具轴刚度/wrench 正确旋转到当前 body。
- 当前姿态等于期望姿态时，两种适配均退化为预期旋转关系。

### 算法测试

- 传统阻抗零误差输出有限且保留模型补偿。
- SE(3) 阻抗零误差输出有限。
- 两种算法在代表性跟踪输入下输出与重构前一致。
- reset 后 Jdot 历史状态清空。
- Eigen no-malloc 测试继续通过。

### 接口和静态检查

```bash
rg -n "force_frame|ComplianceFrame|compliance_frame|error_frame" README.md docs src tools
```

除历史调试文档中明确保留的原始记录外，不应再出现正式接口引用。

### 构建与 launch

```bash
catkin build
roslaunch --dump-params space_assembly_bringup control.launch \
  controller:=se3 start_planner:=false
```

## 非目标

- 不修改传统阻抗或 SE(3) 阻抗公式。
- 不调整用户当前刚度、阻尼、惯量和力矩限幅参数。
- 不把 FT contact wrench 接入 1 kHz 力矩闭环。
- 不改变 trajectory、controller status 以外的 topic 名称。
- 不保留 `force_frame` 兼容参数或旧消息字段。

