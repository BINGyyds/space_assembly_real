# 仓库结构精简实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 将配置收敛为 5 个顶层 YAML，将 common/control/runtime/sensor 生产 `.h/.cpp` 从约 110 个收敛到约 50 个，同时保持启动期控制器/力控坐标系选择、实时安全门、FT freshness 和 ROS 进程边界。

**Architecture:** 先建立临时的仓库外验证门，再依次重构配置/launch、common/control、runtime/sensor。每一阶段只合并物理文件，不改变原有类和实时语义。最后删除 Codex 新增测试、contract、fixture、legacy 配置、过程文档和临时验证文件。

**Tech Stack:** ROS1 Noetic、catkin、C++17、Eigen3、libfranka、XmlRpc、Ruby/YAML、CMake。

## Global Constraints

- controller 仅允许启动时选择 `classical|se3`，运行中禁止切换。
- force frame 仅允许启动时选择 `base|tool`，运行中禁止切换。
- hardware load 与 collision arrays 都成功后 torque controller 才能初始化。
- 超过 hard cap 的值必须拒绝，不得裁剪。
- measured FT wrench 不得进入 torque controller。
- 1 kHz update 内禁止参数读取、日志、锁和动态分配。
- 生产注释使用中文，必要技术标识符和单位保留英文。
- 最终提交不得保留 Codex 新增测试、contract、fixture、临时 stub 或 `docs/superpowers`/`.superpowers`。

---

### Task 1: 建立仓库外临时回归门

**Files:**
- Create temporarily: `/private/tmp/space_assembly_consolidation/config_contract.rb`
- Create temporarily: `/private/tmp/space_assembly_consolidation/source_layout_contract.rb`
- Create temporarily: `/private/tmp/space_assembly_consolidation/comment_contract.rb`
- Modify: none in repository

**Interfaces:**
- Consumes: 当前配置目录、生产源码目录、launch XML。
- Produces: 三个实施期临时 contract；最终不进入 git。

- [ ] **Step 1: 写目标配置与 launch 的失败 contract**

`config_contract.rb` 必须检查：

```ruby
require 'yaml'
require 'rexml/document'

root = File.expand_path('/Users/lirongbing/Workspace/space_assembly_real')
config_root = File.join(root, 'src/space_assembly_bringup/config')
launch_root = File.join(root, 'src/space_assembly_bringup/launch')

expected_yaml = %w[robot.yaml safety.yaml control.yaml experiment.yaml maintenance.yaml]
actual_yaml = Dir[File.join(config_root, '**/*.yaml')]
                  .map { |path| path.delete_prefix(config_root + '/') }
                  .sort
abort("unexpected YAML: #{actual_yaml.inspect}") unless actual_yaml == expected_yaml.sort

expected_launch = %w[hardware.launch control.launch command.launch sensor.launch experiment.launch maintenance.launch]
actual_launch = Dir[File.join(launch_root, '*.launch')]
                    .map { |path| File.basename(path) }.sort
abort("unexpected launch: #{actual_launch.inspect}") unless actual_launch == expected_launch.sort

expected_yaml.each do |name|
  YAML.safe_load(File.read(File.join(config_root, name)), aliases: false)
end
expected_launch.each do |name|
  REXML::Document.new(File.read(File.join(launch_root, name)))
end
```

- [ ] **Step 2: 写目标源码布局的失败 contract**

`source_layout_contract.rb` 固定允许的 common/control 库文件名，并限制总数：

```ruby
root = '/Users/lirongbing/Workspace/space_assembly_real/src'

expected_common = %w[geometry.cpp robot_config.cpp ros_utils.cpp trajectory.cpp]
expected_control = %w[
  controller.cpp controller_runtime.cpp controller_configuration.cpp
  controller_safety.cpp impedance_controller.cpp franka_model.cpp
  trajectory_command.cpp hardware_safety.cpp
]

common = Dir[File.join(root, 'space_assembly_common/src/*.cpp')]
           .map { |path| File.basename(path) }.sort
control = Dir[File.join(root, 'space_assembly_control/src/*.cpp')]
            .map { |path| File.basename(path) }.sort
abort("common layout #{common.inspect}") unless common == expected_common.sort
abort("control layout #{control.inspect}") unless control == expected_control.sort

production = Dir[File.join(root, 'space_assembly_{common,control,runtime,sensor}/**/*.{h,cpp}')]
abort("too many production files: #{production.length}") unless production.length <= 52
```

- [ ] **Step 3: 写中文注释检查**

`comment_contract.rb` 扫描本次新增/合并后的生产文件，禁止完整英文说明句；允许 namespace 收尾、URL、标识符和没有自然语言的短标签。对每个匹配项打印文件和行号，由人工复核。

- [ ] **Step 4: 确认 RED**

Run:

```bash
ruby /private/tmp/space_assembly_consolidation/config_contract.rb
ruby /private/tmp/space_assembly_consolidation/source_layout_contract.rb
```

Expected: 两个命令均失败；第一个报告当前 18 个 YAML/13 个 launch，第二个报告旧 common/control 文件布局。

- [ ] **Step 5: 记录现有行为基线**

Run 当前可用的 focused tests、Ruby contracts、11 个 CMake contracts、YAML/XML/shell 解析与严格 stub syntax；记录通过数量。不得在这一步修改生产代码。

---

### Task 2: 收敛配置为五个顶层 YAML

**Files:**
- Create: `src/space_assembly_bringup/config/robot.yaml`
- Create: `src/space_assembly_bringup/config/safety.yaml`
- Create: `src/space_assembly_bringup/config/control.yaml`
- Create: `src/space_assembly_bringup/config/experiment.yaml`
- Create: `src/space_assembly_bringup/config/maintenance.yaml`
- Delete: all other files under `src/space_assembly_bringup/config/`

**Interfaces:**
- Consumes: 当前 canonical robot/controller/collision/trajectory/recording 数值，以及 maintenance legacy 文件中的采样/关节目标/reset 值。
- Produces: 固定 `/space_assembly/config/{robot,safety,control,experiment,maintenance}` 五个正式配置根。

- [ ] **Step 1: 创建 `robot.yaml`**

从 `config/robots/panda_attachment_v1.yaml` 原样迁移以下字段：

```yaml
schema_version: 1
profile_name: panda_attachment_v1
arm_id: panda
joint_names: [panda_joint1, panda_joint2, panda_joint3, panda_joint4, panda_joint5, panda_joint6, panda_joint7]
base_frame_id: panda_link0
ee_frame_id: panda_EE
tcp:
  tcp_frame_id: attachment
  rotation_ee_tcp: [-0.70710678, -0.70710678, 0.0, 0.70710678, -0.70710678, 0.0, 0.0, 0.0, 1.0]
  position_ee_tcp: [0.0, 0.0, 0.107]
home_joint_position: [0.0, -0.7853981633974483, 0.0, -2.356194490192345, 0.0, 1.5707963267948966, 0.7853981633974483]
sensor_extrinsics:
  sensor_frame_id: ft_sensor
  rotation_tcp_sensor: [-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0]
  position_tcp_sensor: [0.0, 0.0, 0.0488]
gravity:
  base: [0.0, 0.0, -9.80665]
franka_load:
  mass: 0.609
  center_of_mass_ee: [0.0, 0.0, 0.132]
  inertia_com_ee: [0.0003, 0.0, 0.0, 0.0, 0.0003, 0.0, 0.0, 0.0, 0.0002]
```

FT compensation calibration 使用当前 robot profile 的完整已存在字段和值，不改变任何物理数值。`software_torque_limits` 不放入本文件。

- [ ] **Step 2: 创建 `safety.yaml`**

结构固定为：

```yaml
schema_version: 1
profile_id: panda_safe
profile_version: 1
approved: true
software_torque_limits:
  absolute_torque_limit: [60, 60, 60, 60, 10, 10, 10]
  max_torque_rate: [800, 800, 800, 800, 800, 800, 800]
trajectory_error_limits:
  max_position_error: 0.05
  max_orientation_error: 0.35
collision:
  service:
    name: /franka_control/set_full_collision_behavior
    wait_timeout: 5.0
  lower_torque_thresholds_acceleration: [20, 20, 18, 18, 16, 14, 12]
  upper_torque_thresholds_acceleration: [20, 20, 18, 18, 16, 14, 12]
  lower_torque_thresholds_nominal: [20, 20, 18, 18, 16, 14, 12]
  upper_torque_thresholds_nominal: [20, 20, 18, 18, 16, 14, 12]
  lower_force_thresholds_acceleration: [20, 20, 20, 25, 25, 25]
  upper_force_thresholds_acceleration: [20, 20, 20, 25, 25, 25]
  lower_force_thresholds_nominal: [20, 20, 20, 25, 25, 25]
  upper_force_thresholds_nominal: [20, 20, 20, 25, 25, 25]
```

- [ ] **Step 3: 创建 `control.yaml`**

结构固定为一个文件内的两个控制器：

```yaml
schema_version: 1
controllers:
  classical:
    algorithm: classical
    stiffness: [2000.0, 2000.0, 300.0, 100.0, 100.0, 100.0]
    damping: [100.0, 100.0, 100.0, 20.0, 20.0, 20.0]
    nullspace: {stiffness: 1.0, damping: 0.5}
  se3:
    algorithm: se3
    stiffness: [2000.0, 2000.0, 2000.0, 500.0, 500.0, 500.0]
    damping: [100.0, 100.0, 100.0, 50.0, 50.0, 50.0]
    apparent_inertia: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]
    nullspace: {stiffness: 1.0, damping: 0.5}
filters:
  jacobian_dot_cutoff_hz: 10.0
```

`pseudoinverse_damping=1.0e-4` 与 `operational_space_damping=1.0e-4` 改为控制代码常量，不再暴露。

- [ ] **Step 4: 创建 `experiment.yaml`**

文件固定包含 `schema_version: 1`，并按下表完整迁移现有子树；迁移只改变路径，不改变字段名和数值：

| 新路径 | 唯一来源 | 迁移规则 |
|---|---|---|
| `trajectory.default_profile` | 当前 command sender 的默认 profile | 固定为当前默认值 `benchmark` |
| `trajectory.planner` | 当前 planner YAML 的时间、采样和发布参数 | 完整复制现有键值 |
| `trajectory.command` | 当前 command sender YAML | 完整复制现有键值，删除 legacy alias/path 键 |
| `trajectory.profiles` | `trajectories/default_profiles.yaml:profiles` | 完整复制全部 profile、waypoint、时长、半径、频率和方向 |
| `contact_detector` | 当前 contact detector 配置 | 完整复制阈值、迟滞、窗口和 freshness 键值 |
| `ft_contact.filter_cutoff_hz` | 当前 FT contact 配置 | 固定为现值 `3.5514399210736487` |
| `recording.experiment` | `recording/experiment.yaml` | 完整复制现有键值 |
| `recording.trajectory_tracking` | `recording/trajectory_tracking.yaml` | 完整复制现有键值 |

不得创建空 mapping，不得引入新的可调参数。

- [ ] **Step 5: 创建 `maintenance.yaml`**

将以下当前值迁入固定子树：

```yaml
schema_version: 1
reset_home:
  speed_factor: 0.10
ft_calibration:
  sample_count: 100
  sample_rate: 100.0
  settle_time: 1.0
  wait_timeout: 30.0
  calibration_path: /tmp/space_assembly_ft_sensor_calibration.yaml
  samples_csv_path: /tmp/space_assembly_ft_sensor_samples.csv
ft_joint_calibration:
  speed_factor: 0.10
  sample_count: 100
  sample_rate: 100.0
  settle_time: 1.0
  wait_timeout: 30.0
  samples_csv_path: /tmp/space_assembly_ft_sensor_samples.csv
  calibration_path: /tmp/space_assembly_ft_sensor_calibration.yaml
  joint_targets:
    - [0.0, -0.7853981633974483, 0.0, -2.356194490192345, 0.0, 1.5707963267948966, 0.7853981633974483]
    - [0.0, -0.65, 0.0, -2.25, 0.0, 1.45, 0.7853981633974483]
    - [0.0, -0.90, 0.0, -2.45, 0.0, 1.75, 0.7853981633974483]
    - [0.15, -0.7853981633974483, 0.15, -2.356194490192345, -0.10, 1.5707963267948966, 0.95]
    - [-0.15, -0.7853981633974483, -0.15, -2.356194490192345, 0.10, 1.5707963267948966, 0.62]
```

- [ ] **Step 6: 删除其他 YAML 并验证 GREEN**

使用 `apply_patch` 删除现有 18 个 YAML 中被五个新文件替代的文件。运行临时 `config_contract.rb` 的 YAML 部分，Expected: YAML 列表和解析通过，launch 列表仍失败。

- [ ] **Step 7: 提交配置阶段**

```bash
git add src/space_assembly_bringup/config
git commit -m "refactor: consolidate experiment configuration"
```

---

### Task 3: 简化 launch 与日常命令

**Files:**
- Keep/Rewrite: `src/space_assembly_bringup/launch/hardware.launch`
- Create: `src/space_assembly_bringup/launch/control.launch`
- Create: `src/space_assembly_bringup/launch/command.launch`
- Create: `src/space_assembly_bringup/launch/sensor.launch`
- Create: `src/space_assembly_bringup/launch/experiment.launch`
- Create: `src/space_assembly_bringup/launch/maintenance.launch`
- Delete: all other `src/space_assembly_bringup/launch/*.launch`
- Modify: `tools/*.sh`

**Interfaces:**
- Consumes: 五个 `/space_assembly/config/...` 根。
- Produces: 六个主要启动入口和兼容的 tools 脚本。

- [ ] **Step 1: 为每个 launch 固定配置加载**

每个 launch 使用 `clear_params="true"` group 加载它拥有的固定子树。禁止 `file` 类型的 legacy 参数，禁止动态 config path。固定映射：

```text
robot.yaml       -> /space_assembly/config/robot
safety.yaml      -> /space_assembly/config/safety
control.yaml     -> /space_assembly/config/control
experiment.yaml  -> /space_assembly/config/experiment
maintenance.yaml -> /space_assembly/config/maintenance
```

- [ ] **Step 2: 重写 `hardware.launch`**

仅保留 `robot_ip`、`load_gripper` 等硬件连接参数；启动 franka_control 和 `set_franka_load`。向工具传入 `robot_config_ns=/space_assembly/config/robot` 与 `safety_config_ns=/space_assembly/config/safety`。

- [ ] **Step 3: 创建 `control.launch`**

只暴露：

```xml
<arg name="controller" default="se3" />
<arg name="force_frame" default="tool" />
<arg name="start_planner" default="true" />
```

用 `$(eval ...)` 严格限制 controller 为 `classical|se3`、frame 为 `base|tool`。控制器固定参数：

```text
robot_config_ns=/space_assembly/config/robot
safety_config_ns=/space_assembly/config/safety
controller_config_ns=/space_assembly/config/control/controllers/<controller>
force_frame=<force_frame>
```

保留 watchdog、spawner、planner 和 static TF publisher。

- [ ] **Step 4: 创建 `command.launch`**

只暴露 `trajectory`、`mode`、`run_id` 所需的 one-shot command 参数；默认 trajectory 从 experiment.yaml 读取。删除 `profile_name` alias、legacy planner config 和 override 参数树。

- [ ] **Step 5: 创建 `sensor.launch`**

使用 `mode:=raw|contact|calibrate` 选择三个独立 executable；mode 只决定启动哪个进程，不把它们合成一个进程。参数来源固定为 robot/experiment/maintenance。

- [ ] **Step 6: 创建 `experiment.launch` 与 `maintenance.launch`**

`experiment.launch` 使用 `recording:=none|experiment|trajectory` 和 `run_id` 选择 recorder。`maintenance.launch` 使用 `action:=reset_home|ft_joint_calibration`，确保两个直连 FCI 工具不能同时启动。

- [ ] **Step 7: 更新 tools 脚本**

保持用户脚本名不变，将内部 roslaunch 目标改为六个新入口；示例：

```bash
tools/start_control_stack.sh controller:=se3 force_frame:=tool
tools/send_trajectory_command.sh trajectory:=benchmark
tools/start_ft_contact_publisher.sh mode:=contact
tools/reset_home.sh action:=reset_home
```

- [ ] **Step 8: 验证 launch GREEN 并提交**

Run `config_contract.rb`，Expected: 5 YAML 与 6 launch 全部通过。再解析所有 XML 和 `bash -n` 所有脚本。

```bash
git add src/space_assembly_bringup/launch tools
git commit -m "refactor: reduce bringup to six launch entrypoints"
```

---

### Task 4: 合并 `space_assembly_common`

**Files:**
- Create: `include/space_assembly_common/geometry.h`, `src/geometry.cpp`
- Create: `include/space_assembly_common/robot_config.h`, `src/robot_config.cpp`
- Create: `include/space_assembly_common/ros_utils.h`, `src/ros_utils.cpp`
- Create: `include/space_assembly_common/trajectory.h`, `src/trajectory.cpp`
- Delete: prior common headers/sources replaced by those files
- Modify: `src/space_assembly_common/CMakeLists.txt`
- Modify: all consumers of prior common include paths

**Interfaces:**
- Consumes: existing namespaces and signatures.
- Produces: same public functions, re-exported from four headers; `config_resolution` API is removed.

- [ ] **Step 1: 合并 geometry**

按顺序将 `lie_group`、`math_utils`、`tcp_frame`、`transformations` 声明与实现迁入 `geometry.h/.cpp`。保留原 namespace，避免调用点符号变化；仅更新 include 路径。

- [ ] **Step 2: 合并 robot config 与 ROS utils**

`robot_profile` 改名为 `robot_config`，保持 `RobotKinematicsProfile` 类型名以降低风险。`interface_names` 与 `ros_params` 合入 `ros_utils`。删除 `config_resolution` 及所有 legacy precedence 类型。

- [ ] **Step 3: 合并 trajectory sampler**

`reference_trajectory_sampler` 迁入 `trajectory.h/.cpp`，保持 namespace 与函数签名。

- [ ] **Step 4: 更新 CMake 与全仓 include**

common library 只编译：

```cmake
add_library(${PROJECT_NAME}
  src/geometry.cpp
  src/robot_config.cpp
  src/ros_utils.cpp
  src/trajectory.cpp
)
```

- [ ] **Step 5: 验证并提交**

运行仍存在的 common/controller/trajectory/FT 测试和严格 syntax；再运行 `source_layout_contract.rb`，Expected: common 部分通过、control 部分仍失败。

```bash
git add src/space_assembly_common src/space_assembly_control src/space_assembly_runtime src/space_assembly_sensor
git commit -m "refactor: consolidate common utilities"
```

---

### Task 5: 合并 `space_assembly_control`

**Files:**
- Create: eight header/source pairs listed in the approved design
- Delete: all replaced control headers/sources
- Modify: `src/space_assembly_control/CMakeLists.txt`
- Modify: `src/space_assembly_control/space_assembly_control_plugins.xml`

**Interfaces:**
- Consumes: `/space_assembly/config/{robot,safety,control}` and fixed startup scalars.
- Produces: same single ros_control plugin and public ROS topics.

- [ ] **Step 1: 合并 controller configuration**

把 controller profile、runtime defaults、safety config 与 startup validation 迁入 `controller_configuration.h/.cpp`。删除 legacy/override 参数。解析入口改为：

```cpp
bool loadControllerConfiguration(
    const ros::NodeHandle &controller_nh,
    const ros::NodeHandle &safety_nh,
    const std::string &force_frame,
    ResolvedControllerConfiguration *output,
    std::string *detail);
```

force frame 只接受 `base|tool`；controller namespace leaf 只接受 `classical|se3`。runtime timeout/rate/diagnostics 使用代码默认。safety hard caps 继续编译期固定，并验证 YAML soft limits 不超过 hard caps。

- [ ] **Step 2: 合并 controller safety**

将 core、state machine、robot health、torque guard 与 status publish gate 共置到 `controller_safety.h/.cpp`。保留现有 class、enum 和调用顺序，禁止更改 fault transition、hold capture、rate/absolute limit 次序。

- [ ] **Step 3: 合并 impedance controller**

将 Classical、SE(3)、factory、frame adapter、input builder 与 fixed-size solver checks 共置到 `impedance_controller.h/.cpp`。保持两个 concrete class 和启动时 factory；不得在 update 中出现 switch、allocation 或 config read。

- [ ] **Step 4: 合并 trajectory command 与 hardware safety**

validator/mailbox 合入 `trajectory_command`；startup matcher/gate 合入 `hardware_safety`。保持 mailbox 的非实时验证→实时 snapshot 边界和 hardware live service fail-closed 匹配。

- [ ] **Step 5: 更新 Controller 参数入口**

`Controller::loadParameters` 只读取 robot/safety/controller 三个绝对 namespace 和 `force_frame`；删除 advanced、collision、legacy、override 参数。初始化日志使用中文输出 controller、frame、robot id 和 safety id。

- [ ] **Step 6: 更新 CMake 并确认 GREEN**

control library 只编译八个 `.cpp`。运行所有现有 control tests、stub syntax 和实时路径静态扫描。运行 `source_layout_contract.rb`，Expected: common/control 全部通过。

- [ ] **Step 7: 提交 control 阶段**

```bash
git add src/space_assembly_control src/space_assembly_bringup/launch
git commit -m "refactor: consolidate force controller modules"
```

---

### Task 6: 合并 `space_assembly_runtime`

**Files:**
- Create: `startup_config.h/.cpp`, `policies.h/.cpp`, `recording.h/.cpp`, `trajectory.h/.cpp`
- Keep: seven independent `src/nodes/*.cpp`
- Keep: `reset_home.cpp`, `set_franka_load.cpp`, `ft_joint_calibrator.cpp`
- Delete: replaced runtime libraries, `print_resolved_config.cpp`, resolved summary files
- Modify: `src/space_assembly_runtime/CMakeLists.txt`, `package.xml`

**Interfaces:**
- Consumes: robot/safety/experiment/maintenance fixed roots.
- Produces: same ROS processes except standalone print tool.

- [ ] **Step 1: 合并 startup config**

collision parser 与 Franka load parser 迁入 `startup_config`。safety parser 从 `safety.collision` 读取数组；load parser 从 `robot.franka_load` 读取物理参数。删除 resolved summary helper。

- [ ] **Step 2: 合并 policies 与 recording**

contact detector、controller watchdog、joint pose calibrator policy 共置到 `policies`；recording profile 身份检查与 recording utils 共置到 `recording`。类和 namespace 保持不变。

- [ ] **Step 3: 合并 trajectory**

builder、primitive、circle、spiral、profile loader、decoupled trajectory 共置到 `trajectory.h/.cpp`。保留所有现有 primitive 类型和 YAML profile 语义。

- [ ] **Step 4: 更新 nodes/tools**

更新 include 和固定 config namespace。planner 从 `experiment.trajectory` 读取；recorders/contact detector 从 `experiment` 读取；maintenance tools 从 `maintenance` 读取。所有启动摘要改为中文。

- [ ] **Step 5: 删除独立诊断工具与反向依赖**

删除 `print_resolved_config`、resolved summary target 和 runtime 对 `space_assembly_control` 的依赖。hardware/controller/planner/sensor 各自打印实际选择。

- [ ] **Step 6: 验证并提交**

运行 trajectory、recording、hardware safety、policy tests 和工具 strict syntax。生产 runtime 头/源应收敛到设计树。

```bash
git add src/space_assembly_runtime src/space_assembly_bringup
git commit -m "refactor: consolidate runtime support modules"
```

---

### Task 7: 合并 `space_assembly_sensor`

**Files:**
- Create: `include/space_assembly_sensor/ft_sensor.h`, `src/ft_sensor.cpp`
- Create: `include/space_assembly_sensor/ft_calibration.h`, `src/ft_calibration.cpp`
- Keep: `kwcapture.h` and three executable sources
- Delete: replaced pairer/profile/filter/calibration headers and sources
- Modify: `src/space_assembly_sensor/CMakeLists.txt`

**Interfaces:**
- Consumes: robot/experiment/maintenance roots.
- Produces: same raw、calibration、contact wrench executables and message semantics.

- [ ] **Step 1: 合并 sensor processing**

profile、sample pairer、wrench filter 共置到 `ft_sensor.h/.cpp`。保留 source stamp/steady receipt watermark、50 ms freshness、epoch reset 和 continuous-time cutoff 算法。

- [ ] **Step 2: 合并 calibration**

标定求解、补偿、结果读写共置到 `ft_calibration.h/.cpp`。保留 approved/valid/identity/quality gate 和事务式输出。

- [ ] **Step 3: 更新三个 executable**

raw publisher 仍唯一访问厂商 SDK；calibrator 读取 maintenance；contact publisher 读取 robot calibration 与 experiment filter。注释翻译为中文。

- [ ] **Step 4: 验证并提交**

运行 pairer、filter、calibration、profile 现有测试和两个节点 strict syntax，确认单个/重复/stale raw 不会产生新输出。

```bash
git add src/space_assembly_sensor src/space_assembly_runtime src/space_assembly_bringup
git commit -m "refactor: consolidate force sensor processing"
```

---

### Task 8: 中文注释、文档和最终清理

**Files:**
- Modify: production `.h/.cpp`, root `README.md`, `docs/architecture.md`, `docs/debugging.md`
- Delete: Codex-added tests/contracts/fixtures and CMake registrations
- Delete: old config/launch/migration/summary files already superseded
- Delete: `docs/superpowers/`, `.superpowers/`
- Delete temporarily: `/private/tmp/space_assembly_consolidation/`

**Interfaces:**
- Consumes: 完成重构且通过回归的生产树。
- Produces: 无 Codex 测试/过程产物的最终仓库。

- [ ] **Step 1: 翻译并精简注释**

对生产源码执行 comment contract；逐项把完整英文说明翻译为中文。删除机械式 `@param/@return` 和重复函数名说明，保留坐标系、单位、实时、安全与 fail-closed 注释。

- [ ] **Step 2: 更新用户文档**

README 只展示五个 YAML、六个 launch 和四个常用启动选择。architecture/debugging 使用新文件名与 namespace；删除 legacy migration、profile resolver 和 print tool 说明。

- [ ] **Step 3: 运行最后一次完整测试**

在删除测试前运行所有仍可用 focused tests、Ruby/CMake contracts、严格 syntax、YAML/XML/shell/diff 检查。确认输出无失败并保存摘要。

- [ ] **Step 4: 删除 Codex 测试与注册**

以 `git diff --diff-filter=A --name-only df007a3..HEAD -- src` 审计 Codex 新增文件，删除其中 `test/`、contract、fixture；同时删除这些 target、`CATKIN_ENABLE_TESTING` 注册和仅为测试存在的依赖。用户原有、仍有用途的测试不在本轮新增范围内；若用户再次要求全部删除，再单独处理。

- [ ] **Step 5: 删除过程和临时文件**

删除整个 `docs/superpowers/`、忽略目录 `.superpowers/`、本轮临时 contract/stub/binary。使用 `apply_patch` 删除仓库文件；临时目录清理由终端完成，不得删除工作区其他路径。

- [ ] **Step 6: 无测试文件下验证生产树**

Run:

```bash
ruby -e 'require "yaml"; Dir["src/**/*.yaml"].each { |f| YAML.safe_load(File.read(f), aliases: false) }'
ruby -e 'require "rexml/document"; (Dir["src/**/*.xml"] + Dir["src/**/*.launch"]).each { |f| REXML::Document.new(File.read(f)) }'
ruby -e 'Dir["**/*.sh"].each { |f| abort(f) unless system("bash", "-n", f) }'
git diff --check
git status --short
```

并重新执行生产目标的 strict stub syntax。若 Noetic/catkin 可用，再运行完整 catkin build；否则明确记录宿主限制。

- [ ] **Step 7: 验收文件数**

运行 `source_layout_contract.rb` 与 `config_contract.rb`，Expected: 5 YAML、6 launch、common/control 精确布局、生产 `.h/.cpp <= 52`。运行 comment contract，所有实质英文说明已人工处理。

- [ ] **Step 8: 最终提交**

```bash
git add README.md docs src tools
git commit -m "refactor: simplify repository architecture"
```

Expected final status: 工作树干净；最终 commit 不包含新测试、contract、fixture、stub、二进制或 superpowers 文档。
