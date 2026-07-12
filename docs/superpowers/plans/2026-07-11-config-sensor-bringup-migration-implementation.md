# Configuration, Sensor, and Bringup Migration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把日常实验配置收敛为少量启动选择，同时建立 robot/TCP/负载/FT 标定单一事实源，并确保传感器旧数据或碰撞配置失败时不会启动 torque controller。

**Architecture:** 版本化、unrooted YAML profile 由唯一 launch loader 装入绝对 namespace；各消费者通过共享 typed reader 读取该 namespace。业务 topic 由部署级 `interface_namespace` 解析，外部 Franka topic 统一 remap。FT publisher 使用一次性 raw sample 与有界时差 state 配对；bringup gate 依次应用 Franka load 和 approved collision arrays，全部成功后才启动 controller。

**Tech Stack:** ROS Noetic、roslaunch/rosparam、C++17、Eigen、yaml-cpp、franka_msgs、GoogleTest/rostest、catkin。

## Global Constraints

- Canonical profile YAML 均为 unrooted map；任何消费者只读取传入的绝对 `*_config_ns`。
- `interface_namespace` 默认 `/space_assembly`，不写入 robot profile；业务 topic 使用 public NodeHandle + 固定相对名。
- Franka state/controller-manager 等外部接口只通过共享 remap/service 配置连接。
- `franka_load` 与 `ft_compensation_calibration` 是两个物理模型，类型和 namespace 都不能互换。
- 未 `approved:true`、校验失败或 service 未成功的 collision profile 必须阻断 torque controller 启动。
- 每个 raw FT sample 最多产生一个 contact wrench；输出保留 raw source stamp，不用 timer 的 `now()` 伪装新数据。
- Legacy 参数只用于显式迁移；旧 collision scalar 和 measured wrench torque feedback 永远不能恢复危险行为。
- 本计划建立在 safety 和 strategy/frame 两个计划完成之后。
- 本机无 ROS/catkin；所有 catkin/rostest/roslaunch 命令必须在 Ubuntu 20.04/ROS Noetic 容器或工控机复验。

---

### Task 1: Define versioned canonical profiles and one namespace loader

**Files:**
- Create: `src/space_assembly_bringup/config/robots/panda_attachment_v1.yaml`
- Modify: `src/space_assembly_bringup/config/controllers/classical_default.yaml`
- Modify: `src/space_assembly_bringup/config/controllers/se3_default.yaml`
- Create: `src/space_assembly_bringup/config/trajectories/default_profiles.yaml`
- Modify: `src/space_assembly_bringup/config/advanced/controller_numerics.yaml`
- Create: `src/space_assembly_bringup/config/recording/experiment.yaml`
- Create: `src/space_assembly_bringup/config/recording/trajectory_tracking.yaml`
- Create: `src/space_assembly_bringup/config/collision/panda_conservative_v1.yaml`
- Create: `src/space_assembly_bringup/launch/load_robot_profile.launch`
- Create: `src/space_assembly_bringup/launch/load_control_profiles.launch`
- Create: `src/space_assembly_bringup/test/profile_namespace.test`
- Create: `src/space_assembly_bringup/test/profile_namespace_test.cpp`
- Modify: `src/space_assembly_bringup/CMakeLists.txt`
- Modify: `src/space_assembly_bringup/package.xml`

**Canonical namespaces:**

```text
/space_assembly/profiles/robots/panda_attachment_v1
/space_assembly/profiles/controllers/{classical_default,se3_default}
/space_assembly/profiles/trajectories/default_profiles
/space_assembly/profiles/advanced/controller_numerics
/space_assembly/profiles/collision/panda_conservative_v1
```

- [ ] **Step 1: Write a failing namespace isolation rostest**

Load two robot fixtures into different namespaces and assert each namespace has exactly its own `schema_version`, `base_frame_id`, `tcp`, `home_joint_position`, `sensor_extrinsics`, `franka_load` and `ft_compensation_calibration`; assert no keys appear at `/tcp`, `/frames`, `/controller/homepos` or another profile namespace.

Assert each production YAML has no wrapper key such as `space_assembly_controller`, `cartesian_planner`, `set_franka_load` or node name.

- [ ] **Step 2: Confirm RED**

```bash
catkin build space_assembly_bringup --no-deps --catkin-make-args run_tests
catkin_test_results build/space_assembly_bringup
```

Expected: loaders, canonical profiles and test target do not exist.

- [ ] **Step 3: Create minimal canonical data**

Robot profile contains physical and approved robot-bound facts only: schema/profile id, arm id, joint names, base/EE/TCP frames and `T_E_TCP`, home joints, FT sensor extrinsics, gravity, `franka_load`, FT compensation calibration metadata/data, and per-joint software torque soft limits. Controller profiles contain only algorithm, default control frame, nominal task gains, native SE(3) inertia when needed and nullspace values. The trajectory catalog contains planner behavior plus named entries; `trajectory_catalog=default_profiles` selects the loaded file, while `trajectory_profile=single_test|benchmark|...` selects one entry. Advanced profile owns numerical regularization/filters/diagnostic rates. Collision profile contains schema/profile id, `approved:true`, service settings and all eight required arrays.

The existing FT numerical result has no trustworthy sensor id/version/RMSE/condition metadata. Preserve it only as an unapproved migration record with `approved:false` and `valid:false`; do not infer approval. The contact publisher remains blocked until a new calibration is solved and explicitly reviewed.

Use conservative collision defaults:

```yaml
lower_torque_thresholds_acceleration: [20, 20, 18, 18, 16, 14, 12]
upper_torque_thresholds_acceleration: [20, 20, 18, 18, 16, 14, 12]
lower_torque_thresholds_nominal: [20, 20, 18, 18, 16, 14, 12]
upper_torque_thresholds_nominal: [20, 20, 18, 18, 16, 14, 12]
lower_force_thresholds_acceleration: [20, 20, 20, 25, 25, 25]
upper_force_thresholds_acceleration: [20, 20, 20, 25, 25, 25]
lower_force_thresholds_nominal: [20, 20, 20, 25, 25, 25]
upper_force_thresholds_nominal: [20, 20, 20, 25, 25, 25]
```

- [ ] **Step 4: Implement idempotent launch loaders**

`load_robot_profile.launch` accepts `profile_name`, `profile_file`, `profile_root_ns` and documents the absolute `robot_config_ns` convention. `load_control_profiles.launch` does the same for controller, trajectory catalog, advanced and collision profiles. Load into fresh versioned namespaces; never merge a newly selected profile into a stable mutable `/space_assembly_controller` tree.

- [ ] **Step 5: Confirm GREEN and commit**

```bash
git add src/space_assembly_bringup
git commit -m "feat: add versioned canonical configuration profiles"
```

### Task 2: Add a strict robot-kinematics reader and remove duplicated TCP/home facts

**Files:**
- Create: `src/space_assembly_common/include/space_assembly_common/robot_profile.h`
- Create: `src/space_assembly_common/src/robot_profile.cpp`
- Create: `src/space_assembly_common/test/robot_profile_test.cpp`
- Modify: `src/space_assembly_common/include/space_assembly_common/tcp_frame.h`
- Modify: `src/space_assembly_common/src/tcp_frame.cpp`
- Modify: `src/space_assembly_common/CMakeLists.txt`
- Modify: `src/space_assembly_common/package.xml`
- Modify: `src/space_assembly_control/src/controller.cpp`
- Modify: `src/space_assembly_control/src/controller_runtime.cpp`
- Modify: `src/space_assembly_runtime/src/nodes/cartesian_planner.cpp`
- Modify: `src/space_assembly_runtime/src/tools/reset_home.cpp`
- Modify: `src/space_assembly_runtime/src/tools/ft_sensor_joint_pose_calibrator.cpp`
- Modify: `src/space_assembly_sensor/src/ft_sensor_calibrator.cpp`
- Modify: `src/space_assembly_sensor/src/ft_sensor_contact_wrench_publisher.cpp`
- Create: `src/space_assembly_runtime/src/nodes/robot_profile_static_tf_publisher.cpp`
- Modify: `src/space_assembly_runtime/CMakeLists.txt`
- Modify: `src/space_assembly_runtime/package.xml`

**Interfaces:**

```cpp
struct RobotKinematicsProfile {
  int schema_version = 0;
  std::string profile_name;
  std::string arm_id;
  std::string base_frame_id;
  std::string ee_frame_id;
  std::array<std::string, 7> joint_names;
  math::Vector7d home_joint_position = math::Vector7d::Zero();
  tcp_frame::TcpFrameConfig tcp;
};

bool parseRobotKinematicsProfile(const XmlRpc::XmlRpcValue&,
                                 RobotKinematicsProfile*, std::string* detail);
bool loadRobotKinematicsProfile(const ros::NodeHandle& absolute_profile_nh,
                                RobotKinematicsProfile*, std::string* detail);
```

- [ ] **Step 1: Write failing typed-reader tests**

Test the pure XmlRpc parser with a complete fixture plus rooted wrapper, missing/schema mismatch/non-finite/bad SO(3)/duplicate or wrong joint count/empty frame cases. Require `||R^T R-I||<1e-6` and `|det(R)-1|<1e-6`. If joint names are omitted, derive exactly `<arm_id>_joint1..7`; otherwise require seven unique names.

- [ ] **Step 2: Confirm RED**

Expected: typed reader does not exist and consumers still open local `tcp/home/load` namespaces.

- [ ] **Step 3: Implement one validated read path**

Read once during each node/controller initialization. Require an absolute `robot_config_ns`; copy the immutable result into each process. Add `readRequiredTcpFrameParameters()` for canonical use and retain the existing default-valued reader only in the legacy resolver.

- [ ] **Step 4: Migrate all consumers and static TF publication**

Add `robot_profile_static_tf_publisher` using `tf2_ros::StaticTransformBroadcaster`; it reads only the robot kinematics profile and publishes E→TCP. Controller, planner, reset-home, joint-pose calibrator, sensor calibration/compensation and recorders all receive the same `robot_config_ns`. Remove numeric TCP/home duplicates and delete the old static-transform literal after the new publisher is tested. Load/extrinsic/calibration migration is completed in Task 3.

- [ ] **Step 5: Confirm a single effective source and commit**

```bash
rg -n "0\.107|rotation_ee_tcp|position_ee_tcp|homepos" src/space_assembly_bringup src/space_assembly_control src/space_assembly_runtime src/space_assembly_sensor
```

Expected: TCP/home physical values occur only in the selected robot profile (comments/test fixtures excepted); consumers only contain typed field names.

```bash
git add src
git commit -m "refactor: centralize robot and tool configuration"
```

### Task 3: Strictly separate Franka load from FT sensor calibration

**Files:**
- Create: `src/space_assembly_runtime/include/space_assembly_runtime/franka_bringup_config.h`
- Create: `src/space_assembly_runtime/src/bringup/franka_bringup_config.cpp`
- Create: `src/space_assembly_runtime/test/franka_bringup_config_test.cpp`
- Create: `src/space_assembly_sensor/include/space_assembly_sensor/ft_sensor_profile.h`
- Create: `src/space_assembly_sensor/src/ft_sensor_profile.cpp`
- Create: `src/space_assembly_sensor/test/ft_sensor_profile_test.cpp`
- Modify: `src/space_assembly_sensor/include/space_assembly_sensor/ft_sensor_calibration.h`
- Modify: `src/space_assembly_sensor/src/ft_sensor_calibration.cpp`
- Modify: `src/space_assembly_sensor/src/ft_sensor_calibrator.cpp`
- Modify: `src/space_assembly_sensor/src/ft_sensor_contact_wrench_publisher.cpp`
- Modify: `src/space_assembly_runtime/src/tools/set_franka_load.cpp`
- Modify: `src/space_assembly_runtime/CMakeLists.txt`
- Modify: `src/space_assembly_sensor/CMakeLists.txt`

**Interfaces:**

```cpp
struct FrankaLoadConfig {
  double mass = 0.0;
  Eigen::Vector3d center_of_mass_ee = Eigen::Vector3d::Zero();
  Eigen::Matrix3d inertia_com_ee = Eigen::Matrix3d::Zero();
};
bool loadFrankaLoadConfig(const ros::NodeHandle& robot_nh,
                          FrankaLoadConfig*, std::string* detail);

struct FtSensorProfile {
  std::string sensor_id;
  Eigen::Matrix3d rotation_tcp_sensor = Eigen::Matrix3d::Identity();
  Eigen::Vector3d position_tcp_sensor = Eigen::Vector3d::Zero();
  FtSensorCalibrationResult calibration;
};
bool loadFtSensorProfile(const ros::NodeHandle& robot_nh,
                         FtSensorProfile*, std::string* detail);
```

- [ ] **Step 1: Write failing type, frame and quality tests**

Load a fixture containing both the current Franka total load (`0.609 kg`, E frame) and the historical FT downstream estimate (`0.184227275 kg`, TCP/sensor frame); assert each consumer receives only its own value and there is no fallback across namespaces/types. Test missing/non-finite mass/COM/inertia, non-symmetric or non-PSD inertia, rigid-body inertia triangle violation, bad FT mount SO(3), sensor-id mismatch and missing calibration metadata.

- [ ] **Step 2: Extend calibration result and solver diagnostics**

Add `sensor_id`, `calibration_version`, `valid`, `approved`, force RMSE, torque RMSE, condition number and sample count to `FtSensorCalibrationResult`. Compute SVD condition metrics in the static solver and mark degenerate pose sets invalid. Calibration output is an unrooted `ft_compensation_calibration` fragment and always writes `approved:false`; only a human-reviewed profile change can approve it.

- [ ] **Step 3: Implement disjoint strict loaders and publisher gate**

Franka load requires positive finite mass, finite COM and symmetric PSD inertia satisfying rigid-body triangle inequalities. FT publisher requires approved+valid calibration, matching nonempty sensor id/version, finite values and RMSE/condition within immutable code bounds or a more conservative advanced profile. Missing/bad FT calibration blocks only the compensated-wrench publisher, not hardware/controller startup.

- [x] **Step 4: Confirm GREEN and commit**

```bash
git add src/space_assembly_runtime src/space_assembly_sensor src/space_assembly_bringup/config/robots
git commit -m "refactor: separate Franka load and FT calibration models"
```

### Task 4: Normalize public interfaces and external remaps

**Files:**
- Create: `src/space_assembly_common/include/space_assembly_common/interface_names.h`
- Create: `src/space_assembly_common/src/interface_names.cpp`
- Create: `src/space_assembly_common/test/interface_names_test.cpp`
- Modify: `src/space_assembly_runtime/src/nodes/cartesian_planner.cpp`
- Modify: `src/space_assembly_runtime/src/nodes/planner_command_sender.cpp`
- Modify: `src/space_assembly_runtime/src/nodes/contact_detector.cpp`
- Modify: `src/space_assembly_runtime/src/nodes/experiment_recorder.cpp`
- Modify: `src/space_assembly_runtime/src/nodes/trajectory_tracking_recorder.cpp`
- Modify: `src/space_assembly_control/src/controller_runtime.cpp`
- Modify: `src/space_assembly_sensor/src/ft_sensor_raw_publisher.cpp`
- Modify: `src/space_assembly_sensor/src/ft_sensor_contact_wrench_publisher.cpp`
- Modify: `src/space_assembly_sensor/src/ft_sensor_calibrator.cpp`
- Modify: `src/space_assembly_bringup/launch/control_stack.launch`
- Modify: `src/space_assembly_bringup/launch/planner_command.launch`
- Modify: `src/space_assembly_bringup/launch/experiment_recording.launch`
- Modify: `src/space_assembly_bringup/launch/trajectory_tracking_recording.launch`
- Modify: `src/space_assembly_bringup/launch/ft_sensor_raw_publisher.launch`
- Modify: `src/space_assembly_bringup/launch/ft_sensor_contact_wrench_publisher.launch`
- Modify: `src/space_assembly_bringup/launch/ft_sensor_calibration.launch`

**Interfaces:**

```cpp
struct InterfaceNames {
  std::string trajectory;
  std::string controller_status;
  std::string controller_cancel;
  std::string planner_command;
  std::string planner_status;
  std::string raw_wrench;
  std::string contact_wrench;
  std::string contact_state;
};

bool makeInterfaceNames(const std::string& interface_namespace,
                        InterfaceNames*, std::string* detail);
```

- [ ] **Step 1: Write failing name-resolution tests**

Assert `/space_assembly`, `/cell_a/space_assembly` and trailing-slash inputs yield identical canonical joining rules; reject relative or root-only namespaces. Add a rostest with planner and controller in different private namespaces and assert both resolve the same public trajectory topic.

- [ ] **Step 2: Implement public/private NodeHandle separation**

Each node receives private config handles but constructs business publishers/subscribers from a public handle rooted at `interface_namespace`. Fixed relative interfaces are `control/trajectory`, `control/status`, `control/cancel`, `planner/command`, `planner/status`, `ft_sensor/raw`, `ft_sensor/contact_wrench`, and `data/contact_state`. Remove topic strings from robot/controller/trajectory YAML.

- [ ] **Step 3: Centralize Franka remaps**

ROS1 `<include>` cannot inject remaps into sibling nodes, so use one explicit launch convention: every relevant top-level launch exposes `franka_state_topic` (default `/franka_state_controller/franka_states`), each consumer subscribes to the local name `franka_states`, and its enclosing `<node>` applies `<remap from="franka_states" to="$(arg franka_state_topic)"/>`. Franka services/controller-manager names use shared launch args passed as private parameters. Do not derive external Franka interfaces from `interface_namespace`.

- [ ] **Step 4: Confirm GREEN and commit**

```bash
git add src
git commit -m "refactor: normalize public ROS interfaces"
```

### Task 5: Make FT compensation source-driven, fresh, and calibration-gated

**Files:**
- Modify: `docs/ft_sensor_calibration.md`
- Modify: `docs/todo.md`
- Modify: `src/space_assembly_bringup/config/ft_sensor_calibration.yaml`
- Modify: `src/space_assembly_bringup/test/robot_profile_consumers_test.rb`
- Create: `src/space_assembly_msgs/msg/FtWrenchStamped.msg`
- Create: `src/space_assembly_msgs/test/ft_wrench_message_contract_test.cmake`
- Modify: `src/space_assembly_msgs/CMakeLists.txt`
- Modify: `src/space_assembly_msgs/msg/ContactState.msg`
- Modify: `src/space_assembly_msgs/package.xml`
- Create: `src/space_assembly_sensor/include/space_assembly_sensor/ft_sample_pairer.h`
- Create: `src/space_assembly_sensor/src/ft_sample_pairer.cpp`
- Create: `src/space_assembly_sensor/test/ft_sample_pairer_test.cpp`
- Create: `src/space_assembly_sensor/include/space_assembly_sensor/ft_wrench_filter.h`
- Create: `src/space_assembly_sensor/src/ft_wrench_filter.cpp`
- Create: `src/space_assembly_sensor/test/ft_wrench_filter_test.cpp`
- Modify: `src/space_assembly_sensor/include/space_assembly_sensor/ft_sensor_calibration.h`
- Modify: `src/space_assembly_sensor/src/ft_sensor_calibration.cpp`
- Modify: `src/space_assembly_sensor/src/ft_sensor_calibrator.cpp`
- Modify: `src/space_assembly_sensor/src/ft_sensor_contact_wrench_publisher.cpp`
- Modify: `src/space_assembly_sensor/src/ft_sensor_raw_publisher.cpp`
- Modify: `src/space_assembly_sensor/CMakeLists.txt`
- Modify: `src/space_assembly_sensor/package.xml`
- Modify: `src/space_assembly_sensor/README.md`
- Modify: `src/space_assembly_sensor/test/ft_sensor_calibration_test.cpp`
- Modify: `src/space_assembly_sensor/test/ft_sensor_profile_test.cpp`
- Modify: `src/space_assembly_sensor/test/robot_profile_consumer_contract_test.cmake`
- Modify: `src/space_assembly_runtime/CMakeLists.txt`
- Modify: `src/space_assembly_runtime/src/nodes/contact_detector.cpp`
- Create: `src/space_assembly_runtime/include/space_assembly_runtime/contact_detector_policy.h`
- Create: `src/space_assembly_runtime/src/contact_detector_policy.cpp`
- Create: `src/space_assembly_runtime/test/contact_detector_policy_test.cpp`
- Modify: `src/space_assembly_runtime/src/nodes/experiment_recorder.cpp`
- Modify: `src/space_assembly_runtime/src/tools/ft_sensor_joint_pose_calibrator.cpp`
- Create: `src/space_assembly_runtime/include/space_assembly_runtime/joint_pose_calibrator_policy.h`
- Create: `src/space_assembly_runtime/src/joint_pose_calibrator_policy.cpp`
- Create: `src/space_assembly_runtime/test/joint_pose_calibrator_policy_test.cpp`
- Create: `src/space_assembly_runtime/test/joint_pose_calibrator_control_period_contract_test.cmake`
- Modify: `src/space_assembly_runtime/include/space_assembly_runtime/recording/recording_utils.h`
- Modify: `src/space_assembly_runtime/src/recording/recording_utils.cpp`
- Modify: `src/space_assembly_runtime/test/recording_test.cpp`
- Modify: `src/space_assembly_runtime/test/robot_profile_consumer_contract_test.cmake`

**Interfaces:**

```cpp
struct FtPairingLimits {
  double max_source_skew_s = 0.020;
  double receipt_ttl_s = 0.050;
  double max_future_offset_s = 0.005;
  std::size_t max_state_samples = 256;
};
class FtSamplePairer {
 public:
  FtIngressStatus addRaw(const space_assembly_msgs::FtWrenchStamped&,
                         std::chrono::steady_clock::time_point receipt);
  FtIngressStatus addState(const franka_msgs::FrankaState&,
                           std::chrono::steady_clock::time_point receipt);
  FtPairStatus takeNext(const ros::Time& ros_now,
                        std::chrono::steady_clock::time_point steady_now,
                        FtSamplePair*);
  void reset() noexcept;
};
```

- [ ] **Step 1: Add failing freshness/pairing/filter tests**

Cover: one raw identity `(source_frame_number, header.stamp)` produces exactly one output; repeated poll calls produce none; raw or state steady-receipt age over 50 ms fails; source stamps older than ROS time by over 50 ms also fail so a stalled callback queue cannot refresh old data; the pairer waits for a valid state watermark at/after raw time before choosing the closest state on either side; nearest source-stamped state skew over 20 ms fails; future offset over 5 ms, out-of-order and non-finite samples fail; source frame number and stamp are preserved; ROS clock rollback does not revive data; hardware-frame rollback with increasing stamp is treated as source restart; restart or stale gap resets filter state. Recorder tests must also prove that stale contact/robot-state samples become NaN instead of being resampled under a new record timestamp, ContactState/wrench data match the same source identity, and boundary interpolation cannot cross a gap or source epoch. Contact detection must publish one explicit invalid state after a rejected sample or steady-time dropout. Calibration approval/quality gating remains covered by Task 3.

- [ ] **Step 2: Confirm RED and reproduce the stale-republish defect**

Expected: current timer publishes the same raw sample repeatedly with `ros::Time::now()`.

- [ ] **Step 3: Implement a bounded source-driven synchronizer**

Callbacks record steady receipt time and a local generation. Keep a bounded state deque of at most 256 samples, wait for the valid state watermark to reach raw time, then pair each raw with the nearest source-stamped state on either side within 20 ms. Consume each raw identity at most once, and require both steady receipt age and ROS source age within a 50 ms TTL. Compute and publish only after `takeNext()` returns ready; never refresh age by republishing. ROS 1 `roscpp` owns and rewrites `Header.seq`, so publish raw and contact data as `space_assembly_msgs/FtWrenchStamped`, copy the full 64-bit SDK `frame_number` through its independent `source_frame_number`, and preserve the raw source stamp in output.

Propagate the same independent identity into `ContactState`. The experiment
recorder applies the same immutable source/receipt freshness bounds, pairs state
and wrench by identity+stamp, records source time/frame/age, and writes NaN for
stale or unmatched contact fields rather than repeating cached values. Its
bounded Franka-state history also matches the contact source time within 20 ms;
boundary interpolation is forbidden across an epoch, non-increasing identity,
or source gap. A bounded pending rising-edge retry handles cross-topic arrival
reordering without reusing an unrelated latest pose.

`ContactState.valid` makes downstream validity explicit. A steady-time watchdog
publishes one `valid=false` state after input loss or rejection and clears
debounce state. Both calibration paths reject a raw frame that differs from the
canonical sensor frame; the joint-pose path uses steady deadlines, finite
startup validation, source epochs, and an RAII control-thread join guard.

- [ ] **Step 4: Replace dimensionless alpha with a physical cutoff**

Use `alpha=-expm1(-2*pi*filter_cutoff_hz*dt)` with `dt` from consecutive raw source stamps. Reset filter state on source restart or stale gap. Task 5 fails closed if legacy `filter_alpha` or `publish_rate` is present. Task 7 may convert explicit legacy values only in its migration resolver using `fc=-ln(1-alpha)*publish_rate/(2*pi)` and emit one warning.

- [ ] **Step 5: Confirm GREEN and commit**

```bash
git add docs src
git commit -m "fix: prevent stale FT wrench reuse"
```

### Task 6: Apply approved collision arrays before controller start

**Files:**
- Create: `src/space_assembly_runtime/include/space_assembly_runtime/collision_profile.h`
- Create: `src/space_assembly_runtime/src/bringup/collision_profile.cpp`
- Create: `src/space_assembly_runtime/test/collision_profile_test.cpp`
- Create: `src/space_assembly_msgs/srv/HardwareSafetyStatus.srv`
- Create: `src/space_assembly_control/include/space_assembly_control/hardware_safety_status_matcher.h`
- Create: `src/space_assembly_control/src/hardware_safety_status_matcher.cpp`
- Create: `src/space_assembly_control/test/hardware_safety_status_matcher_test.cpp`
- Create: `src/space_assembly_runtime/test/hardware_safety_startup_contract_test.cmake`
- Create: `src/space_assembly_bringup/test/hardware_safety_launch_test.rb`
- Modify: `src/space_assembly_msgs/CMakeLists.txt`
- Modify: `src/space_assembly_runtime/src/tools/set_franka_load.cpp`
- Modify: `src/space_assembly_runtime/CMakeLists.txt`
- Modify: `src/space_assembly_common/include/space_assembly_common/interface_names.h`
- Modify: `src/space_assembly_common/src/interface_names.cpp`
- Modify: `src/space_assembly_control/include/space_assembly_control/controller.h`
- Modify: `src/space_assembly_control/src/controller.cpp`
- Modify: `src/space_assembly_control/CMakeLists.txt`
- Modify: `src/space_assembly_bringup/launch/hardware.launch`
- Modify: `src/space_assembly_bringup/launch/control_stack.launch`

**Interfaces:**

```cpp
struct CollisionProfile {
  std::string profile_id;
  bool approved = false;
  std::array<double, 7> lower_torque_acceleration;
  std::array<double, 7> upper_torque_acceleration;
  std::array<double, 7> lower_torque_nominal;
  std::array<double, 7> upper_torque_nominal;
  std::array<double, 6> lower_force_acceleration;
  std::array<double, 6> upper_force_acceleration;
  std::array<double, 6> lower_force_nominal;
  std::array<double, 6> upper_force_nominal;
};
```

- [x] **Step 1: Write failing parser and startup-gate tests**

Reject wrong lengths, non-finite/non-positive values, lower > upper, unapproved profile, unknown schema and legacy scalar threshold input. Enforce immutable code caps `[20,20,18,18,16,14,12]` for every torque array and `[20,20,20,25,25,25]` for every Cartesian array; YAML approval can only choose equal or more conservative values. With fake service clients, assert the safety-status gate is never ready when set-load fails, collision service is missing, transport fails, response success is false or profile ids mismatch.

- [x] **Step 2: Confirm RED**

Expected: current tool accepts scalar thresholds and can preserve an unknown prior configuration when disabled.

- [x] **Step 3: Replace scalar fill with exact arrays and a strict gate**

Read `robot_config_ns/franka_load` and `collision_config_ns`. Require approved collision profile every hardware bringup. Fill all eight `SetFullCollisionBehavior` arrays exactly, call set-load and collision, and confirm both responses. There is no canonical `configure:false` bypass.

After success, keep the bringup process alive and advertise `HardwareSafetyStatus` with `ready`, robot profile id and collision profile id/version; `hardware.launch` marks it `required=true`. `Controller::init()` waits for the service and rejects startup unless the live response is ready and matches its requested profiles. A stale rosparam cannot satisfy the gate, and controller-manager service calls never originate from this load/collision helper.

- [x] **Step 4: Confirm GREEN and commit**

```bash
git add README.md docs src tools
git commit -m "fix: gate torque startup on approved collision profile"
```

### Task 7: Add explicit legacy migration and resolved-config diagnostics

**Files:**
- Create: `src/space_assembly_common/include/space_assembly_common/config_resolution.h`
- Create: `src/space_assembly_common/src/config_resolution.cpp`
- Create: `src/space_assembly_common/test/config_resolution_test.cpp`
- Create: `src/space_assembly_control/include/space_assembly_control/controller_runtime_configuration.h`
- Create: `src/space_assembly_control/src/controller_runtime_configuration.cpp`
- Create: `src/space_assembly_control/test/controller_runtime_configuration_test.cpp`
- Create: `src/space_assembly_control/include/space_assembly_control/controller_safety_configuration.h`
- Create: `src/space_assembly_control/src/controller_safety_configuration.cpp`
- Create: `src/space_assembly_runtime/include/space_assembly_runtime/resolved_config_summary.h`
- Create: `src/space_assembly_runtime/include/space_assembly_runtime/recording/recording_profile.h`
- Create: `src/space_assembly_runtime/src/tools/print_resolved_config.cpp`
- Modify: `src/space_assembly_runtime/CMakeLists.txt`
- Modify: `src/space_assembly_bringup/launch/control_stack.launch`
- Modify: `src/space_assembly_bringup/launch/hardware.launch`
- Modify: `src/space_assembly_bringup/launch/planner_command.launch`
- Modify: `src/space_assembly_bringup/launch/reset_home.launch`
- Modify: `src/space_assembly_bringup/launch/ft_sensor_calibration.launch`
- Modify: `src/space_assembly_bringup/launch/ft_sensor_contact_wrench_publisher.launch`
- Modify: `src/space_assembly_bringup/launch/experiment_recording.launch`
- Modify: `src/space_assembly_bringup/launch/trajectory_tracking_recording.launch`
- Modify: repository root `README.md`
- Modify: `src/space_assembly_control/README.md`
- Modify: `src/space_assembly_sensor/README.md`

- [x] **Step 1: Write failing precedence and safety-exception tests**

Define `ConfigSource::{kCodeDefault,kCanonical,kLegacy,kExplicitScalar}` plus `ResolvedParameter{name,source_key,source}`. Assert normal precedence is `explicit scalar > explicit legacy file > canonical profile > code default`, with warn-once conflict diagnostics and retained provenance. Assert old `max_delta_torque` converts to Nm/s by division by 0.001; scalar absolute torque expands to seven values and is rejected if any hard cap is exceeded. The currently shipped legacy values (`10 Nm per 1 ms`, scalar `60 Nm`) must parse and then fail hard-cap validation rather than be clipped. Assert old collision scalar/configure never overrides approved arrays, non-unit legacy wrench scale is rejected with migration guidance, and old measured-wrench feedback `enabled:true` fails.

- [x] **Step 2: Make all legacy file args opt-in**

Set `controller_config`, `impedance_config`, `planner_config`, `franka_load_config` and FT legacy config args to empty defaults. Use `$(eval ...)` conditions to load them only when explicitly nonempty. Never overlay sources into one tree: canonical stays under `/space_assembly/profiles/...`, legacy under `/space_assembly/legacy/<consumer>/...`, and scalar values under `/space_assembly/overrides/<consumer>/...`. Map `profile_name→trajectory_profile`, keep `trajectory_catalog` distinct, and map `impedance_config→legacy controller override`; never materialize old trees by default.

- [x] **Step 3: Add resolved configuration output**

`print_resolved_config` validates and prints profile ids/namespaces, algorithm, compliance frame, TCP id/transform checksum, soft/hard torque limits, trajectory profile, FT calibration id/approval/quality, collision profile id/approval and interface namespace. It must not print secrets or full high-rate data. Launch logs the same fixed summary once at startup.

- [x] **Step 4: Run full migration regression**

```bash
catkin build space_assembly_common space_assembly_msgs space_assembly_sensor space_assembly_control space_assembly_runtime space_assembly_bringup
catkin test space_assembly_common space_assembly_sensor space_assembly_control space_assembly_runtime space_assembly_bringup
catkin_test_results
roslaunch --dump-params space_assembly_bringup control_stack.launch robot_profile:=panda_attachment_v1 controller_profile:=classical_default control_frame:=base start_controller:=false start_planner:=false
roslaunch --dump-params space_assembly_bringup control_stack.launch robot_profile:=panda_attachment_v1 controller_profile:=se3_default control_frame:=tool start_controller:=false start_planner:=false
rosrun space_assembly_runtime print_resolved_config _robot_config_ns:=/space_assembly/profiles/robots/panda_attachment_v1 _controller_config_ns:=/space_assembly/profiles/controllers/se3_default
rg -n "torque_threshold:\s*[0-9]|force_threshold:\s*[0-9]" src/space_assembly_bringup
rg -n -U "external_wrench_feedback:\s*\n\s*enabled:\s*true" src/space_assembly_bringup
git diff --check
```

Expected: tests pass; canonical launches have no legacy default tree; forbidden scalar/feedback search has no matches; resolved config reports selected ids; diff check is silent.

Host verification on 2026-07-12 used 87 focused strict-parser/controller tests,
57 Ruby launch/profile tests with 1098 assertions, 11 CMake contracts, four
`-Werror` ROS-stub syntax checks, and YAML/XML/shell/diff scans. The macOS host
does not provide ROS Noetic, catkin or a ROS master, so the two dump-params
launches, full catkin build/test and live Franka validation remain deployment
checks for the Noetic workstation.

- [x] **Step 5: Commit the migration stage**

```bash
git add src README.md docs
git commit -m "refactor: simplify bringup profiles and enforce safety gates"
```

## Stage Acceptance

- 日常启动只需选择 robot/controller/control-frame/trajectory profile；高级数值参数不出现在常用 CLI。
- TCP、home、sensor extrinsics、Franka load 与 FT compensation calibration 各有一个 canonical 生效来源。
- `franka_load` 和 FT downstream calibration 不可被同一 API 或 namespace 消费。
- 业务节点在不同 private namespace 下仍解析到同一 `interface_namespace`。
- 单个或断流 FT raw sample 不会被伪装为持续新测量。
- 未 approved 或未成功应用的 collision profile 会阻断 torque controller。
- Legacy 文件默认不加载，且不能放宽 hard cap、恢复 scalar collision 阈值或启用 measured-wrench torque feedback。
