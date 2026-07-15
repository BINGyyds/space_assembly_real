# 真机实验问题

每次启动 controller 依然稳定复现 FAULT_INVALID_PERIOD

## 调试记录

developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws$ tools/start_hardware.sh
... logging to /home/developer/catkin_ws/log/ros/cc0eea58-800a-11f1-8a54-38a7463d49d5/roslaunch-ming-ThinkBook-14-G7-IAH-3823.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://127.0.0.1:42225/

SUMMARY
========

CLEAR PARAMETERS
 * /set_franka_load/
 * /space_assembly/config/robot/
 * /space_assembly/config/safety/

PARAMETERS
 * /effort_joint_trajectory_controller/constraints/goal_time: 0.5
 * /effort_joint_trajectory_controller/constraints/panda_joint1/goal: 0.05
 * /effort_joint_trajectory_controller/constraints/panda_joint2/goal: 0.05
 * /effort_joint_trajectory_controller/constraints/panda_joint3/goal: 0.05
 * /effort_joint_trajectory_controller/constraints/panda_joint4/goal: 0.05
 * /effort_joint_trajectory_controller/constraints/panda_joint5/goal: 0.05
 * /effort_joint_trajectory_controller/constraints/panda_joint6/goal: 0.05
 * /effort_joint_trajectory_controller/constraints/panda_joint7/goal: 0.05
 * /effort_joint_trajectory_controller/gains/panda_joint1/d: 30
 * /effort_joint_trajectory_controller/gains/panda_joint1/i: 0
 * /effort_joint_trajectory_controller/gains/panda_joint1/p: 600
 * /effort_joint_trajectory_controller/gains/panda_joint2/d: 30
 * /effort_joint_trajectory_controller/gains/panda_joint2/i: 0
 * /effort_joint_trajectory_controller/gains/panda_joint2/p: 600
 * /effort_joint_trajectory_controller/gains/panda_joint3/d: 30
 * /effort_joint_trajectory_controller/gains/panda_joint3/i: 0
 * /effort_joint_trajectory_controller/gains/panda_joint3/p: 600
 * /effort_joint_trajectory_controller/gains/panda_joint4/d: 30
 * /effort_joint_trajectory_controller/gains/panda_joint4/i: 0
 * /effort_joint_trajectory_controller/gains/panda_joint4/p: 600
 * /effort_joint_trajectory_controller/gains/panda_joint5/d: 10
 * /effort_joint_trajectory_controller/gains/panda_joint5/i: 0
 * /effort_joint_trajectory_controller/gains/panda_joint5/p: 250
 * /effort_joint_trajectory_controller/gains/panda_joint6/d: 10
 * /effort_joint_trajectory_controller/gains/panda_joint6/i: 0
 * /effort_joint_trajectory_controller/gains/panda_joint6/p: 150
 * /effort_joint_trajectory_controller/gains/panda_joint7/d: 5
 * /effort_joint_trajectory_controller/gains/panda_joint7/i: 0
 * /effort_joint_trajectory_controller/gains/panda_joint7/p: 50
 * /effort_joint_trajectory_controller/joints: ['panda_joint1', ...
 * /effort_joint_trajectory_controller/type: effort_controller...
 * /franka_control/arm_id: panda
 * /franka_control/collision_config/lower_force_thresholds_acceleration: [20.0, 20.0, 20.0...
 * /franka_control/collision_config/lower_force_thresholds_nominal: [20.0, 20.0, 20.0...
 * /franka_control/collision_config/lower_torque_thresholds_acceleration: [20.0, 20.0, 18.0...
 * /franka_control/collision_config/lower_torque_thresholds_nominal: [20.0, 20.0, 18.0...
 * /franka_control/collision_config/upper_force_thresholds_acceleration: [20.0, 20.0, 20.0...
 * /franka_control/collision_config/upper_force_thresholds_nominal: [20.0, 20.0, 20.0...
 * /franka_control/collision_config/upper_torque_thresholds_acceleration: [20.0, 20.0, 18.0...
 * /franka_control/collision_config/upper_torque_thresholds_nominal: [20.0, 20.0, 18.0...
 * /franka_control/cutoff_frequency: 100
 * /franka_control/internal_controller: joint_impedance
 * /franka_control/joint_limit_warning_threshold: 0.1
 * /franka_control/joint_names: ['panda_joint1', ...
 * /franka_control/rate_limiting: True
 * /franka_control/realtime_config: enforce
 * /franka_control/robot_ip: 172.16.1.2
 * /franka_state_controller/arm_id: panda
 * /franka_state_controller/joint_names: ['panda_joint1', ...
 * /franka_state_controller/publish_rate: 30
 * /franka_state_controller/type: franka_control/Fr...
 * /joint_state_publisher/rate: 30
 * /joint_state_publisher/source_list: ['franka_state_co...
 * /position_joint_trajectory_controller/constraints/goal_time: 0.5
 * /position_joint_trajectory_controller/constraints/panda_joint1/goal: 0.05
 * /position_joint_trajectory_controller/constraints/panda_joint2/goal: 0.05
 * /position_joint_trajectory_controller/constraints/panda_joint3/goal: 0.05
 * /position_joint_trajectory_controller/constraints/panda_joint4/goal: 0.05
 * /position_joint_trajectory_controller/constraints/panda_joint5/goal: 0.05
 * /position_joint_trajectory_controller/constraints/panda_joint6/goal: 0.05
 * /position_joint_trajectory_controller/constraints/panda_joint7/goal: 0.05
 * /position_joint_trajectory_controller/joints: ['panda_joint1', ...
 * /position_joint_trajectory_controller/type: position_controll...
 * /robot_description: <?xml version="1....
 * /rosdistro: noetic
 * /rosversion: 1.17.4
 * /space_assembly/config/robot/arm_id: panda
 * /space_assembly/config/robot/base_frame_id: panda_link0
 * /space_assembly/config/robot/ee_frame_id: panda_EE
 * /space_assembly/config/robot/franka_load/center_of_mass_ee: [0.0, 0.0, 0.132]
 * /space_assembly/config/robot/franka_load/inertia_com_ee: [0.0003, 0.0, 0.0...
 * /space_assembly/config/robot/franka_load/mass: 0.609
 * /space_assembly/config/robot/ft_compensation_calibration/approved: False
 * /space_assembly/config/robot/ft_compensation_calibration/center_of_mass_tcp: [0.0, 0.0, 0.0461...
 * /space_assembly/config/robot/ft_compensation_calibration/force_bias_tcp: [0.760384833, -1....
 * /space_assembly/config/robot/ft_compensation_calibration/mass: 0.184227275
 * /space_assembly/config/robot/ft_compensation_calibration/source: legacy_unverified
 * /space_assembly/config/robot/ft_compensation_calibration/torque_bias_tcp: [0.0442778993, 0....
 * /space_assembly/config/robot/ft_compensation_calibration/valid: False
 * /space_assembly/config/robot/gravity/base: [0.0, 0.0, -9.80665]
 * /space_assembly/config/robot/home_joint_position: [0.0, -0.78539816...
 * /space_assembly/config/robot/joint_names: ['panda_joint1', ...
 * /space_assembly/config/robot/profile_name: panda_attachment_v1
 * /space_assembly/config/robot/schema_version: 1
 * /space_assembly/config/robot/sensor_extrinsics/position_tcp_sensor: [0.0, 0.0, 0.0488]
 * /space_assembly/config/robot/sensor_extrinsics/rotation_tcp_sensor: [-1.0, 0.0, 0.0, ...
 * /space_assembly/config/robot/sensor_extrinsics/sensor_frame_id: ft_sensor
 * /space_assembly/config/robot/tcp/position_ee_tcp: [0.0, 0.0, 0.107]
 * /space_assembly/config/robot/tcp/rotation_ee_tcp: [-0.70710678, -0....
 * /space_assembly/config/robot/tcp/tcp_frame_id: attachment
 * /space_assembly/config/safety/approved: True
 * /space_assembly/config/safety/collision/lower_force_thresholds_acceleration: [20, 20, 20, 25, ...
 * /space_assembly/config/safety/collision/lower_force_thresholds_nominal: [20, 20, 20, 25, ...
 * /space_assembly/config/safety/collision/lower_torque_thresholds_acceleration: [20, 20, 18, 18, ...
 * /space_assembly/config/safety/collision/lower_torque_thresholds_nominal: [20, 20, 18, 18, ...
 * /space_assembly/config/safety/collision/service/name: /franka_control/s...
 * /space_assembly/config/safety/collision/service/wait_timeout: 5.0
 * /space_assembly/config/safety/collision/upper_force_thresholds_acceleration: [20, 20, 20, 25, ...
 * /space_assembly/config/safety/collision/upper_force_thresholds_nominal: [20, 20, 20, 25, ...
 * /space_assembly/config/safety/collision/upper_torque_thresholds_acceleration: [20, 20, 18, 18, ...
 * /space_assembly/config/safety/collision/upper_torque_thresholds_nominal: [20, 20, 18, 18, ...
 * /space_assembly/config/safety/profile_id: panda_safe
 * /space_assembly/config/safety/profile_version: 1
 * /space_assembly/config/safety/schema_version: 1
 * /space_assembly/config/safety/software_torque_limits/absolute_torque_limit: [60, 60, 60, 60, ...
 * /space_assembly/config/safety/software_torque_limits/max_torque_rate: [800, 800, 800, 8...
 * /space_assembly/config/safety/trajectory_error_limits/max_orientation_error: 0.35
 * /space_assembly/config/safety/trajectory_error_limits/max_position_error: 0.05

NODES
  /
    franka_control (franka_control/franka_control_node)
    joint_state_publisher (joint_state_publisher/joint_state_publisher)
    robot_state_publisher (robot_state_publisher/robot_state_publisher)
    set_franka_load (space_assembly_runtime/set_franka_load)
    state_controller_spawner (controller_manager/spawner)

auto-starting new master
process[master]: started with pid [3869]
ROS_MASTER_URI=http://127.0.0.1:11311

setting /run_id to cc0eea58-800a-11f1-8a54-38a7463d49d5
process[rosout-1]: started with pid [3879]
started core service [/rosout]
process[franka_control-2]: started with pid [3887]
process[state_controller_spawner-3]: started with pid [3888]
process[robot_state_publisher-4]: started with pid [3889]
process[joint_state_publisher-5]: started with pid [3895]
process[set_franka_load-6]: started with pid [3900]
[INFO] [1784091929.195889314]: set_franka_load: waiting for service `/franka_control/set_load`
[INFO] [1784091929.196958210]: waitForService: Service [/franka_control/set_load] has not been advertised, waiting...
[INFO] [1784091929.217519940]: waitForService: Service [/franka_control/set_load] is now available.
[INFO] [1784091929.311376693]: set_franka_load: applied end-effector load, mass=0.609 kg
[INFO] [1784091929.311407627]: set_franka_load: waiting for service `/franka_control/set_full_collision_behavior`
[INFO] [1784091929.359006923]: set_franka_load: applied safety profile `panda_safe` v1
[INFO] [1784091929.359568644]: set_franka_load: hardware safety status ready, robot=panda_attachment_v1, safety=panda_safe v1
[INFO] [1784091929.386266]: Controller Spawner: Waiting for service controller_manager/load_controller
[INFO] [1784091929.387561]: Controller Spawner: Waiting for service controller_manager/switch_controller
[INFO] [1784091929.389186]: Controller Spawner: Waiting for service controller_manager/unload_controller
[INFO] [1784091929.390672]: Loading controller: franka_state_controller
[INFO] [1784091929.399210]: Controller Spawner: Loaded controllers: franka_state_controller
[INFO] [1784091929.402831]: Started controllers: franka_state_controller
[INFO] [1784091932.930888954]: Controller: live hardware safety gate matched robot `panda_attachment_v1` and safety `panda_safe` v1
[INFO] [1784091932.932904108]: Controller initialized: controller=se3, robot_id=panda_attachment_v1, safety_id=panda_safe_v1, TCP=attachment
[INFO] [1784091932.932927958]: Controller interfaces: trajectory=/space_assembly/control/trajectory, status=/space_assembly/control/status, cancel=/space_assembly/control/cancel
[INFO] [1784091932.936014021]: FrankaHW: Prepared switching controllers to joint_torque with parameters limit_rate=1, cutoff_frequency=100, internal_controller=joint_impedance
[INFO] [1784091933.160146002]: FrankaHW: Prepared switching controllers to <none> with parameters limit_rate=1, cutoff_frequency=100, internal_controller=joint_impedance
[INFO] [1784091933.365102986]: franka_control, main loop
[ERROR] [1784091958.919176825]: Could not stop controller 'space_assembly_controller' since it is not running
^C[set_franka_load-6] killing on exit
[joint_state_publisher-5] killing on exit
[robot_state_publisher-4] killing on exit
[state_controller_spawner-3] killing on exit
[franka_control-2] killing on exit
[INFO] [1784091960.580696]: Shutting down spawner. Stopping and unloading controllers...
[INFO] [1784091960.581894]: Stopping all controllers...
[WARN] [1784091960.689883]: Controller Spawner error while taking down controllers: unable to connect to service: [Errno 104] Connection reset by peer
[rosout-1] killing on exit
[master] killing on exit
shutting down processing monitor...
... shutting down processing monitor complete
done


developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws$ tools/start_control_stack.sh controller:=se3
... logging to /home/developer/catkin_ws/log/ros/cc0eea58-800a-11f1-8a54-38a7463d49d5/roslaunch-ming-ThinkBook-14-G7-IAH-3942.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://127.0.0.1:33333/

SUMMARY
========

CLEAR PARAMETERS
 * /cartesian_planner/
 * /space_assembly/config/control/
 * /space_assembly/config/experiment/
 * /space_assembly_controller/

PARAMETERS
 * /cartesian_planner/interface_namespace: /space_assembly
 * /controller_watchdog/controller_manager_ns: /controller_manager
 * /controller_watchdog/controller_name: space_assembly_co...
 * /controller_watchdog/interface_namespace: /space_assembly
 * /rosdistro: noetic
 * /rosversion: 1.17.4
 * /space_assembly/config/control/controllers/classical/algorithm: classical
 * /space_assembly/config/control/controllers/classical/damping: [100.0, 100.0, 10...
 * /space_assembly/config/control/controllers/classical/nullspace/damping: 0.5
 * /space_assembly/config/control/controllers/classical/nullspace/stiffness: 1.0
 * /space_assembly/config/control/controllers/classical/stiffness: [2000.0, 2000.0, ...
 * /space_assembly/config/control/controllers/se3/algorithm: se3
 * /space_assembly/config/control/controllers/se3/apparent_inertia: [1.0, 1.0, 1.0, 1...
 * /space_assembly/config/control/controllers/se3/damping: [100.0, 100.0, 10...
 * /space_assembly/config/control/controllers/se3/nullspace/damping: 0.5
 * /space_assembly/config/control/controllers/se3/nullspace/stiffness: 1.0
 * /space_assembly/config/control/controllers/se3/stiffness: [2000.0, 2000.0, ...
 * /space_assembly/config/control/diagnostics/enabled: True
 * /space_assembly/config/control/diagnostics/publish_rate: 100.0
 * /space_assembly/config/control/filters/jacobian_dot_cutoff_hz: 10.0
 * /space_assembly/config/control/schema_version: 1
 * /space_assembly/config/experiment/benchmark/bias_profiles/B00/rpy_camera_deg: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B00/translation_camera: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B01/rpy_camera_deg: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B01/translation_camera: [0.004, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B02/rpy_camera_deg: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B02/translation_camera: [-0.004, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B03/rpy_camera_deg: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B03/translation_camera: [0.0, 0.004, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B04/rpy_camera_deg: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B04/translation_camera: [0.0, -0.004, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B05/rpy_camera_deg: [1.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B05/translation_camera: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B06/rpy_camera_deg: [-1.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B06/translation_camera: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B07/rpy_camera_deg: [0.0, 1.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B07/translation_camera: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B08/rpy_camera_deg: [0.0, -1.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B08/translation_camera: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B09/rpy_camera_deg: [0.0, 0.0, 2.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B09/translation_camera: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B10/rpy_camera_deg: [0.0, 0.0, -2.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B10/translation_camera: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B11/rpy_camera_deg: [0.5, -0.5, 1.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B11/translation_camera: [0.002, -0.002, 0.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B12/rpy_camera_deg: [-0.5, 0.5, -1.0]
 * /space_assembly/config/experiment/benchmark/bias_profiles/B12/translation_camera: [-0.002, 0.002, 0.0]
 * /space_assembly/config/experiment/benchmark/home_check/joint_tolerance: 0.03
 * /space_assembly/config/experiment/benchmark/nominal_accuracy/rpy_camera_deg: [0.5, 0.5, 1.0]
 * /space_assembly/config/experiment/benchmark/nominal_accuracy/translation_camera_m: [0.002, 0.002, 0....
 * /space_assembly/config/experiment/benchmark/runtime/controller_status_timeout: 0.2
 * /space_assembly/config/experiment/benchmark/runtime/planner_status_timeout: 1.5
 * /space_assembly/config/experiment/benchmark/runtime/state_timeout: 0.1
 * /space_assembly/config/experiment/benchmark/runtime/status_publish_rate: 20.0
 * /space_assembly/config/experiment/benchmark/runtime/terminal_publish_duration: 1.0
 * /space_assembly/config/experiment/benchmark/runtime/wait_timeout: 30.0
 * /space_assembly/config/experiment/benchmark/runtime/wrench_timeout: 0.1
 * /space_assembly/config/experiment/benchmark/success/abort_force_limit: 30.0
 * /space_assembly/config/experiment/benchmark/success/axial_tolerance: 0.001
 * /space_assembly/config/experiment/benchmark/success/post_trajectory_timeout: 5.0
 * /space_assembly/config/experiment/benchmark/success/stable_duration: 2.0
 * /space_assembly/config/experiment/benchmark/success/success_force_limit: 15.0
 * /space_assembly/config/experiment/benchmark/trajectory/approach_distance: 0.1
 * /space_assembly/config/experiment/benchmark/trajectory/approach_duration: 20.0
 * /space_assembly/config/experiment/benchmark/trajectory/insertion_duration: 11.0
 * /space_assembly/config/experiment/benchmark/true_target/approved: False
 * /space_assembly/config/experiment/benchmark/true_target/frame_id: panda_link0
 * /space_assembly/config/experiment/benchmark/true_target/orientation_xyzw: [0.0, 0.0, 0.0, 1.0]
 * /space_assembly/config/experiment/benchmark/true_target/position: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/benchmark/virtual_camera/parent_frame_id: attachment
 * /space_assembly/config/experiment/benchmark/virtual_camera/position: [-0.08, 0.0, 0.1]
 * /space_assembly/config/experiment/benchmark/virtual_camera/rpy_deg: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/contact_detector/contact_off_duration: 0.05
 * /space_assembly/config/experiment/contact_detector/contact_off_threshold: 3.0
 * /space_assembly/config/experiment/contact_detector/contact_on_duration: 0.02
 * /space_assembly/config/experiment/contact_detector/contact_on_threshold: 5.0
 * /space_assembly/config/experiment/ft_contact/filter_cutoff_hz: 3.5514399210736487
 * /space_assembly/config/experiment/recording/experiment/output_root: /home/developer/c...
 * /space_assembly/config/experiment/recording/experiment/record_interval: 0.01
 * /space_assembly/config/experiment/recording/experiment/run_id: experiment
 * /space_assembly/config/experiment/recording/experiment/write_header: True
 * /space_assembly/config/experiment/recording/trajectory_tracking/output_root: /home/developer/c...
 * /space_assembly/config/experiment/recording/trajectory_tracking/post_record_duration: 0.0
 * /space_assembly/config/experiment/recording/trajectory_tracking/record_interval: 0.01
 * /space_assembly/config/experiment/recording/trajectory_tracking/write_header: True
 * /space_assembly/config/experiment/schema_version: 1
 * /space_assembly/config/experiment/trajectory/command/command_id: trajectory_command
 * /space_assembly/config/experiment/trajectory/command/hold_last_point: True
 * /space_assembly/config/experiment/trajectory/command/mode: profile
 * /space_assembly/config/experiment/trajectory/command/relative_delta_body: [0.0, 0.0, 0.0, 0...
 * /space_assembly/config/experiment/trajectory/command/result_timeout: 10.0
 * /space_assembly/config/experiment/trajectory/command/target_type: relative_to_curre...
 * /space_assembly/config/experiment/trajectory/command/trajectory_profile: benchmark
 * /space_assembly/config/experiment/trajectory/command/wait_timeout: 30.0
 * /space_assembly/config/experiment/trajectory/default_profile: benchmark
 * /space_assembly/config/experiment/trajectory/planner/backend: decoupled
 * /space_assembly/config/experiment/trajectory/planner/default_segment_durations: [10.0]
 * /space_assembly/config/experiment/trajectory/planner/hold_command_duration: 0.25
 * /space_assembly/config/experiment/trajectory/planner/hold_last_point: True
 * /space_assembly/config/experiment/trajectory/planner/max_rotation_delta: 0.0
 * /space_assembly/config/experiment/trajectory/planner/max_translation_delta: 0.0
 * /space_assembly/config/experiment/trajectory/planner/prepend_current_pose_to_target_commands: True
 * /space_assembly/config/experiment/trajectory/planner/status_publish_rate: 2.0
 * /space_assembly/config/experiment/trajectory/planner/trajectory_dt: 0.005
 * /space_assembly/config/experiment/trajectory/planner/trajectory_start_delay: 0.1
 * /space_assembly/config/experiment/trajectory/profiles/benchmark/hold_last_point: True
 * /space_assembly/config/experiment/trajectory/profiles/benchmark/mode: multi_cartesian
 * /space_assembly/config/experiment/trajectory/profiles/benchmark/prepend_current_pose: True
 * /space_assembly/config/experiment/trajectory/profiles/benchmark/segment_durations: [20.0, 11.0]
 * /space_assembly/config/experiment/trajectory/profiles/benchmark/trajectory_dt: 0.005
 * /space_assembly/config/experiment/trajectory/profiles/benchmark/waypoints: [{'position': [-0...
 * /space_assembly/config/experiment/trajectory/profiles/circle_test/circle/approach_duration: 4.0
 * /space_assembly/config/experiment/trajectory/profiles/circle_test/circle/direction: cw
 * /space_assembly/config/experiment/trajectory/profiles/circle_test/circle/duration: 10.0
 * /space_assembly/config/experiment/trajectory/profiles/circle_test/circle/radius: 0.02
 * /space_assembly/config/experiment/trajectory/profiles/circle_test/circle/return_duration: 4.0
 * /space_assembly/config/experiment/trajectory/profiles/circle_test/circle/revolutions: 1.0
 * /space_assembly/config/experiment/trajectory/profiles/circle_test/circle/start_phase: 0.0
 * /space_assembly/config/experiment/trajectory/profiles/circle_test/circle/trajectory_dt: 0.005
 * /space_assembly/config/experiment/trajectory/profiles/circle_test/hold_last_point: True
 * /space_assembly/config/experiment/trajectory/profiles/circle_test/mode: circle_xy
 * /space_assembly/config/experiment/trajectory/profiles/single_test/mode: single_cartesian
 * /space_assembly/config/experiment/trajectory/profiles/single_test/relative_delta_body: [-0.01, 0.0, 0.0,...
 * /space_assembly/config/experiment/trajectory/profiles/single_test/segment_durations: [5.0]
 * /space_assembly/config/experiment/trajectory/profiles/single_test/trajectory_dt: 0.005
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/hold_last_point: True
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/mode: spiral_exploration
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/approach_duration: 4.0
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/approach_z: 0.005
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/random_phase: False
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/return_duration: 4.0
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/rotation_frequency: [0.4, 0.4, 0.5]
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/spiral_frequency: 0.2
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/stage1_duration: 4.0
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/stage1_radius: 0.01
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/stage1_rotation_amplitude: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/stage1_z: 0.001
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/stage2_duration: 6.0
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/stage2_radius: 0.005
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/stage2_rotation_amplitude: [0.0, 0.0, 0.0]
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/stage2_z: 0.0
 * /space_assembly/config/experiment/trajectory/profiles/spiral_collection/spiral/trajectory_dt: 0.005
 * /space_assembly_controller/controller: se3
 * /space_assembly_controller/type: space_assembly_co...

NODES
  /
    cartesian_planner (space_assembly_runtime/cartesian_planner)
    controller_watchdog (space_assembly_runtime/controller_watchdog)
    robot_profile_static_tf_publisher (space_assembly_runtime/robot_profile_static_tf_publisher)
    space_assembly_controller_spawner (controller_manager/spawner)

ROS_MASTER_URI=http://127.0.0.1:11311

process[robot_profile_static_tf_publisher-1]: started with pid [3993]
process[controller_watchdog-2]: started with pid [3994]
process[space_assembly_controller_spawner-3]: started with pid [3996]
[INFO] [1784091932.714179391]: robot_profile_static_tf_publisher: published panda_EE -> attachment, config_root=/space_assembly/config/robot
process[cartesian_planner-4]: started with pid [4005]
[INFO] [1784091932.726456116]: cartesian_planner: default trajectory = benchmark
[INFO] [1784091932.918799]: Controller Spawner: Waiting for service controller_manager/load_controller
[INFO] [1784091932.920557]: Controller Spawner: Waiting for service controller_manager/switch_controller
[INFO] [1784091932.922387]: Controller Spawner: Waiting for service controller_manager/unload_controller
[INFO] [1784091932.923795]: Loading controller: space_assembly_controller
[INFO] [1784091932.933375]: Controller Spawner: Loaded controllers: space_assembly_controller
[INFO] [1784091932.936965]: Started controllers: space_assembly_controller
[WARN] [1784091933.365774531]: controller_watchdog: stopped controller after HARD_FAULT 'space_assembly_controller'
^C[cartesian_planner-4] killing on exit
[space_assembly_controller_spawner-3] killing on exit
[controller_watchdog-2] killing on exit
[robot_profile_static_tf_publisher-1] killing on exit
[INFO] [1784091958.916218]: Shutting down spawner. Stopping and unloading controllers...
[INFO] [1784091958.917033]: Stopping all controllers...
[INFO] [1784091958.919277]: Unloading all loaded controllers...
[INFO] [1784091958.920023]: Trying to unload space_assembly_controller
[INFO] [1784091958.925496]: Succeeded in unloading space_assembly_controller
shutting down processing monitor...
... shutting down processing monitor complete
done

developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws$ tools/send_hold_command.sh
... logging to /home/developer/catkin_ws/log/ros/cc0eea58-800a-11f1-8a54-38a7463d49d5/roslaunch-ming-ThinkBook-14-G7-IAH-4028.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://127.0.0.1:42249/

SUMMARY
========

CLEAR PARAMETERS
 * /planner_command_sender/

PARAMETERS
 * /planner_command_sender/interface_namespace: /space_assembly
 * /planner_command_sender/mode: hold_current_tcp
 * /rosdistro: noetic
 * /rosversion: 1.17.4

NODES
  /
    planner_command_sender (space_assembly_runtime/planner_command_sender)

ROS_MASTER_URI=http://127.0.0.1:11311

process[planner_command_sender-1]: started with pid [4079]
^C[planner_command_sender-1] killing on exit
shutting down processing monitor...
... shutting down processing monitor complete
done

