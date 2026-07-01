# 真机实验问题

1. 启动hardware后，不管是启动controller还是reset_home都会导致hardware进程报错终止-正常，抢用FCI
2. 目前传感器零位标定结果不是特别好，三个方向的力矩标定的还行误差比较小（0.00x的量级），但是接触力标定的不是特别理想（yz都在0.1或者0.2的量级）
3. tools/run_joint_space_torque_hold.sh，tools/run_se3_cartesian_impedance_control.sh，tools/run_se3_trajectory_tracking.sh都尝试了，这三个都出现了一开始机械臂会直接向下动的情况，像是最开始的位姿信息读取不准确？前两者后续表现的效果与期望的一致，最后一个无法成功运行


## 调试记录

developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws$ tools/run_joint_space_torque_hold.sh
... logging to /home/developer/catkin_ws/log/ros/f58352fe-74f5-11f1-9ca2-38a7463d49d5/roslaunch-ming-ThinkBook-14-G7-IAH-4352.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://127.0.0.1:41987/

SUMMARY
========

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
 * /se3_impedance_controller/absolute_torque_limit: 60.0
 * /se3_impedance_controller/apparent_inertia: [2.0, 2.0, 2.0, 0...
 * /se3_impedance_controller/arm_id: panda
 * /se3_impedance_controller/body_jacobian_dot_filter_alpha: 0.2
 * /se3_impedance_controller/command_timeout: 0.25
 * /se3_impedance_controller/damping_ratio: 1.0
 * /se3_impedance_controller/joint_hold_damping: [8.0, 8.0, 8.0, 6...
 * /se3_impedance_controller/joint_hold_stiffness: [80.0, 80.0, 80.0...
 * /se3_impedance_controller/joint_names: ['panda_joint1', ...
 * /se3_impedance_controller/max_delta_torque: 1.0
 * /se3_impedance_controller/max_orientation_error: 0.35
 * /se3_impedance_controller/max_position_error: 0.05
 * /se3_impedance_controller/nullspace_damping: 0.5
 * /se3_impedance_controller/nullspace_stiffness: 1.0
 * /se3_impedance_controller/operational_space_damping: 1e-05
 * /se3_impedance_controller/position_ee_tcp: [0.0, 0.0, 0.107]
 * /se3_impedance_controller/reference_topic: /space_assembly/s...
 * /se3_impedance_controller/rotation_ee_tcp: [-0.70710678, -0....
 * /se3_impedance_controller/status_publish_rate: 50.0
 * /se3_impedance_controller/status_topic: /space_assembly/s...
 * /se3_impedance_controller/stiffness: [120.0, 120.0, 12...
 * /se3_impedance_controller/tcp_frame_id: attachment
 * /se3_impedance_controller/type: space_assembly_co...

NODES
  /
    attachment_static_transform_publisher (tf/static_transform_publisher)
    franka_control (franka_control/franka_control_node)
    joint_state_publisher (joint_state_publisher/joint_state_publisher)
    robot_state_publisher (robot_state_publisher/robot_state_publisher)
    space_assembly_controller_spawner (controller_manager/spawner)
    state_controller_spawner (controller_manager/spawner)

ROS_MASTER_URI=http://127.0.0.1:11311

process[franka_control-1]: started with pid [4410]
process[state_controller_spawner-2]: started with pid [4411]
process[robot_state_publisher-3]: started with pid [4416]
process[joint_state_publisher-4]: started with pid [4417]
process[attachment_static_transform_publisher-5]: started with pid [4419]
process[space_assembly_controller_spawner-6]: started with pid [4424]
[INFO] [1782873800.411591]: Controller Spawner: Waiting for service controller_manager/load_controller
[INFO] [1782873800.413545]: Controller Spawner: Waiting for service controller_manager/switch_controller
[INFO] [1782873800.416140]: Controller Spawner: Waiting for service controller_manager/unload_controller
[INFO] [1782873800.418156]: Loading controller: franka_state_controller
[INFO] [1782873800.429312]: Controller Spawner: Loaded controllers: franka_state_controller
[INFO] [1782873800.438015]: Started controllers: franka_state_controller
[INFO] [1782873800.440994]: Controller Spawner: Waiting for service controller_manager/load_controller
[INFO] [1782873800.443313]: Controller Spawner: Waiting for service controller_manager/switch_controller
[INFO] [1782873800.445307]: Controller Spawner: Waiting for service controller_manager/unload_controller
[INFO] [1782873800.447392]: Loading controller: se3_impedance_controller
[INFO] [1782873800.491274344]: Se3ImpedanceController: TCP frame = attachment
[INFO] [1782873800.496068604]: Se3ImpedanceController: listening on /space_assembly/se3/reference, status on /space_assembly/se3/status
[INFO] [1782873800.497683]: Controller Spawner: Loaded controllers: se3_impedance_controller
[INFO] [1782873800.500498175]: FrankaHW: Prepared switching controllers to joint_torque with parameters limit_rate=1, cutoff_frequency=100, internal_controller=joint_impedance
[INFO] [1782873800.503589]: Started controllers: se3_impedance_controller
^C[space_assembly_controller_spawner-6] killing on exit
[attachment_static_transform_publisher-5] killing on exit
[state_controller_spawner-2] killing on exit
[INFO] [1782873868.260662]: Shutting down spawner. Stopping and unloading controllers...
[joint_state_publisher-4] killing on exit
[robot_state_publisher-3] killing on exit
[franka_control-1] killing on exit
[INFO] [1782873868.262543]: Stopping all controllers...
[INFO] [1782873868.262719]: Shutting down spawner. Stopping and unloading controllers...
[INFO] [1782873868.264235]: Stopping all controllers...
[WARN] [1782873868.378339]: Controller Spawner error while taking down controllers: unable to connect to service: connection from sender terminated before handshake header received. 0 bytes were received. Please check sender for additional details.
[WARN] [1782873868.379752]: Controller Spawner error while taking down controllers: unable to connect to service: [Errno 104] Connection reset by peer
shutting down processing monitor...
... shutting down processing monitor complete
done
developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws$ tools/run_reset_home.sh 
... logging to /home/developer/catkin_ws/log/ros/f58352fe-74f5-11f1-9ca2-38a7463d49d5/roslaunch-ming-ThinkBook-14-G7-IAH-4705.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://127.0.0.1:33621/

SUMMARY
========

PARAMETERS
 * /reset_home/home_joint_position: [0.0, -0.78539816...
 * /reset_home/robot_ip: 172.16.1.2
 * /reset_home/speed_factor: 0.1
 * /rosdistro: noetic
 * /rosversion: 1.17.4

NODES
  /
    reset_home (space_assembly_apps/reset_home)

ROS_MASTER_URI=http://127.0.0.1:11311

process[reset_home-1]: started with pid [4761]
[INFO] [1782873874.209845967]: reset_home: connecting to Franka at 172.16.1.2
[INFO] [1782873874.218043627]: reset_home: moving to home, max joint delta = 0.055596 rad, duration = 5 s
[INFO] [1782873879.217700885]: reset_home: reached home joint position
[reset_home-1] process has finished cleanly
log file: /home/developer/catkin_ws/log/ros/f58352fe-74f5-11f1-9ca2-38a7463d49d5/reset_home-1*.log
all processes on machine have died, roslaunch will exit
shutting down processing monitor...
... shutting down processing monitor complete
done
developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws$ tools/run_se3_cartesian_impedance_control.sh
... logging to /home/developer/catkin_ws/log/ros/f58352fe-74f5-11f1-9ca2-38a7463d49d5/roslaunch-ming-ThinkBook-14-G7-IAH-4875.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://127.0.0.1:36983/

SUMMARY
========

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
 * /se3_cartesian_impedance_control/base_frame_id: panda_link0
 * /se3_cartesian_impedance_control/detail: se3_cartesian_imp...
 * /se3_cartesian_impedance_control/position_ee_tcp: [0.0, 0.0, 0.107]
 * /se3_cartesian_impedance_control/publish_rate: 100.0
 * /se3_cartesian_impedance_control/reference_topic: /space_assembly/s...
 * /se3_cartesian_impedance_control/rotation_ee_tcp: [-0.70710678, -0....
 * /se3_cartesian_impedance_control/state_topic: /franka_state_con...
 * /se3_cartesian_impedance_control/tcp_frame_id: attachment
 * /se3_cartesian_impedance_control/wait_timeout: 30.0
 * /se3_impedance_controller/absolute_torque_limit: 60.0
 * /se3_impedance_controller/apparent_inertia: [2.0, 2.0, 2.0, 0...
 * /se3_impedance_controller/arm_id: panda
 * /se3_impedance_controller/body_jacobian_dot_filter_alpha: 0.2
 * /se3_impedance_controller/command_timeout: 0.25
 * /se3_impedance_controller/damping_ratio: 1.0
 * /se3_impedance_controller/joint_hold_damping: [8.0, 8.0, 8.0, 6...
 * /se3_impedance_controller/joint_hold_stiffness: [80.0, 80.0, 80.0...
 * /se3_impedance_controller/joint_names: ['panda_joint1', ...
 * /se3_impedance_controller/max_delta_torque: 1.0
 * /se3_impedance_controller/max_orientation_error: 0.35
 * /se3_impedance_controller/max_position_error: 0.05
 * /se3_impedance_controller/nullspace_damping: 0.5
 * /se3_impedance_controller/nullspace_stiffness: 1.0
 * /se3_impedance_controller/operational_space_damping: 1e-05
 * /se3_impedance_controller/position_ee_tcp: [0.0, 0.0, 0.107]
 * /se3_impedance_controller/reference_topic: /space_assembly/s...
 * /se3_impedance_controller/rotation_ee_tcp: [-0.70710678, -0....
 * /se3_impedance_controller/status_publish_rate: 50.0
 * /se3_impedance_controller/status_topic: /space_assembly/s...
 * /se3_impedance_controller/stiffness: [120.0, 120.0, 12...
 * /se3_impedance_controller/tcp_frame_id: attachment
 * /se3_impedance_controller/type: space_assembly_co...

NODES
  /
    attachment_static_transform_publisher (tf/static_transform_publisher)
    franka_control (franka_control/franka_control_node)
    joint_state_publisher (joint_state_publisher/joint_state_publisher)
    robot_state_publisher (robot_state_publisher/robot_state_publisher)
    se3_cartesian_impedance_control (space_assembly_apps/se3_cartesian_impedance_control)
    space_assembly_controller_spawner (controller_manager/spawner)
    state_controller_spawner (controller_manager/spawner)

ROS_MASTER_URI=http://127.0.0.1:11311

process[franka_control-1]: started with pid [4927]
process[state_controller_spawner-2]: started with pid [4928]
process[robot_state_publisher-3]: started with pid [4929]
process[joint_state_publisher-4]: started with pid [4931]
process[attachment_static_transform_publisher-5]: started with pid [4937]
process[space_assembly_controller_spawner-6]: started with pid [4942]
process[se3_cartesian_impedance_control-7]: started with pid [4944]
[INFO] [1782873909.003062906]: se3_cartesian_impedance_control: waiting for current Franka state on /franka_state_controller/franka_states
[INFO] [1782873909.260152]: Controller Spawner: Waiting for service controller_manager/load_controller
[INFO] [1782873909.263308]: Controller Spawner: Waiting for service controller_manager/switch_controller
[INFO] [1782873909.266083]: Controller Spawner: Waiting for service controller_manager/unload_controller
[INFO] [1782873909.267970]: Loading controller: franka_state_controller
[INFO] [1782873909.286192]: Controller Spawner: Waiting for service controller_manager/load_controller
[INFO] [1782873909.290187]: Controller Spawner: Waiting for service controller_manager/switch_controller
[INFO] [1782873909.294620]: Controller Spawner: Loaded controllers: franka_state_controller
[INFO] [1782873909.297714]: Controller Spawner: Waiting for service controller_manager/unload_controller
[INFO] [1782873909.309169]: Started controllers: franka_state_controller
[INFO] [1782873909.310129]: Loading controller: se3_impedance_controller
[INFO] [1782873909.338480855]: Se3ImpedanceController: TCP frame = attachment
[INFO] [1782873909.342376928]: Se3ImpedanceController: listening on /space_assembly/se3/reference, status on /space_assembly/se3/status
[INFO] [1782873909.343661]: Controller Spawner: Loaded controllers: se3_impedance_controller
[INFO] [1782873909.351601090]: FrankaHW: Prepared switching controllers to joint_torque with parameters limit_rate=1, cutoff_frequency=100, internal_controller=joint_impedance
[INFO] [1782873909.354335]: Started controllers: se3_impedance_controller
[INFO] [1782873909.520999295]: se3_cartesian_impedance_control: publishing hold reference to /space_assembly/se3/reference at 100 Hz
[ERROR] [1782873909.954496880]: libfranka: Move command aborted: motion aborted by reflex! ["communication_constraints_violation"]
control_command_success_rate: 0.78
[INFO] [1782873909.954542706]: franka_control, main loop
^C[se3_cartesian_impedance_control-7] killing on exit
[space_assembly_controller_spawner-6] killing on exit
[INFO] [1782873957.294400]: Shutting down spawner. Stopping and unloading controllers...
[attachment_static_transform_publisher-5] killing on exit
[INFO] [1782873957.295415]: Stopping all controllers...
[joint_state_publisher-4] killing on exit
[franka_control-1] killing on exit
[robot_state_publisher-3] killing on exit
[state_controller_spawner-2] killing on exit
[INFO] [1782873957.299249]: Shutting down spawner. Stopping and unloading controllers...
[INFO] [1782873957.302297]: Stopping all controllers...
[WARN] [1782873957.451784]: Controller Spawner error while taking down controllers: unable to connect to service: [Errno 104] Connection reset by peer
[WARN] [1782873957.451971]: Controller Spawner error while taking down controllers: unable to connect to service: connection from sender terminated before handshake header received. 0 bytes were received. Please check sender for additional details.
shutting down processing monitor...
... shutting down processing monitor complete
done
developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws$ tools/run_reset_home.sh 
... logging to /home/developer/catkin_ws/log/ros/f58352fe-74f5-11f1-9ca2-38a7463d49d5/roslaunch-ming-ThinkBook-14-G7-IAH-7267.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://127.0.0.1:45171/

SUMMARY
========

PARAMETERS
 * /reset_home/home_joint_position: [0.0, -0.78539816...
 * /reset_home/robot_ip: 172.16.1.2
 * /reset_home/speed_factor: 0.1
 * /rosdistro: noetic
 * /rosversion: 1.17.4

NODES
  /
    reset_home (space_assembly_apps/reset_home)

ROS_MASTER_URI=http://127.0.0.1:11311

process[reset_home-1]: started with pid [7317]
[INFO] [1782874135.733554880]: reset_home: connecting to Franka at 172.16.1.2
[INFO] [1782874135.740260757]: reset_home: moving to home, max joint delta = 0.164719 rad, duration = 5 s
[INFO] [1782874140.740040796]: reset_home: reached home joint position
[reset_home-1] process has finished cleanly
log file: /home/developer/catkin_ws/log/ros/f58352fe-74f5-11f1-9ca2-38a7463d49d5/reset_home-1*.log
all processes on machine have died, roslaunch will exit
shutting down processing monitor...
... shutting down processing monitor complete
done
developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws$ tools/run_se3_trajectory_tracking.sh
... logging to /home/developer/catkin_ws/log/ros/f58352fe-74f5-11f1-9ca2-38a7463d49d5/roslaunch-ming-ThinkBook-14-G7-IAH-7363.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://127.0.0.1:36173/

SUMMARY
========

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
 * /se3_impedance_controller/absolute_torque_limit: 60.0
 * /se3_impedance_controller/apparent_inertia: [2.0, 2.0, 2.0, 0...
 * /se3_impedance_controller/arm_id: panda
 * /se3_impedance_controller/body_jacobian_dot_filter_alpha: 0.2
 * /se3_impedance_controller/command_timeout: 0.25
 * /se3_impedance_controller/damping_ratio: 1.0
 * /se3_impedance_controller/joint_hold_damping: [8.0, 8.0, 8.0, 6...
 * /se3_impedance_controller/joint_hold_stiffness: [80.0, 80.0, 80.0...
 * /se3_impedance_controller/joint_names: ['panda_joint1', ...
 * /se3_impedance_controller/max_delta_torque: 1.0
 * /se3_impedance_controller/max_orientation_error: 0.35
 * /se3_impedance_controller/max_position_error: 0.05
 * /se3_impedance_controller/nullspace_damping: 0.5
 * /se3_impedance_controller/nullspace_stiffness: 1.0
 * /se3_impedance_controller/operational_space_damping: 1e-05
 * /se3_impedance_controller/position_ee_tcp: [0.0, 0.0, 0.107]
 * /se3_impedance_controller/reference_topic: /space_assembly/s...
 * /se3_impedance_controller/rotation_ee_tcp: [-0.70710678, -0....
 * /se3_impedance_controller/status_publish_rate: 50.0
 * /se3_impedance_controller/status_topic: /space_assembly/s...
 * /se3_impedance_controller/stiffness: [120.0, 120.0, 12...
 * /se3_impedance_controller/tcp_frame_id: attachment
 * /se3_impedance_controller/type: space_assembly_co...
 * /se3_trajectory_reference_publisher/base_frame_id: panda_link0
 * /se3_trajectory_reference_publisher/detail: se3_trajectory_tr...
 * /se3_trajectory_reference_publisher/duration: 5.0
 * /se3_trajectory_reference_publisher/max_rotation_delta: 0.35
 * /se3_trajectory_reference_publisher/max_translation_delta: 0.05
 * /se3_trajectory_reference_publisher/position_ee_tcp: [0.0, 0.0, 0.107]
 * /se3_trajectory_reference_publisher/publish_rate: 100.0
 * /se3_trajectory_reference_publisher/reference_topic: /space_assembly/s...
 * /se3_trajectory_reference_publisher/relative_delta_body: [0.1, 0.0, 0.0, 0...
 * /se3_trajectory_reference_publisher/rotation_ee_tcp: [-0.70710678, -0....
 * /se3_trajectory_reference_publisher/state_topic: /franka_state_con...
 * /se3_trajectory_reference_publisher/tcp_frame_id: attachment
 * /se3_trajectory_reference_publisher/wait_timeout: 30.0

NODES
  /
    attachment_static_transform_publisher (tf/static_transform_publisher)
    franka_control (franka_control/franka_control_node)
    joint_state_publisher (joint_state_publisher/joint_state_publisher)
    robot_state_publisher (robot_state_publisher/robot_state_publisher)
    se3_trajectory_reference_publisher (space_assembly_planner/se3_trajectory_reference_publisher)
    space_assembly_controller_spawner (controller_manager/spawner)
    state_controller_spawner (controller_manager/spawner)

ROS_MASTER_URI=http://127.0.0.1:11311

process[franka_control-1]: started with pid [7415]
process[state_controller_spawner-2]: started with pid [7416]
process[robot_state_publisher-3]: started with pid [7417]
process[joint_state_publisher-4]: started with pid [7419]
process[attachment_static_transform_publisher-5]: started with pid [7424]
process[space_assembly_controller_spawner-6]: started with pid [7431]
process[se3_trajectory_reference_publisher-7]: started with pid [7437]
[FATAL] [1782874144.809522338]: se3_trajectory_reference_publisher: translation delta exceeds max_translation_delta
[INFO] [1782874145.007175]: Controller Spawner: Waiting for service controller_manager/load_controller
[INFO] [1782874145.011893]: Controller Spawner: Waiting for service controller_manager/switch_controller
[INFO] [1782874145.013425]: Controller Spawner: Waiting for service controller_manager/unload_controller
[INFO] [1782874145.016806]: Loading controller: franka_state_controller
[INFO] [1782874145.019998]: Controller Spawner: Waiting for service controller_manager/load_controller
[INFO] [1782874145.022058]: Controller Spawner: Waiting for service controller_manager/switch_controller
[INFO] [1782874145.024928]: Controller Spawner: Loaded controllers: franka_state_controller
[INFO] [1782874145.025177]: Controller Spawner: Waiting for service controller_manager/unload_controller
[INFO] [1782874145.030495]: Loading controller: se3_impedance_controller
[INFO] [1782874145.032122]: Started controllers: franka_state_controller
[INFO] [1782874145.039495630]: Se3ImpedanceController: TCP frame = attachment
[INFO] [1782874145.041610987]: Se3ImpedanceController: listening on /space_assembly/se3/reference, status on /space_assembly/se3/status
[INFO] [1782874145.043263]: Controller Spawner: Loaded controllers: se3_impedance_controller
[INFO] [1782874145.046057507]: FrankaHW: Prepared switching controllers to joint_torque with parameters limit_rate=1, cutoff_frequency=100, internal_controller=joint_impedance
[INFO] [1782874145.049839]: Started controllers: se3_impedance_controller
[se3_trajectory_reference_publisher-7] process has died [pid 7437, exit code 1, cmd /home/developer/catkin_ws/devel/.private/space_assembly_planner/lib/space_assembly_planner/se3_trajectory_reference_publisher __name:=se3_trajectory_reference_publisher __log:=/home/developer/catkin_ws/log/ros/f58352fe-74f5-11f1-9ca2-38a7463d49d5/se3_trajectory_reference_publisher-7.log].
log file: /home/developer/catkin_ws/log/ros/f58352fe-74f5-11f1-9ca2-38a7463d49d5/se3_trajectory_reference_publisher-7*.log
^C[space_assembly_controller_spawner-6] killing on exit
[attachment_static_transform_publisher-5] killing on exit
[joint_state_publisher-4] killing on exit
[robot_state_publisher-3] killing on exit
[INFO] [1782874156.540917]: Shutting down spawner. Stopping and unloading controllers...
[state_controller_spawner-2] killing on exit
[INFO] [1782874156.541607]: Shutting down spawner. Stopping and unloading controllers...
[franka_control-1] killing on exit
[INFO] [1782874156.542058]: Stopping all controllers...
[INFO] [1782874156.542734]: Stopping all controllers...
[WARN] [1782874156.702841]: Controller Spawner error while taking down controllers: unable to connect to service: [Errno 104] Connection reset by peer
[WARN] [1782874156.702866]: Controller Spawner error while taking down controllers: unable to connect to service: connection from sender terminated before handshake header received. 0 bytes were received. Please check sender for additional details.
shutting down processing monitor...
... shutting down processing monitor complete
done

