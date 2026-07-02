# 真机实验问题

1. 启动hardware后，不管是启动controller还是reset_home都会导致hardware进程报错终止-正常，抢用FCI
2. 目前传感器零位标定结果不是特别好，三个方向的力矩标定的还行误差比较小（0.00x的量级），但是接触力标定的不是特别理想（yz都在0.1或者0.2的量级）
3. tools/run_joint_space_torque_hold.sh，tools/run_se3_cartesian_impedance_control.sh，tools/run_se3_trajectory_tracking.sh都尝试了，这三个都出现了一开始机械臂会直接向下动的情况，像是最开始的位姿信息读取不准确？前两者后续表现的效果与期望的一致，最后一个无法成功运行
4. 目前末端负载也加了，虽然没有出现一开始机械臂会直接向下动的情况，但是还是不太行，感觉是控制器写的有问题


## 调试记录

developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws/tools$ ./run_se3_trajectory_tracking.sh
... logging to /home/developer/catkin_ws/log/ros/a5a9587a-7552-11f1-bf26-38a7463d49d5/roslaunch-ming-ThinkBook-14-G7-IAH-17594.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://127.0.0.1:38209/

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
 * /se3_impedance_controller/joint_names: ['panda_joint1', ...
 * /se3_impedance_controller/max_delta_torque: 1.0
 * /se3_impedance_controller/max_orientation_error: 0.35
 * /se3_impedance_controller/max_position_error: 0.05
 * /se3_impedance_controller/nullspace_damping: 0.5
 * /se3_impedance_controller/nullspace_stiffness: 1.0
 * /se3_impedance_controller/operational_space_damping: 0.0001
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
 * /se3_trajectory_reference_publisher/relative_delta_body: [0.005, 0.0, 0.0,...
 * /se3_trajectory_reference_publisher/rotation_ee_tcp: [-0.70710678, -0....
 * /se3_trajectory_reference_publisher/state_topic: /franka_state_con...
 * /se3_trajectory_reference_publisher/tcp_frame_id: attachment
 * /se3_trajectory_reference_publisher/wait_timeout: 30.0
 * /set_franka_load/center_of_mass: [0.0, 0.0, 0.132]
 * /set_franka_load/controller_manager_ns: /controller_manager
 * /set_franka_load/controller_name: se3_impedance_con...
 * /set_franka_load/controller_switch_timeout: 5.0
 * /set_franka_load/inertia: [0.0003, 0.0, 0.0...
 * /set_franka_load/mass: 0.609
 * /set_franka_load/service_name: /franka_control/s...
 * /set_franka_load/start_controller: True
 * /set_franka_load/wait_timeout: 5.0

NODES
  /
    attachment_static_transform_publisher (tf/static_transform_publisher)
    franka_control (franka_control/franka_control_node)
    joint_state_publisher (joint_state_publisher/joint_state_publisher)
    robot_state_publisher (robot_state_publisher/robot_state_publisher)
    se3_trajectory_reference_publisher (space_assembly_planner/se3_trajectory_reference_publisher)
    set_franka_load (space_assembly_apps/set_franka_load)
    state_controller_spawner (controller_manager/spawner)

ROS_MASTER_URI=http://127.0.0.1:11311

process[franka_control-1]: started with pid [17649]
process[state_controller_spawner-2]: started with pid [17650]
process[robot_state_publisher-3]: started with pid [17651]
process[joint_state_publisher-4]: started with pid [17656]
process[attachment_static_transform_publisher-5]: started with pid [17659]
process[set_franka_load-6]: started with pid [17663]
process[se3_trajectory_reference_publisher-7]: started with pid [17665]
[INFO] [1782914348.030042755]: set_franka_load: waiting for service `/franka_control/set_load`
[INFO] [1782914348.032456796]: set_franka_load: mass = 0.609 kg, center_of_mass = [0, 0, 0.132] m
[INFO] [1782914348.034557319]: se3_trajectory_reference_publisher: waiting for current Franka state on /franka_state_controller/franka_states
[INFO] [1782914348.087418556]: set_franka_load: Franka load model updated
[INFO] [1782914348.087461054]: set_franka_load: waiting for service `/controller_manager/load_controller`
[INFO] [1782914348.088228563]: set_franka_load: waiting for service `/controller_manager/switch_controller`
[INFO] [1782914348.088665181]: set_franka_load: loading controller `se3_impedance_controller`
[INFO] [1782914348.101887764]: Se3ImpedanceController: TCP frame = attachment
[INFO] [1782914348.104986574]: Se3ImpedanceController: listening on /space_assembly/se3/reference, status on /space_assembly/se3/status
[INFO] [1782914348.105562296]: set_franka_load: starting controller `se3_impedance_controller`
[INFO] [1782914348.108126021]: FrankaHW: Prepared switching controllers to joint_torque with parameters limit_rate=1, cutoff_frequency=100, internal_controller=joint_impedance
[INFO] [1782914348.110941489]: set_franka_load: controller `se3_impedance_controller` is running
[INFO] [1782914348.228678]: Controller Spawner: Waiting for service controller_manager/load_controller
[INFO] [1782914348.233419]: Controller Spawner: Waiting for service controller_manager/switch_controller
[INFO] [1782914348.235554]: Controller Spawner: Waiting for service controller_manager/unload_controller
[INFO] [1782914348.237954]: Loading controller: franka_state_controller
[set_franka_load-6] process has finished cleanly
log file: /home/developer/catkin_ws/log/ros/a5a9587a-7552-11f1-bf26-38a7463d49d5/set_franka_load-6*.log
[ERROR] [1782914348.347435580]: libfranka: Move command aborted: motion aborted by reflex! ["communication_constraints_violation"]
control_command_success_rate: 0.78
[INFO] [1782914348.347477071]: franka_control, main loop
[INFO] [1782914348.348597]: Controller Spawner: Loaded controllers: franka_state_controller
[INFO] [1782914348.352325]: Started controllers: franka_state_controller
[INFO] [1782914348.490460605]: se3_trajectory_reference_publisher: publishing trajectory reference to /space_assembly/se3/reference for 5 s at 100 Hz
^C[se3_trajectory_reference_publisher-7] killing on exit
[attachment_static_transform_publisher-5] killing on exit
[joint_state_publisher-4] killing on exit
[robot_state_publisher-3] killing on exit
[state_controller_spawner-2] killing on exit
[franka_control-1] killing on exit
[INFO] [1782914353.337187]: Shutting down spawner. Stopping and unloading controllers...
[INFO] [1782914353.338202]: Stopping all controllers...
[WARN] [1782914353.414036]: Controller Spawner error while taking down controllers: unable to connect to service: [Errno 104] Connection reset by peer
shutting down processing monitor...
... shutting down processing monitor complete
done
developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws/tools$ ./run_reset_home.sh 
... logging to /home/developer/catkin_ws/log/ros/a5a9587a-7552-11f1-bf26-38a7463d49d5/roslaunch-ming-ThinkBook-14-G7-IAH-17809.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://127.0.0.1:40281/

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

process[reset_home-1]: started with pid [17859]
[INFO] [1782914356.184812544]: reset_home: connecting to Franka at 172.16.1.2
[FATAL] [1782914356.230044530]: reset_home: libfranka exception: libfranka: Move command rejected: command not possible in the current mode ("Reflex")!
[reset_home-1] process has died [pid 17859, exit code 1, cmd /home/developer/catkin_ws/devel/.private/space_assembly_apps/lib/space_assembly_apps/reset_home __name:=reset_home __log:=/home/developer/catkin_ws/log/ros/a5a9587a-7552-11f1-bf26-38a7463d49d5/reset_home-1.log].
log file: /home/developer/catkin_ws/log/ros/a5a9587a-7552-11f1-bf26-38a7463d49d5/reset_home-1*.log
all processes on machine have died, roslaunch will exit
shutting down processing monitor...
... shutting down processing monitor complete
done
developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws/tools$ ./run_reset_home.sh 
... logging to /home/developer/catkin_ws/log/ros/a5a9587a-7552-11f1-bf26-38a7463d49d5/roslaunch-ming-ThinkBook-14-G7-IAH-17972.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://127.0.0.1:39471/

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

process[reset_home-1]: started with pid [18022]
[INFO] [1782914365.691839290]: reset_home: connecting to Franka at 172.16.1.2
[INFO] [1782914365.697763880]: reset_home: moving to home, max joint delta = 0.191139 rad, duration = 5 s
[INFO] [1782914370.697415262]: reset_home: reached home joint position
[reset_home-1] process has finished cleanly
log file: /home/developer/catkin_ws/log/ros/a5a9587a-7552-11f1-bf26-38a7463d49d5/reset_home-1*.log
all processes on machine have died, roslaunch will exit
shutting down processing monitor...
... shutting down processing monitor complete
done
developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws/tools$ ./run_joint_space_torque_hold.sh 
... logging to /home/developer/catkin_ws/log/ros/a5a9587a-7552-11f1-bf26-38a7463d49d5/roslaunch-ming-ThinkBook-14-G7-IAH-18158.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://127.0.0.1:42435/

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
 * /se3_impedance_controller/joint_names: ['panda_joint1', ...
 * /se3_impedance_controller/max_delta_torque: 1.0
 * /se3_impedance_controller/max_orientation_error: 0.35
 * /se3_impedance_controller/max_position_error: 0.05
 * /se3_impedance_controller/nullspace_damping: 0.5
 * /se3_impedance_controller/nullspace_stiffness: 1.0
 * /se3_impedance_controller/operational_space_damping: 0.0001
 * /se3_impedance_controller/position_ee_tcp: [0.0, 0.0, 0.107]
 * /se3_impedance_controller/reference_topic: /space_assembly/s...
 * /se3_impedance_controller/rotation_ee_tcp: [-0.70710678, -0....
 * /se3_impedance_controller/status_publish_rate: 50.0
 * /se3_impedance_controller/status_topic: /space_assembly/s...
 * /se3_impedance_controller/stiffness: [120.0, 120.0, 12...
 * /se3_impedance_controller/tcp_frame_id: attachment
 * /se3_impedance_controller/type: space_assembly_co...
 * /set_franka_load/center_of_mass: [0.0, 0.0, 0.132]
 * /set_franka_load/controller_manager_ns: /controller_manager
 * /set_franka_load/controller_name: se3_impedance_con...
 * /set_franka_load/controller_switch_timeout: 5.0
 * /set_franka_load/inertia: [0.0003, 0.0, 0.0...
 * /set_franka_load/mass: 0.609
 * /set_franka_load/service_name: /franka_control/s...
 * /set_franka_load/start_controller: True
 * /set_franka_load/wait_timeout: 5.0

NODES
  /
    attachment_static_transform_publisher (tf/static_transform_publisher)
    franka_control (franka_control/franka_control_node)
    joint_state_publisher (joint_state_publisher/joint_state_publisher)
    robot_state_publisher (robot_state_publisher/robot_state_publisher)
    set_franka_load (space_assembly_apps/set_franka_load)
    state_controller_spawner (controller_manager/spawner)

ROS_MASTER_URI=http://127.0.0.1:11311

process[franka_control-1]: started with pid [18217]
process[state_controller_spawner-2]: started with pid [18218]
process[robot_state_publisher-3]: started with pid [18219]
process[joint_state_publisher-4]: started with pid [18225]
process[attachment_static_transform_publisher-5]: started with pid [18226]
process[set_franka_load-6]: started with pid [18231]
[INFO] [1782914377.013704080]: set_franka_load: waiting for service `/franka_control/set_load`
[INFO] [1782914377.014941756]: set_franka_load: mass = 0.609 kg, center_of_mass = [0, 0, 0.132] m
[INFO] [1782914377.030393518]: set_franka_load: Franka load model updated
[INFO] [1782914377.030476904]: set_franka_load: waiting for service `/controller_manager/load_controller`
[INFO] [1782914377.031182725]: set_franka_load: waiting for service `/controller_manager/switch_controller`
[INFO] [1782914377.031803895]: set_franka_load: loading controller `se3_impedance_controller`
[INFO] [1782914377.040623259]: Se3ImpedanceController: TCP frame = attachment
[INFO] [1782914377.042935916]: Se3ImpedanceController: listening on /space_assembly/se3/reference, status on /space_assembly/se3/status
[INFO] [1782914377.044424596]: set_franka_load: starting controller `se3_impedance_controller`
[INFO] [1782914377.047494446]: FrankaHW: Prepared switching controllers to joint_torque with parameters limit_rate=1, cutoff_frequency=100, internal_controller=joint_impedance
[INFO] [1782914377.050277537]: set_franka_load: controller `se3_impedance_controller` is running
[INFO] [1782914377.231260]: Controller Spawner: Waiting for service controller_manager/load_controller
[INFO] [1782914377.233046]: Controller Spawner: Waiting for service controller_manager/switch_controller
[INFO] [1782914377.234839]: Controller Spawner: Waiting for service controller_manager/unload_controller
[INFO] [1782914377.236411]: Loading controller: franka_state_controller
[ERROR] [1782914377.285108798]: libfranka: Move command aborted: motion aborted by reflex! ["communication_constraints_violation"]
control_command_success_rate: 0.78
[INFO] [1782914377.285149195]: franka_control, main loop
[INFO] [1782914377.285697]: Controller Spawner: Loaded controllers: franka_state_controller
[INFO] [1782914377.289231]: Started controllers: franka_state_controller
[set_franka_load-6] process has finished cleanly
log file: /home/developer/catkin_ws/log/ros/a5a9587a-7552-11f1-bf26-38a7463d49d5/set_franka_load-6*.log
^C[attachment_static_transform_publisher-5] killing on exit
[joint_state_publisher-4] killing on exit
[franka_control-1] killing on exit
[robot_state_publisher-3] killing on exit
[state_controller_spawner-2] killing on exit
[INFO] [1782914381.924402]: Shutting down spawner. Stopping and unloading controllers...
[INFO] [1782914381.927310]: Stopping all controllers...
[WARN] [1782914382.075732]: Controller Spawner error while taking down controllers: unable to connect to service: [Errno 104] Connection reset by peer
shutting down processing monitor...
... shutting down processing monitor complete
done
developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws/tools$ 





developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws/tools$ ./run_joint_space_torque_hold.sh 
... logging to /home/developer/catkin_ws/log/ros/803fb9aa-75be-11f1-9990-38a7463d49d5/roslaunch-ming-ThinkBook-14-G7-IAH-3499.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://127.0.0.1:37825/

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
 * /se3_impedance_controller/arm_id: panda
 * /se3_impedance_controller/joint_names: ['panda_joint1', ...
 * /se3_impedance_controller/type: space_assembly_co...
 * /set_franka_load/center_of_mass: [0.0, 0.0, 0.132]
 * /set_franka_load/controller_manager_ns: /controller_manager
 * /set_franka_load/controller_name: se3_impedance_con...
 * /set_franka_load/controller_switch_timeout: 5.0
 * /set_franka_load/inertia: [0.0003, 0.0, 0.0...
 * /set_franka_load/mass: 0.609
 * /set_franka_load/service_name: /franka_control/s...
 * /set_franka_load/start_controller: True
 * /set_franka_load/wait_timeout: 5.0

NODES
  /
    attachment_static_transform_publisher (tf/static_transform_publisher)
    franka_control (franka_control/franka_control_node)
    joint_state_publisher (joint_state_publisher/joint_state_publisher)
    robot_state_publisher (robot_state_publisher/robot_state_publisher)
    set_franka_load (space_assembly_apps/set_franka_load)
    state_controller_spawner (controller_manager/spawner)

auto-starting new master
process[master]: started with pid [3545]
ROS_MASTER_URI=http://127.0.0.1:11311

setting /run_id to 803fb9aa-75be-11f1-9990-38a7463d49d5
process[rosout-1]: started with pid [3555]
started core service [/rosout]
process[franka_control-2]: started with pid [3562]
process[state_controller_spawner-3]: started with pid [3563]
process[robot_state_publisher-4]: started with pid [3564]
process[joint_state_publisher-5]: started with pid [3570]
process[attachment_static_transform_publisher-6]: started with pid [3572]
process[set_franka_load-7]: started with pid [3578]
[INFO] [1782959648.635203164]: set_franka_load: waiting for service `/franka_control/set_load`
[INFO] [1782959648.636076278]: waitForService: Service [/franka_control/set_load] has not been advertised, waiting...
[INFO] [1782959648.657549160]: waitForService: Service [/franka_control/set_load] is now available.
[INFO] [1782959648.657601224]: set_franka_load: mass = 0.609 kg, center_of_mass = [0, 0, 0.132] m
[INFO] [1782959648.822967]: Controller Spawner: Waiting for service controller_manager/load_controller
[INFO] [1782959648.824842]: Controller Spawner: Waiting for service controller_manager/switch_controller
[INFO] [1782959648.826698]: Controller Spawner: Waiting for service controller_manager/unload_controller
[INFO] [1782959648.828732]: Loading controller: franka_state_controller
[INFO] [1782959648.838096]: Controller Spawner: Loaded controllers: franka_state_controller
[INFO] [1782959648.842140]: Started controllers: franka_state_controller
[INFO] [1782959648.888831753]: set_franka_load: Franka load model updated
[INFO] [1782959648.888914839]: set_franka_load: waiting for service `/controller_manager/load_controller`
[INFO] [1782959648.890077097]: set_franka_load: waiting for service `/controller_manager/switch_controller`
[INFO] [1782959648.890724497]: set_franka_load: loading controller `se3_impedance_controller`
[WARN] [1782959648.894051333]: Se3ImpedanceController: minimal Coriolis-only torque controller enabled
[INFO] [1782959648.895239439]: set_franka_load: starting controller `se3_impedance_controller`
[INFO] [1782959648.896295431]: FrankaHW: Prepared switching controllers to joint_torque with parameters limit_rate=1, cutoff_frequency=100, internal_controller=joint_impedance
[INFO] [1782959648.897047679]: set_franka_load: controller `se3_impedance_controller` is running
[set_franka_load-7] process has finished cleanly
log file: /home/developer/catkin_ws/log/ros/803fb9aa-75be-11f1-9990-38a7463d49d5/set_franka_load-7*.log
^C[attachment_static_transform_publisher-6] killing on exit
[robot_state_publisher-4] killing on exit
[franka_control-2] killing on exit
[state_controller_spawner-3] killing on exit
[INFO] [1782959689.336652]: Shutting down spawner. Stopping and unloading controllers...
[joint_state_publisher-5] killing on exit
[INFO] [1782959689.338981]: Stopping all controllers...
[WARN] [1782959689.429707]: Controller Spawner error while taking down controllers: unable to connect to service: [Errno 104] Connection reset by peer
[rosout-1] killing on exit
[master] killing on exit
shutting down processing monitor...
... shutting down processing monitor complete
done

