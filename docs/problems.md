# 真机实验问题

1. 启动hardware后，不管是启动controller还是reset_home都会导致hardware进程报错终止
2. 单独启动controller，机械臂会直接向下动，非常像是控制器初始状态没有给重力补偿导致的运动，运动速度不是特别快可能是因为设置了关节限速
3. 目前传感器零位标定结果不是特别好，三个方向的力矩标定的还行误差比较小（0.00x的量级），但是接触力标定的不是特别理想（yz都在0.1或者0.2的量级）


## 调试记录

developer@ming-ThinkBook-14-G7-IAH:~/catkin_ws/tools$ ./run_controller.sh
... logging to /home/developer/catkin_ws/log/ros/dd0d2c6c-742e-11f1-a4a7-38a7463d49d5/roslaunch-ming-ThinkBook-14-G7-IAH-48665.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://127.0.0.1:42945/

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

process[franka_control-1]: started with pid [48717]
process[state_controller_spawner-2]: started with pid [48718]
process[robot_state_publisher-3]: started with pid [48719]
process[joint_state_publisher-4]: started with pid [48725]
process[attachment_static_transform_publisher-5]: started with pid [48726]
process[space_assembly_controller_spawner-6]: started with pid [48733]
[INFO] [1782788852.528550]: Controller Spawner: Waiting for service controller_manager/load_controller
[INFO] [1782788852.529610]: Controller Spawner: Waiting for service controller_manager/switch_controller
[INFO] [1782788852.531207]: Controller Spawner: Waiting for service controller_manager/unload_controller
[INFO] [1782788852.533076]: Loading controller: franka_state_controller
[INFO] [1782788852.539028]: Controller Spawner: Waiting for service controller_manager/load_controller
[INFO] [1782788852.539211]: Controller Spawner: Loaded controllers: franka_state_controller
[INFO] [1782788852.540603]: Controller Spawner: Waiting for service controller_manager/switch_controller
[INFO] [1782788852.542295]: Controller Spawner: Waiting for service controller_manager/unload_controller
[INFO] [1782788852.543097]: Started controllers: franka_state_controller
[INFO] [1782788852.544744]: Loading controller: se3_impedance_controller
[INFO] [1782788852.553477766]: Se3ImpedanceController: TCP frame = attachment
[INFO] [1782788852.555988627]: Se3ImpedanceController: listening on /space_assembly/se3/reference, status on /space_assembly/se3/status
[INFO] [1782788852.557049]: Controller Spawner: Loaded controllers: se3_impedance_controller
[INFO] [1782788852.559629444]: FrankaHW: Prepared switching controllers to joint_torque with parameters limit_rate=1, cutoff_frequency=100, internal_controller=joint_impedance
[INFO] [1782788852.561712]: Started controllers: se3_impedance_controller
[ERROR] [1782788853.590489816]: libfranka: Move command aborted: motion aborted by reflex! ["communication_constraints_violation"]
control_command_success_rate: 0.42
[INFO] [1782788853.590523739]: franka_control, main loop
^C[space_assembly_controller_spawner-6] killing on exit
[attachment_static_transform_publisher-5] killing on exit
[robot_state_publisher-3] killing on exit
[INFO] [1782788858.433956]: Shutting down spawner. Stopping and unloading controllers...
[joint_state_publisher-4] killing on exit
[state_controller_spawner-2] killing on exit
[INFO] [1782788858.434942]: Stopping all controllers...
[franka_control-1] killing on exit
[INFO] [1782788858.435418]: Shutting down spawner. Stopping and unloading controllers...
[INFO] [1782788858.438020]: Stopping all controllers...
[WARN] [1782788858.592203]: Controller Spawner error while taking down controllers: unable to connect to service: connection from sender terminated before handshake header received. 0 bytes were received. Please check sender for additional details.
[WARN] [1782788858.593598]: Controller Spawner error while taking down controllers: unable to connect to service: [Errno 104] Connection reset by peer
shutting down processing monitor...
... shutting down processing monitor complete
done

简单说：这不是“没有编译好”的问题，而是“扭矩控制一启动就触发了 Franka 的实时通信/reflex 保护”，并且当前 controller 的初始 hold 逻辑也确实不够稳。
