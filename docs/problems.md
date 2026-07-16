# 真机实验问题

导纳控制实时性不足/控制周期偶发超时

## 调试记录


* status_publish_rate: 50

[INFO] [1784169978.204547102]: AdmittancePositionController initialized: mode=simplified, TCP=attachment, trajectory=/space_assembly/control/trajectory, wrench=/space_assembly/ft_sensor/contact_wrench
[INFO] [1784169978.209102476]: FrankaHW: Prepared switching controllers to joint_position with parameters limit_rate=1, cutoff_frequency=100, internal_controller=joint_impedance
[ERROR] [1784170021.559972337]: libfranka: Move command aborted: motion aborted by reflex! ["communication_constraints_violation"]
control_command_success_rate: 0.78
[INFO] [1784170021.560019682]: franka_control, main loop
[INFO] [1784170056.023002814]: FrankaHW: Prepared switching controllers to <none> with parameters limit_rate=1, cutoff_frequency=100, internal_controller=joint_impedance
^C[set_franka_load-5] killing on exit
[joint_state_publisher-4] killing on exit
[state_controller_spawner-2] killing on exit
[robot_state_publisher-3] killing on exit
[franka_control-1] killing on exit
[INFO] [1784170056.970545]: Shutting down spawner. Stopping and unloading controllers...
[INFO] [1784170056.971980]: Stopping all controllers...
[WARN] [1784170057.132552]: Controller Spawner error while taking down controllers: unable to connect to service: [Errno 104] Connection reset by peer
shutting down processing monitor...
... shutting down processing monitor complete
done


* status_publish_rate: 10

[INFO] [1784170318.039772551]: FrankaHW: Prepared switching controllers to <none> with parameters limit_rate=1, cutoff_frequency=100, internal_controller=joint_impedance
[ERROR] [1784170318.244648339]: Motion finished commanded, but the robot is still moving! ["joint_motion_generator_velocity_discontinuity", "joint_motion_generator_acceleration_discontinuity"]
control_command_success_rate: 0.97
[INFO] [1784170318.244706981]: franka_control, main loop
^C[set_franka_load-5] killing on exit
[robot_state_publisher-3] killing on exit
[joint_state_publisher-4] killing on exit
[franka_control-1] killing on exit
[state_controller_spawner-2] killing on exit
[INFO] [1784170321.303376]: Shutting down spawner. Stopping and unloading controllers...
[INFO] [1784170321.304627]: Stopping all controllers...
[WARN] [1784170321.403204]: Controller Spawner error while taking down controllers: unable to connect to service: [Errno 104] Connection reset by peer
shutting down processing monitor...
... shutting down processing monitor complete
done





