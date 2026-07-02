# space_assembly_control

本包包含 Space Assembly 真机实验使用的 C++ `ros_control` 控制器插件。

当前注册的控制器：

- `space_assembly_control/Controller`

该控制器基于 `franka_hw`、`hardware_interface` 和 `pluginlib` 实现，在
`franka_ros` 的控制循环中输出关节力矩命令。控制器层负责 ROS/hardware 集成、
reference 选择和限幅；阻抗算法层当前提供 `classical` 和 `se3` 两种实现。
