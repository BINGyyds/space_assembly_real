# space_assembly_control

本包包含 Space Assembly 真机实验使用的 C++ `ros_control` 控制器插件。

当前注册的控制器：

- `space_assembly_control/Se3ImpedanceController`

该控制器基于 `franka_hw`、`hardware_interface` 和 `pluginlib` 实现，在
`franka_ros` 的控制循环中输出关节力矩命令。第一版只用于当前末端位姿 hold
验证，后续力控 benchmark 和 experiment 会继续基于本包扩展。
