# space_assembly_control

本包提供 Space Assembly 真机实验的单个 C++ `ros_control` 力矩控制器插件：

```text
space_assembly_control/Controller
```

插件运行在 `franka_control` 的 1 kHz 控制循环中。启动期负责严格加载配置、取得硬件 handle、构造唯一算法并完成 live safety 身份握手；实时周期只执行模型读取、轨迹采样、阻抗计算、力矩安全约束和命令写入。

## 启动选择

```bash
tools/start_control_stack.sh controller:=se3
```

- `controller`：`classical` 或 `se3`，默认 `se3`。
- 该选项仅在 `Controller::init()` 读取；没有 service、dynamic reconfigure 或运行时切换接口。
- 刚度、阻尼和轨迹前馈 wrench 始终沿当前期望 `attachment` 轴定义。classical 内部转换到 base/world，SE(3) 内部转换到当前 TCP body frame。
- 当前 SE(3) 默认 K/D 是沿用真机基线的各向同性参数。要实验方向柔顺性，应先审核一组各向异性增益。
- trajectory wrench 是期望前馈命令；FT measured/contact wrench 只用于监测、接触检测和记录，不进入力矩方程。

## 配置与安全

控制器只读取固定配置根：

```text
/space_assembly/config/robot
/space_assembly/config/safety
/space_assembly/config/control/controllers/<controller>
```

`control.yaml` 保存两种算法的 K/D、SE(3) apparent inertia 和 nullspace 增益；完整根、两个算法分支及 filters 都会一次性严格校验。`safety.yaml` 保存软件力矩限幅及轨迹误差门。未知键、缺失键、错误 schema 或超出编译期 hard cap 的值都会使初始化失败，不会被忽略或静默裁剪。

初始化还会等待 `/space_assembly/hardware/safety_status`，并核对机器人身份和安全配置身份。service 缺失、传输失败、`ready=false` 或身份不一致都会拒绝加载；该检查不进入实时周期。

`ControllerStatus` 与 `ControllerDiagnostics` 低频发布控制器类型、轨迹状态、算法误差和力矩限幅状态。
