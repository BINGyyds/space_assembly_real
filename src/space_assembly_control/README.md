# space_assembly_control

本包提供两个 C++ `ros_control` 插件：

```text
space_assembly_control/Controller                    # classical / SE(3) 力矩阻抗
space_assembly_control/AdmittancePositionController  # SE(3) 导纳 + 关节位置
```

插件均运行在 `franka_control` 的 1 kHz 控制循环中，不建立第二个 FCI 连接。启动期负责严格加载配置、取得硬件 handle、构造算法并完成 live safety 身份握手；实时周期不读取 rosparam、不调用 service、不写文件。

## 启动选择

```bash
tools/start_control_stack.sh controller:=se3
```

- `controller`：`classical` 或 `se3`，默认 `se3`。
- `controller:=admittance`：选择位置导纳插件，消费补偿后的 `attachment` body wrench。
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

`control.yaml` 保存两种阻抗算法和位置导纳的完整参数。阻抗插件严格校验力矩参数；导纳插件严格校验虚拟动力学、wrench 新鲜度、微分 IK 和关节参考限制。未知键、缺失键或非法数值都会使初始化失败，不会被忽略或静默裁剪。

初始化还会等待 `/space_assembly/hardware/safety_status`，并核对机器人身份和安全配置身份。service 缺失、传输失败、`ready=false` 或身份不一致都会拒绝加载；该检查不进入实时周期。

`ControllerStatus` 是三种控制器共用的运行状态。力矩阻抗额外发布 `ControllerDiagnostics`；位置导纳发布 `AdmittanceDiagnostics`，包含名义/虚拟/实际 TCP、导纳状态、wrench、IK 奇异值和关节位置限制状态。
