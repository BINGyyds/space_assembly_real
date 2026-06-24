# Space Assembly Real

本仓库用于 Franka 真机实验的开发环境。当前 Docker 环境为 Ubuntu 20.04 / ROS Noetic，使用 apt 版 `ros-noetic-libfranka 0.9.2` 和 `ros-noetic-franka-ros 0.10.1`，与 `ref/franka_experiment_ming` 已验证过的真机组合保持一致。

`ref/` 目录只作为本地参考，默认不提交到远端。Franka 依赖均通过 ROS apt 包安装，仓库内不再包含 `libfranka/` 源码目录，避免和 apt 版 `franka_ros` 混用。

## 目录

```text
space_assembly_real/
|-- docker/ubuntu-focal/Dockerfile
|-- docker-compose.yml
|-- .env.example
`-- README.md
```

## 克隆

```bash
git clone git@github.com:BINGyyds/space_assembly_real.git
```

## 配置

```bash
cp .env.example .env
```

按工控机和 Franka 控制柜网络修改 `.env`：

```env
ROBOT_IP=172.16.1.2
FRANKA_ROBOT_IP=172.16.1.2
LOCAL_UID=1000
LOCAL_GID=1000
```

## 构建与进入容器

```bash
docker compose build
docker compose down
docker compose up -d
```

进入容器：

```bash
docker exec -it space_assembly_real_dev bash
```

## libfranka 只读检查

进入容器后先运行 apt 版 libfranka 官方只读示例，确认底层 FCI 通信正常：

```bash
echo_robot_state "$ROBOT_IP"
print_joint_poses "$ROBOT_IP"
```

确认与 Franka 之间的通信正常。

## franka_ros smoke test

libfranka 只读检查通过后，再启动官方 `franka_control` 真机 bringup：

```bash
roslaunch franka_control franka_control.launch \
  robot_ip:="$FRANKA_ROBOT_IP" \
  load_gripper:=false \
  robot:=panda
```

另开一个容器终端检查状态 topic：

```bash
rostopic echo -n1 /franka_state_controller/franka_states
rostopic echo -n1 /joint_states
rosservice list | grep '^/franka_control/'
```

这些检查通过后，说明 `franka_control`、`franka_hw`、`controller_manager` 和状态发布链路已经正常。

## Foxglove 可视化

当前适配 Foxglove bridge，用来把 ROS topic 暴露给 Foxglove。启动 `franka_control.launch` 后，可直接查看 `/franka_state_controller/franka_states`、`/joint_states` 等 topic。

容器内先启动 ROS master：

```bash
roscore
```

另开一个容器终端启动 bridge：

```bash
docker exec -it space_assembly_real_dev bash
roslaunch --screen foxglove_bridge foxglove_bridge.launch \
  address:="${FOXGLOVE_ADDRESS:-0.0.0.0}" \
  port:="${FOXGLOVE_PORT:-8765}"
```

在 Foxglove 中连接：

```text
ws://<工控机IP>:8765
```


## 小幅运动示例

libfranka 只读检查通过、确认工作空间安全后，可继续用 apt 版 libfranka 示例做底层运动 baseline：

```bash
generate_joint_position_motion "$ROBOT_IP"
generate_cartesian_pose_motion "$ROBOT_IP"
```

后续再选择 `franka_example_controllers` 中的低风险示例，验证 `controller_manager` 可以加载和启动 ros_control 控制器。

## 注意

- Docker 只负责统一依赖环境，不替代宿主机实时内核。
- 真机测试前需要确认 FCI 已在 Desk 中激活。
- 工控机需要能访问 Franka Control 的 FCI IP。
- 不要再在同一个镜像中额外源码安装 `/usr/local/lib/libfranka.so`，避免和 apt 版 `ros-noetic-libfranka` 混用。
