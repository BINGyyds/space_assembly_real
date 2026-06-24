# Space Assembly Real

本仓库用于 Franka 真机实验的最小开发环境。当前阶段只基于 `libfranka 0.9.2` 做直接控制与测试，Docker 环境为 Ubuntu 20.04 / ROS Noetic。

`ref/` 目录只作为本地参考，默认不提交到远端。当前 Docker 结构参考了旧真机仓库中验证过的工作流，但保留为轻量版本，不安装 `franka_ros` 控制栈。

## 目录

```text
space_assembly_real/
|-- docker/ubuntu-focal/Dockerfile
|-- docker-compose.yml
|-- .env.example
|-- libfranka/      # submodule, fixed at 0.9.2
`-- README.md
```

## 克隆

```bash
git clone --recursive git@github.com:BINGyyds/space_assembly_real.git
```

如果已经克隆过但没有拉 submodule：

```bash
git submodule update --init --recursive
```

## 配置

```bash
cp .env.example .env
```

按工控机和 Franka 控制柜网络修改 `.env`：

```env
ROBOT_IP=172.16.0.2
FRANKA_ROBOT_IP=172.16.0.2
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

## 只读检查

进入容器后先运行 libfranka 官方只读示例：

```bash
echo_robot_state "$ROBOT_IP"
print_joint_poses "$ROBOT_IP"
```

确认与 Franka 之间的通信正常。

## Foxglove 可视化

当前只适配 Foxglove bridge，用来把 ROS topic 暴露给 Foxglove。它不会自动发布 Franka 状态；后续需要再写 `libfranka -> ROS topic` 的状态发布节点。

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

只读检查通过、确认工作空间安全后再运行：

```bash
generate_joint_position_motion "$ROBOT_IP"
generate_cartesian_pose_motion "$ROBOT_IP"
```

## 注意

- Docker 只负责统一依赖环境，不替代宿主机实时内核。
- 真机测试前需要确认 FCI 已在 Desk 中激活。
- 工控机需要能访问 Franka Control 的 FCI IP。
- 当前不引入 `franka_ros` 控制器，后续 ROS1 架构单独开发。
