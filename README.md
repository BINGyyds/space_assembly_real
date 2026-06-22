# Franka ROS1 Docker Environment (On-Orbit 架构 2.0)

这个仓库用于在 Ubuntu 24 宿主机上，通过 Docker 容器提供 Ubuntu 20.04 + ROS1 Noetic + Franka 的开发与运行环境。当前代码库围绕 on-orbit 架构 2.0 组织，主链路覆盖：

- `PlannerCommand` 统一命令入口
- `decoupled / se3` 规划后端
- supervisor 模式切换与轨迹转发
- `imp / hqp` 两套控制器
- 真机 / Gazebo 复用同一上层栈

## 文档入口

详细文档已整理在仓库的 `docs/` 目录中，GitHub 上可直接阅读。建议从这里开始：

- [GitHub 文档目录](docs/)
- [GitHub 文档首页](docs/index.md)
- [文档首页](docs/index.md)
- [快速开始](docs/quickstart.md)
- [架构总览](docs/architecture.md)
- [模块说明](docs/packages.md)
- [运行与命令](docs/commands.md)
- [绘图与后处理](docs/plotting.md)
- [模式与状态映射](docs/mode-and-status.md)
- [观测与日志](docs/observability.md)

如果在毕业论文中引用仓库，推荐直接给出：

- 仓库主页：`https://github.com/ming751/franka_experiment_ming`
- 文档目录：`https://github.com/ming751/franka_experiment_ming/tree/main/docs`

## 最短启动路径

复制环境变量模板：

```bash
cp .env.example .env
```

启动容器并进入：

```bash
docker compose up --build -d
docker exec -it ros1-franka bash
```

在容器内编译：

```bash
source /opt/ros/noetic/setup.bash
cd /workspace
catkin_make
source /workspace/devel/setup.bash
```

启动手动实验主入口：

```bash
roslaunch on_orbit_bringup manual_experiment.launch
```

另一个终端发送规划命令：

```bash
rosrun on_orbit_apps planner_demo.py \
  _planner_id:=se3 \
  _target_type:=absolute \
  _use_waypoints:=false \
  _target_position:=[0.50,0.20,0.30] \
  _target_orientation:=[0.0,0.0,0.0,1.0]
```

## 生成文档站

安装依赖：

```bash
python3 -m pip install -r requirements-docs.txt
```

本地预览：

```bash
mkdocs serve
```

静态构建：

```bash
mkdocs build --strict
```
