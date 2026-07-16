# Remote SSH 连接工控机进行远程容器开发

本文档说明如何在个人电脑上使用 VS Code 连接远程工控机，并进入工控机上的 Dev Container 进行代码开发、镜像构建、工作区编译和源码查看。

推荐工作流：

```text
个人电脑 VS Code
  -> Remote SSH 连接工控机
    -> 打开工控机上的 space_assembly_real 仓库
      -> Dev Containers 进入工控机 Docker 容器
        -> 在 /home/developer/catkin_ws 中编辑、编译和检查 ROS 工作区
```

这种方式下，个人电脑只负责显示、编辑和远程终端交互；Docker 镜像构建、容器启动和 ROS 工作区编译都发生在工控机上。

Franka 控制脚本、controller 启停和现场可视化只属于工控机现场流程，不属于本文档的远程开发流程。

## 工控机准备

确认工控机可以被 SSH 访问：

```bash
ssh ming@192.168.0.118
```

确认工控机已安装 Docker，并且当前用户可以直接运行 Docker：

```bash
docker version
docker compose version
```

如果出现 `/var/run/docker.sock` 权限错误，需要把当前用户加入 `docker` 组，然后重新登录：

```bash
sudo usermod -aG docker "$USER"
```

在工控机上准备仓库：

```bash
cd /home/lrb/Workspace
git clone <本仓库地址> space_assembly_real
cd /home/lrb/Workspace/space_assembly_real
cp .env.example .env
```

根据实际 Franka Control FCI IP 修改 `.env`：

```env
ROBOT_IP=172.16.1.2
FRANKA_ROBOT_IP=172.16.1.2
FOXGLOVE_ADDRESS=0.0.0.0
FOXGLOVE_PORT=8765
```

确认 `LOCAL_UID` 和 `LOCAL_GID` 与工控机当前用户一致：

```bash
id -u
id -g
```

如果不一致，修改 `.env`：

```env
LOCAL_UID=<id -u 输出>
LOCAL_GID=<id -g 输出>
```

构建镜像：

```bash
docker compose build
```

## 个人电脑准备

个人电脑上的 VS Code 需要安装：

```text
Remote - SSH
Dev Containers
```

个人电脑不需要安装本项目的 Docker 镜像；Dev Containers 会使用远程工控机上的 Docker。

建议在个人电脑的 SSH 配置中加入工控机别名：

```sshconfig
Host franka-ipc
  HostName 192.168.0.118
  User ming
  Port 22
```

然后在个人电脑终端确认可以登录：

```bash
ssh franka-ipc
```

## VS Code 连接流程

在个人电脑 VS Code 中执行：

```text
Ctrl+Shift+P
Remote-SSH: Connect to Host...
```

选择：

```text
franka-ipc
```

连接成功后，在这个远程 VS Code 窗口中打开工控机仓库目录：

```text
/home/lrb/Workspace/space_assembly_real
```

然后执行：

```text
Ctrl+Shift+P
Dev Containers: Rebuild and Reopen in Container
```

VS Code 会读取仓库中的 `.devcontainer/devcontainer.json`，并使用工控机上的 `docker-compose.yml` 启动服务 `dev`。

进入容器后，VS Code 工作目录是：

```text
/home/developer/catkin_ws
```

## 容器内编译

第一次配置工作区或从非 Release 编译切换到 Release 时，在 VS Code 终端中执行：

```bash
cd /home/developer/catkin_ws
catkin config --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
catkin clean -y
catkin build
python3 src/tools/merge_compile_commands.py
source devel/setup.bash
```

之后同一个容器工作区会记住 `catkin config`。日常新开终端后通常只需要：

```bash
cd /home/developer/catkin_ws
catkin build
python3 src/tools/merge_compile_commands.py
source devel/setup.bash
```

Release 编译是 Franka 1 kHz torque control 的真机默认要求。`CMAKE_EXPORT_COMPILE_COMMANDS=ON` 会让各 package build 目录生成 clangd 所需的 `compile_commands.json`。未优化编译可能让 Cartesian impedance 的 Eigen、LDLT 和 pseudo-inverse 计算超过实时周期，触发 `communication_constraints_violation`。

`catkin build` 用于编译 ROS 工作区。`merge_compile_commands.py` 会把各 package 的编译数据库合并到：

```text
/home/developer/catkin_ws/compile_commands.json
```

这样 clangd 才能正确提供跳转、补全和索引。

## 开发侧检查

远程开发阶段可以做不连接 Franka 的静态检查，例如确认 launch 参数和 ROS package 是否可见：

```bash
cd /home/developer/catkin_ws
source devel/setup.bash

rospack find space_assembly_bringup
rospack find space_assembly_control
rospack plugins --attrib=plugin controller_interface | grep space_assembly_control

roslaunch --dump-params space_assembly_bringup control.launch \
  control_mode:=impedance impedance_algorithm:=se3 start_planner:=false
roslaunch --dump-params space_assembly_bringup command.launch mode:=hold_current_tcp
```

## 路径关系

工控机宿主机仓库：

```text
/home/lrb/Workspace/space_assembly_real
```

容器内 ROS 工作区：

```text
/home/developer/catkin_ws
```

当前 Docker Compose 挂载宿主机的 `src/` 和 `tools/`：

```text
宿主机: /home/lrb/Workspace/space_assembly_real/src
容器内: /home/developer/catkin_ws/src

宿主机: /home/lrb/Workspace/space_assembly_real/tools
容器内: /home/developer/catkin_ws/tools
```

因此：

- ROS package 源码和 `tools/` 运行脚本在容器内可以直接编辑。
- `build/`、`devel/`、`logs/` 只存在于容器内部，不污染宿主机仓库。
- README、`.devcontainer/`、`docker-compose.yml` 等其他仓库根目录文件，需要在 Remote SSH 的工控机宿主机窗口中编辑。

## 现场运行边界

Franka 相关运行脚本只在工控机现场终端或工控机容器中执行。这类命令会连接 FCI、加载控制器或启动可视化 bridge，需要现场操作者确认机器人状态、急停和安全空间。远程开发流程只负责把代码、镜像和工作区准备好。

现场运行入口见 [真机运行流程](runtime_workflow.md) 和 [调试与排障](debugging.md)。

## 常见问题

如果 Dev Containers 提示 Docker 权限不足，先在工控机上确认：

```bash
docker ps
```

如果仍然是 Docker socket 权限问题，执行：

```bash
sudo usermod -aG docker "$USER"
```

然后退出 SSH，重新登录工控机。

如果 C++ 跳转或补全不正常，重新生成编译数据库：

```bash
cd /home/developer/catkin_ws
catkin build
python3 src/tools/merge_compile_commands.py
```

必要时在 VS Code 中执行：

```text
Developer: Reload Window
```

如果现场 Foxglove 调试连接不上，在工控机侧检查：

```bash
echo "$FOXGLOVE_ADDRESS"
echo "$FOXGLOVE_PORT"
```

并确认启动 bridge 时绑定到 `0.0.0.0`、端口为 `8765`。若工控机开启防火墙，需要放行该端口。
