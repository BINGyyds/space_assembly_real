# Remote SSH 连接工控机进行容器开发

本文档说明如何在个人电脑上使用 VS Code 连接远程工控机，并进入工控机上的 Dev Container 进行开发、编译和真机调试。

推荐工作流：

```text
个人电脑 VS Code
  -> Remote SSH 连接工控机
    -> 打开工控机上的 space_assembly_real 仓库
      -> Dev Containers 进入工控机 Docker 容器
        -> 在 /home/developer/catkin_ws 中编译和运行 ROS
```

这种方式下，个人电脑只负责显示和编辑；Docker、ROS、编译、Franka FCI 通信都发生在工控机上。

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

进入 Dev Container 后，在 VS Code 终端中执行：

```bash
cd /home/developer/catkin_ws
catkin build
python3 src/tools/merge_compile_commands.py
source devel/setup.bash
```

`catkin build` 用于编译 ROS 工作区。`merge_compile_commands.py` 会把各 package 的编译数据库合并到：

```text
/home/developer/catkin_ws/compile_commands.json
```

这样 clangd 才能正确提供跳转、补全和索引。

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

## 运行真机测试

每个新终端先加载工作区环境：

```bash
cd /home/developer/catkin_ws
source devel/setup.bash
```

无真机时先检查 launch 参数：

```bash
roslaunch space_assembly_bringup se3_cartesian_impedance_control.launch \
  start_franka_control:=false \
  start_controller:=false \
  start_se3_cartesian_impedance_control:=false
```

真机 hold 测试：

```bash
roslaunch space_assembly_bringup se3_cartesian_impedance_control.launch \
  start_franka_control:=true \
  start_controller:=true \
  start_se3_cartesian_impedance_control:=true
```

带 Foxglove bridge 的真机 hold 测试：

```bash
roslaunch space_assembly_bringup se3_cartesian_impedance_control.launch \
  start_franka_control:=true \
  start_controller:=true \
  start_se3_cartesian_impedance_control:=true \
  start_foxglove_bridge:=true
```

也可以使用容器内脚本：

```bash
tools/run_hardware.sh
tools/run_controller.sh
tools/run_se3_cartesian_impedance_control.sh
tools/run_foxglove.sh
```

在个人电脑 Foxglove 中连接：

```text
ws://<工控机IP>:8765
```

推荐观察：

```text
/space_assembly/se3/reference
/space_assembly/se3/status
/franka_state_controller/franka_states
/joint_states
/tf
/tf_static
```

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

如果 Foxglove 连接不上，检查：

```bash
echo "$FOXGLOVE_ADDRESS"
echo "$FOXGLOVE_PORT"
```

并确认启动 bridge 时绑定到 `0.0.0.0`，个人电脑能访问工控机的 `8765` 端口。若工控机开启防火墙，需要放行该端口。
