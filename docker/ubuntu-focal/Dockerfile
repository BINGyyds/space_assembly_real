# 避免依赖外部 docker/dockerfile 前端镜像，方便在代理或限流环境下构建。
# 这里固定使用 Ubuntu 20.04（focal），因为 ROS1 Noetic 官方主要面向该版本。
# 项目目标是让 Ubuntu 24 宿主机通过容器继续使用 ROS1 + Franka。
FROM ubuntu:focal

# 避免 apt 安装时弹出交互式提示。
ENV DEBIAN_FRONTEND=noninteractive

# 容器默认时区。
ENV TZ=Asia/Shanghai

# 构建参数：
# USER_ID / GROUP_ID 用于尽量贴近宿主机权限模型；
# ROS_APT_MIRROR 方便在国内环境下更稳定地安装 ROS 包；
# APT_RETRIES / APT_TIMEOUT 用于提升构建阶段的网络容错。
ARG USER_ID=1000
ARG GROUP_ID=1000
ARG ROS_APT_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ros/ubuntu
ARG APT_RETRIES=5
ARG APT_TIMEOUT=30

COPY llvm.sh /tmp/llvm.sh

# 创建非 root 开发用户，避免工作区挂载后生成 root 所属文件。
RUN set -eux; \
    APT_OPTS="-o Acquire::Retries=${APT_RETRIES} -o Acquire::http::Timeout=${APT_TIMEOUT} -o Acquire::https::Timeout=${APT_TIMEOUT}"; \
    apt-get ${APT_OPTS} update; \
    apt-get ${APT_OPTS} install -y sudo; \
    # 如果目标 GID 不存在，则创建 developer 组
    if ! getent group ${GROUP_ID} > /dev/null; then \
        groupadd -g ${GROUP_ID} developer; \
    fi; \
    # 创建 developer 用户，允许使用一个已存在的 UID
    useradd --non-unique --create-home --shell /bin/bash --uid ${USER_ID} --gid ${GROUP_ID} developer; \
    # 添加 sudo 权限
    usermod -aG sudo developer; \
    echo 'developer ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/developer; \
    rm -rf /var/lib/apt/lists/*

# 安装基础开发工具、调试工具、clang 工具链，以及 libfranka 常见系统依赖。
RUN set -eux; \
    APT_OPTS="-o Acquire::Retries=${APT_RETRIES} -o Acquire::http::Timeout=${APT_TIMEOUT} -o Acquire::https::Timeout=${APT_TIMEOUT}"; \
    apt-get ${APT_OPTS} update; \
    apt-get ${APT_OPTS} install -y \
    # 基础构建工具
    build-essential \
    cmake \
    ninja-build \
    pkg-config \
    # 版本控制
    git \
    # 调试和分析工具
    gdb \
    valgrind \
    # 代码质量工具
    # clang-17 \
    # #clangd \
    # clang-format-17 \
    # clang-tidy-17 \
    # 编译缓存
    ccache \
    # 系统工具
    sudo \
    bash-completion \
    # 实用工具
    curl \
    wget \
    vim \
    nano \
    tree \
    htop \
    lsb-release \
    gnupg \
    ca-certificates \
    software-properties-common \
    # libfranka 依赖
    libpoco-dev \
    libeigen3-dev \
    libfmt-dev \
    # X11和OpenGL开发库
    libx11-dev \
    libxrandr-dev \
    libxinerama-dev \
    libxcursor-dev \
    libxi-dev \
    libgl1-mesa-dev \
    libglu1-mesa-dev; \
    bash /tmp/llvm.sh 18; \
    apt-get ${APT_OPTS} install -y \
    clang-format-18 \
    clang-tidy-18; \
    rm -rf /var/lib/apt/lists/*

# 安装 ROS1 Noetic 及常见控制相关组件。
RUN set -eux; \
    APT_OPTS="-o Acquire::Retries=${APT_RETRIES} -o Acquire::http::Timeout=${APT_TIMEOUT} -o Acquire::https::Timeout=${APT_TIMEOUT}"; \
    mkdir -p /etc/apt/keyrings; \
    curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc \
      | gpg --dearmor -o /etc/apt/keyrings/ros-archive-keyring.gpg; \
    echo "deb [signed-by=/etc/apt/keyrings/ros-archive-keyring.gpg] ${ROS_APT_MIRROR} focal main" \
      > /etc/apt/sources.list.d/ros1.list; \
    apt-get ${APT_OPTS} update; \
    apt-get ${APT_OPTS} install -y \
      ros-noetic-desktop-full \
      ros-noetic-combined-robot-hw \
      ros-noetic-ros-control \
      ros-noetic-ros-controllers \
      ros-noetic-joint-trajectory-controller \
      ros-noetic-foxglove-bridge \
      python3-rosdep \
      python3-rosinstall \
      python3-rosinstall-generator \
      python3-wstool \
      python3-catkin-tools \
      python3-vcstool \
      ros-noetic-pinocchio \
      libyaml-cpp-dev; \
    rm -rf /var/lib/apt/lists/*

# 如果后续切换到更高版本 libfranka，可能需要 robotpkg 提供的 pinocchio。
# 这里暂时保留为备选方案，没有默认启用。
# RUN set -eux; \
#     APT_OPTS="-o Acquire::Retries=${APT_RETRIES} -o Acquire::http::Timeout=${APT_TIMEOUT} -o Acquire::https::Timeout=${APT_TIMEOUT}"; \
#     mkdir -p /etc/apt/keyrings; \
#     curl -fsSL http://robotpkg.openrobots.org/packages/debian/robotpkg.asc \
#       | gpg --dearmor -o /etc/apt/keyrings/robotpkg.gpg; \
#     echo "deb [arch=amd64 signed-by=/etc/apt/keyrings/robotpkg.gpg] http://robotpkg.openrobots.org/packages/debian/pub focal robotpkg" \
#       > /etc/apt/sources.list.d/robotpkg.list; \
#     apt-get ${APT_OPTS} update; \
#     apt-get ${APT_OPTS} install -y robotpkg-pinocchio robotpkg-coal

# 单独安装 libfranka 与 franka_ros，和上面的 ROS 基础环境拆开更直观。
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
    ros-noetic-libfranka ros-noetic-franka-ros && \
    rm -rf /var/lib/apt/lists/*

# 手动安装 boost-ext/sml。
# 某些 franka 相关包依赖它，但系统仓库里不一定直接提供可用版本。
RUN git clone https://github.com/boost-ext/sml.git /tmp/sml && \
    cd /tmp/sml && \
    mkdir build && cd build && \
    cmake .. && \
    make install && \
    rm -rf /tmp/sml

# 创建 boost_sml 兼容性软链接，解决 CMake 包名查找差异。
# 这里不改上游源码，而是在系统层做一层适配。
RUN mkdir -p /usr/local/lib/cmake/boost_sml && \
    ln -sf ../sml/smlConfig.cmake /usr/local/lib/cmake/boost_sml/boost_smlConfig.cmake && \
    ln -sf ../sml/smlConfigVersion.cmake /usr/local/lib/cmake/boost_sml/boost_smlConfigVersion.cmake && \
    ln -sf ../sml/smlTargets.cmake /usr/local/lib/cmake/boost_sml/smlTargets.cmake && \
    ln -sf ../sml/smlConfig.cmake /usr/local/lib/cmake/boost_sml/smlConfig.cmake

# 注入 package.xml，让 boost_sml 可以被 catkin 当作系统级包识别。
# 这样无需在工作区 src 中额外放一个垫片包。
RUN mkdir -p /usr/local/share/boost_sml && \
    echo '<?xml version="1.0"?><package format="2"><name>boost_sml</name><version>0.0.1</version><description>System SML</description><maintainer email="none">none</maintainer><license>BSL</license><buildtool_depend>catkin</buildtool_depend></package>' > /usr/local/share/boost_sml/package.xml

# 初始化 rosdep，方便后续在容器内解析 ROS 依赖。
RUN if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then \
      rosdep init; \
    fi

# 开启 ccache，加快重复编译。
ENV PATH=/usr/lib/ccache:$PATH
ENV CCACHE_DIR=/workspace/.ccache

# 如果后续启用 robotpkg 版 pinocchio，可通过这里补充 CMake 搜索路径。
ENV CMAKE_PREFIX_PATH=/opt/openrobots/lib/cmake

# 配置 Git 默认分支名。
RUN git config --global init.defaultBranch main

# 基础工具链自检，尽早暴露镜像构建问题。
RUN gcc --version && \
    g++ --version && \
    cmake --version && \
    clang-18 --version

# 当前项目的 on_orbit 规划链路已经使用仓库内的 C++ TOPPRA 实现，
# 因此这里不再额外安装 Python 版 toppra / scipy，避免网络超时拖慢镜像构建。

RUN ln -sf /usr/bin/clang-18 /usr/bin/clang && \
    ln -sf /usr/bin/clang++-18 /usr/bin/clang++ && \
    ln -sf /usr/bin/clangd-18 /usr/bin/clangd && \
    ln -sf /usr/bin/clang-format-18 /usr/bin/clang-format && \
    ln -sf /usr/bin/clang-tidy-18 /usr/bin/clang-tidy

# 进入容器后默认加载 ROS1 环境。
RUN echo "source /opt/ros/noetic/setup.bash" >> /home/developer/.bashrc


# 工作目录与 docker-compose 挂载路径保持一致。
WORKDIR /workspace

# 默认使用普通用户进入容器。
USER developer

# 默认进入交互式 shell，方便直接在容器内开发和调试。
CMD ["/bin/bash"]
