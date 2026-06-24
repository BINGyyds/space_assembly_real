# 这里固定使用 Ubuntu 20.04 / ROS Noetic 环境。
# 当前阶段只做 libfranka 0.9.2 直接控制，不安装 franka_ros，避免 Franka 版本混用。
FROM ros:noetic-ros-base-focal

# 避免 apt 安装时弹出交互式提示。
ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=Asia/Shanghai

# 默认 Franka Control FCI IP，可在 docker-compose/.env 中覆盖。
ENV ROBOT_IP=172.16.0.2
ENV FRANKA_ROBOT_IP=172.16.0.2

# USER_ID / GROUP_ID 用于对齐宿主机用户，避免挂载目录生成 root 文件。
# APT_RETRIES / APT_TIMEOUT 用于提高工控机网络不稳定时的构建成功率。
ARG USER_ID=1000
ARG GROUP_ID=1000
ARG APT_RETRIES=5
ARG APT_TIMEOUT=30

# 安装基础开发工具、调试工具、ROS control 头文件和 libfranka 源码构建依赖。
RUN set -eux; \
    APT_OPTS="-o Acquire::Retries=${APT_RETRIES} -o Acquire::http::Timeout=${APT_TIMEOUT} -o Acquire::https::Timeout=${APT_TIMEOUT}"; \
    apt-get ${APT_OPTS} update; \
    apt-get ${APT_OPTS} install -y --no-install-recommends \
      bash-completion \
      build-essential \
      ca-certificates \
      ccache \
      cmake \
      curl \
      gdb \
      git \
      gnupg \
      htop \
      iputils-ping \
      libeigen3-dev \
      libfmt-dev \
      libpoco-dev \
      lsb-release \
      nano \
      net-tools \
      ninja-build \
      pkg-config \
      python3-catkin-tools \
      ros-noetic-catkin \
      ros-noetic-controller-interface \
      ros-noetic-controller-manager \
      ros-noetic-hardware-interface \
      ros-noetic-realtime-tools \
      ros-noetic-ros-control \
      ros-noetic-foxglove-bridge \
      software-properties-common \
      sudo \
      tree \
      valgrind \
      vim \
      wget \
    && rm -rf /var/lib/apt/lists/*; \
    if ! getent group "${GROUP_ID}" >/dev/null; then \
      groupadd -g "${GROUP_ID}" developer; \
    fi; \
    useradd --non-unique --create-home --shell /bin/bash --uid "${USER_ID}" --gid "${GROUP_ID}" developer; \
    usermod -aG sudo developer; \
    echo 'developer ALL=(ALL) NOPASSWD:ALL' >/etc/sudoers.d/developer; \
    chmod 0440 /etc/sudoers.d/developer

# 使用仓库 submodule 中固定的 libfranka 0.9.2 源码构建并安装官方示例。
COPY libfranka /opt/libfranka-src

RUN set -eux; \
    test -f /opt/libfranka-src/common/CMakeLists.txt; \
    cmake -S /opt/libfranka-src -B /opt/libfranka-build \
      -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_TESTS=OFF \
      -DBUILD_EXAMPLES=ON; \
    cmake --build /opt/libfranka-build -j$(nproc); \
    cmake --install /opt/libfranka-build; \
    echo "/usr/local/lib" >/etc/ld.so.conf.d/libfranka.conf; \
    ldconfig; \
    rm -rf /opt/libfranka-build

# 开启 ccache，加快后续在容器内重复编译。
ENV PATH=/usr/lib/ccache:$PATH
ENV CCACHE_DIR=/workspace/space_assembly_real/.ccache

# 进入容器后默认加载 ROS Noetic 环境，方便后续扩展 ROS1 工具链。
RUN echo "source /opt/ros/noetic/setup.bash" >> /home/developer/.bashrc \
    && chown developer:$(id -gn developer) /home/developer/.bashrc

WORKDIR /workspace/space_assembly_real
USER developer
CMD ["/bin/bash"]
