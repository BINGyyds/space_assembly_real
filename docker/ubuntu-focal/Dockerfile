# Python for PCF/RAC is built into the image at a private prefix.
# The default ROS image and its system Python 3.8 remain unchanged.
ARG ROS_BASE_IMAGE=ros:noetic-ros-base-focal
FROM ${ROS_BASE_IMAGE} AS contact-field-build
ARG APT_RETRIES=5
ARG APT_TIMEOUT=30
ARG UBUNTU_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ubuntu
ENV DEBIAN_FRONTEND=noninteractive
RUN set -eux; \
    sed -E -i "s#https?://(archive\.ubuntu\.com/ubuntu|security\.ubuntu\.com/ubuntu)#${UBUNTU_MIRROR}#g" /etc/apt/sources.list; \
    apt-get -o Acquire::ForceIPv4=true -o Acquire::https::Timeout=${APT_TIMEOUT} -o Acquire::Retries=${APT_RETRIES} -o Acquire::http::Timeout=${APT_TIMEOUT} update; \
    apt-get -o Acquire::ForceIPv4=true -o Acquire::https::Timeout=${APT_TIMEOUT} -o Acquire::Retries=${APT_RETRIES} -o Acquire::http::Timeout=${APT_TIMEOUT} install -y --no-install-recommends \
      build-essential ca-certificates curl xz-utils \
      libbz2-dev libffi-dev libgdbm-dev liblzma-dev libncursesw5-dev \
      libreadline-dev libsqlite3-dev libssl-dev uuid-dev zlib1g-dev; \
    rm -rf /var/lib/apt/lists/*
# Source and checksum: https://www.python.org/downloads/release/python-31020/
RUN set -eux; \
    curl --fail --location --retry 5 --connect-timeout 30 \
      https://www.python.org/ftp/python/3.10.20/Python-3.10.20.tar.xz -o /tmp/python.tar.xz; \
    echo 'de6517421601e39a9a3bc3e1bc4c7b2f239297423ee05e282598c83ec0647505  /tmp/python.tar.xz' | sha256sum -c -; \
    mkdir /tmp/python-src; \
    tar -xJf /tmp/python.tar.xz -C /tmp/python-src --strip-components=1; \
    cd /tmp/python-src; \
    ./configure --prefix=/opt/contact_field_env --with-ensurepip=install; \
    make -j4; \
    make install; \
    ln -s python3 /opt/contact_field_env/bin/python; \
    rm -rf /tmp/python-src /tmp/python.tar.xz

# Keep Python cached when dependency downloads need to be retried.
COPY docker/ubuntu-focal/contact-field-requirements.txt /tmp/contact-field-requirements.txt
ARG CONTACT_FIELD_PIP_INDEX_URL=https://pypi.tuna.tsinghua.edu.cn/simple
RUN /opt/contact_field_env/bin/python -m pip --disable-pip-version-check install \
      --no-cache-dir --only-binary=:all: \
      --index-url "${CONTACT_FIELD_PIP_INDEX_URL}" \
      --retries 5 --timeout 60 -r /tmp/contact-field-requirements.txt

# 这里固定使用 Ubuntu 20.04 / ROS Noetic 环境。
# 使用 ROS apt 版 libfranka/franka_ros，和旧真机仓库验证过的版本组合保持一致。
FROM ${ROS_BASE_IMAGE}

# 避免 apt 安装时弹出交互式提示。
ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=Asia/Shanghai
ENV LANG=C.UTF-8
ENV LC_ALL=C.UTF-8

# 默认 Franka Control FCI IP，可在 docker-compose/.env 中覆盖。
ENV ROBOT_IP=172.16.1.2
ENV FRANKA_ROBOT_IP=172.16.1.2

# USER_ID / GROUP_ID 用于对齐宿主机用户，避免挂载目录生成 root 文件。
# APT_RETRIES / APT_TIMEOUT 用于提高工控机网络不稳定时的构建成功率。
ARG USER_ID=1000
ARG GROUP_ID=1000
ARG APT_RETRIES=5
ARG APT_TIMEOUT=30
ARG UBUNTU_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ubuntu
ARG ROS_LIBFRANKA_VERSION=0.9.2-1focal.20250426.004608
ARG ROS_FRANKA_CONTROL_VERSION=0.10.1-1focal.20250521.012537
ARG ROS_FRANKA_DESCRIPTION_VERSION=0.10.1-1focal.20250519.234307
ARG ROS_FRANKA_EXAMPLE_CONTROLLERS_VERSION=0.10.1-1focal.20250521.013021
ARG ROS_FRANKA_GAZEBO_VERSION=0.10.1-1focal.20250521.013929
ARG ROS_FRANKA_GRIPPER_VERSION=0.10.1-1focal.20250520.000301
ARG ROS_FRANKA_HW_VERSION=0.10.1-1focal.20250520.000357
ARG ROS_FRANKA_MSGS_VERSION=0.10.1-1focal.20250426.013424
ARG ROS_FRANKA_ROS_VERSION=0.10.1-1focal.20250521.015020
ARG ROS_FRANKA_VISUALIZATION_VERSION=0.10.1-1focal.20250519.235403

# 安装基础开发工具、调试工具、ROS control 组件，以及 apt 版 libfranka/franka_ros。
RUN set -eux; \
    sed -E -i "s#https?://(archive\.ubuntu\.com/ubuntu|security\.ubuntu\.com/ubuntu)#${UBUNTU_MIRROR}#g" /etc/apt/sources.list; \
    APT_OPTS="-o Acquire::Retries=${APT_RETRIES} -o Acquire::http::Timeout=${APT_TIMEOUT} -o Acquire::https::Timeout=${APT_TIMEOUT}"; \
    apt-get ${APT_OPTS} update; \
    apt-get ${APT_OPTS} install -y --no-install-recommends \
      bash-completion \
      build-essential \
      ca-certificates \
      ccache \
      clang-format \
      clangd \
      cmake \
      curl \
      gdb \
      git \
      gnupg \
      htop \
      iputils-ping \
      libeigen3-dev \
      libfmt-dev \
      libjsoncpp-dev \
      libpoco-dev \
      libssl-dev \
      libyaml-cpp-dev \
      lsb-release \
      nano \
      net-tools \
      ninja-build \
      pkg-config \
      python3-catkin-tools \
      ros-noetic-catkin \
      ros-noetic-controller-interface \
      ros-noetic-controller-manager \
      ros-noetic-franka-control=${ROS_FRANKA_CONTROL_VERSION} \
      ros-noetic-franka-description=${ROS_FRANKA_DESCRIPTION_VERSION} \
      ros-noetic-franka-example-controllers=${ROS_FRANKA_EXAMPLE_CONTROLLERS_VERSION} \
      ros-noetic-franka-gazebo=${ROS_FRANKA_GAZEBO_VERSION} \
      ros-noetic-franka-gripper=${ROS_FRANKA_GRIPPER_VERSION} \
      ros-noetic-franka-hw=${ROS_FRANKA_HW_VERSION} \
      ros-noetic-franka-msgs=${ROS_FRANKA_MSGS_VERSION} \
      ros-noetic-franka-ros=${ROS_FRANKA_ROS_VERSION} \
      ros-noetic-franka-visualization=${ROS_FRANKA_VISUALIZATION_VERSION} \
      ros-noetic-hardware-interface \
      ros-noetic-joint-state-publisher \
      ros-noetic-joint-trajectory-controller \
      ros-noetic-libfranka=${ROS_LIBFRANKA_VERSION} \
      ros-noetic-realtime-tools \
      ros-noetic-robot-state-publisher \
      ros-noetic-ros-control \
      ros-noetic-ros-controllers \
      ros-noetic-foxglove-bridge \
      ros-noetic-tf \
      ros-noetic-xacro \
      software-properties-common \
      sudo \
      tree \
      valgrind \
      vim \
      wget \
      zlib1g-dev; \
    rm -rf /var/lib/apt/lists/*; \
    if ! getent group "${GROUP_ID}" >/dev/null; then \
      groupadd -g "${GROUP_ID}" developer; \
    fi; \
    useradd --non-unique --create-home --shell /bin/bash --uid "${USER_ID}" --gid "${GROUP_ID}" developer; \
    usermod -aG sudo developer; \
    echo 'developer ALL=(ALL) NOPASSWD:ALL' >/etc/sudoers.d/developer; \
    chmod 0440 /etc/sudoers.d/developer

# PCF/RAC runtime; keep /usr/bin/python3 and the global PATH for ROS/catkin.
RUN set -eux; \
    sed -E -i "s#https?://(archive\.ubuntu\.com/ubuntu|security\.ubuntu\.com/ubuntu)#${UBUNTU_MIRROR}#g" /etc/apt/sources.list; \
    apt-get -o Acquire::ForceIPv4=true -o Acquire::https::Timeout=${APT_TIMEOUT} -o Acquire::Retries=${APT_RETRIES} -o Acquire::http::Timeout=${APT_TIMEOUT} update; \
    apt-get -o Acquire::ForceIPv4=true -o Acquire::https::Timeout=${APT_TIMEOUT} -o Acquire::Retries=${APT_RETRIES} -o Acquire::http::Timeout=${APT_TIMEOUT} install -y --no-install-recommends \
      libbz2-1.0 libffi7 libgdbm6 libgdbm-compat4 liblzma5 libncursesw6 \
      libreadline8 libsqlite3-0 libssl1.1 libuuid1 zlib1g libgomp1; \
    rm -rf /var/lib/apt/lists/*
COPY --from=contact-field-build /opt/contact_field_env /opt/contact_field_env
ENV CONTACT_FIELD_PYTHON=/opt/contact_field_env/bin/python
RUN /opt/contact_field_env/bin/python -c "import sys, ssl, sqlite3, bz2, lzma, ctypes, numpy, scipy, yaml, rospkg, catkin_pkg; assert sys.version_info[:3] == (3,10,20); assert numpy.__version__ == '2.2.6'; assert scipy.__version__ == '1.15.2'" \
    && /bin/bash -c 'source /opt/ros/noetic/setup.bash && /opt/contact_field_env/bin/python -c "import rospy, genpy, rosgraph"' \
    && /usr/bin/python3 -c "import sys; assert sys.version_info[:2] == (3,8)"

# 开启 ccache，加快后续在容器内重复编译。
ENV PATH=/usr/lib/ccache:$PATH
ENV CCACHE_DIR=/home/developer/.ccache

# 进入容器后默认加载 ROS Noetic 环境，方便后续扩展 ROS1 工具链。
RUN mkdir -p /home/developer/catkin_ws/src /home/developer/.ccache \
    && chown -R developer:$(id -gn developer) /home/developer/catkin_ws /home/developer/.ccache \
    && echo "source /opt/ros/noetic/setup.bash" >> /home/developer/.bashrc \
    && chown developer:$(id -gn developer) /home/developer/.bashrc

WORKDIR /home/developer/catkin_ws
USER developer
CMD ["/bin/bash"]
