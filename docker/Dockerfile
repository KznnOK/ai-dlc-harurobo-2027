FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble \
    IGNITION_VERSION=fortress

# ROS 2 Humble + Gazebo Fortress (Ignition Gazebo 6) の軽量ヘッドレス構成
# デモやGUI系メタパッケージを避け、ros-gz-sim / ros-gz-bridge とテスト基盤のみを導入する
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-ros-gz-sim \
    ros-humble-ros-gz-bridge \
    ros-humble-xacro \
    python3-colcon-common-extensions \
    python3-setuptools \
    python3-pip \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir \
    "pytest>=7.4,<9" \
    "pytest-bdd>=7.0,<9"

# ビルド時に ign gazebo / ign sdf / xacro / colcon / pytest が利用可能であることを検証
RUN /bin/bash -c "source /opt/ros/humble/setup.bash \
    && ign gazebo --versions \
    && ign sdf --versions \
    && xacro --help >/dev/null \
    && colcon --help >/dev/null \
    && pytest --version"

WORKDIR /workspace
