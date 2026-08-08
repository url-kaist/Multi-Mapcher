FROM ros:humble-ros-base-jammy

ARG DEBIAN_FRONTEND=noninteractive
ARG BUILD_JOBS=2

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      ca-certificates \
      cmake \
      git \
      libeigen3-dev \
      libpcl-dev \
      libtbb-dev \
      libyaml-cpp-dev \
      python3-colcon-common-extensions \
      software-properties-common \
      ros-humble-ament-cmake \
      ros-humble-geometry-msgs \
      ros-humble-launch \
      ros-humble-launch-ros \
      ros-humble-nav-msgs \
      ros-humble-pcl-conversions \
      ros-humble-rclcpp \
      ros-humble-sensor-msgs \
    && add-apt-repository -y ppa:borglab/gtsam-release-4.2 \
    && apt-get update \
    && apt-get install -y --no-install-recommends libgtsam-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/multi_mapcher_ws/src/multi-mapcher
COPY . .

WORKDIR /opt/multi_mapcher_ws
RUN source /opt/ros/humble/setup.bash \
    && colcon build \
      --merge-install \
      --packages-select multi_mapcher \
      --parallel-workers "${BUILD_JOBS}" \
      --event-handlers console_direct+ \
      --cmake-args \
        -DCMAKE_BUILD_TYPE=Release \
        -DMULTI_MAPCHER_BUILD_ROS1=OFF \
        -DMULTI_MAPCHER_BUILD_ROS2=ON \
        -DMULTI_MAPCHER_BUILD_TESTS=ON \
    && source install/setup.bash \
    && colcon test \
      --merge-install \
      --packages-select multi_mapcher \
      --event-handlers console_direct+ \
    && colcon test-result --verbose

COPY docker/ros2/entrypoint.sh /ros_entrypoint_multi_mapcher.sh
RUN chmod +x /ros_entrypoint_multi_mapcher.sh

ENTRYPOINT ["/ros_entrypoint_multi_mapcher.sh"]
CMD ["bash"]
