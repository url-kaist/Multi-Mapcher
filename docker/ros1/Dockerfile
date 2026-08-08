FROM ros:noetic-ros-base-focal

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
      software-properties-common \
      ros-noetic-catkin \
      ros-noetic-geometry-msgs \
      ros-noetic-nav-msgs \
      ros-noetic-pcl-conversions \
      ros-noetic-roscpp \
      ros-noetic-sensor-msgs \
    && add-apt-repository -y ppa:borglab/gtsam-release-4.2 \
    && apt-get update \
    && apt-get install -y --no-install-recommends libgtsam-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/multi_mapcher_ws/src/multi-mapcher
COPY . .

WORKDIR /opt/multi_mapcher_ws
RUN source /opt/ros/noetic/setup.bash \
    && catkin_make \
      -DCMAKE_BUILD_TYPE=Release \
      -DMULTI_MAPCHER_BUILD_ROS1=ON \
      -DMULTI_MAPCHER_BUILD_ROS2=OFF \
      -DMULTI_MAPCHER_BUILD_TESTS=ON \
      -j"${BUILD_JOBS}" \
    && cd build \
    && ctest --output-on-failure

COPY docker/ros1/entrypoint.sh /ros_entrypoint_multi_mapcher.sh
RUN chmod +x /ros_entrypoint_multi_mapcher.sh

ENTRYPOINT ["/ros_entrypoint_multi_mapcher.sh"]
CMD ["bash"]
