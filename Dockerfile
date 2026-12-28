# Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress for the AGIBOT D1 Max.
FROM osrf/ros:humble-desktop

RUN apt-get update && apt-get install -y --no-install-recommends \
      git nano mesa-utils x11-utils python3-numpy python3-colcon-common-extensions \
      ros-humble-ros-gz ros-humble-joint-state-publisher \
      ros-humble-slam-toolbox ros-humble-navigation2 ros-humble-nav2-bringup \
      ros-humble-rmw-zenoh-cpp \
  && rm -rf /var/lib/apt/lists/*

# Same user and group number as on the laptop, so saved maps belong to you.
ARG UID=1000
ARG GID=1000
RUN groupadd -o -g "$GID" robot && useradd -o -m -u "$UID" -g "$GID" -s /bin/bash robot
RUN printf '%s\n' 'source /opt/ros/humble/setup.bash' \
      '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /home/robot/.bashrc

USER robot
WORKDIR /ws
