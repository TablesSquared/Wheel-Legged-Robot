# [cheesecake] ROS 2 Jazzy + Gazebo Harmonic, same ROS version as the Pi
FROM ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
  ros-jazzy-ros-gz ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-rviz2 ros-jazzy-teleop-twist-keyboard ros-jazzy-tf2-ros ros-jazzy-tf2-tools \
  ros-jazzy-robot-state-publisher \
  python3-numpy python3-scipy python3-yaml procps iproute2 mesa-utils libgl1-mesa-dri
