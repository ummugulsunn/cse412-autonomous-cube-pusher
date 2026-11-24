#!/usr/bin/env bash
# =============================================================
# CSE412 Robotics - ROS 2 Jazzy + Gazebo Harmonic setup
# Run inside Ubuntu 24.04 (Noble):   bash setup_ros2_jazzy.sh
# =============================================================
set -e

echo "==> 1/5 Basic tools"
sudo apt update
sudo apt install -y software-properties-common curl git locales
sudo add-apt-repository -y universe
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

echo "==> 2/5 ROS 2 apt repository"
ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F '"tag_name"' | awk -F'"' '{print $4}')
CODENAME=$(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${CODENAME}_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update
sudo apt upgrade -y

echo "==> 3/5 ROS 2 Jazzy desktop + dev tools"
sudo apt install -y ros-jazzy-desktop ros-dev-tools

echo "==> 4/5 Project packages (Gazebo Harmonic, SLAM Toolbox, Nav2, vision)"
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-cv-bridge python3-opencv

echo "==> 5/5 Shell setup"
grep -q "/opt/ros/jazzy/setup.bash" ~/.bashrc || echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc

source /opt/ros/jazzy/setup.bash
echo
echo "ROS distro : $ROS_DISTRO"
gz sim --version | head -1 || true
echo "DONE. Close this terminal and open a new one."
