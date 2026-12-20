#!/usr/bin/env bash
# Fresh Ubuntu 20.04 amd64. The existing Ubuntu mirrors are left in place.
set -eu
source /etc/os-release
if [[ "$VERSION_CODENAME" != focal || "$(dpkg --print-architecture)" != amd64 ]]; then
  echo "This ROS 1 package set targets Ubuntu 20.04 amd64." >&2; exit 2
fi
if [[ $EUID != 0 ]]; then exec sudo -H bash "$0" "$@"; fi
export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get -y --no-install-recommends install ca-certificates curl gnupg
if ! apt-cache show ros-noetic-ros-base >/dev/null 2>&1; then
  curl --retry 3 -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] ${ROS_MIRROR:-https://mirrors.ustc.edu.cn/ros/ubuntu/} focal main" > /etc/apt/sources.list.d/ros1.list
  apt-get update
fi
apt-get -y --no-install-recommends install \
  build-essential cmake git rsync libarmadillo-dev libeigen3-dev \
  ros-noetic-ros-base ros-noetic-rviz ros-noetic-cv-bridge ros-noetic-pcl-ros \
  ros-noetic-image-transport ros-noetic-tf ros-noetic-tf-conversions \
  ros-noetic-tf2-geometry-msgs ros-noetic-rosbag ros-noetic-topic-tools \
  ros-noetic-mavros-msgs ros-noetic-rosbash \
  python3-numpy python3-scipy python3-matplotlib python3-pil python3-yaml \
  python3-pandas python3-pytest python3-opencv ffmpeg fonts-noto-cjk \
  xvfb xauth x11-apps xdotool imagemagick mesa-utils libgl1-mesa-dri
