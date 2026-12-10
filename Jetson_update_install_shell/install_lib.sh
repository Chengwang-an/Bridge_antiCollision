#!/usr/bin/env bash
# Jetson JP4.6.1 / Ubuntu 18.04 aarch64
# ROS Melodic + PCL 编译依赖安装脚本
# Usage: sudo bash install_ros1_melodic_pcl.sh

set -eu

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

info()  { echo -e "${GREEN}[INFO]${NC} $*"; }
warn()  { echo -e "${YELLOW}[WARN]${NC} $*"; }
error() { echo -e "${RED}[ERROR]${NC} $*" >&2; }

if [ "$EUID" -ne 0 ]; then
    error "Please run as root: sudo bash $0"
    exit 1
fi

# ---------------------------------------------------------------------------
# Config
# ---------------------------------------------------------------------------
ROS_DISTRO="melodic"

info "Updating package index..."
apt-get update -y

info "Adding ROS Melodic apt source..."
sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
apt-key adv --keyserver 'hkp://keyserver.ubuntu.com:80' --recv-key C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654

info "Installing base build tools + utilities..."
DEBIAN_FRONTEND=noninteractive apt-get install -y \
    cmake \
    git \
    gcc \
    g++ \
    make \
    build-essential \
    pkg-config \
    wget \
    curl \
    ptpd \
    redis-server \
    redis-tools \
    lsb-release

info "Install ROS Melodic base + perception / pcl 前置依赖..."
DEBIAN_FRONTEND=noninteractive apt-get install -y \
    ros-melodic-ros-desktop-full \
    ros-melodic-perception \
    libpcl-dev \
    libeigen3-dev \
    libflann-dev \
    libvtk6-dev \
    libboost-all-dev \
    python-rosdep \
    python-rosinstall \
    python-rosinstall-generator \
    python-wstool \
    python-catkin-tools

info "Initialize rosdep..."
rosdep init || true
sudo mkdir -p /etc/ros/rosdep/sources.list.d
sudo rm -f /etc/ros/rosdep/sources.list.d/20-default.list
sudo curl -o /etc/ros/rosdep/sources.list.d/20-default.list https://mirrors.tuna.tsinghua.edu.cn/github-raw/ros/rosdistro/master/rosdep/sources.list.d/20-default.list
echo 'export ROSDISTRO_INDEX_URL=https://mirrors.tuna.tsinghua.edu.cn/rosdistro/index-v4.yaml' >> ~/.bashrc
source ~/.bashrc
rosdep update

info "Version check:"
cmake --version | head -n1
git --version
gcc --version | head -n1
g++ --version | head -n1
echo "ROS packages:"
dpkg -l | grep ros-melodic | head -n 10



info "Adding ROS env to nvidia user .bashrc"
ROS_LINE="source /opt/ros/melodic/setup.bash"
USER_BASH="/home/nvidia/.bashrc"
if ! grep -qxF "$ROS_LINE" "$USER_BASH"; then
    echo "$ROS_LINE" >> "$USER_BASH"
fi

