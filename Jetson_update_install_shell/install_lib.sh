#!/usr/bin/env bash
# Jetson JP4.6.1 / Ubuntu 18.04 aarch64
# Install cmake git gcc (plus g++/make and build essentials)
# and optionally set up Docker + the ROS 2 Foxy container.
# Usage: sudo bash install_tools.sh

set -eu

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; NC='\033[0m'
info()  { echo -e "${GREEN}[INFO]${NC} $*"; }
warn()  { echo -e "${YELLOW}[WARN]${NC} $*"; }
error() { echo -e "${RED}[ERROR]${NC} $*" >&2; }

if [ "$EUID" -ne 0 ]; then
  error "Please run as root: sudo bash $0"
  exit 1
fi

# ---------------------------------------------------------------------------
# Config (edit these to match your setup)
# ---------------------------------------------------------------------------
ROS_IMAGE="dustynv/ros:foxy-ros-base-l4t-r32.6.1"
CONTAINER_NAME="foxy_dev"
HOST_WS="/home/nvidia/project"
CONTAINER_WS="/workspace"

info "Updating package index (no upgrade)..."
apt-get update -y

info "Installing cmake / git / gcc and build dependencies..."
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
  redis-tools

info "Version check:"
cmake --version | head -n1
git --version
gcc --version | head -n1
g++ --version | head -n1

# ===========================================================================
# Optional: Docker + ROS 2 Foxy container
# ===========================================================================
read -r -p "Set up Docker and create the ROS 2 Foxy container? [Y/n] " docker_ans
if [[ ! "$docker_ans" =~ ^[Nn]$ ]]; then

  # ---------- 1. Docker engine ----------
  if ! command -v docker >/dev/null 2>&1; then
    info "Docker not found. Installing docker.io from apt..."
    DEBIAN_FRONTEND=noninteractive apt-get install -y docker.io
    systemctl enable docker
    systemctl start docker
  else
    info "Docker already installed: $(docker --version)"
  fi

  # Add the real invoking user to the docker group (avoid sudo every time).
  REAL_USER="${SUDO_USER:-$USER}"
  if id "$REAL_USER" >/dev/null 2>&1 && ! id -nG "$REAL_USER" | grep -qw docker; then
    usermod -aG docker "$REAL_USER"
    warn "Added '$REAL_USER' to the docker group. Log out and log back in (or run: newgrp docker) for it to take effect."
  fi


  # ---------- 2. Pull the ROS 2 Foxy image ----------
  info "Pulling image: $ROS_IMAGE"
  if docker image inspect "$ROS_IMAGE" >/dev/null 2>&1; then
    info "Image already present, skipping pull."
  else
    docker pull "$ROS_IMAGE"
  fi

  # ---------- 3. Host workspace ----------
  # Only ensure the single project directory exists; do NOT create any subfolder.
  if [ ! -d "$HOST_WS" ]; then
    info "Creating host directory: $HOST_WS"
    mkdir -p "$HOST_WS"
  else
    info "Host directory already exists: $HOST_WS (left untouched)"
  fi

  # ---------- 4. Create / start the fixed container ----------
  if docker ps -a --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
    info "Container '$CONTAINER_NAME' already exists. Starting it..."
    docker start "$CONTAINER_NAME"
  else
    info "Creating container '$CONTAINER_NAME' (host network, nvidia runtime, mounted $HOST_WS -> $CONTAINER_WS)..."
    docker run -d --name "$CONTAINER_NAME" \
      --net=host \
      --runtime nvidia \
      --privileged \
      --ipc=host \
      --shm-size=2g \
      -v "$HOST_WS:$CONTAINER_WS" \
      -w "$CONTAINER_WS" \
      "$ROS_IMAGE" \
      sleep infinity
  fi

  
  echo
  info "Done. Daily usage:"
  info "  Enter container : sudo docker exec -it $CONTAINER_NAME bash"
  info "  Start/stop      : sudo docker start $CONTAINER_NAME / sudo docker stop $CONTAINER_NAME"
  info "  Inside container: cd $CONTAINER_WS && source install/setup.bash && colcon build --symlink-install"
else
  info "Skipping Docker / ROS 2 container setup."
fi

info "All done."