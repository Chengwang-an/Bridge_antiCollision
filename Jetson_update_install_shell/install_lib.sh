#!/usr/bin/env bash
# Jetson JP4.6.1 / Ubuntu 18.04 aarch64
# Install cmake git gcc (plus g++/make and build essentials)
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
  curl

info "Version check:"
cmake --version | head -n1
git --version
gcc --version | head -n1
g++ --version | head -n1

info "Done."