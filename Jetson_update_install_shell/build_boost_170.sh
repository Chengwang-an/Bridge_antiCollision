#!/bin/bash
set -e

PREFIX="$HOME/local/boost-1.70.0"
SRC_DIR="$HOME/local/src"

echo "==> Install build dependencies"
sudo apt update
sudo apt install -y build-essential libbz2-dev libz-dev

echo "==> Prepare source dir"
mkdir -p "$SRC_DIR"
cd "$SRC_DIR"

echo "==> Download boost 1.70.0"
wget -nc wget https://sourceforge.net/projects/boost/files/boost/1.70.0/boost_1_70_0.tar.gz/download -O boost_1_70_0.tar.gz
tar -xf boost_1_70_0.tar.gz
cd boost_1_70_0

echo "==> Bootstrap"
./bootstrap.sh --prefix="$PREFIX"

echo "==> Build & install (release, shared, multi-thread, only system)"
./b2 install \
  --with-system \
  --threading=multi \
  --variant=release \
  link=shared

echo "==> Done"
echo "Boost install to: $PREFIX"
echo "Include: $PREFIX/include"
echo "Lib:     $PREFIX/lib"