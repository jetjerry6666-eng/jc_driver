#!/bin/bash
cd "$(dirname "$0")"

BUILD_DIR=out/build
INSTALL_DIR=out/install
LOG_DIR=out/log

source /opt/ros/humble/setup.bash

echo "BUILD_DIR=$BUILD_DIR"
echo "INSTALL_DIR=$INSTALL_DIR"
echo "LOG_DIR=$LOG_DIR"

colcon --log-base "$LOG_DIR" \
    build --build-base "$BUILD_DIR" --install-base "$INSTALL_DIR
