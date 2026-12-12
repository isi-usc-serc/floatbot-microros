#!/usr/bin/env bash

# Resolve workspace directory regardless of where the script is called from
WS_DIR="$(cd "$(dirname "${BASH_SOURCE}")" && pwd)"

echo "Checking system prerequisites..."
sudo apt-get updatey
sudo apt-get install -y python3-vcstool gcc-arm-none-eabi gdb-multiarch openocd build-essential

echo "Importing external repositories..."
if [ -f "$WS_DIR/dependencies.repos" ]; then
    mkdir -p "$WS_DIR"
    vcs import "$WS_DIR" < "$WS_DIR/dependencies.repos"
fi

echo "Generating micro-ros library"
(
    cd "$WS_DIR/floatbot_microros"
    sudo docker pull "microros/micro_ros_static_library_builder:jazzy"
    sudo docker run -it --rm \
        -v "$(pwd):/project" \
        --env MICROROS_LIBRARY_FOLDER=micro_ros_stm32cubemx_utils/microros_static_library \
        "microros/micro_ros_static_library_builder:jazzy"
)
