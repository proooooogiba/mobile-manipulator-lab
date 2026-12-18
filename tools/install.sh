#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /etc/os-release
if [[ $VERSION_CODENAME != jammy || $(dpkg --print-architecture) != amd64 ]]; then
    echo "Нужна Ubuntu 22.04 amd64 с пакетами ROS 2 Humble для Gazebo Harmonic." >&2
    exit 1
fi
mkdir -p .deps
cd .deps
touch COLCON_IGNORE
fetch() {
    curl --retry 4 -fsSL "$1" -o "$2"
    echo "$3  $2" | sha256sum -c -
}

if ! dpkg -s ros2-apt-source >/dev/null 2>&1 && [[ ! -e /etc/apt/sources.list.d/ros2.list ]]; then
    fetch https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.jammy_all.deb \
        ros-source.deb 110b9a462d55252decb8b7c816f61c2ba0d9890ce5fb93ac504e97cae5860d76
    sudo dpkg -i ros-source.deb
fi
if ! grep -qs 'packages.osrfoundation.org/gazebo/ubuntu-stable' /etc/apt/sources.list.d/*; then
    fetch https://packages.osrfoundation.org/gazebo.gpg gazebo.gpg \
        15d0300460e0c9c0efb21fa9770c0bf228988a07d71c4fac985c2161954a25a4
    sudo install -m 644 gazebo.gpg /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
    echo "deb [arch=amd64 signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" |
        sudo tee /etc/apt/sources.list.d/gazebo-stable.list
fi
sudo apt-get -o Acquire::Retries=4 update
sudo apt-get --no-remove --no-install-recommends -o Acquire::Retries=4 install -y \
    build-essential cmake git python3-venv python3-colcon-common-extensions python3-pexpect \
    python3-pytest python3-numpy ros-humble-ament-cmake-pytest ros-humble-tf2-ros-py ros-humble-ros-base ros-humble-xacro ros-humble-rviz2 \
    ros-humble-robot-state-publisher ros-humble-ros-gzharmonic-bridge ros-humble-ros-gzharmonic-sim \
    gz-harmonic rapidjson-dev

python3 -m venv mav
mav/bin/pip install future==1.0.0 'numpy<2' pymavlink==2.4.50 MAVProxy==1.8.71
fetch https://firmware.ardupilot.org/Rover/stable-4.7.3/SITL_x86_64_linux_gnu/ardurover \
    ardurover dd30abdc809bc37fcf4f7319afe44f7b1e4ccb6019193e1914fcf9bd72d19ebc
chmod +x ardurover

rev=f116b03552d05c8d0b0bed5ed67033a1183121d1
git init -q ardupilot_gazebo
git -C ardupilot_gazebo fetch -q --depth 1 https://github.com/ArduPilot/ardupilot_gazebo.git "$rev"
git -C ardupilot_gazebo checkout -q --detach "$rev"
cp ../tools/rover.cmake ardupilot_gazebo/CMakeLists.txt
GZ_VERSION=harmonic cmake -S ardupilot_gazebo -B plugin -DCMAKE_BUILD_TYPE=Release
cmake --build plugin --target ArduPilotPlugin -j 2
./ardurover --help
mav/bin/mavproxy.py --version
