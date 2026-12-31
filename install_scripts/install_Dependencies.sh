#!/bin/bash

# These system-wide upgrades also affect packages outside the ROS workspace.
sudo apt-get update
sudo apt-get upgrade

# Build tools and desktop dependencies.
sudo apt-get -y install curl wget build-essential cmake dkms \
    git autoconf automake autotools-dev gdb libglib2.0-dev libgtk2.0-dev \
    libusb-dev libusb-1.0-0-dev freeglut3-dev libboost-dev libgsl-dev \
    net-tools doxygen

wget -q https://packages.microsoft.com/keys/microsoft.asc -O- | sudo apt-key add -
sudo add-apt-repository -y "deb [arch=amd64] https://packages.microsoft.com/repos/vscode stable main"
sudo apt-get update
sudo apt install -y code

# Qt bindings for the control station and pyuic5 for the interface layout.
sudo apt-get -y install python3-pyqt5
sudo apt -y install pyqt5-dev-tools

sudo pip install future
sudo pip install modern_robotics

# RealSense SDK packages for the L515.
sudo mkdir -p /etc/apt/keyrings
curl -sSf https://librealsense.intel.com/Debian/librealsense.pgp | sudo tee /etc/apt/keyrings/librealsense.pgp > /dev/null
sudo apt-get -y install apt-transport-https
echo "deb [signed-by=/etc/apt/keyrings/librealsense.pgp] https://librealsense.intel.com/Debian/apt-repo `lsb_release -cs` main" | \
sudo tee /etc/apt/sources.list.d/librealsense.list
sudo apt-get update
# Keep the SDK and ROS wrapper on the versions used at the lab station.
sudo apt-get -y --allow-downgrades install librealsense2=2.54.2-* librealsense2-dkms librealsense2-utils=2.54.2-* \
                librealsense2-dev=2.54.2-* librealsense2-dbg=2.54.2-* librealsense2-gl=2.54.2-*
# Check the package holds with apt-mark showhold.
sudo apt-mark hold librealsense2 librealsense2-dkms librealsense2-utils \
                   librealsense2-dev librealsense2-dbg librealsense2-gl

# ROS 2 Humble and the AprilTag node.
sudo apt -y install software-properties-common
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
     http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
     | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt upgrade
sudo apt -y install ros-humble-desktop
sudo apt -y install ros-dev-tools

echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc

sudo apt-get install -y ros-humble-apriltag-ros

# Build the 4.54.1 camera wrapper against the pinned SDK.
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src/
wget https://github.com/IntelRealSense/realsense-ros/archive/refs/tags/4.54.1.zip
unzip 4.54.1.zip
cd ~/ros2_ws
sudo apt-get install python3-rosdep -y
sudo rosdep init
rosdep update
ROS_DISTRO=humble
rosdep install -i --from-path src --rosdistro humble --skip-keys=librealsense2 -y
source /opt/ros/humble/setup.bash
colcon build
source install/local_setup.bash
echo "source ~/ros2_ws/install/local_setup.bash" >> ~/.bashrc
