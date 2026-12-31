#!/bin/bash

# These paths belong to installed packages. Rebuilding the workspace can replace the copies.
sudo cp config/rs_l515_launch.py ~/ros2_ws/install/realsense2_camera/share/realsense2_camera/launch

sudo cp config/tags_Standard41h12.yaml /opt/ros/humble/share/apriltag_ros/cfg/

echo "Configuration files have been successfully moved."
