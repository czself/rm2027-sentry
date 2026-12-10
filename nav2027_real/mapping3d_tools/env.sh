#!/usr/bin/env bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
source /opt/ros/humble/setup.bash
NAV3D_NATIVE="$HOME/nav2027-native-20261201"
source "$NAV3D_NATIVE/workspace/install/local_setup.bash"
export AMENT_PREFIX_PATH="$NAV3D_NATIVE/workspace/install:$NAV3D_NATIVE/deps/opt/ros/humble:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$NAV3D_NATIVE/workspace/install/lib:$NAV3D_NATIVE/deps/opt/ros/humble/lib:$NAV3D_NATIVE/deps/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
export PYTHONPATH="$NAV3D_NATIVE/deps/python:$NAV3D_NATIVE/deps/opt/ros/humble/local/lib/python3.10/dist-packages:$NAV3D_NATIVE/deps/opt/ros/humble/lib/python3.10/site-packages:$PYTHONPATH"
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
source "$HOME/livox_ws/install/setup.bash"
source "$HOME/ros_ws/install/setup.bash"
