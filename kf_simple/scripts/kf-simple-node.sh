#!/bin/bash
# kf_simple without RViz: camera node + Kalman filter + rqt_image_view of /kf_simple/image
# Options: pass launch arguments, e.g.  ./kf-simple-node.sh accel_noise:=0.5   (view:=false = no window)
# Stop:    Ctrl+C

export ROS_HOSTNAME=localhost
export ROS_MASTER_URI=http://localhost:11311
export DISPLAY=${DISPLAY:-:0}   # the image window opens on the camera desktop (VNC) when started over SSH
source /opt/ros/melodic/setup.bash
source ~/Workspace/aditof_sdk/build/catkin_ws/devel/setup.bash
source ~/catkin_ws/devel/setup.bash

# image window on by default, unless view:=... is given
VIEW="view:=true"
for a in "$@"; do [[ $a == view:=* ]] && VIEW=""; done

# roslaunch also starts roscore; the camera starts with depth_data_format=0 (mm)
exec roslaunch kf_simple kf_simple.launch start_camera:=true $VIEW "$@"
