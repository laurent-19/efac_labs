#!/bin/bash
# kf_simple demo: camera node + RViz (aditof_roscpp cam_pcl_rviz.launch) + Kalman filter + KF image
# Tuning: pass launch arguments, e.g.  ./kf-simple.sh accel_noise:=0.5 meas_noise:=0.05
# Stop:   close the "kf_simple" image window, or Ctrl+C

export ROS_HOSTNAME=localhost
export ROS_MASTER_URI=http://localhost:11311
export DISPLAY=${DISPLAY:-:0}   # windows go to the camera desktop (VNC) when started over SSH
source /opt/ros/melodic/setup.bash
source ~/Workspace/aditof_sdk/build/catkin_ws/devel/setup.bash
source ~/catkin_ws/devel/setup.bash

PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  wait 2>/dev/null
}
trap cleanup EXIT
trap exit INT TERM

# 1) camera node + rqt_reconfigure + tf + RViz (roslaunch also starts roscore)
roslaunch aditof_roscpp cam_pcl_rviz.launch &
PIDS+=($!)

# 2) depth as MONO16 in mm (the camera default is an RGBA colour map)
until rosservice list 2>/dev/null | grep -q /aditof_camera_node/set_parameters; do sleep 1; done
rosrun dynamic_reconfigure dynparam set /aditof_camera_node depth_data_format 0

# 3) Kalman filter on the running camera
roslaunch kf_simple kf_simple.launch start_camera:=false "$@" &
PIDS+=($!)

# 4) show the KF result (close the window to stop the demo)
until rostopic list 2>/dev/null | grep -q /kf_simple/image; do sleep 1; done
rqt_image_view /kf_simple/image
