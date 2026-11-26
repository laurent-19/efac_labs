# kf_simple - Kalman Filter on the ADI 3D Smart Camera

A minimal **1-D Kalman Filter** that runs on the **AD-3DSMARTCAM1** (Jetson Nano, Ubuntu 18.04, **ROS 1 Melodic**).
It estimates the **distance** and **speed** of whatever is in the **centre** of the camera view.

| Stream | Topic | Used for |
|---|---|---|
| Depth (640x480, mm) | `/aditof_roscpp/aditof_depth` | the **measurement** `z` = median depth of the centre 40x40 pixels |
| RGB (1920x1080) | `/aditof_roscpp/aditof_rgb` | background of the left view in the KF image |
| RGB, IR, depth, point cloud | `/aditof_roscpp/*` | raw streams, shown in **RViz** (started by the desktop script) |
| KF image (1280x360) | `/kf_simple/image` | the filter result, two views side by side (below) |

`rqt_image_view /kf_simple/image` shows only the filter output:

| Left view: camera | Meaning |
|---|---|
| **box** in the centre | the area where the depth is measured (centre 40x40 depth pixels) |
| **`KF 0.19 m`** under the box | Kalman estimate of the distance |
| colour | green = *predict + correct*, orange = *predict only* (no depth in the centre) |

| Right view: plot of the last 30 s | Meaning |
|---|---|
| **red dots** | measurements `z` (missing when the centre has no depth) |
| **blue line** | Kalman estimate `d` |
| **grey band** | estimate ± 2σ: narrow after a correction, grows with *predict only* |
| **text** (green / orange) | latest values; green = *predict + correct*, orange = *predict only* |

The whole filter is in [`src/kf_simple_node.cpp`](src/kf_simple_node.cpp) (~200 lines).

## Model

State `x = [d, v]` (distance [m], speed [m/s]), constant velocity, one measurement (the distance):

$$
A = \begin{bmatrix} 1 & \Delta t \\ 0 & 1 \end{bmatrix},\quad
H = \begin{bmatrix} 1 & 0 \end{bmatrix},\quad
Q = \sigma_a^2 \begin{bmatrix} \frac{\Delta t^4}{4} & \frac{\Delta t^3}{2} \\ \frac{\Delta t^3}{2} & \Delta t^2 \end{bmatrix},\quad
R = \sigma_m^2
$$

- `Δt` is the real time between two depth frames (~0.5 s, the camera streams at ~2 Hz).
- `σa` = `accel_noise` (default `0.1` m/s²), `σm` = `meas_noise` (default `0.02` m).
- Every frame: **predict** (`d ← d + v·Δt`, `P` grows), then **correct** with `z` only if the centre has valid depth.

## 1. Connect to the Camera

New to the camera? Follow the [Camera Quick Setup](../doc/smartcam/README.md) first: power up, WiFi / Ethernet, SSH, VNC, the ADI demo and the ROS launch files.

Choose **one** of the two connections.

**WiFi hotspot:** connect your PC to the WiFi network `ADI_Smart_Camera` (password `ADI_Smart_Camera`). The camera is at `172.16.1.1`.

![WiFi Access Point Setup](../doc/smartcam/wifi.png)

**Ethernet cable:** to your local network (the camera gets an IP via DHCP, see the [Quick Setup](../doc/smartcam/README.md)), or directly between the PC and the camera: both sides then pick a `169.254.x.x` address by themselves (no setup needed). In both cases you can use the name `adi-smart-camera.local`.

Check the connection from your PC:
```bash
ping adi-smart-camera.local      # or: ping 172.16.1.1
```

> The commands below use `adi-smart-camera.local`. On the hotspot you can use `172.16.1.1` instead. The SSH password is `analog`.

## 2. Copy the Package to the Camera

On your **PC**, from the root of this repository:
```bash
scp -r kf_simple analog@adi-smart-camera.local:~/catkin_ws/src/
```

Copy the start scripts to the camera desktop:
```bash
scp kf_simple/scripts/kf-simple.sh kf_simple/scripts/kf-simple-node.sh analog@adi-smart-camera.local:~/Desktop/
```

## 3. Build on the Camera

Log in to the camera:
```bash
ssh analog@adi-smart-camera.local
```

Source ROS 1 Melodic and the camera SDK workspace:
```bash
source /opt/ros/melodic/setup.bash
source ~/Workspace/aditof_sdk/build/catkin_ws/devel/setup.bash
```

Build only `kf_simple`:
```bash
cd ~/catkin_ws
catkin_make --only-pkg-with-deps kf_simple
```

> `--only-pkg-with-deps` is remembered by catkin. To build all packages again later, run `catkin_make -DCATKIN_WHITELIST_PACKAGES=""`.

> **No `cv_bridge`:** on this Jetson the apt `cv_bridge` is built for OpenCV 3.2, but the system OpenCV is 4.1. The node wraps the image data in a `cv::Mat` by hand instead.

## 4. Run

### Option A: Desktop Script (camera + RViz + KF)

Connect to the camera desktop with a VNC viewer: address `adi-smart-camera.local` (or `172.16.1.1`), password `analog`.

Double-click **`kf-simple.sh`** on the desktop and choose **Execute in Terminal** (`kf-simple-node.sh` is [Option B](#option-b-node-script-camera--kf--image-view-no-rviz)). Or start it over SSH (the windows open on the VNC desktop):
```bash
~/Desktop/kf-simple.sh
```

![Camera desktop with the kf-simple.sh and kf-simple-node.sh scripts](../doc/lab3/kf_simple_desktop.png)

The script:
1. starts `roslaunch aditof_roscpp cam_pcl_rviz.launch`: camera node, `rqt_reconfigure`, tf and **RViz** (depth, IR, RGB and point cloud),
2. switches the depth to **MONO16 in mm** (`dynparam set /aditof_camera_node depth_data_format 0`),
3. starts the Kalman Filter (`kf_simple.launch start_camera:=false`),
4. opens `rqt_image_view /kf_simple/image`: camera view with the KF result + KF plot (the raw streams are in RViz).

**RViz** (left: depth, RGB, IR images; centre: point cloud) and the **KF image** (top right: camera view with the centre box and `KF` distance, plot of the last 30 s):

![RViz with the camera streams and rqt_image_view with the KF view](../doc/lab3/kf_simple_rviz_kf_view.png)

**Close the image window to stop everything.** Pass tuning parameters to the script, e.g.:
```bash
~/Desktop/kf-simple.sh accel_noise:=0.5 meas_noise:=0.05
```

### Option B: Node Script (camera + KF + image view, no RViz)

Starts the camera node, the Kalman Filter (`kf_simple.launch start_camera:=true`) and `rqt_image_view /kf_simple/image`.
Run it from a terminal on the VNC desktop, or over SSH (the window opens on the VNC desktop). Stop with `Ctrl+C`:
```bash
~/Desktop/kf-simple-node.sh
```

Without the image window (numbers in the terminal only):
```bash
~/Desktop/kf-simple-node.sh view:=false
```

> **`Device or resource busy` / `Could not initialize camera!`:** another program still uses the camera (another demo, or a run that is still closing). Stop it, wait a few seconds and start again. Only one camera node can run at a time.

### Option C: Manually over SSH

In **every** SSH terminal, set the ROS hostname and source the workspaces:
```bash
export ROS_HOSTNAME=localhost
source /opt/ros/melodic/setup.bash
source ~/Workspace/aditof_sdk/build/catkin_ws/devel/setup.bash
source ~/catkin_ws/devel/setup.bash
```
> **Why `ROS_HOSTNAME=localhost`?** Without it, the topics are listed but no messages arrive.

Start the camera node and the filter (no RViz):
```bash
roslaunch kf_simple kf_simple.launch
```

Each frame prints one line:
```
z=0.395 m  kf=0.395 m  v=+0.00 m/s  sigma=0.018 m  predict + correct
```

In a second SSH terminal, check that the output image is published (~2 Hz):
```bash
rostopic hz /kf_simple/image
```

To also see the image, start with `view:=true` from a terminal on the VNC desktop:
```bash
roslaunch kf_simple kf_simple.launch view:=true
```

> **Depth format:** `kf_simple.launch` starts the camera with `depth_data_format=0` (MONO16, mm). The camera default (`1`) is an RGBA colour map, which is not a distance. If you start the camera yourself, the node prints a warning until you switch the format.

## 5. Try

| Parameter | Default | Effect when increased |
|---|---|---|
| `meas_noise` (σm → **R**) | `0.02` m | trusts the depth less: smoother, but lags behind |
| `accel_noise` (σa → **Q**) | `0.1` m/s² | expects more motion: follows faster, but noisier |

1. Point at a wall: `z` and `kf` agree within 1-2 cm, `v` is close to 0.
2. Move your hand slowly toward the camera: `v` becomes negative.
3. Run with `meas_noise:=0.2`: the estimate is smoother but slower.
4. Run with `accel_noise:=0.5`: `kf` follows `z` almost exactly (little filtering).
5. Cover the lens: *predict only*. The red dots stop, the blue line keeps moving with the last speed and the band widens. Uncover: it snaps back.

📝 **Note:** the ratio between **Q** and **R** matters more than their absolute values.

## Files

| File | Content |
|---|---|
| `src/kf_simple_node.cpp` | measurement, Kalman Filter, camera view + plot |
| `launch/kf_simple.launch` | camera node (`depth_data_format=0`) + filter, args `accel_noise`, `meas_noise`, `start_camera`, `view` |
| `scripts/kf-simple.sh` | desktop script: camera + RViz + filter + image view |
| `scripts/kf-simple-node.sh` | camera + filter + image view, no RViz (`view:=false` = no window) |
| `CMakeLists.txt`, `package.xml` | catkin package (`roscpp`, `sensor_msgs`, OpenCV) |

> The RGB image appears rotated (in RViz and in the left view): this is how the colour sensor is mounted.
