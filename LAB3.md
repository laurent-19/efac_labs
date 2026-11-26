# Object Tracking - Tag Follower with a Kalman Filter

![Tag follower node tracking the tag](doc/lab3/tag_follower_node.gif)

## Purpose
The goal of this lab is:
- To work with **recorded robot data** (ROS 2 bag files) instead of a live robot.
- To understand how a **Kalman Filter** is used to track an object (a visual tag) seen by a drone camera.
- To experiment with the **filter tuning parameters** (noise covariances) and observe their effect on tracking.

The data comes from an AR.Drone flying over a visual tag. The drone's on-board vision detects the tag and reports its position in the navigation data (`/ardrone/navdata`), while the camera images are published on `/ardrone/image_raw`. The `tagfollower_ros2` node fuses these with a Kalman Filter and draws the result on the image.

## Preliminaries

Before you start this lab:
- Complete [Lab 1](doc/lab1/README.md): you need the `humble` Docker container (or the VM) working, **including the display** (GUI windows must open).
- Complete [Lab 2](LAB2.md): you should know how to build a package with `colcon` and inspect topics with `ros2 topic`.
- Read the OpenCV [Kalman Filter class documentation](https://docs.opencv.org/4.x/dd/d6a/classcv_1_1KalmanFilter.html). A short refresher on the Kalman Filter theory (predict / correct steps) is also recommended.

## TODO

### 1. Start the `humble` Container

On the **host** (WSL / Ubuntu terminal):

Start humble container:
```bash
docker start humble
```

Enter humble container:
```bash
docker exec -it humble bash
```
> **No `humble` container yet?** Create it as described in [Lab 1](doc/lab1/README.md).

All the following steps run **inside the container**.

### 2. Clone the `tagfollower_ros2` Package

Go to the `src` folder of the ROS 2 workspace:
```bash
cd ~/ros_ws/src
```

Clone the package:
```bash
git clone https://github.com/laurent-19/tagfollower_ros2.git
```

### 3. Download the Bag File

The recorded test flight is a ROS 2 bag: a **folder** with a `metadata.yaml` and a `bags2.db3` file (~570 MB). Download both files into `~/ros_ws/bags2`.

Create the `~/ros_ws/bags2` folder and go into it:
```bash
mkdir -p ~/ros_ws/bags2 && cd ~/ros_ws/bags2
```

Download the bag description (topics, message types, duration):
```bash
wget -O metadata.yaml "https://drive.usercontent.google.com/download?id=1sPVzRXpgy9J5FcaDMC16D9drS_pelfjw&export=download&confirm=t"
```

Download the recorded data (~570 MB, takes a while):
```bash
wget -O bags2.db3 "https://drive.usercontent.google.com/download?id=1E18H-k6f7UKJ3CmqDwFhfdpwGxAwQN49&export=download&confirm=t"
```

Check the downloaded files:
```bash
# bags2.db3 should be ~547M
ls -lh
```

> The files are also available in [this Google Drive folder](https://drive.google.com/drive/folders/1-IprMRPzJH1ZYo4l7gAOF6wRUGo_Ud4T?usp=drive_link). If you download them in the browser, copy the folder into the container from the **host** with `docker cp bags2 humble:/root/ros_ws/`.

### 4. Build the Package

Go to the root of the workspace (always build from here):
```bash
cd ~/ros_ws
```

Source ROS 2 Humble:
```bash
source /opt/ros/humble/setup.bash
```

Build only the `tagfollower_ros2` package:
```bash
colcon build --packages-select tagfollower_ros2
```

Source the workspace, so ROS 2 finds the new package and its messages:
```bash
source install/setup.bash
```

> **Why build before playing the bag?** The bag contains custom messages of type `tagfollower_ros2/msg/Navdata`. ROS 2 can only play and decode them after the package that defines them is built and sourced.

### 5. Inspect and Play the Bag

Show the bag info (duration, number of messages, topics and their types):
```bash
cd ~/ros_ws
ros2 bag info bags2
```

Play the recorded data in a loop (`-l` restarts it when it ends). Leave this running:
```bash
ros2 bag play -l bags2
```

Open a **new terminal** on the host and enter the container:
```bash
docker exec -it humble bash
```

Source ROS 2 and the workspace:
```bash
source /opt/ros/humble/setup.bash
source ~/ros_ws/install/setup.bash
```

List all topics that are currently published:
```bash
# You should see /ardrone/image_raw and /ardrone/navdata
ros2 topic list
```

Show the message type and the number of publishers/subscribers of a topic:
```bash
# Type: tagfollower_ros2/msg/Navdata
ros2 topic info /ardrone/navdata
```

Measure how often a topic is published (press `Ctrl+C` to stop):
```bash
ros2 topic hz /ardrone/navdata
```

Print one field of the messages, here the number of detected tags (`0` = no tag, `1` = tag detected):
```bash
ros2 topic echo /ardrone/navdata --field tags_count
```

📝 **Note:** the duration of the bag, the topics, their message types and their publishing rates. Repeat `ros2 topic info` and `ros2 topic hz` for `/ardrone/image_raw`.

### 6. Run the Tag Follower Node

With the bag still playing, open a **new terminal** on the host and enter the container:
```bash
docker exec -it humble bash
```

Source ROS 2 and the workspace:
```bash
source /opt/ros/humble/setup.bash
source ~/ros_ws/install/setup.bash
```

Run the tag follower node:
```bash
ros2 run tagfollower_ros2 tagfollower_node
```
An OpenCV window (`Image window`) shows the camera image with two rectangles drawn on it:
- **red**: the **measured** tag position (from the drone's tag detection, only when a tag is detected), and
- **blue**: the **Kalman Filter estimate** of the tag position.

![Tag follower node](doc/lab3/tag_follower_node.png)

> **No window appears?** Check that you ran `xhost local:root` on the host and that the container was created with `-e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix` (see [Lab 1](doc/lab1/README.md)).

### 7. Understand the Code

Open [`src/followControl_Original.cpp`](https://github.com/laurent-19/tagfollower_ros2/blob/main/src/followControl_Original.cpp) and answer the following questions. Support each answer with the relevant lines of code.

1. **What kind of data sources are used (subscribed) in this program?**
    - Give the topic names, message types and the callback that handles each one.
    - Which of them provides the *measurement* for the filter, and which one is only used for visualization?
2. **How many states are used in the Kalman Filter?**
    - What does each state represent? How many measurements are there, and what is the measurement matrix?
    - *Hint:* look at the `KalmanFilter KF{...}` declaration and at `initKF()`.
3. **What is the transition model used for the filter?**
    - Write down the transition matrix **A** and the resulting equations for `x`, `y`, `Vx`, `Vy`.
    - What is the name of this motion model? What time step `dt` does it assume? (Notice that `deltT` is computed in `navCallback` but never used. What would change if it were?)
4. **What happens when no tag is detected on the image?**
    - Which branch of `navCallback` runs, and which Kalman Filter step (`predict` / `correct`) is executed?
    - What do you expect to happen to the estimate if the tag is lost for a long time? Check it on the playback.

### 8. Tune the Filter

#### How the filter works in this node

```mermaid
flowchart LR
    NAV["/ardrone/navdata<br/>(~200 Hz)"] --> CB["navCallback"]
    CB --> DET{"tags_count == 1 ?"}
    DET -- "yes" --> MEAS["Measurement z<br/>x = tags_xc · 64/120<br/>y = tags_yc · 36/120"]
    MEAS --> PRED1["predict()<br/>x⁻ = A·x<br/>P⁻ = A·P·Aᵀ + Q"]
    PRED1 --> CORR["correct(z)<br/>K = P⁻Hᵀ(HP⁻Hᵀ + R)⁻¹<br/>x = x⁻ + K(z − Hx⁻)<br/>P = (I − KH)P⁻"]
    DET -- "no" --> PRED2["predict() only<br/>(blind prediction)"]
    CORR --> EST["estimation (x, y)"]
    PRED2 --> EST
    IMG["/ardrone/image_raw<br/>(~30 Hz)"] --> DRAW["imageCallback<br/>red = measurement<br/>blue = estimate"]
    EST --> DRAW
    MEAS --> DRAW
```

Each navdata message is **one filter step**. When the tag is visible, the filter predicts and then corrects with the measurement. When the tag is not visible, it only predicts: the estimate keeps moving with the last velocity, and its uncertainty **P** grows by **Q** at every step.

The model set up in `initKF()` (4 states, 2 measurements, no control input):

$$
\mathbf{x} = \begin{bmatrix} x \\ y \\ V_x \\ V_y \end{bmatrix},\quad
A = \begin{bmatrix} 1 & 0 & 1 & 0 \\ 0 & 1 & 0 & 1 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix},\quad
H = \begin{bmatrix} 1 & 0 & 0 & 0 \\ 0 & 1 & 0 & 0 \end{bmatrix}
$$

$$
Q = \mathrm{diag}(10^{-2.5},\ 10^{-2.5},\ 10^{-2},\ 10^{-2}),\quad
R = \mathrm{diag}(0.02,\ 0.02),\quad
P_0 = \mathrm{diag}(0.1,\ 0.1,\ 0.1,\ 0.1)
$$

- **A** is a *constant velocity* model with a time step of **1 navdata message** (`x ← x + Vx`, `Vx ← Vx`). The velocity is therefore in pixels per message, not pixels per second.
- **H** says only the position `(x, y)` is measured. The velocity is never measured, so the filter has to infer it.
- **Q** is small, so the motion model is trusted a lot. **R** is larger, so a single detection moves the estimate only partly toward the measurement.

#### Tuning parameters

The tuning parameters are set in `initKF()`:

| Parameter | Meaning | Default in code |
|---|---|---|
| `KF.processNoiseCov` (**Q**) | How much we trust the motion model. Diagonal: position `1e-2.5`, velocity `1e-2` | `setIdentity(..., 1e-1)`, then the diagonal is overwritten |
| `KF.measurementNoiseCov` (**R**) | How much we trust the tag detection | `2e-2` |
| `KF.errorCovPost` (**P₀**) | Initial uncertainty of the state | `0.1` |
| Initial state `(x, y, Vx, Vy)` | Where the filter starts | The code sets `KF.statePre = (16, 11, 0, 0)`, but `predict()` overwrites `statePre` with `A·statePost`, and `statePost` starts at zero. To change the start state, set **`KF.statePost`**. |

> **Note:** `processNoiseCov.at<float>(i)` accesses the 4x4 matrix as a flat array, so indices `0, 5, 10, 15` are the diagonal elements.

For each experiment: change the value(s), rebuild, re-run the node with the bag playing, and **describe what you observe**.

Stop the running node with `Ctrl+C`, then go to the root of the workspace:
```bash
cd ~/ros_ws
```

Rebuild the package with the new values:
```bash
colcon build --packages-select tagfollower_ros2
```

Source the workspace again:
```bash
source install/setup.bash
```

Run the node again:
```bash
ros2 run tagfollower_ros2 tagfollower_node
```

Suggested experiments:
1. **Increase R** (e.g. `2e-2` → `2`, `20`). Is the estimate smoother? Does it lag behind the measurement?
2. **Decrease R** (e.g. `2e-4`). Does the estimate follow the measurement more closely? Is it noisier?
3. **Increase / decrease Q** (position and velocity terms). How does the response speed change? How does the estimate behave when the tag is lost?
4. **Change the initial state and P₀.** How long does the filter take to converge to the tag?

📝 **Note:** the ratio between **Q** and **R** matters more than their absolute values. Explain why, based on your experiments.

### Hints
- Keep `ros2 bag play -l` running in one terminal while you rebuild and re-run the node in another.
- Use `ros2 topic echo /ardrone/navdata --field tags_xc` to see the raw measurement values.
- Change **one parameter at a time**, so you know what caused the effect.
- Take screenshots of the image window for your report (default vs. tuned parameters).

### Deliverables
- Bag info (duration, topics, message types, rates).
- Answers to the four questions in [Section 7](#7-understand-the-code), with references to the code.
- The tuning experiments from [Section 8](#8-tune-the-filter): parameters used, screenshots, and your observations.

### Additional Resources
- [tagfollower_ros2 repository](https://github.com/laurent-19/tagfollower_ros2)
- [ROS 2 bag tutorial](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Recording-And-Playing-Back-Data/Recording-And-Playing-Back-Data.html)
- [OpenCV KalmanFilter](https://docs.opencv.org/4.x/dd/d6a/classcv_1_1KalmanFilter.html)
