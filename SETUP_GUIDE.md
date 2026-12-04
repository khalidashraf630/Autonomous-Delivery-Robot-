# Delivery Robot — Setup and Run

This project is intended for **Ubuntu 24.04** and **ROS 2 Jazzy**.

Follow the steps in order. The first build may take a few minutes.

## 1. Install the required packages

Open a terminal and run:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-ros-gz-image \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-rqt-image-view \
  python3-colcon-common-extensions \
  python3-rosdep
```

Set up rosdep (needed for dependency installation):

```bash
sudo rosdep init
rosdep update
```

If `sudo rosdep init` says it has already been initialized, just run `rosdep update`.

## 2. Download the project

Clone the repository using the Git URL shared by the project owner. Replace `<REPOSITORY_URL>` with the real URL:

```bash
cd ~
git clone <REPOSITORY_URL>
```

Enter the workspace directory. For example, if the downloaded repository is named `Autonomous-Delivery-Robot-` and contains `ros2_ws`:

```bash
cd ~/Autonomous-Delivery-Robot-/ros2_ws
```

If your folder name or location is different, adjust the path accordingly. You should see the `src` directory when you run `ls`.

## 3. Install dependencies and build

Run these commands from inside the `ros2_ws` directory:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to delivery_robot_gazebo
source install/setup.bash
```

Wait for the build to finish successfully before continuing.

## 4. Launch the simulation

In Terminal 1, from the `ros2_ws` directory, run:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch delivery_robot_gazebo delivery_robot.launch.py
```

Keep this terminal open while the simulation is running.

## 5. Drive the robot with the keyboard

Open Terminal 2 and run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Autonomous-Delivery-Robot-/ros2_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel
```

If the project is stored in a different location, update the second `source` path. Keep the terminal focused to send keyboard commands. Use the key guide printed by the teleoperation program; commonly, `i` moves forward, `,` moves backward, `j` turns left, `l` turns right, and `k` stops.

## 6. Start the usb camera

Open Terminal 3 and run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Autonomous-Delivery-Robot-/ros2_ws/install/setup.bash
ros2 run usb_camera camera_publisher
```

If needed, update the workspace path. In the image viewer, select `/camera/image_raw`.

## 7. Line detection (optional)

Open Terminal 4 and run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Autonomous-Delivery-Robot-/ros2_ws/install/setup.bash
ros2 run line_follower line_detector
```

## How to Run the Final Code (Real Robot)

### 1. Check USB Ports

Connect the USB camera and ESP32-S3 to the laptop.

Open Terminal 1 and run:

```bash
python3 -m serial.tools.list_ports -v
ls /dev/video*
```

Make sure the ports match the code:

- **ESP32-S3:** `/dev/ttyACM0` (in `esp32_bridge.py`)
- **USB Camera:** `/dev/video2` (in `camera_publisher.py`)
- **Baud Rate:** `115200`

**Note:** If the ports are different, update them in the corresponding code before running the system. Make sure the correct camera device is selected.

### 2. Build and Launch the Robot

In Terminal 1, run:

```bash
cd ~/Projects/Autonomous-Delivery-Robot-/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_communication robot.launch.py
```

### 3. Send the Target ArUco ID

Open Terminal 2 and run:

```bash
source ~/Projects/Autonomous-Delivery-Robot-/ros2_ws/install/setup.bash
ros2 topic pub --once /target_aruco_id std_msgs/msg/Int32 "{data: 2}"
```

Replace `2` with the desired marker ID.

The system uses the DICT_4X4_50 dictionary, which supports marker IDs from 0 to 49.

### 4. Monitor the Target Detection Event

Open Terminal 3 and run:

```bash
source ~/Projects/Autonomous-Delivery-Robot-/ros2_ws/install/setup.bash
ros2 topic echo /target_aruco_event
```

Expected output:

```text
data: TARGET_REACHED:2:LEFT
```

`LEFT` or `RIGHT` indicates the detected marker's position.

**Note:** ArUco marker detection and the target arrival event are not fully working yet and still need testing and debugging.

### 5. Monitor Line Error Messages

Open Terminal 4 and run:

```bash
source ~/Projects/Autonomous-Delivery-Robot-/ros2_ws/install/setup.bash
ros2 topic echo /rosout --field msg | grep --line-buffered -E "Sent message:|ESP32 RECEIVED:"
```

Expected output:

```text
Sent message: E:0.2500
ESP32 RECEIVED:E:0.2500
Sent message: E:-0.4906
ESP32 RECEIVED:E:-0.4906
```

- `Sent message`: Line error sent from ROS2 to the ESP32.
- `ESP32 RECEIVED`: Confirmation received from the ESP32.

**Note:** ESP32 reception confirmations require the serial communication test code to be enabled.

### 6. Monitor ArUco Arrival Messages

Open Terminal 5 and run:

```bash
source ~/Projects/Autonomous-Delivery-Robot-/ros2_ws/install/setup.bash
ros2 topic echo /rosout --field msg | grep --line-buffered "Sent arrival message:"
```

Expected output:

```text
Sent arrival message: A:2:L
```

Message format:

```text
A:<target_id>:<position>
```

- `A`: Target ArUco detected.
- `target_id`: Detected target marker ID.
- `L`: LEFT.
- `R`: RIGHT.

**Note:** Line error messages continue to be sent after target detection. ArUco arrival message handling on the ESP32 is not implemented yet.

### Notes

- Keep Terminal 1 running while using the other terminals.
- Close Arduino Serial Monitor before launching ROS2