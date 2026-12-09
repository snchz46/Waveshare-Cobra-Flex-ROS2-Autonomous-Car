# Installation

Step-by-step setup of the two machines of the Cobra Flex, from a clean
operating system to a built ROS 2 workspace.

| | Lab PC | Robot |
| --- | --- | --- |
| Hardware | x86-64 PC | NVIDIA Jetson Orin Nano Developer Kit |
| Operating system | Ubuntu 24.04 | JetPack 6 (Ubuntu 22.04) |
| ROS 2 | Jazzy | Humble |
| Gazebo | Harmonic, from the ROS repository | Harmonic, from the OSRF repository; bridge built from source |
| Steps | [Lab PC](#lab-pc-ubuntu-2404-and-ros-2-jazzy) | [Robot](#robot-jetson-orin-nano-and-ros-2-humble) |

**Procedure.** The steps run in order. Each block of commands is pasted whole
into a terminal; a comment after a command states its expected output. A note
that starts in bold applies only in the case it names. After a block that ends
in an error, the next block is not started: [Troubleshooting](#troubleshooting)
lists the error messages and their solutions.

> **The repository is the workspace.** It is cloned as `~/ros2_ws` itself,
> never into `~/ros2_ws/src` or into another existing workspace.

Short version for the lab PC: [Quick start](../README.md#quick-start) in the root README.

---

## Lab PC: Ubuntu 24.04 and ROS 2 Jazzy

Starting point: Ubuntu 24.04 on an x86-64 PC with internet access.

**Ubuntu release.** `lsb_release -cs` prints `noble`. On any other release the
packages of these steps do not exist; Ubuntu 26.04 (`resolute`) provides ROS 2
Lyrical instead of Jazzy.

### 1. ROS 2 Jazzy

```bash
sudo apt update && sudo apt install -y locales curl software-properties-common
sudo locale-gen en_US en_US.UTF-8
sudo add-apt-repository -y universe

export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
```

### 2. Gazebo Harmonic and project packages

```bash
sudo apt install -y ros-jazzy-ros-gz \
  python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization \
  ros-jazzy-rviz2 ros-jazzy-xacro \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-joy \
  ros-jazzy-robot-state-publisher ros-jazzy-tf2-tools
sudo rosdep init
rosdep update
```

**ROS 2 installed before this guide:** `sudo rosdep init` reports that the
sources list already exists. The message is harmless; `rosdep update` still
runs.

### 3. Repository

**`~/ros2_ws` already exists** (`git clone` stops with `already exists and is
not an empty directory`): the old directory is moved aside first with
`mv ~/ros2_ws ~/ros2_ws_old`.

```bash
git clone https://github.com/snchz46/Waveshare-Cobra-Flex-ROS2-Autonomous-Car.git ~/ros2_ws
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y \
  --skip-keys "sllidar_ros2 zed_wrapper"
ls ~/ros2_ws/src   # 7 directories: six cobraflex* packages and safety_cage
```

### 4. Build

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
```

### 5. Object detection runtime

```bash
sudo apt install -y python3-pip
pip install --user --break-system-packages onnxruntime
```

The detection model is exported once, as described in the
[README of the package](../src/cobraflex_detection/README.md#model).

### 6. Check

```bash
ros2 pkg list | grep -E 'cobraflex|safety_cage'   # 7 lines: six cobraflex* packages and safety_cage
```

Simulation test: `ros2 launch cobraflex gazebo.launch.py` opens Gazebo and RViz
with the robot; Ctrl+C stops it. Next: [2_USAGE.md](2_USAGE.md).

---

## Robot: Jetson Orin Nano and ROS 2 Humble

Starting point: a Jetson Orin Nano Developer Kit flashed with JetPack 6
([NVIDIA getting-started guide](https://developer.nvidia.com/embedded/learn/get-started-jetson-orin-nano-devkit)),
connected to the network. All commands run on the Jetson, in an SSH terminal
from the lab PC ([3_ROBOT_OPERATION.md §5](3_ROBOT_OPERATION.md#5-switching-on-and-connecting)),
unless a step names the lab PC. `<user>`, `<car>` and `<id>` are the values of
the setup card of the robot
([3_ROBOT_OPERATION.md §3](3_ROBOT_OPERATION.md#3-conventions-and-setup-card)).

### 1. JetPack release

```bash
cat /etc/nv_tegra_release   # "# R36 (release), REVISION: 4.x" = L4T 36.4
```

The L4T version (36.4 in the example) selects the ZED SDK installer of
[step 6](#6-zed-sdk).

### 2. ROS 2 Humble

**ROS 2 already installed** (prepared image or earlier installation): the
first block is skipped; the two checks after it apply instead.

```bash
sudo apt update && sudo apt install -y locales curl software-properties-common
sudo locale-gen en_US en_US.UTF-8
sudo add-apt-repository -y universe

export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-humble-ros-base
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
```

**Check 1, signing key** (only with ROS 2 installed before this guide):

```bash
sudo apt update 2>&1 | grep -i "packages.ros.org"   # no output: key valid, go to check 2
```

Output with `EXPKEYSIG F42ED6FBAB17C654` or `signatures were invalid`: the
expired key of the former installation procedure is replaced.

```bash
grep -rl packages.ros.org /etc/apt/sources.list /etc/apt/sources.list.d/   # old entries
sudo rm /etc/apt/sources.list.d/ros2.list    # every file listed above, never ros2.sources
sudo rm -f /usr/share/keyrings/ros-archive-keyring.gpg

export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
echo $ROS_APT_SOURCE_VERSION                 # must not be empty
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update                                  # no error for packages.ros.org
sudo apt install --only-upgrade 'ros-humble-*'   # ROS packages only: a full upgrade also updates L4T
```

**Check 2, one ROS 2 installation** (only with ROS 2 installed before this
guide):

```bash
grep -n "setup.bash" ~/.bashrc   # only /opt/ros/humble/setup.bash and ~/ros2_ws/install/setup.bash
```

**Any other `setup.bash` line** (for example of a source build in
`~/ros2_humble`): the line is deleted from `~/.bashrc`, and a workspace built
with it is cleaned with `rm -rf ~/ros2_ws/build ~/ros2_ws/install ~/ros2_ws/log`.

### 3. Project packages

```bash
sudo apt install -y \
  python3-colcon-common-extensions python3-rosdep \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-robot-localization \
  ros-humble-robot-state-publisher ros-humble-xacro \
  ros-humble-tf2-tools
sudo rosdep init                 # "already exists" with ROS 2 from before: harmless
rosdep update
sudo usermod -aG dialout $USER   # serial ports of the chassis and the LiDAR, active after the next login
```

### 4. Repository

```bash
git clone https://github.com/snchz46/Waveshare-Cobra-Flex-ROS2-Autonomous-Car.git ~/ros2_ws
ls ~/ros2_ws/src   # 7 directories: six cobraflex* packages and safety_cage
```

**`~/ros2_ws` already exists** (`git clone` stops with `already exists and is
not an empty directory`), for example a workspace made by hand with the driver
sources. This block replaces the one above:

```bash
mv ~/ros2_ws ~/ros2_ws_old
git clone https://github.com/snchz46/Waveshare-Cobra-Flex-ROS2-Autonomous-Car.git ~/ros2_ws
mv ~/ros2_ws_old/src/sllidar_ros2 ~/ros2_ws/src/       # if present; then not cloned in step 5
mv ~/ros2_ws_old/src/zed-ros2-wrapper ~/ros2_ws/src/   # if present; then not cloned in step 5
```

### 5. Driver sources

```bash
cd ~/ros2_ws/src
git clone https://github.com/Slamtec/sllidar_ros2.git
git clone https://github.com/stereolabs/zed-ros2-wrapper.git
```

### 6. ZED SDK

The installer for the L4T version of [step 1](#1-jetpack-release) is
downloaded from the [ZED SDK downloads](https://www.stereolabs.com/developers/release)
and copied to the home directory of the robot, for example from the lab PC
with `scp ZED_SDK_Tegra_L4T*.run <user>@<car>:~/`. Required: 5.0.7 or newer
(minimum of the ZED wrapper in December 2026). Verified: ZED SDK 5.6.1 for
L4T 36.4.

```bash
cd ~
sudo apt install -y zstd
chmod +x ZED_SDK_Tegra_L4T*.zstd.run
./ZED_SDK_Tegra_L4T*.zstd.run -- silent   # space between "--" and "silent"
ls /usr/local/zed/zed-config.cmake        # must exist, otherwise the build of step 11 stops
```

**Newest SDK for this L4T version older than 5.0.7** (the build of step 11
stops with `compatible with requested version "5.0.7"`): the wrapper is checked
out at the release with the major and minor version of the installed SDK
([releases](https://github.com/stereolabs/zed-ros2-wrapper/releases); tags
`vX.Y.Z` from 5.2 on, `humble-vX.Y.Z` before), and step 11 runs again.

```bash
cd ~/ros2_ws/src/zed-ros2-wrapper
git fetch --tags
git checkout vX.Y.Z   # major and minor version of the installed SDK
```

### 7. LiDAR

| Model | Baud rate | Setting |
| --- | --- | --- |
| RPLIDAR A2M8 | 115200 | None (default) |
| RPLIDAR A2M12 | 256000 | `COBRAFLEX_LIDAR_MODEL=a2m12`, block at the end of this step |

**Cable.** A micro-USB **data** cable connects the adapter board of the LiDAR
to the Jetson. The 5 V cable supplied with the A2M12, like any charge-only
cable, only powers the adapter: no serial device appears.

```bash
lsusb | grep 10c4:ea60   # one line, Silicon Labs CP210x: the LiDAR adapter
sudo cp ~/ros2_ws/src/sllidar_ros2/scripts/rplidar.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/rplidar       # -> ttyUSB0
```

**Only for an A2M12:**

```bash
echo 'export COBRAFLEX_LIDAR_MODEL=a2m12' >> ~/.bashrc
```

### 8. Lane camera

The CSI lane camera (IMX219-160) requires the camera overlay of JetPack, set
once with the Jetson-IO tool:

```bash
sudo /opt/nvidia/jetson-io/jetson-io.py
```

Menu entries in order: *Configure Jetson 24pin CSI Connector*, *Configure for
compatible hardware*, *Camera IMX219 Dual*, *Save pin changes*, *Save and
reboot to reconfigure pins*. After the reboot, in a new SSH terminal:

```bash
ls /dev/video*   # /dev/video0
gst-launch-1.0 nvarguscamerasrc sensor-id=0 num-buffers=30 ! fakesink   # ends with "Got EOS"
```

**Check fails with `sensor-id=0` and succeeds with `sensor-id=1`:** the camera
is on the other CSI connector; the lane camera node reads sensor 0.

### 9. Gazebo Harmonic

```bash
sudo curl https://packages.osrfoundation.org/gazebo.gpg \
  --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] \
  http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update && sudo apt install -y gz-harmonic
gz sim --version                       # Gazebo Sim, version 8.x

echo "export GZ_VERSION=harmonic" >> ~/.bashrc
export GZ_VERSION=harmonic

cd ~/ros2_ws/src
git clone -b humble https://github.com/gazebosim/ros_gz.git
cd ros_gz
for p in ros_gz ros_gz_image ros_gz_point_cloud ros_gz_sim_demos test_ros_gz_bridge ros_ign*; do
  touch "$p/COLCON_IGNORE"
done
```

**Required also without a monitor:** without `ros_gz` in `src/`, rosdep of
step 11 installs the bridge for Gazebo Fortress.

**`GZ_VERSION=harmonic` before every rosdep run and every build:** without it,
rosdep installs a second Gazebo (Fortress, `ignition-*` packages). The line in
`~/.bashrc` sets it in every new terminal.

### 10. Swap file

The Orin Nano shares 8 GB between CPU and GPU; without a swap file, the kernel
kills the compiler and the build of step 11 stops without a compiler error.

```bash
sudo fallocate -l 8G /swapfile
sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile
echo "/swapfile none swap sw 0 0" | sudo tee -a /etc/fstab
free -h   # line "Swap:" with at least 8 GiB
```

**Swap file from an earlier installation** (`swapon --show` lists
`/swapfile`): the step is skipped.

### 11. Build

Dependencies:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
export GZ_VERSION=harmonic
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

The output ends with `#All required rosdeps installed successfully` and
contains no line that starts with `ERROR:`. **Any `ERROR:` line**, also above
the success line: [Troubleshooting](#robot) before the build.

Build:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
export GZ_VERSION=harmonic
MAKEFLAGS="-j2" colcon build --symlink-install --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
```

- **Only this build command on the Jetson**, also for later builds; a plain
  `colcon build` runs out of memory. One package: the same command with
  `--packages-select <package>`. The full build takes considerably longer than
  on the lab PC.
- **Sources added to `src/`, or checked out at another release:** the
  dependency block runs again before the build.

### 12. Object detection model

The detector runs a TensorRT engine, built on the Jetson from the ONNX model
exported on the lab PC ([README of the package](../src/cobraflex_detection/README.md#model)).

Robot:

```bash
mkdir -p ~/models
python3 -c "import tensorrt; print(tensorrt.__version__)"   # prints a version
```

Lab PC:

```bash
scp ~/models/yolo11n.onnx <user>@<car>:~/models/
```

Robot (several minutes):

```bash
/usr/src/tensorrt/bin/trtexec --onnx=$HOME/models/yolo11n.onnx \
  --saveEngine=$HOME/models/yolo11n.engine --fp16
```

**`import tensorrt` fails:** `sudo apt install nvidia-jetpack`, then the block
again. **After a JetPack update** the engine is built again; it is specific to
the TensorRT release.

### 13. Check

```bash
source ~/ros2_ws/install/setup.bash
ros2 pkg list | grep -E 'cobraflex|safety_cage|sllidar_ros2|zed_wrapper|ros_gz'   # 12 lines
gz sim --version                                      # Gazebo Sim, version 8.x
echo $GZ_VERSION                                      # harmonic
python3 ~/ros2_ws/tools/lidar_check.py /dev/rplidar   # "... hardware OK"
```

LiDAR with ROS, baud rate of the model of this car:

```bash
ros2 run sllidar_ros2 sllidar_node --ros-args -p channel_type:=serial \
  -p serial_port:=/dev/rplidar -p serial_baudrate:=256000 -p frame_id:=lidar_link   # A2M8: 115200
```

In a second terminal, `ros2 topic hz /scan` shows about 10 Hz; Ctrl+C stops
both. Gazebo, with a monitor attached to the Jetson:
`ros2 launch cobraflex gazebo.launch.py`.

### 14. Domain of the car

```bash
echo "export ROS_DOMAIN_ID=<id>" >> ~/.bashrc   # the same line on the paired lab PC
ros2 daemon stop
```

Next: preparation and bring-up,
[3_ROBOT_OPERATION.md §4 to §6](3_ROBOT_OPERATION.md#4-preparation).

---

## Troubleshooting

### Both machines

| Symptom | Cause | Solution |
| --- | --- | --- |
| `Unable to locate package ros-jazzy-…` or `ros-humble-…` | Ubuntu release of the other machine (Jazzy: 24.04, Humble: 22.04), or Ubuntu 26.04 (`resolute`) | Ubuntu 24.04 (`noble`) on the lab PC, 22.04 (`jammy`) on the Jetson |
| `NO_PUBKEY F42ED6FBAB17C654` together with `curl: command not found` | `curl` missing; the broken repository entry stops every `apt update` | `sudo rm /etc/apt/sources.list.d/ros2.list`, `sudo apt update`, `sudo apt install curl`; then the ROS 2 step again, one command at a time |
| `git clone`: `… already exists and is not an empty directory` | `~/ros2_ws` exists | Lab PC [step 3](#3-repository), robot [step 4](#4-repository) |
| Python changes have no effect | Built without `--symlink-install` | Build again with the flag |

### Robot

| Symptom | Cause | Solution |
| --- | --- | --- |
| `apt update`: `EXPKEYSIG F42ED6FBAB17C654`; apt or rosdep: `404 Not Found` for `ros-humble-…` | Expired ROS signing key | Check 1 of [step 2](#2-ros-2-humble) |
| rosdep: `Cannot locate rosdep definition for [zed_description]` | Old rosdep index | `rosdep update` |
| `zed_components`: `Could not find a package configuration file provided by "ZED"`; colcon aborts the other packages | ZED SDK not installed | [Step 6](#6-zed-sdk), then [step 11](#11-build) again |
| `zed_components`: `Could not find a package configuration file provided by "nmea_msgs"` (after a warning for `"zed_msgs"`) or `"nlohmann_json"` | rosdep not run before the build, or failed | Dependency block of [step 11](#11-build) until it ends without `ERROR:` |
| `zed_wrapper` does not build for another reason | JetPack development packages missing | `sudo apt install nvidia-jetpack nvidia-jetpack-dev` |
| `package 'joint_state_publisher' not found`, or another dependency of `cobraflex` | Repository not cloned as `~/ros2_ws`; rosdep did not see the project packages | [Step 4](#4-repository) |
| `Package 'sllidar_ros2' not found` after a build | Build stopped by another package, or workspace not sourced | Build command of [step 11](#11-build) with `--packages-up-to sllidar_ros2`; `source install/setup.bash` |
| Serial port: permission denied | User not in `dialout` | Last line of [step 3](#3-project-packages), then log in again |
| No `/dev/ttyUSB0`; `sllidar_node`: `Error, unexpected error, code: 80008004` | Power-only or charge-only cable | Micro-USB data cable ([step 7](#7-lidar)) |
| `sllidar_node`: `SL_RESULT_OPERATION_TIMEOUT` | Baud rate of the other model, or LiDAR not answering | `COBRAFLEX_LIDAR_MODEL` ([step 7](#7-lidar)); `tools/lidar_check.py` separates hardware from configuration |
| `No such file or directory: …/sllidar_a2m12_launch.py` | The upstream file name contains a space | `cobraflex_sensors.launch.xml`, which starts the node directly |
| A2M12 motor still after power-on | Normal: the driver starts the motor | None |
| `tools/lidar_check.py`: no answer while the launch works | Port held by a running LiDAR node | Stop the launch; the script lists the processes that hold the port |
| No `/dev/video0`, or `nvarguscamerasrc`: no cameras available | Camera overlay not set, or flat cable not seated | [Step 8](#8-lane-camera); cable contacts on both ends |
| `Unable to locate package ros-humble-ros-gzharmonic` | Not available for arm64 | `ros_gz` from source ([step 9](#9-gazebo-harmonic)) |
| `ros_gz_sim`: `Could not find a package configuration file provided by "gz-math7"` | Gazebo Harmonic not installed | [Step 9](#9-gazebo-harmonic); `dpkg -l libgz-math7-dev` shows `ii` |
| `package 'ros_gz_sim' not found` or `package 'ros_gz_bridge' not found` | `ros_gz` missing in `src/`, or its build stopped | [Step 9](#9-gazebo-harmonic), then [step 11](#11-build) |
| rosdep installs `ignition-*` packages (Gazebo Fortress) | `GZ_VERSION` not set during rosdep | `export GZ_VERSION=harmonic`; remove the Fortress packages (`apt list --installed \| grep ignition`) |
| Build stops without a compiler error; `sudo dmesg \| grep -i oom` shows a killed `cc1plus` | Out of memory | [Step 10](#10-swap-file); build with `MAKEFLAGS="-j1"` |
| colcon: `The path '…/ros2_ws/src/install' in the environment variable COLCON_PREFIX_PATH doesn't exist` | A build was once run inside `src/`, and its install space was sourced | `rm -rf ~/ros2_ws/src/{build,install,log}`; remove the line that sources `src/install/setup.bash` from `~/.bashrc`; new terminal |
| `gz sim` keeps using the CPU after Gazebo was closed | Gazebo server left running | `pkill -f "gz sim"` |

---

## Further documentation

- [2_USAGE.md](2_USAGE.md): simulation, SLAM, navigation and lane keeping
- [3_ROBOT_OPERATION.md](3_ROBOT_OPERATION.md): setup card, bring-up and operation of the robot
- [09 · Multi-machine networking](concepts/09_multi_machine_networking.md): lab network, DDS, and Humble and Jazzy in one ROS 2 graph
- [Mathematical Model](../assets/Mathematical%20Model/README.md): kinematics, control and parameters
