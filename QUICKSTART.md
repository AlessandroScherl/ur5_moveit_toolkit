# Quickstart: UR5 + MoveIt on a fresh laptop

From a clean Ubuntu install to moving the UR5, first in simulation and then on the real robot.

**You need:** Ubuntu 24.04 LTS installed natively (not in a VM) and an Ethernet port for the
real robot. No GPU is needed. Do not activate conda in robot terminals.

> **Safety.** Run everything in simulation first. On the real robot, keep the speed slider at
> 10–30 % and the emergency stop within reach. Only one laptop controls the robot at a time.

## 1. Install ROS 2 Jazzy

```bash
sudo apt update && sudo apt install -y software-properties-common curl git
sudo add-apt-repository -y universe
ver=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F tag_name | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt install -y ros-jazzy-desktop
```

## 2. Install and build the toolkit

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ur5_ws/src && cd ~/ur5_ws/src
git clone https://github.com/AlessandroScherl/ur5_moveit_toolkit.git
./ur5_moveit_toolkit/install_dependencies.sh
sudo apt install -y ros-jazzy-ros2controlcli
cd ~/ur5_ws && colcon build --symlink-install
```

## 3. Set up your shell

```bash
cat >> ~/.bashrc <<'EOF'
source /opt/ros/jazzy/setup.bash
source ~/ur5_ws/install/setup.bash
export ROS_DOMAIN_ID=37 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
EOF
```

Log out and back in, then check that no other ROS system is visible. This must print nothing:

```bash
ros2 daemon stop
ros2 node list
```

> **Do not skip the `export` line.** By default ROS 2 talks to every ROS computer on your
> network, including over Wi-Fi. Two robots both use names like `/controller_manager`, so your
> commands could reach someone else's robot, and theirs could reach yours. This line keeps ROS
> on your laptop. The UR driver still works, because it reaches the robot over plain TCP.

## 4. Try it in simulation

Use a separate terminal for each step.

```bash
# T1: fake robot. It goes quiet when it is ready; that is not a hang.
ros2 launch ur5_moveit_toolkit ur5_driver.launch.py use_mock_hardware:=true robot_ip:=0.0.0.0

# T2: start after T1 is quiet, then wait for "You can start planning now!"
ros2 launch ur5_moveit_toolkit ur5_moveit.launch.py

# T3
ros2 run ur5_moveit_toolkit status
ros2 run ur5_moveit_toolkit move_joints --deg 0 -90 90 -90 -90 0
ros2 run ur5_moveit_toolkit move_tcp --dz -0.05
```

In RViz, drag the marker at the tool, then press **Plan**, check the preview, and press
**Execute**. Choose a planner in the **Context** tab.

## 5. Connect to the real robot

The robot is already configured at `10.0.0.30`, so nothing changes on the pendant. Connect your
laptop to the robot with an Ethernet cable. Find your Ethernet name with `ip -brief link`, then
set a static address:

```bash
sudo nmcli connection add type ethernet ifname <ETHERNET_NAME> con-name ur5 ipv4.method manual ipv4.addresses 10.0.0.38/24
sudo nmcli connection up ur5
ping -c 3 10.0.0.30
```

Every laptop needs its own address. Use `10.0.0.38`, `.39` and so on, but not `.30` (the robot)
or `.37` (taken).

## 6. Move the real robot

The robot must be on with brakes released, and no program playing on the pendant.

```bash
# T1: wait for it to go quiet. There must be no FATAL line.
ros2 launch ur5_moveit_toolkit ur5_driver.launch.py robot_ip:=10.0.0.30

# T2: start after T1 is quiet, then wait for "You can start planning now!"
ros2 launch ur5_moveit_toolkit ur5_moveit.launch.py

# T3: must show "Motion mode: trajectory", and the joints must match the pendant
ros2 run ur5_moveit_toolkit status
```

Add `camera_mount:=false` to T1 if the RealSense bracket is not on the arm.

Add the table so MoveIt does not plan through it. Change the size and position to match your
table, and check that the box appears in RViz:

```bash
python3 -c "
import time
from ur5_moveit_toolkit import UR5
with UR5() as r:
    r.add_box('table', (1.5, 1.5, 0.02), (0.0, 0.0, -0.02)); time.sleep(1)"
```

First move, 2 cm straight up. Check that the space above the tool is clear:

```bash
ros2 run ur5_moveit_toolkit move_tcp --dz 0.02
```

## Troubleshooting

| Symptom | Fix |
|---|---|
| `ros2 node list` shows nodes you did not start | Stop. Check the `export` line in step 3, then open a new terminal. |
| `FATAL` in T1, or MoveIt plans but cannot execute | Close all terminals and start again, waiting for T1 to go quiet before T2. |
| Ping says `Destination Host Unreachable` | Check the cable, and that the pendant's *Setup Robot → Network* shows connected with a static address. |
| Protective stop | Unlock it on the pendant, then run `ros2 service call /io_and_status_controller/resend_robot_program std_srvs/srv/Trigger` |
| Calibration `ERROR` in T1 | Does not stop planning, but poses can be slightly off. |
| `ros2 run` or `rclpy` fails with import errors | Conda is active. Run `conda deactivate` or open a new terminal. |

## Harmless messages

- `Could not enable FIFO RT scheduling policy`
- `No 3D sensor plugin(s) defined for octomap updates`
- `Action server: /recognize_objects not available`
- A `move_group` segmentation fault after Ctrl+C. Wait for the prompt before relaunching.

More detail: [README](README.md) and [docs/](docs/).
