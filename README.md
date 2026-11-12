<div align="center">

# match_mobile_robotics_jazzy

ROS 2 Jazzy (Ubuntu 24.04) mobile & manipulator robotics simulation + control workspace

</div>

**Required: configure your workspace path in `~/.bashrc` before using these commands.**
Replace the example directory below with the actual name and location of your
workspace. `WS` must point to the workspace root containing `src/`, not to a
repository inside `src/`. There is no automatic workspace discovery.

```bash
# Add these lines to ~/.bashrc; adjust the workspace folder to match your setup.
export WS="$HOME/your_workspace_folder"
source /opt/ros/jazzy/setup.bash
if [ -f "$WS/install/setup.bash" ]; then
    source "$WS/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-62}"
```

Then reload and verify the configured path:

```bash
source ~/.bashrc
printf 'Workspace: %s\n' "$WS"
test -d "$WS/src" && echo "Workspace src directory found" || echo "Fix WS in ~/.bashrc"
```

Check that the printed path matches your actual workspace folder name. Update
`WS` whenever you move or rename the workspace. Remote workspaces can differ;
set `REMOTE_WS` or the GUI's Remote WS field to the path on the remote computer.


## Overview

For local stationary multi-UR clients, see the
[MATCH UR-only adapter](ur_robot/match_ur_hardware/README.md). The UWA client
uses it under ROS 2 Lyrical with its own inventory/UI; existing MuR launches
and their defaults remain unchanged. Motion controllers start inactive.

This repository is a ROS 2 Jazzy monorepo-style workspace containing simulation, description, control, navigation and utility packages for multiple mobile robot platforms (MiR-like, MUR, UR arm in Gazebo / gz sim) plus example four–wheel-steering control.

Key components:

* `match_gazebo`: Launches Gazebo (Ignition / gz sim) worlds (maze, empty) and bridges selected topics via `ros_gz_bridge`.
* `mir_*` packages: Description, drivers, actions, navigation, REST API, messages/services for a MiR-style platform.
* `mur_*` packages: Description, MoveIt config, simulation launch for a MUR (mobile manipulator) configuration.
* `ur_robot`: Upstream UR (Universal Robots) simulation integration (gz based) via included `.repos` manifests.
* `velocity_pub`: Example four wheel steering velocity + steering angle commander driven by joystick (`sensor_msgs/Joy`).

> NOTE: Some sub-packages have `COLCON_IGNORE` to exclude them until their dependencies are satisfied or they are ready.

## Prerequisites

Tested on Ubuntu 24.04 (Noble) with ROS 2 Jazzy.

### Reproducible hardware-host provisioning

Robot control PCs use checked-in profiles under `config/host_profiles`. The
provisioner is deliberately split at the reboot boundary:

```bash
# Safe diagnosis; makes no changes.
./provision_mur_host.sh --profile mur620b --check --stage system --user rosmatch

# Run this one command interactively so the sudo password is never stored.
sudo ./provision_mur_host.sh --profile mur620b --apply --stage system --user rosmatch
sudo reboot

# Can also be applied separately to an already provisioned control PC. This
# enables GDM automatic login, disables GNOME blanking/dimming/locking and
# prevents system suspend/hibernate for an always-on operator display.
sudo ./provision_mur_host.sh --profile mur620b --apply --stage display --user rosmatch

# Only after uname reports a PREEMPT_RT realtime kernel:
sudo ./provision_mur_host.sh --profile mur620b --apply --stage software --user rosmatch
```

The system stage backs up the existing GRUB, limits, package, hosts, GDM,
dconf and NetworkManager state under `/var/backups/mur-host-provision`. It
retains the generic kernel as a GRUB fallback and does not disable a temporary
USB network connection. Its operator-display configuration is enforced through
system dconf locks so later desktop settings cannot accidentally re-enable
blanking. The software stage imports the immutable companion revisions from
`workspace.repos`, initializes submodules and installs dependencies with
`rosdep`. It does not launch or move any robot.

1. Install ROS 2 Jazzy base + desktop + dev tools and dependencies (gz sim, control, MoveIt, etc.). An example script is provided in `ROS2_setup.sh` (review before executing):

```bash
chmod +x ROS2_setup.sh
./ROS2_setup.sh   # optional convenience; may prompt for sudo
```

2. Source ROS 2 environment (add to your shell RC if desired):

```bash
source /opt/ros/jazzy/setup.bash
```

3. Install additional system packages (if not already present):

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-moveit-py ros-jazzy-srdfdom joystick
sudo apt install -y ros-jazzy-pcl-ros ros-jazzy-pcl-conversions ros-jazzy-pcl-msgs  # required by ira_laser_tools (scan merging)
```

4. (Optional) Install `joy` package for joystick input:

```bash
sudo apt install -y ros-jazzy-joy
```

## Clone & Import External Dependencies

If you have not yet cloned this repository:

```bash
mkdir -p ~/ws/src
cd ~/ws/src
git clone https://github.com/match-ROS/match_mobile_robotics_jazzy.git
git -C match_mobile_robotics_jazzy submodule update --init --recursive
cd ..
```

Import any referenced external repositories (for UR simulation, etc.) using the provided `.repos` files (select the one matching Jazzy when relevant):

```bash
vcs import src < src/match_mobile_robotics_jazzy/ros2.repos
```

If `vcs` is missing:

```bash
sudo apt install -y python3-vcstool
```

## Build

From the workspace root (one level above `src/`):

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --event-handlers console_direct+ \
  --metas src/match_mobile_robotics_jazzy/colcon.meta \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
```

The metadata file builds the Ewellix `serial` submodule with position-independent
code, which is required because `ewellix_driver` links it into a shared library.

Then source the local overlay:

```bash
source install/setup.bash
```

Re-build after changes:

```bash
colcon build --packages-select <pkg_name>
```

Run tests (copyright / lint / style):

```bash
colcon test --packages-select match_gazebo
colcon test-result --verbose
```

## GUI desktop shortcuts (commissioning on the operator PC)

After building the workspace, install the three GUI shortcuts as part of the
initial setup on each Ubuntu operator PC. The companion repository
`match_mur_gui` must be available at `$WS/src/match_mur_gui`, and the packages
`match_mur_gui`, `match_mocap_gui` and `match_mur_navigation` must be built.

```bash
for app in base mocap navigation; do
  python3 "$WS"/src/match_mur_gui/scripts/install_gui_desktop.py \
    --workspace "$WS" --app "$app" || break
done
```

This creates **MuR Basis-GUI**, **MuR Mocap** and **MuR Navigation** with their
icons on the desktop and in the application menu for the current user; no
`sudo` is needed. Double-click a shortcut to open the GUI. Each launcher sources
ROS 2 Jazzy and this workspace automatically, using ROS domain 62 unless
`ROS_DOMAIN_ID` is already set. Installing the shortcuts does not start robot
hardware.

If Ubuntu requests it, right-click the desktop shortcut and select **Allow
Launching** (German: **Starten erlauben**). Re-run the installer after moving the
workspace. For individual setup, see the [Mocap GUI README](mocap/match_mocap_gui/README.md)
and [Navigation README](navigation/match_mur_navigation/README.md); the shared
installer is documented in `match_mur_gui/README.md`.

## Running Simulation (Gazebo / gz sim)

Launch gazebo with a world (default: `maze`):

```bash
ros2 launch match_gazebo gazebo.launch.py world:=maze
```

Available worlds are found in `match_gazebo/worlds/` (e.g. `empty`, `maze` – pass the base name).

The launch file internally:

* Sets `GZ_SIM_RESOURCE_PATH` to include package worlds.
* Includes `ros_gz_sim` launcher with `-v 4 -r` verbosity and real-time flag.
* Bridges topics via `ros_gz_bridge` for `/b_scan`, `/f_scan` (LaserScan) and `/clock`.

To list gz topics:

```bash
gz topic -l
```

## MUR Launch Examples

Single MUR (mur620a) using reusable base:

```bash
ros2 launch mur_launch_sim mur620.launch.py world:=maze
```

Multiple MUR robots (mur620a–d) in one world (first robot starts Gazebo, others reuse it):

```bash
ros2 launch mur_launch_sim multi_mur620.launch.py world:=maze
```

Customize spawn positions / names by cloning `multi_mur620.launch.py` or creating a new launcher that includes `mur_base.launch.py` with different `robot_name` / `x` / `y` arguments. Base arguments available:

* `robot_name` (namespace + entity name)
* `world` (only first include needs to start Gazebo with it)
* `x y z Y` (spawn pose; yaw in radians)
* `include_gz` (`true` only for first robot)
* `lidar_bridge` (bridge that robot's /scan)

Example custom include (second robot without starting gz):

```bash
ros2 launch mur_launch_sim mur_base.launch.py robot_name:=mur620b include_gz:=false x:=2.0 y:=1.0
```

## Real UR10e Driver

The real UR arm is started through the upstream `ur_robot_driver`, included in
this repository as a git submodule. The driver also needs the upstream
`ur_client_library`, included next to it:

```bash
git submodule update --init --recursive \
  ur_robot/Universal_Robots_ROS2_Driver \
  ur_robot/Universal_Robots_Client_Library
```

If you prefer the binary package instead of building the submodule, install it
from apt:

```bash
sudo apt install -y ros-jazzy-ur-robot-driver
```

When building from source, run colcon from the workspace root and restrict the
search paths to the UR sources. Do not run this from `~`, because colcon will
otherwise discover old workspaces and unrelated Python projects:

```bash
cd "$WS"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install \
  --base-paths \
    src/match_mobile_robotics_jazzy/ur_robot/Universal_Robots_Client_Library \
    src/match_mobile_robotics_jazzy/ur_robot/Universal_Robots_ROS2_Driver \
  --packages-up-to ur_robot_driver \
  --allow-overriding ur_controllers ur_dashboard_msgs ur_moveit_config
```

Make sure the robot has the External Control URCap installed and that the teach
pendant program is started. Then launch the driver with the robot controller IP:

```bash
ros2 launch mur_launch_sim ur10e_driver.launch.py robot_ip:=192.168.12.148
```

If the robot cannot connect back to this ROS PC, pass the PC IP explicitly:

```bash
ros2 launch mur_launch_sim ur10e_driver.launch.py \
  robot_ip:=192.168.12.148 \
  reverse_ip:=192.168.12.18
```

The launch defaults to `ur_type:=ur10e` and starts
`scaled_joint_trajectory_controller`, which is the usual controller for real UR
trajectory execution. It remaps the UR driver's robot description to
`/ur/robot_description` so it cannot collide with other publishers such as the
OAK camera description.

## Four Wheel Steering Example (`velocity_pub`)

The `velocity_pub` package publishes steering positions and wheel velocities to controllers at:

* `/forward_position_controller/commands` (`Float64MultiArray` 4 elements)
* `/forward_velocity_controller/commands` (`Float64MultiArray` 4 elements)

Launch the node:

```bash
ros2 launch velocity_pub four_ws_control.launch.py
```

Modes (selected from joystick buttons in `robot_control.py`):

1. Opposite phase (LB)
2. In-phase (A)
3. Pivot turn (RB)
4. None (default / others)

Axes mapping (Xbox layout):

* `axes[1]` forward/back (linear x)
* `axes[0]` lateral (linear y)
* `axes[3]` yaw (angular z)

> Currently the script zeroes steering positions and sets wheel velocities to 0.5 each cycle (lines near the end of `timer_callback`) – adjust logic before deployment.

## Package Notes

* [`match_mur_navigation`](navigation/match_mur_navigation/README.md) extends the MuR base GUI with Mocap-referenced mapping, standalone SLAM, robot-specific RViz and Nav2 map export. Start with `ros2 run match_mur_navigation navigation_gui` after building the package.
* Some packages (e.g. `mir_driver`, `mir_navigation`) require additional hardware / map / config assets; ensure their dependencies are installed or selectively build using `--packages-select`.
* Ignore packages by creating a `COLCON_IGNORE` file in their directory (already used for some doc folders).
* UR simulation support: Use provided `ur_simulation_gz.jazzy.repos` if you want the full UR environment.

## Development Workflow

Formatting / lint (Python):

```bash
pip install black==24.4.2
black .
```

General ROS code style: run `ament_lint_auto` through colcon tests where configured.

Environment convenience:

Add to `~/.bashrc`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ws/install/setup.bash
export ROS_DOMAIN_ID=0  # or set per project
```

## Troubleshooting

| Issue | Cause | Fix |
|-------|-------|-----|
| `package not found` | Overlay not sourced | `source install/setup.bash` |
| Missing `/clock` | Bridge not running | Ensure `match_gazebo` launch ran; check `ros2 node list` |
| Joystick no messages | `joy` not installed / permissions | Install `ros-jazzy-joy`; run `sudo chmod a+rw /dev/input/js*` |
| Build fails for UR | External repos missing | Run `vcs import` with correct `.repos` file |

## Contributing

1. Fork & create feature branch.
2. Add / update tests or simulation launch instructions if behavior changes.
3. Run formatting & lint tests.
4. Submit PR with concise description & reproduction / launch steps.

## License

See `LICENSE` file.

---

Feel free to open issues for missing instructions or feature requests.
