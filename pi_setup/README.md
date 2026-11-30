# Raspberry Pi setup
Files to start the robot automatically on boot and to connect the laptop to it over Zenoh. Run everything on the Pi unless noted otherwise.

| File | Install location | Purpose |
|------|------------------|---------|
| `udev.d/99-esp32.rules` | `/etc/udev/rules.d/` | Stable `/dev/esp32` name for the ESP32 (CH340, `1a86:7523`) |
| `start_robot.sh` | `/home/mypi/` | Updates, builds and launches the code, called from mobile_robot.service |
| `systemd/mobile_robot.service` | `/etc/systemd/system/` | Runs `/home/mypi/start_robot.sh` on boot with `RMW_IMPLEMENTATION=rmw_zenoh_cpp`, restarts on failure |
| `systemd/zenoh_router.service` | `/etc/systemd/system/` | Zenoh router (`rmw_zenohd`) on port 7447, runs independently of the robot |
| `zenoh_router_laptop.sh` | laptop, run from the repo | Laptop Zenoh router connected to the Pi's router |

## Install
Follow these instructions to setup the automatic on boot launch - only needs to be done once
```bash
cd pi_setup
sudo cp udev.d/99-esp32.rules /etc/udev/rules.d/
sudo cp systemd/mobile_robot.service systemd/zenoh_router.service /etc/systemd/system/

sudo udevadm control --reload-rules
sudo udevadm trigger
ls -l /dev/esp32                      # should point to ttyUSB0

sudo systemctl daemon-reload
sudo systemctl enable --now zenoh_router mobile_robot
```
For the Zenoh part (package, shell rc) see "ROS 2 over Zenoh" below, do it before enabling the units.

## Code updates on start
On every (re)start `start_robot.sh` gets the latest code before it launches:
- No `/home/mypi/robot_ws/src/mobile_robot`: clones the `dev` branch from GitHub.
- Otherwise: fetches `dev` and checks out `origin/dev`. Uncommitted changes in the checkout are left alone, the update is skipped with a warning.
- Gets the source dependencies (`xv_11_driver`) at the commits pinned in `dependencies.repos` with `vcs import`, next to `mobile_robot` in `src/`.
- Runs `colcon build --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF` (tests only run in CI) in `/home/mypi/robot_ws` only when the commit of a repo in `src/` differs from the last successful build (stored in `install/.src_commits`) or no install exists.
- Offline, a git timeout (60 s) or a failed build only log a `WARNING` (`journalctl -u mobile_robot`) and the last installed build is launched. A failed build is retried on the next start.

The branch is `BRANCH=dev` at the top of the script, switch it to `main` once `main` is stable.

## Prerequisites
- `/home/mypi/start_robot.sh` exists, is executable and ends with `exec ros2 launch ...` so signals reach the launch
- ROS 2 kilted (`/opt/ros/kilted`), `git`, `colcon`, `vcs` (`python3-vcstool`) and `ros-kilted-rmw-zenoh-cpp` are installed, the build dependencies are installed (rosdep)
- Nav2 (`nav:=true`): the single packages, not `navigation2` (rosdep installs the same from `package.xml`):
  ```bash
  sudo apt install ros-kilted-nav2-controller ros-kilted-nav2-planner ros-kilted-nav2-behaviors \
    ros-kilted-nav2-bt-navigator ros-kilted-nav2-waypoint-follower ros-kilted-nav2-lifecycle-manager \
    ros-kilted-nav2-costmap-2d ros-kilted-nav2-navfn-planner ros-kilted-nav2-regulated-pure-pursuit-controller
  ```
  On the laptop running RViz also `ros-kilted-nav2-rviz-plugins` (for `mobile_robot.rviz`).
- `src/xv_11_driver` is missing or a clone of `michmos/xv_11_driver`: `vcs import` refuses to touch a clone of another URL (e.g. upstream `mjstn/xv_11_driver`), move it out of `src/` once
- user `mypi` is in the `dialout` group
- `serial_port` in `mobile_robot_nodes/description/ros2_control.xacro` is `/dev/esp32`

## Usage

```bash
sudo systemctl stop mobile_robot          # before manual launches (serial port)
sudo systemctl restart mobile_robot
journalctl -u mobile_robot -f             # logs
journalctl -u zenoh_router -f             # router logs
journalctl -u mobile_robot -p err --since "10 min ago"  # errors only
sudo systemctl reset-failed mobile_robot  # after the restart limit was hit
```

The service gives up after 5 starts within 90 s (`StartLimit*` in the unit).

The launch also ends (and the service restarts it) when the ESP32 hardware component leaves the `active` state at runtime, e.g. after a failed handshake: the `hardware_watchdog` node exits then, see "Hardware watchdog" in `OVERVIEW.md`. `ros2 launch` exits with code 0 in that case, hence `Restart=always`.

## ROS 2 over Zenoh
Pi and laptop use `rmw_zenoh_cpp` instead of Fast DDS: over Wi-Fi, Fast DDS multicast discovery collapses once Nav2 and RViz run (SSH drops, RViz goals never reach the Pi). Every ROS 2 process connects to the Zenoh router on its own machine (`tcp/localhost:7447`), and the laptop's router connects to the Pi's router. Without a local router, ROS 2 processes don't see each other. CI and the launch tests stay on Fast DDS.

The Pi's router is `zenoh_router.service`, `mobile_robot.service` sets `RMW_IMPLEMENTATION` itself. Interactive shells (`ros2` CLI, RViz) need `RMW_IMPLEMENTATION=rmw_zenoh_cpp` in the shell rc on both machines, processes with a different RMW don't see the robot.

The laptop router needs the Pi's mDNS name (e.g. `somePi.local`) or an IP with a DHCP reservation:
```bash
pi_setup/zenoh_router_laptop.sh somePi.local   # keep it running in its own terminal
```

### Setup checklist
On the Pi (user shell is zsh):
```bash
sudo apt update && sudo apt install ros-kilted-rmw-zenoh-cpp
source /opt/ros/kilted/setup.zsh                  # re-source, else libzenohc.so is not found
echo 'export RMW_IMPLEMENTATION=rmw_zenoh_cpp' >> ~/.zshrc
export RMW_IMPLEMENTATION=rmw_zenoh_cpp

cd ~/robot_ws/src/mobile_robot/pi_setup          # checkout that contains zenoh_router.service
sudo cp systemd/zenoh_router.service systemd/mobile_robot.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now zenoh_router
sudo systemctl restart mobile_robot
ros2 daemon stop                                   # the daemon still runs with the old RMW

systemctl status zenoh_router mobile_robot         # both active
ros2 topic list                                    # robot topics, e.g. /scan, /odom
```

On the dev machine/laptop (`~/.bashrc` or `~/.zshrc`, `setup.bash` or `setup.zsh` matching the shell):
```bash
sudo apt update && sudo apt install ros-kilted-rmw-zenoh-cpp
source /opt/ros/kilted/setup.bash                 # re-source, else libzenohc.so is not found
echo 'export RMW_IMPLEMENTATION=rmw_zenoh_cpp' >> ~/.bashrc
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 daemon stop

getent hosts somePi.local                          # must print the Pi's IP
pi_setup/zenoh_router_laptop.sh somePi.local       # terminal 1, keep running

# terminal 2 (new shell, so the rc changes apply)
ros2 topic list                                    # shows the Pi's topics
ros2 topic echo /odom --once
# start RViz with the Nav2 setup, send a "Nav2 Goal": the robot drives,
# journalctl -u mobile_robot -f on the Pi shows bt_navigator accepting the goal
```

### Troubleshooting
- `libzenohc.so: cannot open shared object file`: the shell was sourced before the package was installed. Re-source `/opt/ros/kilted/setup.bash` (`setup.zsh`) or open a new shell; the library is in `/opt/ros/kilted/opt/zenoh_cpp_vendor/lib`.
- No topics from the other machine: check `getent hosts somePi.local` on the laptop, that both routers run (`systemctl status zenoh_router` on the Pi, the script on the laptop) and that `echo $RMW_IMPLEMENTATION` is `rmw_zenoh_cpp` in every shell. After switching the RMW, `ros2 daemon stop`.
- ROS 2 processes log that they can't connect to a Zenoh router: no router runs on this machine.
