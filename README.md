# neoracer_ros2_driver

ROS 2 driver for the NeoRacer V1, a 1:12-scale autonomous Ackermann-steering racing robot built by [Neobotics Foundation](https://github.com/Neobotics-Foundation-Inc) in collaboration with Seeed Studio.

## Contents

- [Hardware](#hardware)
- [Architecture](#architecture)
- [Quickstart (fresh JetPack 6.2 install)](#quickstart-fresh-jetpack-62-install)
- [The `racecar` shell tool](#the-racecar-shell-tool)
- [Networking (optional)](#networking-optional)
- [Autonomy: SLAM](#autonomy-slam)
- [Navigation](#navigation)
  - [Planner](#planner)
- [Web dashboard](#web-dashboard)
- [Lab dashboards](#lab-dashboards)
- [Battery guard](#battery-guard)
- [Terminal app](#terminal-app)
- [Files app](#files-app)
- [Car Profile app](#car-profile-app)
- [Handbook](#handbook)
- [Hardware health](#hardware-health)
- [Jupyter notebooks and the student library](#jupyter-notebooks-and-the-student-library)
- [GPU stack](#gpu-stack)
- [Object detection](#object-detection)
- [Checking lidar health](#checking-lidar-health)
- [Coexisting with the vendor workspace](#coexisting-with-the-vendor-workspace)
- [Manual build](#manual-build)
- [Launch](#launch)
- [Troubleshooting](#troubleshooting)
- [Changelog](#changelog)
- [License](#license)
- [Citation](#citation)

## Hardware

| Subsystem | Component | Interface | udev symlink |
|---|---|---|---|
| Drive / steering / IMU / odometry / RC | Seeed OSRbot **ESP32** (OSCORE_NEO) | USB-CDC | `/dev/osrbot_base` |
| 2D LIDAR | RichBeam **LakiBeam1** | Ethernet over USB-C (UDP), sensor at `192.168.8.2` | — |
| Forward camera | USB webcam (MJPG) | USB | `/dev/osrbot_usb_cam` |
| Display | 8×8 LED dot matrix | USB-UART | `/dev/osrbot_led_matrix` |
| Manual control | **FlySky** RC transmitter | receiver wired to the ESP32 | — |
| Compute | Jetson Orin Nano (Seeed reComputer J4012) | — | — |

All `/dev/osrbot_*` paths are stable udev symlinks installed by `scripts/setup_udev.sh`, so devices won't shift between `ttyACM0` and `ttyACM1` across reboots.

One ESP32 carries the IMU, wheel odometry, the FlySky receiver, and the motor ESC. A single `controller` node owns that serial link; there is no separate IMU, PWM, or joystick driver.

## Architecture

```
FlySky RC ──(ESP32)──> controller ──/joy──> gamepad_node ──/gamepad_drive──┐
                          │                                                ├──> mux_node ──/mux_out──> throttle_node ──/motor──┐
                          │        student library ─────────────/drive─────┘   (ESP32 mode switch: up manual, down auto)       │
                          │                                                                                                   │
                          └──> /imu/fused, /odom, /battery/state              controller writes "v <m/s> <deg>" to the ESP32 <───────┘

LakiBeam1 ──(UDP)──> lakibeam1_scan_node ──/scan
USB webcam ────────> camera ──/camera/color  (JPEG-in-Image) ──> inference_node ──/edgetpu/inference
student library ──/dotmatrix/text──> led_matrix ──(USB-UART)──> 8×8 display
battery_guard ──/dotmatrix/alert──> led_matrix  (LOW BATT or CHARGE NOW while the pack is low, ahead of the student's text)
```

Published topics:

- `/imu/fused` (sensor_msgs/Imu), `/odom` (nav_msgs/Odometry), `/battery/state` (sensor_msgs/BatteryState): from the ESP32 V1.1 firmware state frame
- `/joy` (sensor_msgs/Joy): synthesized from FlySky RC channels
- `/mag` (sensor_msgs/MagneticField): ESP32 magnetometer, Gauss converted to Tesla
- `/encoder/speed`, `/battery/voltage` (std_msgs/Float32), `/rc/channels` (std_msgs/Float32MultiArray): the scalar racecar_neo sensor topics the student library's `rc.physics` reads. Same data as `/odom`, `/battery/state`, and `/joy`, under the names the reference platform publishes
- `/rc/link` (std_msgs/Bool): whether the transmitter is present, from the raw FlySky channels; for the mux, not the student library
- `/odom/integrated` (nav_msgs/Odometry): the car's pose at 50 Hz from the state frame, for the calibration tools. `odometry.source` in `config/odom.yaml` picks the ESP32's own pose (`firmware`, the default) or an integration of the body speed and the gyro yaw rate (`integrated`). The controller also publishes its `odom -> base_link` transform, which SLAM and AMCL in the autonomy launch read
- `/scan` (sensor_msgs/LaserScan): LakiBeam1
- `/camera/color` (sensor_msgs/Image, `encoding: jpeg`): native MJPG passthrough at 60 fps. The `data` field is the raw JPEG byte stream, which the student library decodes with `cv2.imdecode`; the node does not decode and re-encode.
- `/edgetpu/inference` (vision_msgs/Detection2DArray): YOLO boxes for the frames on `/camera/color`, stamped with that frame's header. Off at boot by default; see [Object detection](#object-detection).
- `/diagnostics` (diagnostic_msgs/DiagnosticArray): the controller's ESP32 link report once a second (`controller: esp32 link`), and the inference node's health while it runs
- `/controller/firmware` (std_msgs/String, latched): the board's firmware version, `ProjectVer=<firmware build>, Proto=<protocol version>`, read once after the serial port opens and after each reopen; nothing is published until the board answers

The controller publishes `/imu/fused`, `/odom` and `/encoder/speed` only while each has a subscriber, and reads the subscriber counts once a second, so a program that subscribes gets its first message within about 2 s and the full rate from then on. Every other topic is never gated. See [Troubleshooting](#troubleshooting).

The control pipeline (`gamepad` → `mux` → `throttle` → `/motor`) carries the Jetson's commands through one speed-limited path. The handset's mode switch selects who drives: **up** is manual, and the ESP32 drives from the sticks; **down** is autonomy, and the ESP32 follows the Jetson. The mux forwards any fresh `/drive` and publishes zero once it goes stale (`autonomy_passthrough`, the default; see `config/mux.yaml`). Every topic in the pipeline is normalized to `[-1, 1]`; top speed and steering limits live in `config/throttle.yaml`, and the normalized→m/s mapping in `config/controller.yaml`. A NaN or infinite `/drive` speed or steering angle reads as 0 in the throttle node, and the controller reads a NaN or infinite `/motor` field the same way, each field on its own, so a bad command stops the car in place of driving it at full speed. The lab dashboards skip a NaN or infinite tuning value, posted or in the car profile, and keep the old one.

Safety and uptime layers:

- **Mux** forwards fresh `/drive` and publishes zero once it is older than `command_timeout_sec` (0.5 s), so a stopped program stops the car. A lost handset does not zero it; see `config/mux.yaml`. While another source holds the [drive lease](#web-dashboard), a student program's commands are dropped, so a program started second does not drive against it.
- **Watchdog** (`scripts/watchdog.py`) supervises the control and sensor nodes, restarts a dead node, and monitors `/imu/fused` and `/scan` freshness.
- **Nine systemd units at boot** (`neoracer-{data,teleop,watchdog,dashboard,jupyter,mapview,profile,files,battery-guard}.service`), wired with `BindsTo=`/`Wants=` so the watchdog follows teleop up and down. `neoracer-autonomy.service` runs SLAM on top of teleop on demand. Setup installs it but does not enable it; see [Autonomy: SLAM](#autonomy-slam). `neoracer-terminal.service`, the terminal app on port 8091, is installed the same way and starts from its tile on the 8080 page; see [Terminal app](#terminal-app). `neoracer-planner.service`, the Planner on port 8090, is installed the same way and starts from its tile or from `racecar nav mission run`; see [Planner](#planner). nginx on port 80 serves every app at `http://<car>/<name>/`; see [Web dashboard](#web-dashboard). The battery guard, dashboard, map viewer, Planner, Car Profile, Files, terminal and watchdog units, the autonomy unit's stop step and the lab dashboard units start through `scripts/ros_exec.sh`, which sources ROS 2 Humble and the workspace.
- **Battery guard** (`scripts/battery_guard.py`) warns on every terminal, on the 8x8 display and on the 8080 page when the pack voltage is low. It warns only; the board stops the motor by itself below 10.8 V. See [Battery guard](#battery-guard).
- **Launch wrapper** (`scripts/launch_teleop.sh`) creates `~/logs/<timestamp>/`, updates `~/logs/latest`, sweeps FastRTPS SHM orphans, and `exec`s `ros2 launch` so systemd tracks the launch PID.

## Quickstart (fresh JetPack 6.2 install)

Target: **Jetson Orin Nano** (Seeed reComputer J4012) running JetPack 6.2: Ubuntu 22.04.5 LTS (Jammy), Python 3.10, ROS 2 Humble. Humble is the only supported distro on Jammy.

### 1. Flash JetPack

Follow Seeed's [JetPack flashing guide](https://wiki.seeedstudio.com/reComputer_J4012_Flash_Jetpack/) for the reComputer J4012. Factory NeoRacer images ship with JetPack and this repo already present. Skip to step 3 and `git pull` instead of cloning.

### 2. First-boot configuration

Set these during the Ubuntu first-boot wizard. The `racecar` shell tool, udev groups, and systemd `User=` directives are hard-coded to the username; do not change it.

- **Username**: `racecar`
- **Hostname**: `neoracer`
- **Password**: your choice (fleet default is `neobotics`)

Then SSH in, or work on the console.

### 3. Clone and run the orchestrator

```sh
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/Neobotics-Foundation-Inc/neoracer_ros2_driver.git
bash neoracer_ros2_driver/scripts/setup_all.sh
```

`setup_all.sh` is idempotent. Each phase checks for existing state and skips when already applied, so re-running is safe. A failed phase stops the run and prints the command that resumes there (`bash scripts/setup_all.sh --from N`); see [What `setup_all.sh` does](#what-setup_allsh-does).

### 4. Apply group memberships

Setup adds your user to `dialout` and the video groups. Group membership applies to new login sessions only:

```sh
exit                     # close SSH
ssh racecar@<ip>         # back in, groups now active
groups                   # verify dialout appears
```

`newgrp dialout` applies it to a single shell without reconnecting.

### 5. Plug in the hardware and reboot

With the car powered off, connect the ESP32 base, the LakiBeam1 (USB-C), the webcam, and the LED matrix. Power on, then:

```sh
sudo reboot
```

After reboot, verify the stack. Teleop starts at boot:

```sh
racecar status --quick      # host checks only, without the ROS sampling window
racecar service status      # core units running
```

Browse to `http://neoracer.local/` for the live dashboard (`http://neoracer.local:8080` also works).

### 6. (Optional) Switch to AP-mode networking

Once the wired setup works, untether the car from your lab WiFi:

```sh
racecar setup networking
```

Run this from a wired session or the console. It reconfigures the WiFi interface and will drop SSH-over-WiFi. See [Networking (optional)](#networking-optional).

### 7. Car setup

`racecar setup car` takes the car the rest of the way. Run it in a terminal on the car.

```sh
racecar setup car             # the checklist, then the next open step
racecar setup car status      # the checklist only
racecar setup car STEP        # run one step again
racecar setup car done STEP   # mark a step done by hand
```

The steps, in order:

| Step | What it does |
|---|---|
| `identity` | Asks the car's name and an optional nickname; the hostname stays as it is |
| `hardware` | Checks every device answers and names what to plug in (`racecar status --section devices`) |
| `access_point` | Checks that the `neoracer-ap` connection is up. The access point is optional: `racecar setup networking` (step 6) sets it up, and `racecar setup car done access_point` closes the step without it |
| `reboot` | Reads done: nothing on the NeoRacer waits for a reboot after the one in step 5 |
| `firmware` | Reads the drive board's firmware version from the controller (`/controller/firmware`); the driver never flashes the board |
| `extras` | Installs the student library and labs if missing (`racecar library install`, which uses sudo and may ask for your password) |
| `measurements` | Keeps the stock geometry, or takes your measurements into the profile's `params/frames.yaml` |
| `calibration` | Runs `racecar calibrate`, then `racecar calibrate check` |
| `health` | Runs `racecar health` |
| `record` | The car record (parts and labels), with the stock build as defaults |
| `finish` | Backs up the profile to the data root and prints `racecar status` |

Each step checks the car first, so a step already done shows as done and the tool can stop and start again at any point. The state and the car record are kept in the profile's `car.yaml`. The 8080 home page shows how many steps are open, above the apps, with a link to the Setup page of the [Car Profile app](#car-profile-app), and locks nothing: every app stays open whatever the checklist says. A step that ends open prints the address of its page in the [handbook](#handbook). Upstream's checklist also sets a car number and the hostname, sets up an NVMe drive, checks the ESC and flashes the board and camera firmware; the NeoRacer has none of those steps.

### What `setup_all.sh` does

Nine phases, all under `scripts/`:

1. **`setup_ros2.sh`**: ROS 2 Humble apt repo + message/driver packages
2. **`setup_dev_tools.sh`**: build tools and Python hardware libraries, and `ttyd` and `python3-pampy` for the terminal app
3. **`setup_user_env.sh`**: joins device groups; installs the terminal app's PAM service; sources ROS 2, the CUDA toolchain, and the `racecar` shell tool in `.bashrc`
4. **`setup_udev.sh`**: installs `/etc/udev/rules.d/99-racecar.rules` (stable `/dev/osrbot_*`)
5. **`setup_workspace.sh`**: clones the LakiBeam1 driver into `src/lakibeam1` at a pinned tag, then `colcon build --symlink-install`
6. **`setup_ml.sh`**: PyTorch/torchvision for Tegra, Ultralytics, ONNX export tooling; verifies the JetPack TensorRT bindings
7. **`setup_jupyter.sh`**: JupyterLab, `~/jupyter_ws/`, and the [student library and labs](#jupyter-notebooks-and-the-student-library) through `racecar library install --labs-if-missing`
8. **`setup_services.sh`**: installs the systemd units and `/etc/sudoers.d/neoracer`; core stack, map viewer and battery guard enabled at first install, `neoracer-autonomy`, `neoracer-terminal` and `neoracer-planner` installed but not enabled, one unit per lab dashboard listed in `config/apps.yaml`, rendered by `setup_dashboards.sh` from `scripts/dashboards/neoracer-app.service.in` and left disabled
9. **`setup_web.sh`**: installs `nginx-light` and writes the port-80 site from `config/apps.yaml`, so every app answers at `http://<car>/<name>/`; ends by loading the home page through the car's name and each of its addresses

A failed phase stops the run and prints the command that resumes there:

```bash
bash scripts/setup_all.sh --from 5      # start at phase 5
bash scripts/setup_all.sh --skip 6,7    # leave out phases 6 and 7
```

Networking is not one of the phases: it reconfigures WiFi and would drop an SSH-over-WiFi install. Any phase script runs on its own to redo a step, e.g. `racecar setup services` to reinstall the core units, `racecar setup web` after an app is added, or `bash scripts/setup_udev.sh` after a hardware swap.

The lidar driver (package `lakibeam1`) is third-party and is not vendored in this repo. Phase 5 clones it from the [Neobotics fork](https://github.com/Neobotics-Foundation-Inc/Lakibeam_ROS2_Driver) at tag `v1.0-neobotics`, which carries the scan-health fixes described in [docs/lidar_scan_health.md](docs/lidar_scan_health.md). Override with `LAKI_REPO=` / `LAKI_PIN=` to test an unreleased revision.

Phase 7 installs the student library and the labs named in `config/student_library.yaml`: the [library fork](https://github.com/Neobotics-Foundation-Inc/racecar-neo-library) at tag `v0.9.3-neobotics`, the library this driver release was tested with, read-only in `/opt/neoracer-os/library-<tag>/`, and the [labs](https://github.com/Neobotics-Foundation-Inc/neoracer-labs) at tag `v0.9.3-neobotics`, only on a car that has no labs folder yet. `racecar library install --tag <tag> --no-labs` installs another library tag beside it and links that tag. Without `--no-labs`, the command also installs the labs again. The next setup run links the pinned tag again. Without network, phase 7 goes on and names the command to run later: `racecar library install`. See [Jupyter notebooks and the student library](#jupyter-notebooks-and-the-student-library).

## The `racecar` shell tool

`setup_user_env.sh` sources [`scripts/racecar-tool.sh`](scripts/racecar-tool.sh) into `~/.bashrc`. Re-open a shell, then:

```sh
racecar build               # colcon build --symlink-install + source overlay
racecar test                # package test suite, verbose
racecar source              # source the workspace overlay
racecar cd                  # chdir to the package source root
racecar teleop              # full stack in the foreground via launch_teleop.sh
racecar launch lidar        # ros2 launch neoracer_ros2_driver lidar.launch.py
racecar compile             # TensorRT-export the weights inference.yaml points at
racecar compile custom.pt   # ...or a specific .pt, resolved in models/
racecar watchdog            # run the supervisor in the foreground

racecar service status      # active/enabled snapshot for every unit
racecar service install     # install units: core enabled at first install, dashboards disabled
racecar service start       # no name: the core stack
racecar service stop        # no name: the core stack
racecar service restart     # every enabled unit; never starts a disabled one
racecar service start camlabel   # a lab dashboard, for this session
racecar service stop terminal    # the terminal app, and every terminal in it
racecar service logs teleop # journalctl -u neoracer-teleop -f

racecar map start <name>    # build a map after the parked checks; the handset's speed switch UP
racecar map save            # save the map being built
racecar map load <name>     # localize on a saved map
racecar map stop            # stop mapping or localization
racecar map list            # saved maps; unsaved ones marked
racecar launch autonomy map:=<name>   # the same SLAM launch in a terminal

racecar calibrate           # guided calibration: lidar, odom, steering (dynamics by name)
racecar calibrate status    # what is calibrated on this car, when, and the values
racecar calibrate check     # each calibration against the live sensors
racecar calibrate steering --verify   # one step: calibrate, restart teleop, check

racecar setup all           # every setup phase (--from N resumes, --skip N,M leaves out)
racecar setup car           # guided first setup: the checklist, then the next open step
racecar setup services      # install the core units (enabled at first install)
racecar setup networking    # WiFi AP + Ethernet + lidar subnet
racecar update              # repo to latest main + full setup + service restart
racecar update --labs       # ...and install the labs again; the old folder moves to ~/backups

racecar ws [neoracer|osracer]   # switch this shell between workspaces
racecar library install         # pinned student library and the labs
racecar library --list          # student library folders in ~/jupyter_ws
racecar library --select <dir>  # point the student library at a notebook tree
racecar selftest --led[=TEXT]   # send test text to the 8x8 display
racecar clear --led             # blank the display until something writes to it
racecar udev                    # re-install the udev rules
racecar status                  # whole-car diagnostic (--quick, --json, --strict)
racecar health                  # power, the ESP32 link and the data drive over time, with a saved report
racecar health shake|poke       # look for a loose contact while the car is shaken or a connector pressed
racecar check [--all]           # parked checks with the car still; --all adds racecar health power, link and nvme
racecar handbook build          # the handbook as static HTML in handbook/ under the data root
racecar cleanup [--force]       # list / kill stale processes + SHM orphans
racecar help                    # full usage
```

`racecar update` resets the repo to `origin/main` (discarding local edits), runs the full setup, and restarts every enabled service, then every on-demand unit that is running: the terminal app, the Planner or a lab dashboard started from the 8080 page, named on a line of their own, so none keeps running the old code. The terminal app's restart ends the shells in it. Run the update from SSH or the console: a shell in a unit the update restarts (a JupyterLab terminal, the terminal app) ends with that restart. A stopped lab dashboard stays down across an update. Requires internet. It leaves the labs as they are. `racecar update --labs` installs them again from their tag after moving the present folder to `~/backups/`, as [Jupyter notebooks and the student library](#jupyter-notebooks-and-the-student-library) describes.

`racecar test` leaves out the on-car hardware tests in `test/test_hardware.py`. Run them on the car with teleop running and the handset on: `racecar cd`, then `python3 -m pytest -m hardware test/test_hardware.py -v`. Each failure names the device and gives a fix.

The controller counts the ESP32 link while it runs and reports it on `/diagnostics` once a second (`controller: esp32 link`): the lines it accepted, the state frame rate, the longest gap between state frames by the Jetson's clock, parse failures, unknown lines and reconnects. The report also carries the board's firmware version as `firmware` and `protocol`: the controller sends `fw version` once after the port opens and after each reopen, between `v` lines while the car is still, as it sends `trim get`, and latches the same answer on `/controller/firmware`. A board that does not answer leaves both empty, and the controller logs it once. The board's lines carry no checksum, timestamp or sequence number, so lost frames are not counted; a gap over 50 ms, ten frames of the 200 Hz stream, marks a stall. `racecar status` has an `esp32 link` row from the report, and reads the rate of `/imu/fused`, `/odom` and `/encoder/speed` from it in place of counting those topics. The 8080 page's Link chip shows the same report: yellow for a minute after a parse failure, a reconnect or a stall, red with no report or no frames. On a read error the controller closes the port, waits `reconnect_period_sec` (1.0 s in `config/controller.yaml`) and opens it again, so a board that is unplugged and plugged back comes back without a restart. The board stops the motor 0.5 s after the last `v` line it received, so a read error while driving reads as a stop, and once the port is open again the next `/motor` message drives the car at once.

`racecar calibrate` keeps its results in the car profile under `~/.config/racecar`. The steering trim is set in the ESP32 firmware with `trim set`, which also trims manual driving, and the profile keeps a copy. You drive the car for the odometry step with the handset, mode switch up (manual). A step that drives the car by itself drives only while the handset's mode switch is down (autonomy). Start with the switch up and flip it down when the step asks. Flip it up to stop. Turning the handset off does not stop the car. A step whose tool is not installed shows as not installed. The lidar step drives the car forward and back at 0.5 m/s and measures the lidar yaw from the direction of travel. It needs the odometry and dynamics tools as well. `python3 ~/ros2_ws/src/neoracer_ros2_driver/scripts/calibration/calibrate_lidar.py --wall` measures the yaw with the car still and squared to a flat wall, and `--wall --check` reports without writing. Calibration speeds are given in m/s and converted with the car's `max_speed_mps` and throttle caps. A step whose speed is above `speed_cap` stops before any node starts, and its message names the cap and the car profile's `params/throttle.yaml`, where to raise it. The dynamics step drives nine runs: straight at 0.62, 0.75, 0.875 and 1.0 m/s, in reverse at 0.62, 0.75 and 1.0 m/s, and in full-lock circles at 0.62 m/s, and writes the measured values for the simulator to `params/dynamics.yaml`. The reverse runs' keys end in `rev025`, `rev05` and `rev10`, with a negative steady speed. A reverse run starts at the far end of the straight path with the car's rear along it and drives backward; keep 5 meters clear behind the car. Each run's bag holds `/scan`, `/imu/fused`, `/odom/integrated`, `/motor` and `/drive`, of which the analysis reads the first four, and `/encoder/speed`, `/odom`, `/mux_out`, `/battery/voltage` and `/tf`, so the simulator can fit its speed loop to the whole rise and stop. It needs a clear straight path of about 5 meters and a clear area of about 3 by 3 meters. Each of its runs starts only after the mode switch has been seen up and then down. The car starts about 5 seconds after that flip. A run that sees no flip within 60 seconds ends the step, and nothing is written. The steering step measures the steering trim and the command-to-curvature table against the lidar. It drives one pair of legs per steering command at 0.62 m/s: forward on an arc, then backing up about the same distance at the same steering, so the car ends near where it started. The straight pair runs first, three times, then the left commands (0.125, 0.25, 0.375, 0.5, 0.75, 1.0), then the same to the right, then the pairs at +/-0.5 and +/-1.0 again at 0.75 m/s, which show how much the curvature changes with speed. The straight run in the middle by drift stands for the three, and with two runs the one nearer straight. On the NeoRacer the straight drift at one trim varies by about 6 deg/m between runs, so one straight run is not enough to set the trim. Every run is driven first; between runs you can drive the car back to its mark with the handset, mode switch up (manual). Then every run is analyzed, and the runs that could not be measured are offered to drive again (`s` finishes without them; the table needs full lock on both sides). The forward legs give the table, written to `params/steering_table.yaml` (`steering_table.command`, `steering_table.curvature_per_m`, under `/**` so any node can load it; `neoracer_ros2_driver/steering.py` reads it and converts either way); the reverse legs are written as `steering_table.curvature_per_m_reverse` only when one differs from forward by more than 10%. The table's `speed` is the `/drive` value the legs were sent and its `trim` the board's trim in degrees it was written with. The drift at steering 0 gives the trim, which the step writes to the board through `board.steering_trim_deg` on `controller_node`, which sends `trim set` and confirms it with `trim get`, and keeps the old and new values in `params/steering.yaml`. It needs a clear area of about 5 by 5 meters, with the car in the middle. Its check drives the pair at 0 three times and the pairs at +/-0.5: the +/-0.5 legs must match the table within 10%, and the middle drift at 0 within 1 deg/m passes; up to 8 deg/m warns, naming servo and linkage play; beyond that is a mechanical fault. `--bags` analyzes every recorded run given without driving, and reduces a run given more than once the same way. Replay only bags recorded at the board's present trim: the correction adds to it. `racecar calibrate status` shows the board's trim beside that copy, so a new board or a full flash shows as a difference. The lidar, steering and dynamics steps first compare the speed and steering limits of the running nodes with the files, and drive only when they match. `speed_cap` is not in that comparison: the steps read it from the files, so restart teleop after changing it.

`racecar calibrate STEP --verify` runs one step, restarts teleop through the sudoers drop-in so the nodes load the new values, then runs the step's check. A failed check puts back the files as they were before the step and restarts teleop again, so a calibration that does not check out is never kept. The steering trim lives on the drive board, so after a failed steering check the profile copy comes back and the output names the `ros2 param set` command that sets the board back. Each value is also compared with its expected range (`config/calibration_expected.yaml`: the lidar yaw within 5 deg, the odometry scales within 10%, the board trim within its 5 deg range): a value outside it is not written, in every mode. The last check result of each step is kept in `car.yaml` under `calibration:`. With `RACECAR_CAL_PROGRESS` set to a file, the tools append one JSON line per progress event to it (the stage, the collection, the plots and the results); the terminal output is unchanged.

The Calibration page of the Car Profile app (`/profile/calibration`) runs the same: pick a step, follow the instructions in the panel at the top, and answer with its buttons. Calibrate runs `racecar calibrate STEP --verify` and Check runs `racecar calibrate check STEP`, so teleop restarts through the sudoers drop-in with no password. The panel shows the stage, each value against its expected range, the check's criteria and a plot of the run. A tile turns green once its calibration is checked. The lidar, steering and dynamics steps drive the car from the page as they do from a terminal: flip the handset's mode switch DOWN (autonomy) to let the car drive when the panel asks. Flip it UP (manual) to stop it.

The odometry step measures the gyro yaw scale from three circles and the speed scale from a straight run of at least 2 m toward a wall or furniture 3 to 5 m away. The lidar is the reference for both. You drive both runs with the handset, mode switch up (manual). The step writes `odometry.yaw_rate_scale` and `odometry.speed_scale` for `controller_node` to `params/odom.yaml` in the car profile. The scales act on `/odom/integrated` only with `odometry.source: integrated`. Every run and `--check` report two poses against the lidar: the ESP32's own pose, on `/odom`, and the integrated estimate, what `odometry.source: integrated` gives with the scales in use. On the default `firmware` source the tool computes the integrated estimate from the run's `/odom` speed and `/imu/fused` gyro with the driver's integrator. `--check` judges the source in use and lists the other one for comparison. `python3 ~/ros2_ws/src/neoracer_ros2_driver/scripts/calibration/calibrate_odom.py` runs the step on its own, and `--check` reports without writing.

## Networking (optional)

```sh
racecar setup networking
```

Configures an isolated WiFi access point (so a laptop can reach the car headless), a static + DHCP address on Ethernet, and the LakiBeam1 lidar subnet.

> Warning: this reconfigures WiFi. Run it from a wired session or the console, or you will drop your own SSH connection.

Defaults, persisted to `~/.config/racecar/networking.env` and replayed on every re-run:

| Setting | Default | Flag |
|---|---|---|
| AP SSID | `neoracer-1` | `--ssid=NAME` |
| AP password | `neobotics` | `--psk=PASS` |
| AP channel | `6` | `--channel=N` |
| AP address | `10.42.0.1/24` | `--ap-addr=CIDR` |
| Ethernet static | `192.168.10.100/24` | `--eth-static=CIDR` |
| Lidar host | `192.168.8.1/24` | `--lidar-host=CIDR` |
| Lidar sensor | `192.168.8.2` | — |
| WiFi interface | `wlP1p1s0` | `--wifi-iface=NAME` |
| Ethernet interface | `nr_eth0` | `--eth-iface=NAME` |

Ethernet is configured through NetworkManager (not netplan), carrying both the static address and a DHCP autoconnect profile on the native RJ45. The car is reachable at a known address on a bare switch and via DHCP on a lab network.

Inspect or clear the saved overrides:

```sh
racecar setup networking --show     # print current persisted values
racecar setup networking --reset    # disable the AP + clear the saved car ID
```

Run `--reset` before capturing a golden image, so the clone ships with no active AP and no baked-in SSID.

## Autonomy: SLAM

`launch/autonomy.launch.py` runs SLAM on top of teleop. Mapping runs slam_toolbox. Localization on a saved map runs AMCL with map_server, or the slam_toolbox localizer. `autonomy_node` runs in every mode; it publishes `/autonomy/status` and `/autonomy/pose` and serves `/autonomy/save_map`, which the student library uses. Teleop provides `/scan` and the `odom -> base_link -> laser` transforms. Maps go under `~/neoracer_data/maps/<name>/`.

```sh
racecar launch autonomy map:=room                                # build a map named room
ros2 service call /autonomy/save_map std_srvs/srv/Trigger        # save it (another terminal)
racecar launch autonomy mode:=localization map:=room             # AMCL on the saved map
racecar launch autonomy mode:=localization map:=room pose:=global   # AMCL searches the whole map
```

`racecar map` (`scripts/neoracer_map.py`, logic in `scripts/map_control.py`) runs the same launch through `neoracer-autonomy.service`. `start <name>` maps, `save` writes the map, `load <name>` localizes on it, and `stop` ends the run, autosaving a mapping run. `resume`, `recover`, `status`, `list` and `info` cover the rest; `racecar map --help` lists them. Teleop must be running. Starting, loading or resuming stops the lab apps that publish `/drive`. It is refused while a `racecar nav` goal, a mission, the Mapper's Drive panel, a calibration or a student program drives. The unit is started and stopped with `sudo -n systemctl`, which `/etc/sudoers.d/neoracer` allows with no password. Setup installs both.

`racecar map start`, a mapping `racecar map resume`, and `racecar service start autonomy` or `restart autonomy` with a mapping run in the mode file read the handset's speed switch (radio Ch8) and start mapping only with it UP (slow). With the mode switch UP the sticks drive through the firmware, where the driver's caps do not apply and the speed switch's 15 percent cap is the only limit. The switch is read once, before the run starts, so keep it UP until the run ends.

`racecar map start` also runs the parked checks of `racecar check` first, unless a pass stands from this boot and this teleop start with no calibration written since. A failed check stops the start, and the command says so. `--skip-checks` starts without them.

While mapping, the throttle node holds the car to `mapping_speed_cap` (`config/throttle.yaml`). `neoracer-autonomy.service` runs the same launch from the mode file `~/.config/racecar/autonomy.conf` and resumes a mapping run from its autosave after a crash. Setup installs it, and it starts only on demand. Per-car values go in the car profile, `params/slam_mapping.yaml`, `params/amcl.yaml` and so on. Loading a map also starts Nav2; see [Navigation](#navigation). The vendor SLAM and Nav2 stack stays in `~/osracer_ws` for OSRBOT's own tools (`racecar ws osracer`).

Autonomy commands enter through the same mux as other `/drive` commands, so the handset's mode switch still selects whether the car follows them.

Lichtblick and Foxglove are apps for viewing live ROS data on a laptop, much like RViz, with no ROS install on the laptop. Lichtblick is a free, open-source fork of Foxglove Studio, maintained by BMW, and needs no account. Both are optional: nothing on the car needs them, and the bridge they connect to runs only with `foxglove:=true`.

`foxglove:=true` also starts `foxglove_bridge` on port 8765, for Lichtblick (a desktop app that works offline) or the Foxglove app, which requires an account and an internet connection. The bridge serves the map, the scan, the TF frames, the robot description, the odometry, the AMCL pose and particles, and `/autonomy/*`. It leaves the camera out, because camera frames can saturate the car's 2.4 GHz access point. No client can publish through it. foxglove_bridge 3.x does not apply its client topic list, so `config/foxglove.yaml` turns client publishing off. The bridge has no password, so any device that reaches the car on port 8765 can view those topics. Per-car settings go in the car profile, `params/foxglove.yaml`.

To view a mapping run in Lichtblick:

1. Start mapping with the bridge: `racecar launch autonomy map:=room foxglove:=true`.
2. On a laptop on the car's network, open Lichtblick: the desktop app from https://github.com/Lichtblick-Suite/lichtblick/releases, or the web app at https://lichtblick-suite.github.io/lichtblick/. Lichtblick 1.22 or later is needed, because foxglove_bridge 3.x accepts only the `foxglove.sdk.v1` protocol.
3. Choose "Open connection", then "Foxglove WebSocket". Enter `ws://neoracer.local:8765`, or the car's IP address in place of `neoracer.local`, and connect.
4. Load the layout. A layout is a file that sets Lichtblick's panels and the topics in each; this repository's is `config/foxglove_layout.json`, and the car keeps a copy in `~/ros2_ws/install/neoracer_ros2_driver/share/neoracer_ros2_driver/config/`. In the left sidebar's Layouts tab, choose "Import layout", or open the app menu (the Lichtblick logo at the top left) and choose View, then "Import layout from file…". The web app's import needs a browser file picker that Brave, Safari and Firefox do not offer; in those, drag the file from Finder or the file manager onto the Lichtblick window instead.

The layout shows a top-down 3D view of the map, the scan and the pose, following the car. It also shows a table of `/autonomy/status` and a plot of the pose. Its pose estimate tool publishes nothing while client publishing is off.

`scripts/validation/` holds test tools for this launch. `slam_session.py` runs a whole mapping or localization session from one terminal and writes a report under `~/neoracer_data/slam_eval/sessions/`, and its `replay` runs a session's bag through slam_toolbox or AMCL with changed settings, for tuning the SLAM and AMCL configs offline. See `scripts/validation/README.md`.

### Mapper

The Mapper is a web page for mapping and localization. It shows the map the car is building or using, the car on it, the path the car has driven, and the live lidar scan. Its buttons run the same `racecar map` commands as the shell. The page also drives the car: its Drive panel publishes `/drive` while mapping or localization runs, under the [drive lease](#web-dashboard). You can also drive with the handset.

On the map, walls are white, free space is grey and unexplored space is dark. The car is a yellow arrow. It is faded while the car is not localized. The trail is a gold line and the scan is red dots. A short red line and a green line mark the x and y axes at the map's origin. A scale bar sits at the bottom left.

`scripts/mapview.py` serves the page on port 8088. On a phone or laptop on the car's network, open `http://neoracer.local/mapper/` (or `http://neoracer.local:8088`). If that name does not resolve, use the car's IP address instead, for example `http://10.42.0.1/mapper/` on the car's access point. The apps page links to it.

The top bar shows the mode (Mapping or Localization), the map's name, and Localized or Not localized. Details adds the scan fit, the pose spread, the car's pose, the CPU load, the Jetson's junction temperature, and the theme switch. A banner under the bar shows these:

- While mapping: keep the speed switch UP (slow) and turn gently.
- The Jetson is hot: the junction temperature is 85 C or more, the hot band of the System Health page.
- Over-current throttling during this run: the Jetson's over-current counters rose since the run began. Check the battery and its connector.
- No contact: the page has had no answer from the viewer.

| Button | What it does |
|---|---|
| Run checks | Runs `racecar check`: the parked checks, about 5 seconds, with the car still. The rows open in a panel with their repairs. |
| Start mapping | Asks for a map name, then runs `racecar map start NAME`. Teleop must be running and the handset's speed switch UP (slow). Gray until the checks pass. |
| Save | While mapping, runs `racecar map save`. |
| Stop | Runs `racecar map stop`. While mapping, it offers Save and stop, or Stop without saving. A mapping run is autosaved either way. |
| Maps | Opens the list of maps, each with a thumbnail, its state, when it was saved and its size. Each map has Load and Extend, and Keep when it has unsaved changes. |
| Load | Runs `racecar map load NAME`. Choose to start from the car's last saved position on the map, or to search the whole map while you drive (`--global`). |
| Extend | Shows the saved map. Drag on it from where the car is toward the way it faces. The page then runs `racecar map start NEW --from NAME --pose x,y,yaw`. Give the same name to extend the map in place. As for Start mapping, teleop must be running and the speed switch UP (slow), and the button is gray until the checks pass. |
| Keep | Runs `racecar map recover NAME`: the autosave of a run that was never saved becomes the saved map. |
| Set pose | While localizing, drag on the map from where the car is toward the way it faces. The page publishes that pose on `/initialpose`, with the spread `racecar map load` uses. |
| Find me | While localizing with AMCL, calls `/autonomy/global_localization`. AMCL then searches the whole map. Drive slowly until the bar shows Localized. |
| Clear trail | Clears the car's drawn path on every open map page. |
| Zoom in, Zoom out, Center on the car | Change the view only. You can also drag to pan, and pinch or scroll to zoom. |
| Rotate the map left, Rotate the map right | Turn the view 15 degrees per press; hold to keep turning. Two fingers turning on a touch screen turn it too. |
| Keep the car pointing up | Locks the view to the car: it stays in the center with its heading up. Press again, or turn the map, to unlock. |

Start mapping and Extend stay gray until the parked checks pass. A pass (a WARN counts) lasts until a reboot, a teleop restart, or a calibration written since; a pass from the Car Profile app's Checks page counts too. `racecar map start` runs the same checks first unless a pass stands.

The Drive panel (bottom left) drives the car while mapping or localization runs, and is gray otherwise: the on-screen joystick on a touch screen; the pad, W A S D or the arrow keys on a laptop, with a Joystick toggle, as Web Teleop. It publishes `/drive` at 15 Hz with full speed and steering while a key is held. While mapping, the throttle's mapping cap holds the car to about 0.5 m/s. During localization only the car profile's throttle caps limit it, and they are off by default. A command older than 0.5 s drives zero; 0.5 s later the panel publishes nothing, so an idle panel sends no `/drive` while another source drives. Releasing the key, a lost focus or a hidden page stops the car. The panel holds the drive lease only while it drives, and it is gray while another source holds it; the page then says who. Flip the handset's mode switch DOWN (autonomy) to let the car drive. Flip it UP (manual) to stop it.

The Camera panel (bottom right) shows the webcam's picture. Show and Hide open and close it, and the browser remembers the choice; a tap on the picture enlarges it. The frames come from the 8080 server (`/api/camera.jpg`, the color frame at 480 px, about 8 a second while the panel is open). The picture grays out when the last frame is over a second old, and the panel when the camera feature is off.

The commands run one at a time, and the page shows each one's output. A failed command's output stays until the next command. Save and Clear trail act at once. Every other button that runs a command or sets the pose asks you to confirm first. Start and Load stop the current autonomy run. They also stop a lab app that drives the car, after a confirmation that names it.

With no browser open, the viewer holds no ROS subscriptions and publishes nothing. It subscribes to `/autonomy/status`, `/autonomy/pose`, `/map` and `/scan` at the first request and drops them 10 s after the last one. The map list and the thumbnails come from the map folder, `~/neoracer_data/maps`.

`neoracer-mapview.service` runs the viewer as the racecar user, independent of teleop. Setup installs it and enables it at boot. `racecar service stop mapview` stops it until the next boot, and `racecar service disable mapview` keeps it off.

Or run `python3 ~/ros2_ws/src/neoracer_ros2_driver/scripts/mapview.py` in a terminal with the workspace sourced. Either way, the buttons need what `racecar map` needs: `neoracer-autonomy.service` and `/etc/sudoers.d/neoracer`, which setup installs, and teleop running.

## Navigation

Loading a map (`racecar map load NAME`) also starts Nav2: a planner (Smac Hybrid-A* with Reeds-Shepp moves, forward and in reverse), a controller (Regulated Pure Pursuit with reversing), a behavior server and the behavior tree navigator under their own lifecycle manager, and the drive bridge (`nav_bridge_node`), which turns Nav2's `/nav/cmd_vel` into `/drive`. The costmaps come from the saved map and the live lidar scan. The navigator (`nav_server_node`) runs one goal or mission at a time for every front end. It holds the [drive lease](#web-dashboard) as `nav` while one runs; a student program's goal runs under the program's own hold. The handset's mode switch stays the hardware gate: the car moves only with it DOWN (autonomy).

```sh
racecar nav goal X Y HEADING      # x, y in meters, heading in degrees (map frame)
racecar nav move 3                # 3 m ahead of the car, keeping its heading (-2: behind)
racecar nav status                # whether Nav2 is up and who drives
racecar nav cancel                # stop the goal or mission that is running
racecar nav mission list          # saved Planner missions of the loaded map
racecar nav mission run NAME      # run one in the Planner (started if needed)
racecar nav mission stop          # stop the mission that is running
```

`racecar nav goal` and `move` report the distance left until the goal ends; Ctrl+C cancels the goal. Missions are made and saved in the [Planner](#planner). `racecar nav mission run` starts the Planner's service when it is stopped and posts the mission to it.

- A goal is refused while something else drives ("Web Teleop is driving."). A goal the car cannot reach ends it.
- Loading a map and starting to map are refused while a goal, a mission, the Mapper's Drive panel, a calibration or a student program drives. The lab apps that drive are stopped instead.
- Navigation starts once `racecar calibrate steering` has written the steering table; without one, localization runs without Nav2. `racecar launch autonomy mode:=localization map:=room nav:=false` leaves Nav2 out.
- Speeds are in m/s: 0.3 to 1.02 m/s forward and 0.3 to 0.6 m/s in reverse (`config/nav_bridge.yaml`), with Nav2 driving at 1.0 m/s on a clear path. 0.3 m/s is the slowest speed measured steady on the floor, so under it the bridge sends a stop. The bridge converts Nav2's m/s with the car's `max_speed_mps` (`config/controller.yaml`) and the throttle caps (`config/throttle.yaml`), as the calibration tools do.
- The bridge publishes `/drive` only while Nav2 sends commands, the car is localized and the navigator holds the [drive lease](#web-dashboard) for it; then five zeros, then nothing, so an idle Nav2 sends no `/drive` while another source drives. A goal sent to Nav2 directly does not move the car.
- Settings: `config/nav2.yaml` (planner, controller, costmaps; the keys of Humble's Nav2) and `config/nav2_bt.xml` (recovery: clear the costmaps and wait; no turning in place). A car profile `params/nav2.yaml` overrides keys of `config/nav2.yaml`, and `params/nav_bridge.yaml` overrides keys of `config/nav_bridge.yaml`. The launch writes one parameter file per run with this car's footprint from `config/frames.yaml` and the planner's minimum turning radius from the steering table.

### Planner

`neoracer-planner.service` serves the Planner on port 8090 (`http://neoracer.local/planner/`, or `http://neoracer.local:8090`), in the 8080 Autonomy row. It starts when opened and stops with Clear apps. The page shows the map, the car, the lidar scan, the waypoints and the paths Nav2 plans. A mission is a list of waypoints; a single goal is a mission of one. Flip the handset's mode switch DOWN (autonomy) to let the car drive. Flip it UP (manual) to stop it. The page says so while a mission runs.

| Button | Does |
|---|---|
| Set goal | Adds waypoints until Done: a tap for any heading, a drag for a heading. The path of every leg shows dashed, or "No path to waypoint N." |
| Waypoints | Lists the waypoints: heading or any, radius (0.25 to 3 m), speed (0.3 to 1.02 m/s, or full), wait (0 to 600 s), order; loops (1 to 99, or until Stop); Save, and the saved missions of the loaded map |
| Go | Runs the mission; the header shows the waypoint, the loop and the distance left, then Arrived |
| Pause, Resume | Stops the car and holds the mission; Resume sends the waypoint again |
| Skip | Goes on to the next waypoint |
| Stop | Ends the mission |
| Set pose | As in the Mapper |
| Load map | Lists the saved maps; Load starts localization and Nav2 on one |
| Costmap (map tools) | Shows Nav2's global costmap over the map |

- A tap on a marker opens it in Waypoints; a drag moves it. Changes during a mission apply from the next waypoint; a change to the one being driven to sends it again.
- Go is refused while something else drives ("Web Teleop is driving."). While a mission is paused or the car is not localized, a Drive panel can move it.
- A waypoint is reached within its radius, facing its heading if it has one. The car drives on to the next waypoint without stopping, unless the waypoint has a wait.
- Nav2's report that a waypoint is reached counts only with the car near it (its radius plus 0.15 m, and its heading). Otherwise the waypoint is sent again, up to 10 times.
- A waypoint Nav2 cannot reach pauses the mission ("Could not reach waypoint N"): Resume tries again, Skip goes on, Stop ends it.
- Waypoints are red, gold for the next one, and green once reached. They stay green on later loops, except the next one.
- Record (in Waypoints) is off until you turn it on, and can be turned on and off during a mission. It records a bag and an event log until the mission ends, for the groups checked: Car state, Commands, Lidar, Navigation and Camera. The choice is saved with the mission. Go waits up to 3 s for the recorder. The header shows Recording, or Not recording when it cannot; the mission goes on. Waypoints shows the time, size, rate, free space and topics once a second, and the `racecar log analyze` output at the end. Recording stops under 2 GB of free space.
- The bag is `bags/<time>_mission_<name>` under the data root (`~/neoracer_data`), with `events.jsonl` and `mission.yaml` in it; `racecar log analyze` reads both. Groups: `config/mission_data.yaml`, and the car profile's `params/mission_data.yaml`. The groups name the NeoRacer's topics: upstream's `/battery/current`, `/pit/stall` and `/mux/override_active` are left out, because nothing publishes them here, and the Camera group records `/camera/color`.
- Missions are saved beside the map, in `<map>/missions/NAME.yaml`; saving over one moves the old file to `missions/previous/`.
- Loading a map while the Mapper is mapping asks to save the map first. Mapping stays in the Mapper.
- The Drive panel works as in the Mapper, during localization and while no goal is running.
- The costmap is sent only while Costmap is on.
- The Camera panel shows the webcam's picture. Show and Hide open and close it, and a tap on the picture enlarges it. The picture grays out when frames stop, and the panel grays out while the camera is off.
- Lost localization pauses the mission: the car stops, and the header shows Not localized. AMCL updates once a second without the car moving. Driving the car a little or Set pose helps. The mission continues once the car is localized again, with no time limit; Stop ends it.
- Upstream's safety override toggle is not here: the handset's mode switch is the hardware gate. Upstream's stall pause ("Car stalled at waypoint N") has no source here, because the board reports no stall.

## Web dashboard

With `neoracer-dashboard` running, browse to the car with no port:
`http://neoracer.local/`, or an address such as `http://10.42.0.1/` on the
car's access point. It opens the home page (`/home/`, also
`http://neoracer.local:8080`). `racecar setup web` ends by loading the home page
through each of these addresses.

**Name addresses.** Every app has a name address on port 80 as well as its port:
`/home/`, `/profile/`, `/jupyter/`, `/files/`, `/terminal/`, `/wallfollow/`,
`/camlabel/`, `/pursuit/`, `/eps/`, `/smartfollow/`, `/linefollow/`, `/webteleop/`,
`/mapper/`.
The names come from the `path` field of `config/apps.yaml`. Run
`racecar setup web` after an app is added, so the nginx site names it.

- **Apps**: one tile per app, in three rows. Core: [Car Profile](#car-profile-app), JupyterLab and [Files](#files-app), which run from boot. Tools: Terminal and the seven lab dashboards, which start when opened; Clear apps stops them. Autonomy: Mapper (the map viewer), which runs from boot, and the [Planner](#planner), which starts when opened; Clear apps stops the Planner. A tile opens its app in a new tab; a Tools tile first starts its app's service when it is stopped. Six of the lab dashboards publish `/drive`, so opening one of them stops the other five, and it also stops a mapping or localization run after the page asks (a mapping run is saved first). The Planner drives the car through the autonomy service, so opening it stops a driving dashboard but leaves autonomy running, and loading a map leaves it open. See [Terminal app](#terminal-app).
- **Features**: the camera, detections and autonomy. Turning the camera or detections on or off restarts teleop. Camera Label and Line Follow need the camera, Pure Pursuit and Smart Follow need detections, and the page offers to turn them on.
- **System status**: the battery, each node's state and topic rate, the junction temperature, throttling, the data root (with the drive's temperature on a kernel that exposes it), the ESP32 link, the autonomy service, and the tail of `~/logs/latest/watchdog.log`. These health chips refresh every 15 s. The rates of `/imu/fused` and `/odom` come from the controller's link report, so the page holds no subscription on the 200 Hz topics.
- **Battery**: the badge in the bar reads System OK or Check system, and the [battery guard](#battery-guard)'s level replaces that word: Low battery at the first level, Charge now at the stronger one. A banner at the top of the page says the same, yellow at the first level and red at the stronger one; the same banner (`scripts/web/battery.js`) sits on every other page the car serves: the launch page, the Mapper, System Health and the seven lab dashboards, which ask this page for the level through `/api/battery`, while the 8080 page feeds it from its own status poll. The battery card under System status keeps the voltage and the 3S percent, and reads Empty below 10.8 V, where the board has stopped the motor. Upstream's time and power pills sit in the bar hidden: they show the time left and the power drawn, which need a current reading the board does not give.
- **Clock and network**: the bar shows the car's own time and time zone on a window at least 1200 px wide. The network pill names the network the car is on: the name of a WiFi network the car has joined, Ethernet when a wired link is up, Access point when only the hotspot is, or No network. It is green while a link other than the hotspot is up. A click on it lists every Ethernet and WiFi interface with its state and address: the WiFi interface (`wlP1p1s0`, with the hotspot's name), the router link (`nr_eth0`, the board's USB-Ethernet bridge), the lidar link (`usb0`) and the Jetson's RJ45 port, which reads No cable with nothing plugged in. The page reads NetworkManager and `ip` for the pill every 15 s while it is open, and once when a page opens after a quiet spell. On a phone the bar puts the title beside the logo and the badges and buttons on a row under it, on every page the car serves.
- **System Health** (`/health`): the camera, lidar, IMU and encoder panels, the Jetson's load, temperatures and power, and the battery history.

**Driving.** One Jetson source drives the car at a time: a lab dashboard, a `racecar nav` goal, a Planner mission, the Mapper's or the Planner's Drive panel, a calibration run or a student program (`neoracer_ros2_driver/drive_lease.py`). The header shows which ("Driving: Web Teleop"), and `racecar status` has a `driving` row. The Web Teleop, Line Follow, Wall Follow, Pure Pursuit, Smart Follow, Policy Search, Mapper and Planner pages show "X is driving." while another source drives, and the Mapper's and the Planner's Drive panels gray out. The Drive panel holds the car while a key is held and for about a second after. The 8080 page does not open a driving app while a program, a `racecar nav` goal or a calibration drives. A student program holds the car from its start to its end, moving or not. A notebook holds it until its kernel is shut down. A program started while something else holds the car does not move it: the mux drops its commands. The handset's mode switch stays the hardware gate. The Jetson drives the car only with the switch DOWN (autonomy), whoever holds the lease.

The page starts and stops services with `sudo -n systemctl`, so it needs the sudoers drop-in `/etc/sudoers.d/neoracer`, which lets the `racecar` user start, stop and restart each `neoracer-*` unit with no password. Setup installs it from `scripts/sudoers.d-neoracer` once `visudo -c` passes. Without it, the page shows "Could not start" and the app's name, and `racecar service logs dashboard` names the missing permission.

**Addresses.** The apps answer only to the car's own addresses: an IP address, `localhost`, the car's hostname, and the hostname with `.local`. To reach the car by another name, such as one in your own DNS, list it in the car profile's `car.yaml` and restart the car:

```yaml
web_hosts: [lab-car-7.school.edu]
```

**Footer.** Every page the car serves shows the car (its hostname, with the nickname from the car profile's `car.yaml` in parentheses when it has one), "NeoRacer OS", the driver version and the board's firmware version at the bottom of the screen. The firmware reads as its version, `Firmware V1.2`; hovering over it or clicking it shows the board's whole answer (`ProjectVer=<firmware build>, Proto=<protocol version>`). The span appears once the controller has read the version from the board; before that the footer shows the driver version alone. The pages on the other ports ask this page for the car and the firmware version through `/api/about`.

**Home shortcut.** On every app page, the NeoRacer logo in the header goes home. It closes the tab and leaves the home page in front. A tab opened from a bookmark loads the home page instead, at the address in use: the name address through port 80, or port 8080.

## Lab dashboards

Seven lab tools ship in the driver, one folder each in `scripts/dashboards/` and one entry each in `config/apps.yaml`, the app registry that the 8080 page, `racecar service` and `racecar map` read; phase 8 installs their units with `scripts/setup_dashboards.sh`:

| Dashboard | Port | Folder | Purpose |
| --- | --- | --- | --- |
| wallfollow | 8081 | `scripts/dashboards/wallfollow/` | wall following on `/scan` with live PD tuning |
| camlabel | 8082 | `scripts/dashboards/camlabel/` | capture frames and drag boxes; writes a YOLO dataset to `datasets/camlabel` under the data root |
| pursuit | 8083 | `scripts/dashboards/pursuit/` | target following on `/edgetpu/inference` |
| eps | 8084 | `scripts/dashboards/eps/` | episodic policy search; a (1+1)-ES tunes the gap follower's gains from one success or fail press per run |
| smartfollow | 8085 | `scripts/dashboards/smartfollow/` | wallfollow and pursuit combined; follows a detected car, falls back to wall following |
| linefollow | 8086 | `scripts/dashboards/linefollow/` | line following on `/camera/color`; HSV threshold, crop area, and PD steering tuned from trackbars, with a mask view and a stability trace |
| webteleop | 8087 | `scripts/dashboards/webteleop/` | manual driving from the browser: WASD, arrow keys, or buttons, two at once; camera, lidar, encoder, IMU, battery and compass views; a command timeout drives zero when the browser goes quiet |

Save on a dashboard writes the car's tuning to the car profile, `~/.config/racecar/dashboards/<name>.yaml`, over the shipped defaults, and logs go to `dashboards/<name>/` under the data root, so a driver update keeps both. pursuit, smartfollow, and webteleop's detection overlay need detections, which are off at boot. Internals: [docs/dashboards.md](docs/dashboards.md).

Setup installs each unit but leaves it disabled. A dashboard holds the camera or the GPU for its whole run, and wallfollow, pursuit, eps, smartfollow, linefollow, and webteleop all publish `/drive`, so they are started one at a time for a session:

```sh
racecar service start camlabel     # on for this session
racecar service stop camlabel
racecar service enable camlabel    # only if this car should boot into it
```

Starting or restarting one of the six that publish `/drive` first stops any other of them that is running, as the 8080 page does. camlabel runs alongside them. Each of the six takes the drive lease when it starts. One started while something else holds the lease publishes nothing until the holder lets go, and its page says "X is driving."

`racecar service restart` restarts what is enabled and never promotes a disabled dashboard into a running one, so a field update leaves the car's lab selection alone. `racecar update` also restarts a disabled dashboard that is running, after the enabled units, so it comes back on the new code; a stopped one stays stopped. Both restart at most one of the six that publish `/drive`: while one of them runs, another that is enabled stays stopped.

Each dashboard's folder has a README that documents it.

## Battery guard

`neoracer-battery-guard.service` watches the pack voltage from boot and warns when it is low. It runs apart from teleop, so a teleop restart never stops it, and it only warns: nothing counts down, nothing stops and nothing powers off. The board itself stops the motor once the pack reads below 10.8 V for 3 s, and both of the guard's levels sit above that.

The guard reads `/battery/state` (one reading about every 2 s) and compares the median voltage of the last 30 s with two per-cell levels from `config/battery.yaml`, times the pack's 3 cells:

| Level | When | What happens |
|---|---|---|
| `warn` | the median at or under `warn_cell_volts` per cell (3.7 V, 11.1 V for the 3S pack): the voltage the 8080 page's battery card calls low | A yellow line on every terminal of the racecar user (SSH, local consoles) and in the tmux status bar: "Low battery. Charge or swap the battery." LOW and BATT in turn on the 8x8 display. The 8080 page's badge reads Low battery, and a yellow banner with the same line shows on it and on every other page the car serves. |
| `floor` | the median at or under `floor_cell_volts` per cell (3.65 V, 10.95 V), upstream's floor, between the first level and the board's stop | A red line on the same terminals and in the tmux status bar: "Low battery: Charge now." CHARGE and NOW in turn on the display. The 8080 page's badge reads Charge now, and the banner turns red and says the battery is nearly empty and the motor stops below 10.8 V. The level on `/battery/estimate` reads `floor`. |

A level is set as soon as the median reaches it, from at least 12 readings in the 30 s window, and it clears once the median has stayed 0.15 V (0.05 V per cell) above the level for 60 s, so a pack that reads near a level, lower under load and higher at rest, does not cycle in and out of it. Readings older than 5 s or outside 3.0 to 4.3 V per cell never warn and never count in the median, so a car running from USB power alone, where the board reads about 1 V, stays quiet, and the first minute after a pack is connected reads the pack, not the USB readings before it.

- Status: `/battery/estimate` (`diagnostic_msgs/DiagnosticStatus`, latched, 1 Hz) carries `level`, `valid`, `volts` and `cells`; `soc`, `power_w` and `minutes_left` are empty, because the board reports no current. `journalctl -u neoracer-battery-guard -f` shows each level change.
- Log: `<data root>/health/battery/<start>_guard.csv`, one line per reading, saved line by line. The guard writes the log from its own thread, so a drive that stalls on a write never holds up the level or `/battery/estimate`. A bench run with one of the flags below writes `<start>_guard_bench.csv` instead, so a forced level never reads as a real event later.
- Display: while a level holds, the guard sends its word on `/dotmatrix/alert` (`std_msgs/String`) while the word holds and at once when it changes, and holds each word for one pass of the panel plus a space: the panel scrolls one letter through in 0.5 s (`LETTER_SEC` in `scripts/battery_display.py`, measured on a car), and the word goes to the panel with three trailing spaces, more than a letter's width of blank, so it shows once and whole with a gap before the next. `led_matrix_node` writes the word ahead of a student's `/dotmatrix/text`, and writes the student's text, or the idle text, back about 2 s after the last word (`alert_timeout_sec` in `config/led_matrix.yaml`). The node writes a text only when it differs from the last one written, because the panel restarts its scroll on every write.
- Settings: `config/battery.yaml`; the car profile's `params/battery.yaml` overrides it, as [Launch](#launch) describes.
- Bench check without draining the battery: stop the service with `racecar service stop battery-guard`, then from the driver folder run `python3 scripts/battery_guard.py --warn-cell-volts 4.3` for the first level or `python3 scripts/battery_guard.py --floor-cell-volts 4.3` for the stronger one. Each flag raises its level above the pack voltage for that run only, so the level shows after about 25 s, with the level's line on the terminals, yellow for the first level and red for the stronger one. Ctrl+C ends the run; the display returns to its previous text within about 2 s. Then start the service again with `racecar service start battery-guard`.

## Terminal app

Shells on the car in a browser, at `http://neoracer.local/terminal/` (or `http://neoracer.local:8091`). Open it from the Terminal tile in Tools on the 8080 page; the first tap starts `neoracer-terminal.service`, which setup installs without enabling it. `scripts/terminal.py` serves the page and checks the login; one `ttyd` child draws the terminals, and each terminal is a tmux session on the socket `neoracer-terminal`, so it outlives a reload or a dropped link.

**Login.** Use the racecar user's password. A wrong password is answered after at least 3 s. Five wrong passwords in a row lock the login for a minute, for every address. A login lasts until Log out, or 30 minutes without use. Logins work from the car's access point (`10.42.0.0/24`, the hotspot `racecar setup networking` makes), from the router link (`192.168.10.0/24`) and from the car itself; through port 80 the rule reads the browser's address that nginx forwards, not the car's own. To log in from another network, set `terminal: {allow_lan: true}` in `~/.config/racecar/car.yaml`, as [Launch](#launch) describes, and restart the app with `racecar service restart terminal`. The password crosses the network unencrypted: on the access point WPA2 protects it, and on a shared LAN anyone on that network can read it, so allow it only on a network you trust.

**Terminals.** Each new terminal opens in `~/jupyter_ws`. Up to 8 fit on the page.

- Each terminal's bar: Split right, Split down, Max, Export, and Close. Double-click a title to rename it. Drag the gap between two terminals to resize them.
- The header: Presets, Reset (closes all but Terminal 1), A- and A+ (text size), Log out, and the Dark and Light theme buttons.
- The layout is saved on the car. A reload, or the page on another device, shows the same terminals, still running. They run until the app stops.
- A terminal open on two devices takes the size of the one that typed last; the other device shows tmux's dots in the space left over. Type in it to fill that screen again. (Upstream fills the space with blanks through a tmux option the car's tmux 3.2a does not have.)

| Shortcut | Action |
|---|---|
| Ctrl+Shift+E | Split right |
| Ctrl+Shift+O | Split down |
| Ctrl+Shift+X | Maximize or restore |
| Ctrl+Shift+D | Close |

**Presets.** A preset is a layout with a command for some terminals, typed once when it opens. Built-in: One terminal, Teleop logs (`racecar service logs teleop`), Car status (`racecar status` and `htop`), and Four terminals. Save layout as preset keeps your own on the car (`~/.config/racecar/terminal/presets.json`, up to 20). Export presets and Import presets move them between cars as a file.

**Export.** Export in a terminal's bar downloads its text. The car keeps a copy in `terminal/` under the data root (`~/neoracer_data/terminal/`).

**SSH.** Each terminal is a tmux session on its own socket:

```bash
tmux -L neoracer-terminal ls                   # rcn-<id> per terminal
tmux -L neoracer-terminal attach -t rcn-main   # Ctrl+B, then D, to detach
```

`racecar service stop terminal` stops the app and every terminal. `racecar status` has a `neoracer-terminal` row under services, and `racecar service status` lists the unit with its address.

## Files app

`neoracer-files.service` serves port 8089 (`/files/`) from boot. The Pages
list shows every app, its address, and a green dot when it runs. The file
browser opens `~/jupyter_ws` and the folders it links to (the data root with
its maps, bags and dashboard logs, the student library under `/opt/neoracer-os`): code with
line numbers, Markdown and notebooks rendered, images, and a download button
for any file. It changes nothing. A link in the workspace that leads anywhere
else (`/etc`, `~/.ssh`) is answered with 404.

## Car Profile app

`neoracer-profile.service` serves the car's own page on port 8092 (`/profile/`)
from boot. The home page lists the car's parts: the lidar, the camera, the
IMU, the drive board, the battery, the ESC, the motor, the steering servo, the
wheels, the Jetson, the dot matrix, the object detection, the handset and the
wheel encoder. Tap a part to see what it is, its live data rate and message
type, its calibration values, its position from `frames.yaml` and its car
record entry. The drive board shows the firmware version the controller read
on `/controller/firmware`; the Jetson shows its temperature, clocks, GPU, fan,
input power, power mode and memory; the battery shows the voltage and the
charge from the 8080 page. The menu leads to the [handbook](#handbook) pages.
The 8080 Core group has its tile.

The Setup page (`/profile/setup`) runs the `racecar setup car` steps from a
browser: one tile per step, grouped, done or open. A tile opens a popup
that asks the step's questions, says about how long it takes, runs the
step's command in a pseudo-terminal with its output shown, and passes the
password to sudo when a step asks for one. On the NeoRacer only the student
library step asks; the password goes from the page to the car over plain
HTTP on the car's own network, as the Terminal app's login does. One step
runs at a time, from the page or the command line (`racecar-setup.lock` in
the user's runtime folder); `racecar setup car STEP --set KEY=VALUE` is how
the page answers a step's questions. Sensor calibration is on the
Calibration page.

The Checks page (`/profile/checks`) runs `racecar check` from a browser: Run
all, or one check from its card, with the command's output shown and the
last results on the cards (`checks/last.json` under the data root), each row
that is not OK with its repair linked. The shake and poke checks of `racecar
health` have their own buttons, since a person moves the car for them. See
[Hardware health](#hardware-health).

The page draws the car in 3D when a `.glb` model is in `models/car/` under the
data root. No model ships with the driver, so the page lists the parts without
the 3D view. With no page open, the app holds no ROS subscriptions; the rates
of the board's 200 Hz topics come from the controller's link report, so the
page never subscribes to them.

## Handbook

`docs/handbook/` is the operator handbook: installation, health checks,
calibration and upgrades, one step at a time, for the NeoRacer. The Car
Profile app serves the pages at `http://neoracer.local/profile/handbook/index`.
The pages are Markdown in a small subset that `scripts/handbook.py` renders
with no dependencies.

```sh
racecar handbook build          # static HTML in handbook/ under the data root
racecar handbook build DIR      # static HTML in DIR
```

The build stops with an error and writes nothing when a page has Markdown
outside the subset (raw HTML, block quotes, headings past `####`). A heading ending in `{#id}` keeps that anchor
when its text changes; the installation page's anchors are the
`racecar setup car` step names.

## Hardware health

`racecar check` (`scripts/neoracer_check.py`, rules in
`neoracer_ros2_driver/readiness.py`) runs the parked checks with the car
still, in about 5 seconds: every required calibration done and no failed
check, the drive board's IMU at rest (gyro mean under 0.01 rad/s, failing at
the odometry's 2 deg/s stopped gate; gravity within 3%), its odometry holding
still, the lidar's rate against 30 Hz and the share of valid ranges over the
1,080 rays of its 270 degree live window, the ESP32 link rate from the
controller's report on `/diagnostics` against 200 Hz, the camera's frame rate
against 60 Hz, teleop, and the battery guard's level. `--all` adds `racecar
health power`, `link` and `nvme`. Each row that is not OK names its repair;
the IMU and odometry rows ask for a still car, since no step on the Jetson
calibrates the board's sensors. Results go to `checks/last.json` under the
data root, merged with the checks not run; the Car Profile Checks page
(`/profile/checks`) shows them and runs the same, with shake and poke as
guided buttons. Upstream's depth rate row has no source on the NeoRacer.

`racecar health` (`scripts/health.py`) checks the Jetson's power, the ESP32 link and the data drive over time and saves a report, and its `shake` and `poke` steps look for a loose contact. `racecar status` takes one reading of each; `racecar health` samples and tests.

```sh
racecar health          # power, link, then nvme
racecar health power    # the Jetson's input rail for 30 s, throttling, the battery
racecar health link     # the ESP32 serial link for 30 s
racecar health nvme     # the data drive: a 256 MB write and read, free space, kernel log
racecar health shake    # shake the car on each axis and tap the top tray
racecar health poke     # press each connector, one at a time
```

| Step | Checks | FAIL when |
|---|---|---|
| `power` | the Jetson module's input rail (`VDD_IN` on the Jetson's INA3221 power monitor) about 20 times a second for 30 s: the lowest and mean voltage, the share under 4.75 V (the module's minimum in NVIDIA's Jetson Orin Nano Series data sheet), the mean and peak power; the SoC's over-current counters before and after; the ARM clock; the battery voltage from `/battery/state` against the [battery guard](#battery-guard)'s two levels | a sample under 4.75 V; an over-current event during the run; the battery under the guard's stronger level (10.95 V) |
| `link` | the controller's ESP32 link report for 30 s: the frame rate against 200 Hz, the longest gap, and the parse failures, unknown lines and reconnects new during the sample, with the totals since teleop started | no report; a gap over 50 ms; a parse failure or a reconnect during the sample |
| `nvme` | the drive the Jetson boots from: its model; a 256 MB write and read-back in the data root (`~/neoracer_data/.racecar-health-speed`, removed when the test ends) that bypasses the page cache, with MB/s; free space; the drive's temperature when the kernel exposes it; NVMe, PCIe and USB errors in this boot's kernel log | no drive; a read-back mismatch; a kernel log error |

`shake` and `poke` look for a loose contact (`scripts/health_watch.py`). Each prompts one step at a time; Enter starts the step, and it runs for a fixed time (10 s for shake, 5 s for poke) after a 5 s still step that sets the normal scan rate. Teleop must be running. During every step they watch:

| Watch | A fault |
|---|---|
| Input rail | a sample under 4.75 V (`VDD_IN`, about 20 times a second) |
| Throttling | an over-current counter that grows |
| Kernel log | a USB disconnect, reset or over-current trip; an NVMe or PCIe error |
| Data root | a 4 KB write that fails or takes over 1 s (one a second) |
| ESP32 link | over 50 ms between `/imu/fused` frames (5 ms apart normally); a parse failure or a reconnect in the controller's link report |
| Scan rate | `/scan` (2 s bins) under half its still rate |

A step with a fault FAILs and names it; the report adds an events table with the time, step and line of each one. Shake asks you to hold the car with its wheels off the ground; poke runs with the car on a stand. The connectors are in `config/health.yaml`, in prompt order: the drive board's USB lead, the lidar's Ethernet cable, the camera's USB lead, the LED matrix's lead, the handset receiver's lead and the battery plug. Each is pressed and wiggled, never pulled out, apart from two that are pressed only (`how: Press` in the file): the drive board's USB lead, which carries the board's USB hub and must never be loosened or replugged under power, and the battery plug, because a lost pack lead powers the Jetson off with no clean shutdown. A car with other wiring puts its own `poke:` list in the car profile as `params/health.yaml`, which replaces it.

Under 4.85 V, an over-current event from earlier in the boot, the battery under the guard's first level (11.1 V), a slow drive (under 100 MB/s write or 150 MB/s read), an unknown line on the link, or a frame rate more than 2.5% off 200 Hz warn. The battery row needs teleop running; without it the row is skipped. A pack voltage outside 3.0 to 4.3 V per cell, as on USB power alone, warns and is not judged.

Each run writes `report.md`, `report.json` and `samples.csv` (every input rail sample: time, volts, watts) to `health/<time>/` under the data root. The exit code is 1 when a check fails. `--seconds N` sets the power and link sample time. `racecar health` and `racecar health all` run power, link and nvme; shake and poke run only when named.

The car's kernel exposes no hwmon entry for the NVMe drive, so `racecar status` has no `nvme` row and the 8080 page's Data chip shows no drive temperature. On a kernel that exposes `/sys/class/nvme/nvme0/hwmon*/temp1_input`, the row and the chip show the temperature, warn at 70 C and fail at 80 C. Upstream's SMART rows and its Power chip are not ported: the port reads no SMART data and uses no nvme-cli, and the Jetson has no PMIC rail to read.

## Jupyter notebooks and the student library

`http://neoracer.local/jupyter/` or `http://neoracer.local:8888/jupyter/lab` (`:8888/` and `:8888/lab` lead there) serves JupyterLab from `~/jupyter_ws`, with `import rclpy` preconfigured.

Setup installs the student library and labs named in `config/student_library.yaml`, from the Neobotics forks:

- The [library](https://github.com/Neobotics-Foundation-Inc/racecar-neo-library) at its pinned tag, read-only in `/opt/neoracer-os/library-<tag>/`. Its `library/` folder is linked at `~/jupyter_ws/neoracer-os/library`. That library carries `rc.slam` / `rc.nav` and the FlySky auto-start fix. The FlySky RC has no START button, so `rc.go()` enters your program without one; the upstream MIT library waits for the Xbox START.
- The [labs](https://github.com/Neobotics-Foundation-Inc/neoracer-labs) at their pinned tag, in `~/jupyter_ws/neoracer-os/labs`. Setup installs them only when that folder does not exist.

The `rc.*` API matches MIT's RACECAR Neo, so a lab written for either car runs on the other. Four capabilities have no hardware here and raise `NotImplementedError` naming the missing part rather than returning a placeholder: `rc.camera.get_depth_image()` (monocular webcam, no depth sensor), `rc.physics.get_battery_current()` (no current shunt), `rc.led.*` (no addressable strip), and `rc.display.set_matrix()` / `get_matrix()` / `set_matrix_intensity()` (the 8x8 panel takes text only; `show_text()` and `clear()` work). Topic-level detail is in [docs/architecture.md](docs/architecture.md#topic-contract).

```sh
racecar library install             # pinned library, and the labs again from their tag
racecar library install --no-labs   # library only; labs stay as they are
racecar library --status            # selected library, pinned and installed versions
racecar library --list              # valid folders in ~/jupyter_ws
racecar library --select <folder>   # choose which library is on the Python path
```

`racecar library install` moves an existing labs folder to `~/backups/YYYYMMDD_HHMMSS_neoracer-os-labs-<version>` before it installs the new one, so a student's work is kept; `racecar update --labs` runs that install. A library folder that is not the link moves to `~/backups` the same way. On a car set up by an earlier release, the first install moves the library folder there. Older library tags stay in `/opt/neoracer-os` for rollback. Both need internet. Setup does not delete old backup folders. Delete one when it is no longer needed.

`racecar library --select <folder>` chooses which library Python imports: `neoracer-os`, or another `~/jupyter_ws` folder with a `library/` and `labs/` pair copied from a computer. The first install selects `neoracer-os` when nothing is selected.

## GPU stack

Phase 6 (`scripts/setup_ml.sh`, or `racecar setup ml` on its own) installs what the Orin needs to train and run vision models on-board:

| Package | Version | Source |
| --- | --- | --- |
| TensorRT | 10.3.0 | JetPack; verified, not installed |
| PyTorch | 2.8.0 | jetson-ai-lab `jp6/cu126` |
| torchvision | 0.23.0 | jetson-ai-lab `jp6/cu126` |
| Ultralytics | 8.4.x | PyPI |
| onnx, onnxslim | latest | PyPI |
| numpy | 1.26.x | PyPI, held below 2 |

PyTorch does **not** come from PyPI. Its aarch64 wheels are either CPU-only or built for datacenter GPUs (sbsa); neither drives the Orin's integrated GPU. The script reads the CUDA version off the running image and picks the matching jetson-ai-lab index (`jp6/cu126` for JetPack 6.2), so it follows a JetPack upgrade without edits.

Check the install:

```sh
python3 -c "import torch; print(torch.cuda.is_available(), torch.cuda.get_device_name(0))"
# True Orin
```

Deployment goes through TensorRT. Export once, then load the `.engine` the same way as the `.pt`:

```sh
racecar service stop        # the builder needs the memory the stack is holding
racecar compile             # exports what config/inference.yaml points at
```

`racecar compile` reads `model_path` and `imgsz` from [`config/inference.yaml`](config/inference.yaml), so the engine is built at the size it will be served at; an engine is fixed to its export size. Give it a filename (`racecar compile yolo26n.pt`, resolved in `models/`) or a path to override. `--imgsz=`, `--device=`, and `--no-half` override the rest; `--force` rebuilds over an existing engine and skips the stack-is-running guard. The engine lands in `models/` either way.

The equivalent by hand:

```sh
yolo export model=yolo26n.pt format=engine half=True imgsz=640 device=0
yolo predict model=yolo26n.engine source=bus.jpg
```

The export runs ONNX first and then a TensorRT builder pass. Budget the time: YOLO26n at 640 took 471.6 s (7m 52s) to build on a 25 W Orin Nano, and YOLO11n 8m 17s, both peaking near 2.6 GB. The resulting engine is tied to this board and this TensorRT version, so rebuild it after a JetPack upgrade rather than copying it between cars.

What the engine buys, measured on YOLO26n at 640:

| Backend | Inference | End-to-end, idle | `avg_inference_ms`, full stack |
| --- | --- | --- | --- |
| PyTorch fp32 | 35.5 ms | 39.6 ms (25.2 fps) | 50.1 ms |
| TensorRT fp16 | 12.7 ms | 19.5 ms (51.2 fps) | 20.9 ms |

Inference alone is 2.8x faster; end-to-end 2.0x, because letterboxing and NMS run on the CPU and dominate what TensorRT leaves behind. The last column is the node's own `/diagnostics` average with the whole teleop stack loaded, which is the number that matters in service.

FP16 costs nothing visible at this scale: the engine reproduces the fp32 boxes to within a pixel or two and scores them slightly higher.

Two things worth knowing before training on the car:

- The Orin Nano shares 8 GB between CPU and GPU. Training is viable for small models and short fine-tunes; anything larger belongs on a desktop, with only the exported engine copied over.
- `nvpmodel -q` reports the active power mode. The 25 W mode is the default; `sudo nvpmodel -m 0` unlocks MAXN for benchmarking, at the cost of thermals.

## Object detection

`inference_node` runs the frames from `/camera/color` through a YOLO model and publishes `vision_msgs/Detection2DArray` on `/edgetpu/inference`. Detection happens once, on the graph, so several consumers can read the same boxes instead of each holding its own copy of a model.

```sh
racecar launch inference                                   # on its own
racecar teleop                                             # the rest of the stack (inference off by default)
racecar teleop inference_enable:=true                      # with it
ros2 topic echo /edgetpu/inference
```

It is **off** at boot. `scripts/launch_teleop.sh`, which the teleop service and `racecar teleop` both run, reads the per-boot choice in `scripts/features.py`: the camera on and inference off, because inference is the most expensive subsystem (the model holds GPU memory for the life of the stack). The choice is kept in `features.conf` in the car profile (`~/.config/racecar` by default) for the current boot only; after a reboot the defaults apply again. A launch argument given on the command line wins, so `racecar teleop inference_enable:=true` runs it for that launch. The stored choice keeps inference with the camera: turning inference on turns the camera on, and turning the camera off turns inference off. Launch arguments given on the command line are used as given and are not checked against each other.

The node exits at startup if `racecar setup ml` has never run on the car (it logs `ultralytics is not importable`). The rest of the stack comes up regardless; only the detection card goes red.

Each `Detection2D` carries a `bbox` in pixels (`center.position` and `size_x`/`size_y`, origin top-left) and one `results` entry with the class name and score. Class names come out of the weights, so a model trained on your own dataset publishes your own labels with no separate labels file:

```
bus     0.941  center=(399.9, 479.0)  size=(792.6 x 499.2)
person  0.889  center=(740.3, 636.9)  size=(138.9 x 483.8)
```

Settings live in `config/inference.yaml`:

| Parameter | Default | Notes |
| --- | --- | --- |
| `model_path` | `yolo26n.engine` | Absolute path, a filename in `models/`, or a stock Ultralytics name |
| `device` | `"0"` | CUDA index, or `"cpu"` |
| `imgsz` / `score_threshold` / `iou_threshold` | 640 / 0.5 / 0.45 | Model input size and NMS thresholds |
| `max_detections` | 10 | Cap per frame |
| `class_filter` | all | Class indices to keep, e.g. `[0, 2]`; omit the key for every class |
| `max_rate_hz` | 15.0 | Ceiling on inference rate |
| `pause_while_mapping` | true | Drops the camera subscription while `/autonomy/status` reports mapping; the model stays loaded |
| `publish_annotated` | false | Overlay on `/edgetpu/inference/image`, encoded only while subscribed |

Inference is slower than the 60 fps camera, so the subscription holds a single best-effort frame: a frame arriving while the model is busy replaces the one waiting behind it rather than queueing. Detections stay on the present instead of falling behind a backlog, at the cost of frames the model never sees. Measured on a 25 W Orin Nano with the teleop stack running, `yolo26n.pt` averages 50.1 ms per frame; the TensorRT engine cuts that to 20.9 ms, which clears the `max_rate_hz` ceiling of 15 Hz with headroom to spare.

Point `model_path` at an `.engine` to use it; both formats load through the same call. Building one is the export step in [GPU stack](#gpu-stack), and `models/README.md` has the recipe. The `.pt` weights and a TensorRT engine for this fleet's configuration are committed, so a fresh clone runs inference without a download. A car that cannot load the engine falls back to `yolo26n.pt` and says so in the log. Rebuild the engine there with `racecar compile`.

Health lands on `/diagnostics` (latency, detection counts, frame staleness) and on the dashboard as a **YOLO inference** card.

## Checking lidar health

The lidar driver watches its own output. When a scan streams with (nearly) every range `inf` for 3 s, it logs `[scan-watchdog]` at ERROR and attaches the sensor's live state JSON (laser on/off, motor rpm, scan window). On any "the lidar looks dead" report, check this first:

```sh
journalctl -u neoracer-teleop -b | grep scan-watchdog
```

Empty output means the scan never went blind this boot. Add `-f` to watch live while driving; a recovery is logged at INFO with the total blind duration.

A bare `ros2 topic echo /scan` is not evidence of a dead lidar. `echo` truncates arrays to their first 128 values, which sit inside the always-blank rear crop, so a healthy scan prints a wall of `.inf`. Count the values, or use RViz with Fixed Frame `laser`. Full symptom table and the 60-second decision test: [docs/lidar_scan_health.md](docs/lidar_scan_health.md).

## Coexisting with the vendor workspace

Factory images ship the Seeed vendor stack preinstalled in `~/osracer_ws`, including its own copy of the `lakibeam1` package that has diverged from the pinned fork. Two copies of one package means the lidar you get depends on overlay order, and colcon may refuse to build ("underlay override").

Setup reconciles this to a single shared lidar. It makes these changes in `~/osracer_ws`:

- It adds `COLCON_IGNORE` to the vendor copy of `lakibeam1`, so colcon skips it.
- It links the pinned `src/lakibeam1` into `~/osracer_ws/src` and rebuilds that one package there.
- It changes the lidar address in the vendor's `osracer_bringup/launch/lidar.launch.py` from 192.168.198.2 to 192.168.8.2, the lidar's address over USB-C.

Setup also installs four apt packages that the vendor bringup needs and the factory image leaves out: `ros-humble-tf-transformations`, `python3-transforms3d`, `ros-humble-robot-localization` and `ros-humble-imu-complementary-filter`. Both workspaces stay usable, one active per shell, and build from one source. Running setup again gives the same result.

- Setup never edits existing `.bashrc` lines. It appends one marked block, `# Neoracer - default workspace`, which runs after the factory lines and resets the environment to the neoracer overlay.
- `racecar ws osracer` switches the current shell to the vendor stack, `racecar ws neoracer` switches back, and a bare `racecar ws` shows which is active. The switch is per shell and leaves disk state alone.
- Restore the factory default by deleting that block from `~/.bashrc`; every factory line is still there, untouched.
- If the vendor stack autostarts on your image (`systemctl list-unit-files | grep -i osr`), stop it before running teleop; both stacks contend for the serial ports.

## Manual build

Without the shell tool:

```sh
cd ~/ros2_ws
colcon build --packages-select neoracer_ros2_driver --symlink-install
source install/setup.bash
```

## Launch

```sh
racecar teleop                  # or: ros2 launch neoracer_ros2_driver teleop.launch.py
racecar launch controller       # individual subsystems too
racecar launch lidar
racecar launch camera
racecar launch led_matrix
racecar launch inference
racecar launch autonomy
```

Any subsystem can be toggled at launch. In `teleop.launch.py`, `lidar`, `camera`, `led_matrix`, and `inference` all default to on. The teleop service and `racecar teleop` pass `inference_enable:=false` unless inference is turned on for this boot (see [Object detection](#object-detection)):

```sh
ros2 launch neoracer_ros2_driver teleop.launch.py camera_enable:=false
ros2 launch neoracer_ros2_driver teleop.launch.py inference_enable:=false
```

The systemd service is the normal way to run the car: headless, started on every boot once enabled. `racecar teleop` runs the same stack in the foreground for interactive debugging. Startup logs stream, then it goes quiet and holds the terminal while the car is live; the quiet period is normal operation, not a hang. Ctrl+C stops it. Stop the service first, as the two cannot share the serial ports.

Configuration lives in `config/`, loaded by each node's launch file: `controller.yaml` (serial port, m/s mapping, FlySky channel map), `throttle.yaml` (speed and steering caps, the lower caps used while mapping, and `speed_cap`, a clip on the speed of every source; a cap that is not a finite number above 0 is logged and replaced by its default), `gamepad.yaml` and `mux.yaml` (axis indices, arming buttons), `autonomy.yaml` (the localized limits and the scan fit for `autonomy_node`), `slam_mapping.yaml`, `slam_localization.yaml` and `amcl.yaml` (the autonomy launch), `nav2.yaml`, `nav2_bt.xml` and `nav_bridge.yaml` (Nav2 and the drive bridge, started with localization), `foxglove.yaml` (the Foxglove bridge, with `foxglove:=true`), `camera.yaml`, `led_matrix.yaml` (the display's port and idle text, and the battery guard's alert input with its 2 s window), `inference.yaml` (weights, thresholds, inference rate), `battery.yaml` (the battery guard's two levels and its plausible range; the guard reads it, not a launch file).

A car's own values go in the car profile, `~/.config/racecar/params/<name>.yaml`, which each launch file loads after the shipped file, so the profile's keys win and a driver update keeps them. The file has the shape of the shipped one: the node name, `ros__parameters`, then only the keys this car changes, written as floats. This `params/throttle.yaml` holds the car to about 1.0 m/s for every command from the Jetson, the student library included, after `racecar service restart teleop`:

```yaml
throttle_node:
  ros__parameters:
    speed_cap: 0.167
```

Remove the key and restart teleop to lift it. Manual driving with the mode switch up goes from the receiver to the ESP32 and is not capped. `racecar calibrate` reads the cap too: a step whose speed is above it stops before it drives and says so.

The battery guard's settings work the same way: `params/battery.yaml` in the car profile, under `battery_guard:` and `ros__parameters:`, overrides any key of `config/battery.yaml`, and `sudo systemctl restart neoracer-battery-guard.service` applies it. The keys that act on the NeoRacer: `cells` (3; 0 reads the count from the first voltage, which on USB power alone would fix it at 1), `warn_cell_volts` and `floor_cell_volts` (the two levels, per cell), `stale_sec`, `plausible_min_cell_volts` and `plausible_max_cell_volts` (readings outside them never warn). Upstream's curve, load correction, capacity, learner and minutes-left keys need a current reading, which the board does not give, so they set nothing here. `shutdown_enabled` is false, and the guard has no shutdown sequence, so true changes nothing.

The car profile's `car.yaml` holds the car's name and nickname, the setup checklist and the car record ([Car setup](#7-car-setup)), the extra names the apps answer to (`web_hosts`, see [Web dashboard](#web-dashboard)) and one setting of the [terminal app](#terminal-app): by default its login answers only from the car's access point, and `terminal: {allow_lan: true}` opens it to every network the car is on. `racecar service restart terminal` applies a change, and removing the key and restarting the app closes it again. The login sends the password over plain HTTP, so open it only on a network you trust.

## Troubleshooting

**`/dev/osrbot_*` symlink missing.** Re-run `racecar udev` and re-plug the device. `racecar status` shows which links are present; check a device's IDs with `lsusb` or `udevadm info -n /dev/ttyACM0`.

**No `/scan`.** Confirm the lidar answers: `ping 192.168.8.2`. If it doesn't, the USB-C link should bring up an interface at `192.168.8.1`; see [Networking](#networking-optional). Then read [Checking lidar health](#checking-lidar-health) before concluding the sensor is dead.

**Car won't drive.** The ESP32 follows the Jetson only with the handset's mode switch down (autonomy); with it up, the sticks drive. The mux forwards `/drive` only while it is fresh, so check `ros2 topic echo /mux_out --qos-reliability best_effort` while the program runs. Direction and the m/s mapping are tuned in `config/controller.yaml`. `racecar status` names the drive lease's holder in its `driving` row. While a dashboard or a calibration run holds the lease, the mux drops a student program's commands.

**`/camera/color` won't decode.** The node publishes JPEG-in-`Image`. Confirm the webcam offers MJPG: `v4l2-ctl --list-formats-ext -d /dev/osrbot_usb_cam`.

**No `/edgetpu/inference`.** The node is off at boot. `cat ~/logs/latest/launch_args` shows `inference_enable:=false` when teleop was launched without it; see [Object detection](#object-detection). If it is running, `ros2 topic echo /diagnostics` reports what it is doing: `No images received yet` means `/camera/color` is dead, an `Inference failed` message names the model error. A node that exits at startup logs its one reason: `ultralytics is not importable` means phase 6 never ran (`racecar setup ml`), and a load failure names the weights path it tried.

**A lab dashboard won't come up.** It is disabled on purpose; start it with `racecar service start camlabel`. `racecar service status` shows `not installed` if phase 8 never installed it: re-run `racecar service install`. A dashboard that starts and dies is usually a port already held by a sibling dashboard, so stop the other one; `racecar service logs camlabel` names the bind failure.

**FlySky channels are wrong.** The shipped mapping fits the FlySky handset the NeoRacer ships with. For another handset, run `ros2 topic echo /joy` while moving each stick and switch, then set `throttle_channel`, `steering_channel` and `mode_channel` in the car profile, `~/.config/racecar/params/controller.yaml`. With the mode switch up, a handset that goes off reads `-1` on every channel within a second, which maps to neutral. With the switch down the loss is not reported: the channels repeat their last values.

**`/imu/fused`, `/odom` or `/encoder/speed` is silent for a moment after a program starts.** The controller publishes these three topics only while they have a subscriber, and reads the subscriber counts once a second (`LISTENER_REFRESH_SEC` in `neoracer_ros2_driver/controller.py`), so a new subscriber gets its first message within about 2 s (discovery plus that second) and the full rate from then on. The student library's `rc.physics` reads zeros until then, and the System Health page's IMU and encoder panels fill about 2 s after the page opens. Every other topic is never gated, so `racecar status` counts them over its whole window.

**A yellow or red "Low battery" line on the terminal, LOW and BATT on the display.** The battery guard's first level: the pack's 30 s median voltage is at or under `warn_cell_volts` per cell (`config/battery.yaml`). The line is written when the first level is entered, and the tmux status bar shows it for 15 s; the 8080 page's badge reads Low battery, with a banner on every page the car serves. The display shows the words while the level holds, ahead of a student's text, and gives the text back about 2 s after the level clears; CHARGE and NOW mean the stronger level. Charge or swap the battery. The car keeps running; the board stops the motor by itself once the pack reads below 10.8 V for 3 s. `ros2 topic echo /battery/estimate` shows the level and the voltage. See [Battery guard](#battery-guard).

**The terminal page says "Not allowed from this network."** The browser is not on the car's access point. Join the access point, or set `terminal: {allow_lan: true}` in `~/.config/racecar/car.yaml` and restart the app, as [Terminal app](#terminal-app) describes. "Too many tries." means five wrong passwords in a row; the login opens again after a minute. The login page comes back after a while because a login ends after 30 minutes without use, and every login ends when the app restarts.

**The terminals are gone.** Stopping the app (`racecar service stop terminal`, a reboot) ends every terminal. The layout is kept, so the page opens new shells in the same places. "Reload in a moment." means `ttyd` has not opened its socket yet, or started again; reload after a few seconds, and `racecar service logs terminal` shows why it stopped.

**`racecar health power` fails the input row.** The Jetson module's input rail dipped under 4.75 V during the 30 s sample. `samples.csv` in the report folder has every sample, for a plot of when the dips happened. Check the battery and the lead that powers the Jetson.

**`racecar health power` skips the battery row, or it reads "not a 3S pack voltage".** The row needs teleop running, since the controller publishes `/battery/state`. On USB power alone the board reads about 1 V, so the row warns and judges nothing; connect the pack.

**`racecar health nvme` fails the kernel log row.** The row names the first NVMe, PCIe or USB error line of this boot; `journalctl -k -b` shows them all. A USB line names the device by its port (`usb 1-2.2`), and `lsusb -t` maps the port to the device. The FAIL holds until the next boot, since the check reads the whole boot's log.

**A `racecar health shake` or `poke` step fails.** The row names the step and its first event, and the events table in `report.md` lists every one with its time. `input rail` while the battery plug is pressed: the plug or its lead is loose. `usb` on the camera's or the display's step: reseat that lead at both ends, with the car powered off. `usb` or `ESP32 link` on the board's step: the frames from the board stopped for over 50 ms, or the controller reopened the port; the harness between the Jetson and the drive board is the suspect, and it is checked with the car powered off and never replugged under power. The same event on another step points at a lead that moved with the car. A stream that drops and stays down counts against the step it went down in only. `nvme` or `pcie`: the drive's seating. `sensor rate` alone: the scan slowed without a disconnect; repeat the step before replacing a cable. `between steps`: the fault came while no step ran, as when the car was set down or picked up. Events before the first step are not counted, because the watch is still starting then. An `ESP32 link` event in the first minute after teleop starts can come from the start-up load, when nine processes start at once; repeat the test a minute later before suspecting a lead.

**`racecar health shake` or `poke` writes one `teleop` FAIL row and runs no step.** The watch saw no `/imu/fused` frame within 5 s. Start teleop with `racecar service start teleop`; the controller publishes the topic once the watch subscribes.

**JetPack dpkg errors.** Reset the dpkg info directory:

```sh
sudo mv /var/lib/dpkg/info/ /var/lib/dpkg/backup/
sudo mkdir /var/lib/dpkg/info/
sudo apt-get update && sudo apt-get -f install
sudo mv /var/lib/dpkg/backup/* /var/lib/dpkg/info/
sudo rm -rf /var/lib/dpkg/backup/
sudo apt update && sudo apt upgrade -y
```

## Changelog

See [CHANGELOG.md](./CHANGELOG.md). Most recent:

- **0.9.3** (2026-12-xx): navigation on a loaded map with Nav2: the navigator, `racecar nav`, missions and the Planner app (port 8090) with mission recording; one source drives at a time through the drive lease, shown on the 8080 page and in `racecar status`; the Car Profile app (port 8092) with the Setup, Calibration and Checks pages and the handbook; the guided `racecar setup car`; `racecar check`, the parked checks; `racecar calibrate steering` and the steering table, `racecar calibrate STEP --verify` and the expected ranges; the Files app (port 8089); every app at `http://<car>/<name>/` on port 80, and the apps answer only to the car's own addresses; the Mapper's Drive panel, parked checks, rotation and camera panel; the Web Teleop joystick; `racecar library install` and the library and labs at `v0.9.3-neobotics`, where the library gains `rc.nav`; one wording standard on the lines the car prints, apart from those written for the NeoRacer's hardware; one shared module for each helper the nodes and tools carried a copy of; `setup_all.sh --from` and `--skip`.
- **0.9.2** (2026-12-17): one app registry (`config/apps.yaml`) for the 8080 tiles, `racecar service` and the unit install; the 8080 page, the map viewer, the terminal and the lab dashboards on one server base (`scripts/webui.py`) and one page kit (`scripts/web/`); the six lab dashboards that drive share tuning, live sliders and their `/drive` message, and four of them their run logs; the pages that show the lidar turn its angles through one set of yaw helpers (`neoracer_ros2_driver/frames.py`), and the student library at `v0.9.2-neobotics` now applies the car's calibrated lidar yaw too; one camera decoder for every page; the board's firmware version on `/controller/firmware`, shown with the driver version in a footer on every page; the logo in every page header goes home; the 8080 page, the map viewer and the lab dashboards answer a POST from another site with 403; the integrated odometry skips a sample that is not a finite number; `racecar calibrate dynamics` adds reverse runs and a 0.875 m/s run; fixes to the battery levels `racecar health power` reads and to the car profile paths of `racecar log` and the camera and inference choice.
- **0.9.1** (2026-12-08): a warning-only battery guard, with its words on the terminals, the 8x8 display and every page the car serves; a speed cap; the ESP32 link report; a terminal app on port 8091; `racecar health`; a clock and network pill on the 8080 page. The old `/battery` topic goes.

## License

GPLv3. See [LICENSE](./LICENSE). Provided as-is, without express or implied warranty.

## Citation

If you use the NeoRacer ROS 2 driver in published research, please cite this repository. GitHub renders a "Cite this repository" button from [`CITATION.cff`](CITATION.cff) that produces BibTeX and APA automatically.

```bibtex
@software{neobotics_neoracer_ros2_driver_2026,
  author = {Lai, Chris and Bandyopadhyay, Koneshka},
  title  = {{NeoRacer ROS2 Driver}: Hardware Interface for the {NeoRacer V1} Autonomous Racing Platform},
  year   = {2026},
  url    = {https://github.com/Neobotics-Foundation-Inc/neoracer_ros2_driver},
  note   = {Neobotics Foundation Inc.}
}
```
