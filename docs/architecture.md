# Architecture

## Overview

ROS 2 Humble driver for the Neoracer (1/12 scale, Jetson Orin Nano). One ESP32
serial bridge carries the IMU, wheel odometry, FlySky RC receiver, and motor
ESC; a software pipeline arbitrates manual and autonomy drive commands; a lidar,
camera, and 8x8 display round out the stack. Published topics match the topic
contract of `MITRacecarNeo/racecar_neo_ros2_driver`, the reference platform, so
one student library serves both cars; see [Topic contract](#topic-contract).

## Components

| Module (path) | Responsibility | Depends on |
| --- | --- | --- |
| `controller` (neoracer_ros2_driver/controller.py) | ESP32 serial bridge; maps `/motor` to the `v` command, publishes `/imu/fused`, `/odom`, `/odom/integrated` and its TF `odom -> base_link`, `/joy`, `/mag`, `/battery/state`, the scalar `rc.physics` topics, and its link report on `/diagnostics` once a second from the reader thread; asks the board its firmware version (`fw version`) once after the port opens and after each reopen, as it reads the trim, and latches the answer on `/controller/firmware` and in the link report's `firmware` and `protocol` values; `/imu/fused`, `/odom` and `/encoder/speed` go out only while each has a subscriber, read once a second ([Node CPU](#node-cpu)); on a read error it closes the port, waits `reconnect_period_sec` (a value that is not a finite number above 0 is replaced by 1.0) and opens it again; the board stops the motor 0.5 s after the last `v` line it received, so a read error while driving reads as a stop, and the reopen as a restart under the live `/motor` stream. A NaN or infinite `/motor` value reads as 0, each field on its own | controller_lib, controller_link, odometry, pyserial |
| `controller_lib` (neoracer_ros2_driver/controller_lib.py) | pure parsing + FlySky-to-Joy mapping (unit-tested) | - |
| `controller_link` (neoracer_ros2_driver/controller_link.py) | the ESP32 link statistics: lines accepted, parse failures, unknown lines, reconnects, the state frame rate and the longest host-clock gap, as a `DiagnosticStatus` in dictionary form (`controller: esp32 link`; no ROS, unit-tested). The rate sits under the RealSense driver's rate key, so `sysinfo.DIAGNOSTIC_RATE_NAMES` gives `racecar status` and the 8080 page the rate of `/imu/fused`, `/odom` and `/encoder/speed` without a subscription | - |
| `gamepad_node` (neoracer_ros2_driver/gamepad_node.py) | `/joy` to `/gamepad_drive` | ackermann_msgs |
| `mux_node` (neoracer_ros2_driver/mux_node.py) | forward fresh `/drive` to `/mux_out`, zero once stale (`autonomy_passthrough`, the default); with it off, gate `/gamepad_drive` (LB) or `/drive` (RB); drop a student program's `/drive` (frame `base_link`) while another source holds the drive lease | - |
| `spin` (neoracer_ros2_driver/spin.py) | spins a node on rclpy's `EventsExecutor` where `rclpy.experimental` exists and on the default executor otherwise, which on Humble is always; `mux_node`, `throttle_node` and the controller spin through it | rclpy |
| `throttle_node` (neoracer_ros2_driver/throttle_node.py) | speed/steer caps, the mapping caps while `/autonomy/status` reports mapping, and `speed_cap`, a clip on the speed of every source at all times (1.0, off); `/mux_out` to `/motor`. A NaN or infinite `/mux_out` value reads as 0, each field on its own (`limits.finite`), and a cap that is not a finite number above 0 is replaced by its default | - |
| `autonomy_node` (neoracer_ros2_driver/autonomy_node.py) | the one SLAM interface. It reads `/scan`, the localizer's pose (`/pose` from slam_toolbox, `/amcl_pose` from AMCL) and, in localization, `/map`. It publishes `/autonomy/status` (latched, carries the mode the throttle and inference nodes read), `/autonomy/pose` and, for AMCL, `/initialpose`, and serves `/autonomy/save_map`, `/autonomy/autosave` and `/autonomy/global_localization`. Maps go under the data root's `maps/` folder (`~/neoracer_data/maps`; `RACECAR_MAP_ROOT` overrides it). It reads TF and publishes none. The autonomy launch starts it | autonomy, maps, slam_toolbox, nav2_map_server |
| `autonomy` (neoracer_ros2_driver/autonomy.py) | pure localized test, scan fit and map files (unit-tested) | numpy, scipy |
| autonomy launch (launch/autonomy.launch.py) | SLAM on top of teleop: slam_toolbox while mapping; map_server and AMCL under the Nav2 lifecycle manager, or the slam_toolbox localizer, in localization; `autonomy_node` in every mode. With `nav:=true` (the default) and a steering table, localization also starts Nav2's controller, planner, behavior and bt_navigator servers under `lifecycle_manager_navigation`, `nav_bridge_node` and `nav_server_node`, with one parameter file written at launch (`nav2_param_file`: `nav2.yaml`, its car profile override, the footprint from `frames.yaml`, the turning radius from the steering table and `nav2_bt.xml`). Configs `slam_mapping.yaml`, `slam_localization.yaml`, `amcl.yaml`, `autonomy.yaml`, `nav2.yaml` and `nav_bridge.yaml`, each followed by its car profile override. With `foxglove:=true` it also starts `foxglove_bridge` with `foxglove.yaml` (port 8765, view only); `foxglove_layout.json` is a Lichtblick layout, imported by hand. Run by `racecar launch autonomy` or `neoracer-autonomy.service` (scripts/launch_autonomy.sh, autonomy_args.py, autonomy_stop.py) | slam_toolbox, nav2_amcl, nav2_map_server, nav2_lifecycle_manager, nav2_controller, nav2_planner, nav2_behaviors, nav2_bt_navigator, nav, frames, steering, foxglove_bridge |
| `nav_bridge_node` (neoracer_ros2_driver/nav_bridge_node.py) | Nav2's `/nav/cmd_vel` to `/drive` at 20 Hz: speed through `nav.SpeedMap` (the car's `/drive` to m/s scale inside the floor and ceilings of `config/nav_bridge.yaml`), steering through the steering table. It publishes only while Nav2 commands, the car is localized and the drive lease is held for navigation (`DriveLease.follows`), then five zeros, then nothing. Started by the autonomy launch in localization | nav, steering, car_profile, drive_lease, nav_runner, params, paths, qos, spin, ackermann_msgs, geometry_msgs, diagnostic_msgs |
| `nav` (neoracer_ros2_driver/nav.py) | the navigation math: `SpeedMap`, the path curvature to a steering command, the minimum turning radius from the steering table, the footprint from `frames.yaml` and the Nav2 parameter tree the launch writes | steering |
| `nav_runner` (neoracer_ros2_driver/nav_runner.py) | the mission runner without ROS: `Run` steps through a mission and `Commander` takes the front ends' commands under the drive lease (owner `nav`), returning the actions for the navigator node to carry out | missions, drive_lease |
| `nav_server_node` (neoracer_ros2_driver/nav_server_node.py) | the navigator: one goal or mission at a time for every front end. It takes JSON commands on `/nav/command`, publishes `/nav/state` (latched, 5 Hz), `/nav/mission` and `/nav/event`, sends each waypoint to Nav2's `navigate_to_pose` and sets `/speed_limit`; it reads `/autonomy/pose`, `/autonomy/status` and `/pit/stall` (upstream's stall report, with no publisher here). It holds the drive lease as `nav` from a mission's start to its end; a student program's goal runs under the program's own hold. Started by the autonomy launch in localization | nav_link, nav_runner, geometry, qos, spin, nav2_msgs, action_msgs, geometry_msgs, diagnostic_msgs, std_msgs |
| `nav_link` (neoracer_ros2_driver/nav_link.py) | a front end's side of the navigator: `NavLink` sends a command with an id and waits for its answer in `/nav/state`, sending it again every 0.5 s for 2 s; the navigator counts as gone after 2 s without a state. `racecar nav` (scripts/neoracer_nav.py) and the Planner (scripts/planner_app.py) use it | nav_runner, qos |
| `missions` (neoracer_ros2_driver/missions.py) | the mission format (waypoints with heading or any, radius, speed 0.3 to 1.02 m/s or full, wait; loops; recording) and its files beside the map, `<map>/missions/<name>.yaml`, the old file moved to `missions/previous/` on save | maps, yaml |
| validation (scripts/validation/) | test tools on top of the autonomy launch, run from the source tree: `slam_session.py` runs a mapping or localization session (teleop, the launch, foxglove_bridge, an MCAP bag, a load record of the Jetson) and replays its bag through slam_toolbox or AMCL offline; `slam_eval.py`, `scan_fit.py`, `live_fit.py` and `compare_maps.py` measure loads, poses, scan fits and maps. Records go under the data root's `slam_eval/` | the autonomy launch, sysinfo, numpy, SciPy, Pillow |
| `racecar map` (scripts/neoracer_map.py, scripts/map_control.py) | the operator front end for mapping and localization: checks the request, runs the parked checks of `racecar check` before a start unless a pass stands (`neoracer_check.require_pass`; `--skip-checks` leaves them out), writes the mode file `~/.config/racecar/autonomy.conf`, stops and starts `neoracer-autonomy.service` through `sudo -n systemctl`, and waits for `/autonomy/status`. A mapping start reads the speed switch on `/rc/channels` and goes ahead only with it UP; `racecar service start|restart autonomy` runs the same check for a mapping run through the hidden `start-check` action. A start or load stops the lab apps that publish `/drive` | apps, autonomy, maps, rclpy |
| `mission_data` (neoracer_ros2_driver/mission_data.py) | what a Planner mission records: the topic groups of `config/mission_data.yaml` and the car profile's `params/mission_data.yaml`, the bag name, `EventLog` (`events.jsonl` and `mission.yaml` beside the bag) and `summarize`, the mission part of `racecar log analyze` | car_profile, paths, yaml |
| map viewer (scripts/mapview.py, scripts/mapview.html, scripts/web/mapview_core.js, scripts/web/camera_panel.js, neoracer-mapview.service) | the web front end of `racecar map` on port 8088: the live map, the car's pose and trail, the scan, and the autonomy status, drawn by the shared map view (`NrMapView`: pan, zoom, rotate, car-up, the pose drag). Its buttons run `racecar map` as a child process, one at a time, and Run checks runs `racecar check` the same way; Start mapping and Extend stay gray until `neoracer_check.gate` passes. Set pose publishes `/initialpose` and Find me calls `/autonomy/global_localization`. Its Drive panel posts `/cmd`, and a thread publishes `/drive` at 15 Hz under the drive lease as a panel (`labkit.drive_gate('mapview', panel=True)`) while mapping or localization runs: zeros for 0.5 s after the last command goes stale, then nothing. The camera panel reads 8080's `/api/camera.jpg`. It subscribes to `/autonomy/status`, `/autonomy/pose`, `/map` and `/scan` only while a browser polls, and reads the map list and thumbnails from the map folder. Its warnings use the Jetson readers in scripts/sysinfo.py. Setup installs the unit and enables it at boot | apps, map_control, autonomy, maps, check_words, neoracer_check, labkit, features, sysinfo, webui, rclpy, Pillow |
| Planner (scripts/planner_app.py, scripts/planner.html, scripts/mission_recorder.py, neoracer-planner.service) | the mission front end on port 8090, built on the map viewer's `Viewer` and `Handler` under the node name `planner`: the map, the car, the scan, the waypoints and the paths Nav2 plans; a `NavLink` to the navigator for Go, Pause, Resume, Skip and Stop; the path preview through `compute_path_to_pose` before Go; `/plan` while a page polls and `/global_costmap/costmap` while Costmap is on; missions saved beside the map; with a mission's Record toggle on, a `racecar log` bag through `mission_recorder.Recorder` with `mission.yaml` and `events.jsonl` beside it. Its map actions are load, save and stop. Setup installs the unit, not enabled; the Planner tile and `racecar nav mission run` start it | mapview, webui, apps, missions, mission_data, nav_link, nav_runner, maps, geometry, qos, neoracer_log, nav2_msgs, rclpy |
| battery guard (scripts/battery_guard.py, scripts/battery_alert.py, neoracer_ros2_driver/battery.py, neoracer-battery-guard.service) | the low-battery warning, from boot and apart from teleop: the 30 s median of `/battery/state` against two per-cell levels sets a level (`ok`, `warn`, `floor`) on `/battery/estimate` (latched, 1 Hz), which the 8080 page reads for its badge and its banner, writes a yellow line (first level) or a red line (stronger level) on the user's terminals and in the tmux status bar, sends the level's word to the 8x8 display on `/dotmatrix/alert` (`battery_display.py`), and appends each reading to a CSV under the data root's `health/battery/`. It warns only; the board stops the motor below 10.8 V ([Battery guard](#battery-guard)) | battery, battery_alert, battery_display, car_profile, data_root, rclpy |
| `racecar health` (scripts/health.py, scripts/health_watch.py) | hardware checks over time with a saved report under the data root's `health/<time>/`: the Jetson's input rail from the INA3221 for 30 s with the SoC's over-current counters before and after, the ARM clock and the battery against the guard's two levels; the controller's ESP32 link report for 30 s; the drive's model, a 256 MB write and read-back in the data root with O_DIRECT, free space, the hwmon temperature when the kernel exposes it, and this boot's kernel log for NVMe, PCIe and USB errors. `shake` and `poke` run timed steps (the car shaken on each axis, each connector in `config/health.yaml` pressed) while the input rail, the over-current counters, the kernel log, a data-root write, the ESP32 link and the scan rate are watched, and charge each event to its step. It reuses `diagnose.Check`, its status words and `nvme_check` ([Hardware health](#hardware-health)) | diagnose, sysinfo, battery, car_profile, data_root, controller_link, rclpy |
| `racecar setup car` (scripts/car_setup.py) | the guided first setup of a car after `setup_all.sh` and its reboot: identity (name and nickname), hardware, access point, reboot, board firmware, student library, car geometry, calibration, health, car record and a profile backup. Each step has a check that reads the car (the device rows of `racecar status`, the active NetworkManager connections, `/api/about` on 8080 for the board's firmware, `paths.student_library()`, the calibration status rows, the newest `health/<time>/report.json`); a passing check records the step in the car profile's `car.yaml` under `setup:`, `done STEP` records it by hand, and the car record lives under `record:`. The 8080 page carries the open steps in `/api/status` as `setup` and shows how many are open above the apps; nothing locks on it. The Setup page of the Car Profile app runs the same steps with `--set KEY=VALUE` for the answers, and a lock on `racecar-setup.lock` in the user's runtime folder keeps one step at a time between the page and the command line. | car_profile, fileio, paths, term, sysinfo, diagnose, calibrate, data_root, frames, yaml |
| terminal app (scripts/terminal.py, scripts/terminal.html, scripts/terminal_login.html, neoracer-terminal.service) | shells on the car in the browser on port 8091, behind the racecar user's password through PAM (service `neoracer-terminal`). One `ttyd` child on a Unix socket draws every terminal; each terminal is a tmux session `rcn-<id>` on the socket `neoracer-terminal`, so it outlives a reload. The layout and the car's presets live in the profile's `terminal/`, exports under the data root's `terminal/`. Installed, not enabled: the 8080 Terminal tile starts the unit through `sudo -n systemctl` ([Terminal app](#terminal-app)) | apps, webui, car_profile, data_root, ttyd, tmux, python3-pampy |
| `racecar check` (scripts/neoracer_check.py, neoracer_ros2_driver/readiness.py) | the parked checks with the car still, about 5 seconds: the calibration state from `calibrate.STEPS` and `car.yaml`, the board's IMU at rest and its odometry holding still from 3 s of `/imu/fused` and `/odom/integrated`, the lidar's rate and the valid share of its 270 degree live window from `/scan`, the ESP32 link rate from the controller's report on `/diagnostics`, the camera's frame rate counted on `/camera/color`, the teleop unit and the 8080 page's battery summary; `--all` runs `health.py power`, `link` and `nvme` and reads their reports. `readiness.py` holds the rows and thresholds as pure functions. The results merge into `checks/last.json` under the data root, and `gate()` says whether a pass stands for this boot and this teleop start ([Hardware health](#hardware-health)) | readiness, apps, car_profile, units, paths, term, data_root, sysinfo, calibrate, rclpy |
| Car Profile app (scripts/profile_app.py, scripts/profile.html, scripts/profile_handbook.html, scripts/profile_setup.html, scripts/profile_calibration.html, scripts/profile_checks.html, scripts/pty_job.py, scripts/web/profile_nav.js, neoracer-profile.service) | the car's own page on port 8092: the parts of the NeoRacer, each with its live topic rates and message types, its calibration values, its `frames.yaml` position and its car record entry; the drive board's firmware from `/controller/firmware`, the Jetson's readings from `sysinfo`, the battery from the 8080 page's `/api/battery`; the handbook pages from `docs/handbook/` through `handbook.render`. The Setup page runs `car_setup.py STEP --set KEY=VALUE`, the Calibration page `calibrate.py STEP --verify` or `calibrate.py check STEP`, and the Checks page `neoracer_check.py` (one check, a list, or `--all`) or `health.py shake|poke` in a pseudo-terminal (`pty_job.py`: the output as lines, an unfinished line as a prompt, a prompt that names a password as a secret), one step at a time; the Calibration page reads the tools' progress events from the file `RACECAR_CAL_PROGRESS` names. One rclpy node subscribes to a selected part's topics (raw) only while a page polls, and the board's 200 Hz rates come from the link report on `/diagnostics`. A `.glb` in the data root's `models/car/` is drawn with three.js (`scripts/web/vendor/three/`); without one the page lists the parts. Enabled at boot with the core units | apps, car_profile, frames, paths, check_words, data_root, qos, handbook, sysinfo, webui, pty_job, neoracer_check, rclpy |
| Files app (scripts/files_app.py, scripts/files.html, scripts/handbook.py, neoracer-files.service) | the car's pages with their addresses and state, and a read-only browser of `~/jupyter_ws` on port 8089: folders, code with line numbers, Markdown and notebooks rendered through `handbook.render`, images, any file downloaded. A path never steps up with `..`, and a link in the workspace is followed only into the workspace, the student library under `/opt/neoracer-os` or the data root. Enabled at boot with the core units | apps, paths, units, data_root, webui, handbook |
| web server (scripts/setup_web.sh, `apps.py nginx`) | nginx on port 80 with one `location /<path>/` per app from `config/apps.yaml`, so every app answers at `http://<car>/<name>/` and `http://<car>/` opens the home page; each app's port keeps working. `racecar setup web` installs `nginx-light` and the generated site | apps, nginx-light |
| `camera` (neoracer_ros2_driver/camera.py) | USB webcam to `/camera/color` (JPEG-in-Image) | opencv, numpy |
| `inference_node` (neoracer_ros2_driver/inference_node.py) | YOLO on `/camera/color` frames to `/edgetpu/inference` (Detection2DArray), paused while `/autonomy/status` reports mapping | inference_lib, ultralytics, torch, vision_msgs |
| `inference_lib` (neoracer_ros2_driver/inference_lib.py) | pure frame decode + box geometry (unit-tested) | opencv, numpy |
| `led_matrix` (neoracer_ros2_driver/led_matrix_node.py) | `/dotmatrix/text` to USB-UART 8x8; a `/dotmatrix/alert` word under `alert_timeout_sec` (2 s) old is written ahead of it, and the user's text, or `idle_text`, is written back after; writes `idle_text` on startup and shutdown, and a text only when it differs from the last written | pyserial |
| `lakibeam1` (pinned fork, cloned to `src/`) | Lakibeam lidar to `/scan` | rclcpp, libcurl |
| `frames` (launch/frames.launch.py, neoracer_ros2_driver/frames.py) | `robot_state_publisher` on urdf/neoracer.urdf.xacro: the static TF tree `base_link` -> `laser`, `imu_link`, `camera_link`, `base_footprint`, offsets from config/frames.yaml and the car profile | robot_state_publisher, xacro |

## Data pipeline

```
FlySky RC -> controller -> /joy -> gamepad_node -> /gamepad_drive ->
   mux_node -> /mux_out -> throttle_node -> /motor -> controller -> ESP32 ESC
student lib -> /drive ------------------------^  (autonomy; the ESP32 takes it with the mode switch down)
ESP32 -> /imu/fused, /odom   Lakibeam -> /scan   USB cam -> /camera/color
student lib -> /dotmatrix/text -> led_matrix -> 8x8 display
battery_guard -> /dotmatrix/alert -> led_matrix  (the level's word, ahead of the student's text while fresh)

/camera/color -> inference_node -> /edgetpu/inference -> student lib / downstream perception
                |
                +-> /edgetpu/inference/image (annotated overlay; only while subscribed)
```

## Interfaces

- Serial: ESP32 on `/dev/osrbot_base` (controller.py); 8x8 display on
  `/dev/osrbot_led_matrix` (led_matrix_node.py). Wire protocol in
  `docs/esp32_protocol.md`.
- Network: Lakibeam lidar over UDP at `192.168.8.2` (launch/lidar.launch.py).
- USB video: camera at `/dev/osrbot_usb_cam` (camera.py).
- Topics: `/motor`, `/imu/fused`, `/odom`, `/odom/integrated`, `/joy`, `/mag`, `/battery/state`, `/scan`,
  `/camera/color`, `/edgetpu/inference`, `/dotmatrix/text`, `/dotmatrix/alert`, `/drive`, the
  scalar `/encoder/speed`, `/battery/voltage`, `/rc/channels`,
  `/diagnostics` (the controller's link report, the inference node's health),
  `/controller/firmware` (the board's firmware version, latched; the 8080 page reads it for `/api/about`)
  and `/battery/estimate` (the battery guard's level).
- TF: the static tree from `base_link` (frames), `odom -> base_link` from the
  controller, and `map -> odom` from slam_toolbox or AMCL in the autonomy launch.
- Weights: `share/neoracer_ros2_driver/models/`, searched before the working
  directory and before Ultralytics' own cache (inference_lib.resolve_model_path).

## Topic contract

`MITRacecarNeo/racecar_neo_ros2_driver` is the authority on topic names. The
student library (`Neobotics-Foundation-Inc/racecar-neo-library`) subscribes to
that set, so any name this driver invents costs portability. The two platforms
run different hardware behind identical names:

| Topic | Reference source | NeoRacer source |
| --- | --- | --- |
| `/camera/color` | RealSense D435i color, remapped | USB webcam, JPEG-in-Image |
| `/imu/fused` | `imu_fusion_node` blending D435i and LSM9DS1 | ESP32 IMU, single source |
| `/mag`, `/encoder/speed`, `/battery/voltage`, `/rc/channels`, `/rc/link` | `pit_node` from the Teensy | `controller` from the ESP32 |
| `/diagnostics` | camera, `edgetpu_node`, `pit_node` (Teensy link, 1 Hz) | `inference_node`, `controller` (ESP32 link, 1 Hz) |
| `/edgetpu/inference` | Coral EdgeTPU, tflite | Orin iGPU, YOLO through TensorRT |
| `/dotmatrix/text` | MAX7219 chain, 24x8 | USB-UART 8x8 panel |
| `/dotmatrix/alert` | `battery_guard.py` frames (8x24 pixels) to `pit_node` | `battery_guard.py` words (`std_msgs/String`) to `led_matrix` |
| `/scan`, `/joy`, `/drive`, `/motor`, `/mux_out`, `/gamepad_drive` | same | same |

Four reference topics have no NeoRacer hardware behind them, so nothing
publishes them and the matching library method raises `NotImplementedError`
naming the missing part: `/camera/depth` (no depth camera), `/battery/current`
(no current shunt), `/led/pixels` (no addressable strip), and
`/dotmatrix/pixels` (the panel firmware takes text only). Upstream's `/led/alert`,
the battery guard's flash on the strip, has no strip here either; the guard
sends the dot matrix words only.

`/map` comes from slam_toolbox or map_server in the autonomy launch, as on the
reference platform. The driver does not start the vendor EKF or the vendor
Nav2 stack, so `/odometry/filtered` and the vendor `/cmd_vel` are gone;
upstream's Nav2 set runs with localization and publishes `/plan` and
`/nav/cmd_vel`, and the navigator adds `/nav/command`, `/nav/state`,
`/nav/mission`, `/nav/event` and `/speed_limit` (the Navigation section
below).

## GPU stack

`inference_node` is the one driver node that uses the GPU. It is off at boot
(`scripts/features.py`). Once it is turned on, the GPU is held for the life of
the teleop stack; launch teleop without it to get the memory back. The stack is
installed by `scripts/setup_ml.sh` into the user site so the systemd units (which
run as the same user) can import it.

```
.pt weights -> ultralytics -> ONNX -> TensorRT builder -> .engine (config-specific)
                    |                                          |
                torch/CUDA                              runtime inference
                (training, eager inference)             (deployment)
```

TensorRT comes from JetPack; PyTorch and torchvision come from the jetson-ai-lab
index for the image's CUDA version, because the PyPI aarch64 builds do not target
Tegra. An engine is tied to its GPU, TensorRT version, and platform; the
committed one covers the fleet's stock configuration (SM 8.7, TensorRT
10.3.0.30, JetPack L4T R36.4.3). A car outside it falls back to the `.pt`
rather than failing, and logs that it did.

## App registry

`config/apps.yaml` lists every app the car serves in a browser: id, name,
icon, port, its name path on port 80 (`path`, and `prefixed` when the app
serves under that path itself), group, unit, whether it publishes `/drive`
(`exclusive`), whether 8080 may start it, what it needs (the camera, or
inference), and for lab dashboards the folder and script.
`neoracer_ros2_driver/apps.py` reads it, and runs as a plain script for the
shell side.

```
config/apps.yaml ──▶ apps.py ─┬─▶ dashboard.py   tiles, open_app, Clear apps, CORS ports
                              ├─▶ map_control.py DRIVING_APPS (the manual driving apps)
                              ├─▶ each app       its PORT
                              ├─▶ checkouts.py   the old checkouts' names
                              └─▶ apps.py list ─┬─▶ setup_dashboards.sh  units from
                                                │   scripts/dashboards/neoracer-app.service.in
                                                └─▶ racecar service      one-at-a-time rule,
                                                    racecar update       the restarts
```

Every app's server is built on `scripts/webui.py`:

| Piece | Gives |
|---|---|
| `AppHandler` | `send`, `send_json`, `read_json` (body read before `do_POST`, at most 64 KiB, so keep-alive stays clean), `page`, `serve_asset` for `/ui/`, HTTP/1.1, no request log |
| `AppHandler.prefix`, `with_base`, `AppHandler.redirect`, `AppHandler.client_ip` | Name paths: nginx sends `X-Forwarded-Prefix` (`/mapper/`, validated); `page` puts `<base href="<prefix>">` and `web/route.js` after `<head>`, so relative links resolve under the path and on the port; `redirect` keeps the prefix; `client_ip` takes `X-Real-IP` only from loopback |
| `web/route.js` | `NrRoute.app(id, sub)`: another app's address, in the name form on port 80 and the port form otherwise, from `apps.routes()` (`{{routes}}`); `NrRoute.named` says which |
| `Server`, `serve()` | Threaded server that logs a dropped connection as one line, an optional spin thread, SIGINT and SIGTERM taken back from rclpy, then `cleanup` and the join |
| `ros_spinner`, `spin_until_stopped` | Executor loop that logs an error and spins on; ends quietly at shutdown. The EventsExecutor where `rclpy.experimental` exists; on Humble the default executor |
| `IdleGate` | Something kept open while a page asks for it: the 8080 monitoring, its sensor panels and the map viewer's subscriptions |
| `fill`, `read_page`, `static_file` | `{{asset}}` (`ASSET_VERSION`), `{{home}}` (the 8080 port), `{{driver}}` (the `package.xml` version) and `{{routes}}` filled in pages and shared scripts; `read_page` adds `web/footer.js` (the car as `hostname (nickname)`, NeoRacer OS, the driver version, the board's firmware version; the car and the firmware from the home page's `/api/about`, the firmware once the controller has read it) and `web/home.js` (the header's `.nr-logo` link goes home: closes the tab, else loads the home page at the address in use; skipped on a page whose `<body>` has `data-home`) before `</body>` |
| `own_host`, `car_names` | `AppHandler.parse_request` answers 421 to any request whose Host is not the car's own: an IP address, `localhost`, the hostname, `hostname.local`, or `car.yaml` `web_hosts`; a name pointed at the car (DNS rebinding) would otherwise pass the Origin checks |
| `same_origin`, `sibling_origin`, `AppHandler.refuse_cross_site` | Origin checks for page-only calls and for CORS from the other app ports; every app's `do_POST` calls `refuse_cross_site` first, so a POST from another site's page gets 403 (the terminal keeps its own check on `same_origin`) |
| `scripts/web/` `ui.js`, `api.js`, `tune.js`, `logs.js` | The page side: helpers, POST and `/state` polling, tuning sliders, the Logs section (`docs/dashboards.md`) |
| `web/mapview_core.js`, `web/camera_panel.js` | `NrMapView`: a map on a canvas with pan, zoom, rotate, car-up, a drag tool for poses and the layers a page picks from, drawn in the page's `--map-*` tokens with the car's outline the page gives it; `NrCamera`: the Camera panel beside a map, polling 8080's `/api/camera.jpg` every 120 ms while open |

### Name paths

```
browser ──▶ nginx :80 /<path>/ ──▶ 127.0.0.1:<port>/   (X-Forwarded-Prefix, X-Real-IP, Upgrade)
                      /jupyter/ ──▶ 127.0.0.1:8888/jupyter/   (prefixed: JupyterLab base_url)
browser ──▶ <car>:<port>/        (direct; prefix /)
```

`config/apps.yaml` gives each app a `path` (default: its id; the map viewer's
is `mapper`) and `prefixed` (the app serves under its path itself).
`apps.routes()` feeds both `apps.py nginx` (the site `scripts/setup_web.sh`
installs as `/etc/nginx/sites-available/neoracer`) and `web/route.js`. Every
page links its own files and calls relative to its address (`ui/neoracer.css`,
`api/status`), so one page works under both forms.

### Files app

`scripts/files_app.py` (`neoracer-files.service`, port 8089, core group),
page `scripts/files.html`. Read-only, GET only. `resolve` returns None for
`..`; a path leaves `~/jupyter_ws` only through a link the workspace holds,
and only into `allowed_roots()`: the workspace, `paths.STUDENT_LIBRARY_ROOT`
(`/opt/neoracer-os`) and the data root. `/api/pages` lists home and every app
with `systemctl is-active`; `/api/list` a folder; `/api/view` a file as text,
or as HTML for Markdown (`handbook.render`, script links dropped) and notebooks
(cells escaped, PNG outputs only when base64); `/api/raw` the bytes, HTML as
text/plain and SVG under a `default-src 'none'` CSP. `scripts/handbook.py` is
upstream's Markdown renderer with the NeoRacer stylesheet; the Car Profile app
serves its pages and `racecar handbook build` writes them as static HTML.

### Car Profile app

`scripts/profile_app.py` (`neoracer-profile.service`, port 8092, core group)
serves the car's own page. The home page (`scripts/profile.html`) lists the
parts, draws the car model with three.js when one is present (vendored in
`scripts/web/vendor/three/`, 0.170.0, MIT; `VERSION` names the files), and
the sidebar (`web/profile_nav.js`) leads to the handbook pages
(`scripts/profile_handbook.html`), the Setup page (`scripts/profile_setup.html`),
the Calibration page (`scripts/profile_calibration.html`) and the Checks page
(`scripts/profile_checks.html`). The three pages run one command in a
pseudo-terminal through `scripts/pty_job.py` and poll its lines and prompt;
the Calibration page also polls the progress events the calibration tools
write to the file `RACECAR_CAL_PROGRESS` names, and the Checks page shows the
rows of `checks/last.json` worded by `check_words` on its cards.

```
<data root>/models/car/*.glb ──▶ /model (ETag) ──▶ GLTFLoader ──▶ part click
car.yaml, params/, frames ──▶ /api/car, /api/part ◀── PARTS (node id -> part)
docs/handbook/*.md ──▶ handbook.render ──▶ /api/handbook/<page> ──▶ /handbook/<page>
Live node: a part's topics subscribed while polled, IdleGate closes 10 s after
```

`PARTS` maps the part ids (the node names a NeoRacer model would carry) to
topics, `racecar calibrate` steps, `frames.yaml` prefixes and car record keys.
The board's 200 Hz topics (`/imu/fused`, `/odom`, `/encoder/speed`) take their
rate from the controller's link report on `/diagnostics`
(`sysinfo.DIAGNOSTIC_RATE_TOPICS`); the rest are counted from raw arrivals
over 2 s. The drive board's firmware comes from the latched
`/controller/firmware`, the Jetson's readings from `sysinfo` (temperature,
ARM clock, GPU, fan, `VDD_IN`, power mode, memory), and the battery's voltage
and charge from the 8080 page's `/api/battery`. No model ships with the
driver; a car without one shows the part list only. `do_POST` answers 403 to
any request whose Origin is not the page's own, a request with no Origin
included.

A new app is one entry, its unit, and for 8080 start and stop its lines in
`scripts/sudoers.d-neoracer`; `test/test_apps.py` checks that the drop-in
grants start, stop and restart of every startable app. The boot stack is not
an app list: `units.CORE` names it, `setup_services.sh` and `diagnose.py`
keep their own, and `test_units.py` and `test_apps.py` check that the three
agree. Clear apps stops every app whose unit is outside `units.CORE`.

## Lab dashboards

Seven lab tools ship in the driver, one folder each in `scripts/dashboards/`,
and `scripts/setup_dashboards.sh` installs their units. `setup_services.sh` runs
it, so `racecar service install` and `setup_all.sh` both install them, with no
network.

```
setup_services.sh
    |
    |-- core units -> /etc/systemd/system/ -> enabled at boot
    |-- neoracer-autonomy.service -> /etc/systemd/system/ -> not enabled
    |-- neoracer-terminal.service -> /etc/systemd/system/ -> not enabled
    |-- sudoers.d-neoracer -> visudo -c -> /etc/sudoers.d/neoracer (root, 0440)
    |
    `-- setup_dashboards.sh
              |
              |-- dashboards/checkouts.py: old checkouts' tuning -> car profile,
              |                            the checkouts -> dashboards/.migrated/
              |
              `-- scripts/dashboards/neoracer-app.service.in
                      -> rendered once per dashboard in config/apps.yaml
                      -> /etc/systemd/system/ -> installed disabled
```

The battery guard, dashboard, map viewer, Planner, Files, terminal and watchdog units,
the autonomy unit's `ExecStop` and every rendered dashboard unit start through
`scripts/ros_exec.sh`, which sources ROS 2 Humble and the workspace and sets
no discovery variable. The setup scripts that install units, the PAM service
and the profile.d file share `scripts/setup_lib.sh` (`install_if_changed`, the
target user). `racecar service status` reads the core units from
`neoracer_ros2_driver/units.py` (`units.py core`) and the page addresses from
the app registry (`apps.py list --fields unit,port`, `apps.py home`).

Each dashboard is a single process that subscribes to driver topics and serves
its own web UI: wallfollow (8081) on `/scan`, camlabel (8082) on
`/camera/color`, pursuit (8083) on `/edgetpu/inference`, eps (8084) on `/scan`
and `/odom`, smartfollow (8085) on all four of those topics at once, linefollow
(8086) on `/camera/color` and `/odom`, webteleop (8087) on `/camera/color`,
`/scan`, `/odom`, `/imu/fused`, `/mag`, `/battery/state` and
`/edgetpu/inference`. They stay off by default because each holds the camera
or the GPU for its whole run, and wallfollow, pursuit, eps, smartfollow,
linefollow, and webteleop all publish `/drive`, and the drive lease below
lets one of them publish at a time. One at a time, started per session through
`racecar service start <name>`. Autonomy and those six also run one at a
time, because a driving app beside the localizer or slam_toolbox leaves too
little CPU. A `racecar map` start, load or resume stops them first
(`DRIVING_APPS` in `scripts/map_control.py`).

### Navigation (Nav2)

Localization (`launch/autonomy.launch.py`, `mode:=localization`) also starts
Nav2's controller, planner, behavior and navigator servers under
`lifecycle_manager_navigation`, `nav_bridge_node`, and the navigator
(`nav_server_node`). `nav2_param_file`
writes one parameter file at launch: `config/nav2.yaml`, the car profile
override, the footprint from `frames.yaml` and the planner's minimum turning
radius from the steering table. Without a steering table, Nav2 is left out.
The parameter set is upstream's in the form Humble's Nav2 (1.1) reads: one
progress checker plugin, the behavior server's `costmap_topic` and
`footprint_topic`, plugin names as the Humble plugin descriptions give them
(`nav2_smac_planner/SmacPlannerHybrid`, `nav2_behaviors/Wait`), no navigator
plugin list and no error code names; the two Regulated Pure Pursuit keys
Humble lacks are left out, and `config/nav2_bt.xml` is in the BehaviorTree.CPP
v3 form, without error code ports.

```
Planner ──/nav/command──▶ nav_server_node ──NavigateToPose──▶ bt_navigator (config/nav2_bt.xml)
racecar nav ──┘   ◀──/nav/state, /nav/mission, /nav/event──┘
   ──▶ planner_server (Smac Hybrid-A*, Reeds-Shepp) ──▶ controller_server (Regulated Pure Pursuit)
   ──/nav/cmd_vel──▶ nav_bridge_node ──/drive──▶ mux_node ──/mux_out──▶ throttle_node ──/motor──▶ controller
```

`neoracer_ros2_driver/nav.py` holds the bridge's math: `SpeedMap` turns m/s
into the normalized `/drive` speed through the car's scale (controller_node's
`max_speed_mps`, 6.0 m/s for `/motor` 1.0, and throttle_node's caps), inside
the bridge's floor (0.3 m/s, the slowest speed measured steady on the floor;
under it, a stop) and ceilings (1.02 m/s forward, 0.6 m/s in reverse,
`config/nav_bridge.yaml`); `drive_steering` maps the curvature w / v through
the steering table (reverse table backing up). The bridge publishes only while
Nav2 commands, the car is localized and the drive lease is held for navigation
(`DriveLease.follows`), then a few zeros, then nothing, so it does not fight
another `/drive` publisher; the Mapper's Drive panel follows the same rule.
The mux is unchanged.

`nav_server_node` runs the missions of every front end. `nav_runner.py` holds
the mission runner without ROS: `Run` steps through a mission of `missions.py`
waypoints, and `Commander` takes the commands and holds the lease (owner
`nav`, under the name of the front end) from a mission's start to its end,
returning the actions for the navigator node to carry out. A start is refused
while a mission runs or something else drives. While the car
waits for the operator (paused, or localization lost) the record is marked
`share`, and one Drive panel may drive under it (`drive_panel.json`).
`nav_bridge_node` drives only under the navigator's lease (`follows`), so a goal
sent to Nav2 directly does not move the car. A mission that fails pauses when
its front end can resume it (the Planner) and ends otherwise. Upstream pauses a mission on
the stall report `/pit/stall` too; nothing publishes it on the NeoRacer.
`racecar map start`, `load` and `resume` are refused while something drives
(`map_control.require_parked`; the driving apps are stopped instead). A student
program holds the lease itself, one owner per program (`program-<pid>`,
`drive_lease.is_program`). Its goal carries its `pid` and `heartbeat`: the
navigator drives it under the program's lease (the program marks its record
`nav`, which `follows` accepts), the program sends `alive` (no answer) every
0.2 s, and the goal stops 0.5 s after the last one or when the program no
longer holds the car. The 8080 watch leaves a program that holds the lease
itself. Front ends use `nav_link.NavLink`: a command on `/nav/command` (JSON,
with an id), its answer in `/nav/state` (5 Hz, latched). `racecar nav`
(`scripts/neoracer_nav.py`) sends one goal as owner `cli-<pid>` and reports the
distance left until it ends; `move` measures from the car's `map` to
`base_link` transform. `racecar nav cancel` stops the goal or mission that is
running and cancels every Nav2 goal through
`navigate_to_pose/_action/cancel_goal`; `racecar nav status` says whether Nav2
is up and who drives. `racecar nav mission list`, `run` and `stop` list the
saved missions of the loaded map, run one in the Planner and stop it; `run`
starts the Planner's unit through `sudo -n systemctl` (the sudoers drop-in)
when it is stopped and posts to `/api/run_saved` on 8090. Closing the Planner
stops a mission started from it.

The Planner (`scripts/planner_app.py`, page `scripts/planner.html`, unit
`neoracer-planner.service`, port 8090) builds on the Mapper's server:
`Navigator` subclasses `mapview.Viewer` under the node name `planner`, and
its `Handler` subclasses `mapview.Handler`. It adds a `NavLink`, a `/plan`
subscription (thinned to 400 points), and a `/global_costmap/costmap`
subscription held only while the page has Costmap on. Map actions are
limited to load, save, and stop. Every leg is previewed through
`compute_path_to_pose` before Go: the first from the car, the next from each
waypoint, and one back to the first when the mission loops. Humble's result
carries no error code, so a path of two points or more is the preview and
anything shorter is none.

With its Record toggle on (`record` in the mission, off by default), a
mission records through `scripts/mission_recorder.py`, which runs `racecar
log` (`scripts/neoracer_log.py`) as a child and only ever stops its own
recording. `Run` keeps events only meanwhile, under a key of that recording;
`Navigator` gets them on `/nav/event` and writes them to `events.jsonl` in the
bag folder (`mission_data.EventLog`) with the first `/plan` per waypoint, and
`mission_data.summarize` is the mission part of `racecar log analyze`. The
groups (`config/mission_data.yaml`) are upstream's five, less the topics
nothing publishes on the NeoRacer (`/battery/current`, `/pit/stall`,
`/mux/override_active`), with the Camera group on `/camera/color`. The unit
has `KillMode=mixed`, so stopping the Planner lets it stop its mission and
finish the bag. Both pages draw with `scripts/web/mapview_core.js`
(`NrMapView`: view transform, pan, zoom, rotate, car-up, drag tools, layers;
`pick` turns a press on a marker into a one-drag tool). The page has no
override toggle and loads no `override.js` or `stall.js`: the handset's mode
switch is the hardware gate, and the page's banner says so while a mission
runs. `#driving-slot` places the "X is driving." banner outside the map, as
on the Mapper.

```
planner.html ──HTTP poll 10 Hz──▶ planner_app.py (Navigator) ──▶ /autonomy/*, /map, /scan, /plan
                                        ├── compute_path_to_pose (preview)
                                        ├── /nav/command ──▶ nav_server_node ──▶ navigate_to_pose, /speed_limit
                                        └── /global_costmap/costmap (Costmap on only)
```

The Planner is an `exclusive` app in the `autonomy` group:
`apps.driving_apps()` includes it (one driving app at a time), and
`apps.manual_driving_apps()` leaves it out, so `racecar map load` and the
8080 Autonomy actions do not close it, and opening it does not stop
autonomy. `racecar service start planner` stops a running lab dashboard that
drives first, and starting one stops the Planner.

`neoracer_ros2_driver/drive_lease.py` lets one source at a time publish
`/drive`: a record in `/run/racecar/drive_lease.json` with the holder and a
heartbeat, free once the heartbeat is 1 s old. `DriveGate` is the check before
every publish (Web Teleop, Line Follow and Wall Follow, through
`labkit.drive_gate`); dynamics calibration uses `DriveLease`. The Mapper's
and the Planner's Drive panels take it as a panel (`labkit.drive_gate('mapview',
panel=True)` and `labkit.drive_gate('planner', panel=True)`):
only while a command is fresh, with zeros for 0.5 s after the last one and
nothing after, so an idle panel sends no `/drive` while another source
drives. The first to take
it holds it; the second is refused with the holder's name. A source refused or
cut off while moving stays off until its command is zero. Without the folder
nothing is enforced; `neoracer-data.service` makes it (`RuntimeDirectory`).
8080 reads the record for `/api/driver` (the header pill and
`scripts/web/driving.js`, which shows "X is driving." on the driving pages
and the Mapper and the Planner, whose Drive panels gray out meanwhile; the map pages give the
banner its place with `#driving-slot`).
`racecar status` reads it for its `driving` row. `open_app` reads it so that a
driving app does not open over a holder that is not an app. Its sampler also
holds the lease for a student program whose library takes none
(`drive_lease.ProgramWatch`) while
its `drive_pub` node publishes `/drive`: from `create_racecar()` until the
process ends. `mux_node` drops `/drive` messages with frame `base_link` (the
library's; no driver source uses it) while another source holds the lease
(`drive_lease.ProgramFilter`, read at most every 0.1 s), so a program started
second does not drive against the holder. The handset's mode switch in the
drive board stays the gate on whether the Jetson drives at all. Of the
Jetson's sources, only the lease holder publishes `/drive`.

A dashboard's tuning lives in the car profile and its logs under the data
root, never in the tree, so a driver update keeps both. Before the dashboards
moved in-tree, setup cloned each one's repository to
`scripts/dashboards/<repo>_dashboard/` and the tuning lived in the checkout;
`checkouts.py` carries a car across, as [docs/dashboards.md](dashboards.md)
describes. `racecar service restart` acts only on enabled units, and
`racecar update` restarts a disabled dashboard only while it is running, so a
field update never brings a dashboard up on its own.

## Battery guard

`scripts/battery_guard.py`, run by `neoracer-battery-guard.service` from boot,
apart from teleop, so a teleop restart never stops it. The guard only warns:
it has no countdown, no shutdown sequence and no cancel path, because the
Jetson has no power-off privilege on the NeoRacer and the board stops the
motor by itself below 10.8 V. Modules:

| File | Role |
|---|---|
| `neoracer_ros2_driver/battery.py` | Upstream's estimator: the per-cell levels and plausible range, the cell count, charge from the curve, power and time left, `CapacityLearner`; no ROS. With a current that is not finite the charge, power and time left are None and the learner skips the sample |
| `scripts/battery_guard.py` | `Guard` level machine (ok, warn, floor) over the 30 s median voltage, `/battery/estimate`, the CSV log written from its own thread |
| `scripts/battery_alert.py` | A yellow line at the first level and a red line at the stronger one on every terminal of the user and in the tmux status bar (the default socket and the terminal app's socket `neoracer-terminal`); upstream's module with the second level's line and the two colours added |
| `scripts/battery_display.py` | The 8x8 display's word for each level: LOW and BATT in turn at `warn`, CHARGE and NOW at `floor`, each word sent with three trailing spaces and held for one pass of the panel plus one letter's time (`LETTER_SEC` 0.5 s per letter, measured on a car); the words of upstream's module, without its pixel frames and LED strip pattern |

```
  /battery/state -> battery_guard -+-> /battery/estimate (level, valid, volts, cells; soc, power_w, minutes_left empty)
      (0.5 Hz)                     |     `-> dashboard -> 8080 badge and banner; /api/battery -> /ui/battery.js on the other pages
                                   +-> terminals, tmux status bar
                                   +-> /dotmatrix/alert (the word, every 0.5 s) -> led_matrix_node -> 8x8 display
                                   `-> <data root>/health/battery/<start>_guard.csv
```

The 8080 page reads the level from `/battery/estimate` (`scripts/dashboard.py`,
`estimate_view`): its badge reads Low battery at `warn` and Charge now at
`floor`, and a banner at the top of the page says the same. Every other page
the car serves loads `scripts/web/battery.js`, which asks `GET /api/battery` on
8080 every 3 s and draws the same banner; the answer carries a CORS header for
the car's own app ports. Upstream's time and power pills are in the bar, hidden
until the estimate carries minutes and power, which needs a current reading.

The Camera panel of the Mapper and the Planner (`scripts/web/camera_panel.js`) asks `GET
/api/camera.jpg` on 8080 every 120 ms while it is open: the webcam's JPEG
frame scaled to 480 px (`overview.Overview.panel_jpeg`), none when the last
frame is over 0.3 s old. The request opens the
camera feed alone; the other feeds stay closed until the System Health page
asks for them.

Levels: `warn` when the 30 s median voltage is at or under `warn_cell_volts`
times the cell count, `floor` at or under `floor_cell_volts` times the cell
count (`config/battery.yaml`; `cells` is 3). The median takes plausible
readings only and needs 12 of the 15 expected at the board's 0.5 Hz. A level
rises as soon as the median reaches it and falls once the median has stayed
0.05 V per cell (0.15 V on the 3S pack) above it for 60 s, so a pack near a
level does not cycle in and out of it; each change is an event in the journal
and the CSV, and each level entered writes its line, yellow for the first and red for the stronger one. While a level holds, the display shows its words in turn,
ahead of a student's text; `led_matrix_node` writes the text back about 2 s
after the last word. Readings that are stale (5 s) or outside 3.0 to 4.3 V per cell
never warn, and the implausible ones never count in the median, so the board's
reading on USB power alone, about 1 V, never pulls the median down once a pack
is connected. The cell count is fixed because upstream reads it from the first
voltage, and on USB power alone the board reads about 1 V, which would fix
the count at 1 for the run.

Upstream's charge, power and time left need the current, which the board
does not report, so `/battery/estimate` carries them as empty strings, never
0 or NaN, and the capacity learner stays at `capacity_mah`. Upstream's
countdown, `safe_shutdown.py`, polkit power rule, LED strip flash and
`battery_curve.py` are not ported in this release. Neither are the 8080 page's
Shut Down tile and `POST /api/shutdown`, which need that privilege, nor its
Cancel shutdown button and `POST /api/battery/cancel`, which need a countdown.
The dot matrix words go as text in place of upstream's pixel frames.

## Terminal app

`scripts/terminal.py` on port 8091, run by `neoracer-terminal.service` (not at
boot; the 8080 Terminal tile starts it through `sudo -n systemctl` and
`/etc/sudoers.d/neoracer`, which lists the unit's start, stop and restart as it
does for every other unit). Standard library only, plus `pam` from
`python3-pampy`, imported at the login.

```
  browser - :8091 -> terminal.py -+- login (PAM, neoracer-terminal) -> session cookie
                                  +- /api/layout, /api/presets/*, /api/scrollback
                                  `- /pane/<id>/ -> /run/neoracer-terminal/ttyd.sock -> ttyd
                                                      -> tmux -L neoracer-terminal new-session -A -s rcn-<id>
```

- `ttyd` is one child process on a Unix socket in a 0700 folder (systemd
  `RuntimeDirectory=neoracer-terminal`), so 8091 is the only TCP listener. Its
  flags: `-b /pane -W -a -d 3`. Setup turns off the package's own
  `ttyd.service`, a login shell on localhost:7681.
- The proxy checks the session, the terminal id (`[a-z0-9]{1,16}`), and on a
  WebSocket upgrade that `Origin` matches `Host`. It replaces the query with
  `?arg=rcn-<id>`, so a client cannot pass tmux arguments, then copies bytes
  both ways without parsing frames. Reads block; a watcher thread closes
  both sockets when the session ends.
- A connection the browser dropped mid-request is one line in the journal,
  `Connection dropped by <address>`, not a traceback; any other error in a
  request keeps its traceback. The server class is `webui.Server`, which
  every app serves through. The 8080 page's readiness probe reads the
  whole login page, so the app is not cut off mid-write at a Terminal tile
  start.
- Each terminal is a tmux session `rcn-<id>` on the socket `neoracer-terminal`
  (`config/terminal.tmux.conf`, read from the source tree), started in
  `~/jupyter_ws`. The tmux server runs in the unit's cgroup
  (`KillMode=control-group`), so stopping the app ends every terminal.
  Upstream's `fill-character` setting, which fills the area a smaller device
  leaves unused with blanks, is left out: it needs tmux 3.3, and the car's
  tmux is 3.2a.
- Login: the password of the account running the unit, through PAM service
  `neoracer-terminal` (`scripts/pam.d-neoracer-terminal`, installed to
  `/etc/pam.d/` by `setup_user_env.sh`). `terminal.py` answers a wrong
  password after at least 3 s, in the request's own thread; PAM adds its own
  fail delay when the system has one. Five wrong passwords in a row lock the
  login for 60 s, for every address (upstream's `LoginGuard`).
  Sessions are in memory and end after 30 minutes without
  requests or traffic. Logins come from the access point subnet (10.42.0.0/24,
  the hotspot of `scripts/setup_networking.sh`), the router link's subnet
  (192.168.10.0/24) and the car only, read from the address nginx forwards
  in `X-Real-IP` when the page came through port 80 (`/terminal/`; the
  redirects after a login stay under that path), unless the profile's `car.yaml` sets
  `terminal.allow_lan`.
- Layout: a tree of terminals and splits in the profile's
  `terminal/layout.json`, versioned; a save over an older version returns
  409 and the current layout. The page places every terminal absolutely
  from the tree, since moving an iframe reloads it.
- Presets: layouts whose terminals may carry a start command.
  `config/terminal_presets.json` ships the built-ins; the profile's
  `terminal/presets.json` holds the car's. Applying one creates each tmux
  session with `new-session -d`, types its command with `send-keys -l`, saves
  the layout, and closes the old terminals.
- Export: `tmux capture-pane -p -J -S -`, returned to the page and written to
  `<data root>/terminal/<stamp>-<title>.txt`.
- The battery guard sends its low-battery line to the tmux status bar on this
  socket (`TMUX_SOCKETS` in `scripts/battery_alert.py`). On the car's tmux 3.2a
  the message has not drawn in a status bar yet, so a terminal in the app
  shows no line.
- `racecar status` reads the unit with `systemctl is-active` and counts the
  `rcn-` sessions on the socket; `racecar service status` lists the unit.

## Student library

`config/student_library.yaml` pins the library tag and the labs tag.
`scripts/student_library.py` (`racecar library install`, run by
`setup_jupyter.sh` with `--labs-if-missing`) clones the library as root into
`/opt/neoracer-os/library-<tag>/`, precompiles it, and points the
`~/jupyter_ws/neoracer-os/library` link at its `library/` folder; the labs
repo is a bare clone in `~/.cache/neoracer-os/labs.git`, and its whole tree
at the tag is unpacked into `~/jupyter_ws/neoracer-os/labs`, stamped with
its version in `.racecar-labs-version`. Folders it replaces move to
`~/backups/<time>_neoracer-os-<labs|library>-<version>`. `racecar update
--labs` runs the labs install through `RACECAR_LABS_REFRESH=1`. Python finds
the selected library through `racecar_student.pth` in user site-packages
(`racecar library --select`); driver code finds the pinned one with
`paths.student_library()`.

## Hardware health

`scripts/health.py` is the sampling counterpart of `racecar status`: it reuses
`diagnose.Check`, its status words and `nvme_check`, but measures over time
and keeps a record. `racecar health [power|link|nvme|shake|poke]` runs the
step named, or power, link and nvme, and writes the report under the data
root's `health/<time>/`.

```
racecar health [power|link|nvme|shake|poke]
  power ── sample_input_rail (INA3221 VDD_IN, 20/s, 30 s) ─┐
         ├ read_oc_counts before and after                 │
         ├ read_arm_clock                                  │
         ├ BatterySampler (/battery/state, rclpy)          ├─► Check rows ─┐
  link ── collect_link (/diagnostics, 1 Hz, 30 s)          │               │
  nvme ─ ├ speed_test (O_DIRECT 256 MB, read back)         │               ▼
         ├ read_disk, read_nvme_temp                       │   <data root>/health/<time>/
         └ journalctl -k -b (NVMe, PCIe, USB errors) ──────┘     report.md, report.json,
                                                                 samples.csv
  shake ┐ health_watch.Watch: the input rail, the over-current counters, a data-root
  poke  ┘ write, journalctl -k -f, /imu/fused gaps, the link report, the /scan rate
          ─► Check rows, one per step, and an events table ─► the same report folder
```

The power step reads the Jetson where upstream reads the Pi: the board's
INA3221 power monitor gives the module's input rail in place of the PMIC's
EXT5V, and the SoC's over-current counters, read before and after the
sample, take the place of the throttle bits (an event during the run fails,
one from earlier in the boot warns). The battery row reads the guard's two
levels through `battery.load_config`, the reader the guard itself uses
(`config/battery.yaml` from the installed share with the car profile on
top): under the first warns, under the stronger fails. The link step is
upstream's over the controller's report (`controller_link`): a parse
failure stands in for a CRC failure, an unknown line for skipped bytes.
The nvme step keeps the write and read-back, the free space and the kernel
log, and leaves out upstream's mount, data root placement and SMART rows:
the Jetson boots from its drive, the data root is in the home folder, and
the car has no nvme-cli.

`shake` and `poke` run `health_watch.Watch`: four threads (the input rail
from the INA3221 about 20 times a second; a 1 s loop for the over-current counters
and a data-root write; a `journalctl -k -f` follower; an rclpy node on
`/imu/fused` stamps, `/scan` arrivals and the controller's link report on
`/diagnostics`) append timestamped events. `run_steps` times each prompted
step; `rate_drops` compares each step's scan rate with the first, still
one; `step_checks` charges each event to the step it falls in (with 1 s of
grace after the step ends). The poke list is `config/health.yaml`, replaced
whole by the car profile's `params/health.yaml`; a connector with
`how: Press` is pressed and not wiggled, which is how the lead between the
Jetson and the drive board and the battery plug are handled. Upstream's
EXT5V thread, its under-voltage kernel pattern and its RealSense rates have
no source on the Jetson.
`sysinfo.read_nvme_temp` reads the drive's hwmon entry, which the car's
kernel does not expose; with it, `racecar status` gains an `nvme` row and
the 8080 page's Data chip the temperature. `report.json` is the
machine-readable form for later tools, and `samples.csv` holds every input
rail sample as time, volts and watts.

`racecar check` (`scripts/neoracer_check.py`) is the short check before a
map or a drive, with the car still. `neoracer_ros2_driver/readiness.py`
holds the rows as pure functions over a few seconds of data, each threshold
with its source in a comment: the gyro mean against the integrated
odometry's 2 deg/s stopped gate, the gravity magnitude from the board's
fused IMU, the odometry drift, the lidar's rate against its 30 Hz with the
valid share over the 1,080 rays of the live window, and each stream's rate
as a share of its nominal. The script samples `/imu/fused`, `/odom/integrated`, `/scan`
and `/diagnostics` for 3 s after 2 s of discovery, counts `/camera/color`
frames raw, reads the teleop unit and the 8080 page's `/api/battery`, and
with `--all` runs `health.py power`, `link` and `nvme` and reads the newest
`report.json` of each. The rows merge into `checks/last.json` under the data
root, so one check run leaves the others' rows in place; `gate()` reads the
file and holds a pass (a WARN counts) for this boot and this teleop start
with no calibration written since. The Checks page of the Car Profile app
runs the same commands in its pseudo-terminal. Upstream's board rate row
reads its own link report here, its IMU rows read the drive board's fused
IMU, and its depth rate row has no source on the NeoRacer.

## Node CPU

`mux_node`, `throttle_node` and the controller spin through
`neoracer_ros2_driver/spin.py`, upstream's wrapper: it spins the node on
rclpy's `EventsExecutor` where `rclpy.experimental` exists, and on the default
executor otherwise. The default executor rebuilds its wait set over every
entity of the node on each wake-up, which at 200 Hz inputs costs more than the
callbacks; the EventsExecutor queues events instead. ROS 2 Humble has no
`rclpy.experimental`, so on the NeoRacer the default executor runs, and the
wrapper stays so the nodes take the EventsExecutor on a later release without
edits.

The controller publishes `/imu/fused`, `/odom` and `/encoder/speed` only while
each has a subscriber, read once a second (`LISTENER_REFRESH_SEC`); a new
subscriber gets the full rate about 2 s after it subscribes (discovery plus
that second). Every other topic is never gated, nor are `/battery/state`,
`/diagnostics` and the `odom -> base_link` transform:
`racecar status` counts the low-rate topics and `/odom/integrated` over a 5 s
window, where a gated start would read short, and reads the three gated rates
from the controller's link report. Upstream's `pit_node` gates every telemetry
topic; upstream's `racecar status` reads the PIT IMU rate from the link report
and counts the other PIT topics over the same window, at a floor of 0.8 of
nominal.

The controller's CPU share before the gate, measured with `top -b -d 2` with
teleop idle, the handset off and no page open on port 8080 for 15 s (one core
is 100 percent): 67 to 70 percent on one car at the 0.9.0 base, and 47 to 71
percent, about 62 on average, on the test car just before this change. The
watchdog's freshness monitor holds a subscription on `/imu/fused` for its
whole run, so that topic never gates in service; the saving is the `/odom` and
`/encoder/speed` work while no page or program reads them.

Measured the same way after the gate, on the same car: 55 to 67 percent with
no page open and 60 to 63 percent with the System Health page open, which is
no measurable change. The watchdog holds `/imu/fused` for its whole run, and
the controller's cost sits in reading and parsing the 200 Hz serial stream
rather than in publishing, so the gate saves little on this car; `/odom` and
`/encoder/speed` do stop while nothing reads them.

## Constraints

- The ESP32 USB-CDC port ignores baud. `/imu/fused` streams about 200 Hz; `/scan` ~30 Hz.
- The ESP32 fails over to direct RC control on serial timeout, so the pipeline
  must stream `/motor` continuously to retain authority.
- All drive topics are normalized to `[-1, 1]`; the physical mapping lives in
  `config/controller.yaml` (m/s, degrees) and `config/throttle.yaml` (caps).
- CPU and GPU share the Orin Nano's 8 GB. A TensorRT build peaks near 3 GB, so
  it competes with a running teleop stack.
- numpy is held below 2.0: `cv_bridge` and `sensor_msgs_py` ship binaries built
  against the numpy 1 C ABI.
