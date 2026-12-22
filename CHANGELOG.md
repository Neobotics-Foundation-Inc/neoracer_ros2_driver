# Changelog

All notable changes to this project. Format: Keep a Changelog
(keepachangelog.com). Versioning: the number follows the upstream release the driver ports.

## [Unreleased]

### Added
- The Web Teleop page drives from an on-screen joystick on a phone or tablet, and a Joystick mode toggle on a laptop swaps the pad for it; the browser remembers the choice (`scripts/web/joystick.js`). Up and down set the throttle and left and right the steering, in proportion to the push after a dead zone of 10% of the reach; the speed and angle sliders still scale the command. The knob centers and the car stops on release, on a cancelled touch, when the page is hidden and when it loses focus. The service clamps each axis to -1..1.
- The apps answer only to the car's own addresses: an IP address, `localhost`, the car's hostname and the hostname with `.local`. Any other name in a request's Host header is answered with 421 before any handler runs, on every app, so a page on another name pointed at the car cannot reach it. Another name the car should answer to goes in the car profile's `car.yaml` as `web_hosts: [name]`, read when the apps start.
- The footer on every page names the car: its hostname, with the nickname from `car.yaml` in parentheses when the profile has one. `/api/about` carries it as `car`.
- `racecar library install` installs the student library and the labs named in `config/student_library.yaml` (`scripts/student_library.py`, from upstream's 0.9.3): the library at its tag, read only under `/opt/neoracer-os/library-<tag>/` and linked at `~/jupyter_ws/neoracer-os/library`, and the labs at their tag in `~/jupyter_ws/neoracer-os/labs`. A labs folder already there, or a library that is a real folder, moves to `~/backups/<time>_neoracer-os-<labs|library>-<version>` first, so a car set up by an earlier release keeps its copy and its `racecar library --select` choice keeps working. Older library tags stay under `/opt/neoracer-os`. `racecar library --status` adds the pinned and installed versions, and `paths.student_library()` gives driver code the pinned library's folder. Both repositories stay at `v0.9.2-neobotics`.
- `setup_all.sh --from N` resumes at phase N and `--skip N,M` leaves phases out; a failed phase stops the run and prints the command that resumes there. `racecar setup services` runs `setup_services.sh` on its own.
- `racecar setup car` (`scripts/car_setup.py`, from upstream's 0.9.3): the guided first setup of a car after `setup_all.sh` and its reboot. Eleven steps, in order: identity (the car's name and an optional nickname), hardware, access point, reboot, board firmware, student library, car geometry, calibration, health, car record and a profile backup. Each step has a check that reads the car, so a step already done shows as done and the tool can stop and start again at any point; `racecar setup car status` prints the checklist, `racecar setup car STEP` runs one step and `racecar setup car done STEP` marks one done by hand. The state and the car record live in the car profile's `car.yaml` under `setup:` and `record:`. Upstream's car number, hostname change, NVMe, ESC and camera firmware steps are not in the NeoRacer's list; its firmware step reads the drive board's version from the controller and never flashes it, and its access point step reads whether the `neoracer-ap` connection is up.
- The 8080 page shows how many `racecar setup car` steps are open, above the apps. Every app stays open whatever `car.yaml` holds. Upstream's page keeps the apps outside Core closed until setup is done.
- `car.yaml` holds an optional nickname, written by `racecar setup car identity`; `racecar profile` prints it after the car's name, and the footer on every page shows it.
- Name addresses: every app at `http://<car>/<name>/` on port 80 (`/home/`, `/jupyter/`, `/files/`, `/terminal/`, `/wallfollow/`, `/camlabel/`, `/pursuit/`, `/eps/`, `/smartfollow/`, `/linefollow/`, `/webteleop/`, `/mapper/`), served by nginx from the `path` field of `config/apps.yaml` (`neoracer_ros2_driver/apps.py nginx`). `http://<car>/` with no port, by the `.local` name or an IP address, opens the home page. `racecar setup web` (`scripts/setup_web.sh`, phase 9 of `setup_all.sh`) installs `nginx-light`, writes the site and checks the home page through each address. The port addresses keep working; links between apps follow the address in use (`scripts/web/route.js`).
- Files app (`scripts/files_app.py`, `neoracer-files.service`, port 8089, Core row after JupyterLab): the car's pages with their addresses and state, and a read-only browser of `~/jupyter_ws` (code highlighted, Markdown and notebooks rendered through `scripts/handbook.py`, upstream's Markdown renderer, images shown, any file downloaded). A link in the workspace is followed only into the workspace, the student library under `/opt/neoracer-os` and the data root; a link to anywhere else is answered with 404. The unit is enabled at boot with the core units, and `/etc/sudoers.d/neoracer` gains its start, stop and restart.
- The Car Profile app (`scripts/profile_app.py`, `neoracer-profile.service`, port 8092, `/profile/`, first in the Core row; from upstream's 0.9.3): the car's own page. It lists the NeoRacer's parts, and a selected part shows its live topic rates and message types, its calibration values, its position from `frames.yaml` and its car record entry. The drive board shows the firmware version from `/controller/firmware`, the Jetson its temperature, clocks, GPU, fan, input power, power mode and memory, and the battery the voltage and charge from the 8080 page. The rates of the board's 200 Hz topics come from the controller's link report, and the other topics are counted raw, so a selected part costs no deserialization. The page draws the car in 3D when a `.glb` model is in `models/car/` under the data root; none ships, so the page lists the parts. A POST from anywhere but the page itself is answered with 403. The unit is enabled at boot with the core units, `/etc/sudoers.d/neoracer` gains its start, stop and restart, and the 8080 page's setup note links to it. `racecar setup car` prints the handbook address of a step that ends open.
- The handbook (`docs/handbook/`, from upstream's 0.9.3 with the NeoRacer's pages): installation (JetPack, the installer, the setup phases and the guided car setup), health checks, calibration and upgrade. The Car Profile app serves the pages at `/profile/handbook/<page>`, and `racecar handbook build [DIR]` writes them as static HTML, by default to `handbook/` under the data root.

- `racecar calibrate steering` measures the command-to-curvature table from forward and reverse pairs at 0.62 m/s (straight, then left, then right; every run driven first, then analyzed, then the failed ones offered again), compares it with pairs at 0.75 m/s, and writes it to `params/steering_table.yaml` in the car profile; `neoracer_ros2_driver/steering.py` reads it. The table's `speed` holds the `/drive` value the legs were sent and its `trim` the board's trim in degrees. `--bags` analyzes recorded runs without driving. The speeds are upstream's intended ones, stated in m/s and converted with the car's limits as the other calibration drives are. The straight pair is driven three times, in the calibration and in the check. The run in the middle by drift stands for the pair, and with two runs the one nearer straight. The check warns up to 8 deg/m of drift. `--bags` analyzes every bag given and reduces a run given more than once the same way. On the NeoRacer test car the straight drift at one trim spread over 6 deg/m between runs, twice the spread on upstream's reference car, so one straight run can set the trim up to about 1 deg off.
- `racecar calibrate STEP --verify`: calibrate, restart teleop through the sudoers drop-in, run the step's check; a failed check restores the previous values and, for the steering step, names the command that sets the board's trim back. `racecar calibrate check` and `--verify` keep each step's last result in `car.yaml` under `calibration:`.
- Calibration values outside their expected range (`config/calibration_expected.yaml`: the lidar yaw within 5 deg, the odometry scales within 10%, the board trim within its 5 deg range) are not written.
- `RACECAR_CAL_PROGRESS` makes the calibration tools write progress events (`scripts/calibration/progress.py`: the stage, the collection, a plot per step and the results); the terminal output is unchanged.

### Changed
- `racecar calibrate status` lists the steering table under the steering step. A calibration bag without `/odom/integrated` is named in the error; the steering and dynamics steps offer the run again.
- Pages link relative to their own address (`<base href>`), so they work under a name path and on their port. JupyterLab serves under `/jupyter/` on its own port too (`http://<car>:8888/jupyter/`, `--ServerApp.base_url`); `:8888/` and `:8888/lab` redirect there (`scripts/jupyter/neoracer_jupyter_redirect.py`).
- The Terminal reads the client's address that nginx forwards (`X-Real-IP`, trusted only from the car itself) for its network rule and its login log lines, and its redirects stay under `/terminal/`.
- The Terminal's login lock is upstream's: five wrong passwords in a row lock the login for a minute, for every address. The per-address count and the twenty-failure lock of 0.9.1 are gone; the 3 s answer after a wrong password and the network rule stay.
- Setup installs the student library and the labs through `racecar library install --labs-if-missing`: the library is no longer copied into `~/jupyter_ws/neoracer-os/library` on every run, the labs are installed only when the folder is missing, and setup goes on without network and names the command to run later. `racecar update --labs` installs the labs again from their tag after moving the present folder to `~/backups/`, in place of the copy to `labs-backup-<date>-<time>` beside them that overlaid the shipped files. `LIB_PIN`, `LIB_REPO`, `LABS_PIN` and `LABS_REPO` are gone; the pin file names the repositories and tags. Setup no longer resets a library selection whose folder is gone; `racecar library --select neoracer-os` restores it.
- The nodes and the tools share one module for each helper they carried a copy of, as upstream's 0.9.3 does: `neoracer_ros2_driver/term.py` (the terminal colors of `racecar status` and `racecar calibrate`), `geometry.py` (the quaternion yaw and the stamp in seconds), `bags.py` (one bag reader, with the storage read from the bag's own metadata, so the validation tools read sqlite3 bags as well as mcap), `ros_cli.py` (a node for one job and a service call with timeouts, for the command-line tools), `units.py` (the unit names and the systemctl command; `units.py core` lists the units enabled at boot), `qos.py` (the latched and the sensor profiles), `params.declare_params` (a node's parameters from one table of defaults, beside the guards for the doubles that tolerate an integer) and `spin.run_node` (a node's process from `rclpy.init` to shutdown). `racecar log analyze`, `racecar calibrate dynamics --analyze` and `racecar calibrate lidar --analyze` find a bag the same way (`neoracer_log.find_bag`): a path, a name under the bag root, or the newest bag. The three tools that read the yaw as `2 * atan2(z, w)` read the full formula. No topic, parameter or QoS value changes.
- The battery guard, dashboard, map viewer, terminal and watchdog units, the autonomy unit's stop step and the lab dashboard units start through `scripts/ros_exec.sh`, which sources ROS 2 Humble and the workspace, in place of an inline `bash -c` line in each unit; the script sets no discovery variable, as the units set none before. `racecar service install` rewrites the installed units. The setup scripts that install units, the PAM service and the profile.d file share `scripts/setup_lib.sh`, which installs a file only when it changed. `racecar service status` reads the core units from `units.py core` and the page addresses from `config/apps.yaml` (`apps.py home` gives the 8080 page's unit and port), not from each unit's Description line. The watchdog ends quietly when its unit stops.
- Every line the car prints or shows follows upstream's 0.9.3 wording standard where the NeoRacer's line was upstream's: one instruction per sentence, no reason attached to a step, no shell command on a page, the `[ OK ]`, `[WARN]`, `[FAIL]` and `[SKIP]` marks of `racecar status` in the calibration tables, a confirm that asks only the question, no progress or success text where a tile or a pill shows it (the 8080 page's tiles gray out while a change runs), one line per failure with the cause in the app's log (`Could not start Mapper.`), `No reading` for a missing value, `No contact` for a page that cannot reach the car, `WiFi` throughout, the 8080 app names on the lab pages (`Web Teleop`, `Line Follow`, `Wall Follow`, `Camera Label`, `Smart Follow`, `Pure Pursuit`, `Policy Search`), a Settings panel with slider labels instead of setting keys (`Angle kp`, `Crop top`), state boxes in sentence case (Policy Search keeps its phase words), degree, micro and superscript units, the Refresh button gone from the 8080 page (it updates every 3 seconds), and the map viewer's job bar showing only a failure or an unsaved stop. The low-battery line reads `Low battery. Charge or swap the battery.`. Lines the NeoRacer had adapted (the handset, the drive board, the speed switch) keep their wording.
- A calibration step's prompt takes `q` as well as Enter, `s` and `b`. In a tool's own steps, `q` ends that tool's steps, and the tool reports and writes only what it measured before `q`. At a `racecar calibrate` step prompt, `q` marks the steps left as not run. `neoracer_ros2_driver/check_words.py` words check result rows for the pages (the step names, whole words, plurals and units, repairs that name the step), and `test/test_lab_text.py` keeps the removed wording out of the seven lab pages and the map viewer.
- The 8080 page's apps sit in three rows, as upstream's: Core (JupyterLab), Tools (Terminal and the seven lab dashboards) and Autonomy (Mapper, the map viewer's name from upstream's 0.9.3: `Could not start Mapper.`, `Start mapping or load a map in the Mapper.`). Clear apps stops every app whose unit is not started at boot (`units.CORE`), the Terminal included; its failure line reads `Could not stop the apps.`. Ports and units are unchanged.
- The 8080 page draws its low-battery banner through the shared `scripts/web/battery.js`, fed from its own status poll, in place of a copy of its own; the words are unchanged.
- Every page and shared script links `icons.svg` with the asset version, so a new icon shows right after an update; `icons.svg` gains upstream's 0.9.3 icons.
- `racecar calibrate` restarts teleop through the sudoers drop-in (`sudo -n systemctl restart neoracer-teleop.service`) and no longer says that the restart may ask for a password.

## [0.9.2] - 2026-12-17

This release serves the 8080 page, the map viewer, the terminal and the seven lab dashboards through one base and one page kit, lists the apps in one file, shares the lab dashboards' tuning, run logs, `/drive` messages, camera decoding and lidar angles, reads the board's firmware version onto `/controller/firmware` and shows it with the driver version in a footer on every page, adds reverse and 0.875 m/s runs to `racecar calibrate dynamics`, and pins the student library and the labs at `v0.9.2-neobotics`, where the library's lidar reader now turns its samples by the car's calibrated lidar yaw. The logo in every page header goes home, and every lab dashboard's settings are sliders that apply while dragging. The 8080 page, the map viewer and the lab dashboards answer a POST from another site's page with 403; the integrated odometry drops a sample that is not a finite number; the car profile paths of `racecar log` and the camera and inference choice, and the battery levels `racecar health power` reads, are fixed.

### Added
- The controller reads the board's firmware version once after the serial port opens and after each reopen (`fw version`, sent while the car is still, as `trim get` is) and latches the answer on `/controller/firmware` (`std_msgs/String`, latched): `ProjectVer=<firmware build>, Proto=<protocol version>`. The `controller: esp32 link` report on `/diagnostics` carries the two values as `firmware` and `protocol`, empty until the board answers. No version is hard-coded. A board that does not answer is logged once.
- Every page the car serves ends in a footer: NeoRacer OS, the driver version from `package.xml`, and the board's firmware version once the controller has read it, shown as its version (`Firmware V1.2`) with the board's whole answer on hover or on a click. The 8080 page answers `GET /api/about` with both, for the pages on the other ports; a footer that cannot reach it keeps the last answer. In Safari on a Mac, the footer of Web Teleop, Line Follow and Wall Follow sits under the page and cannot be clicked; Chrome shows it.
- The NeoRacer logo in every page header goes home: it closes the tab, which leaves the 8080 page that opened it in front, or loads the 8080 page when the browser keeps the tab open (a bookmark, a typed address). The 8080 page's own logo is unchanged.

### Changed
- Every app the car serves in a browser (the 8080 page, the map viewer, the terminal and the seven lab dashboards) serves through one shared base, `scripts/webui.py`: `AppHandler` and `serve()`. All of them now keep connections alive (HTTP/1.1), read a request body before handling it (a body over 64 KiB is answered with 413), stop cleanly on SIGTERM, no longer print a traceback for a connection the browser dropped (the 8080 page and the terminal log it as one line, as the terminal alone did before), and keep spinning ROS after an error; the 8080 page's ROS thread and the map viewer's no longer end on the first one. Wall follow serves requests in parallel like the other dashboards. Pages link the shared files as `?v={{asset}}` and the shared scripts reach the 8080 page as `{{home}}`; both are filled in when sent.
- The apps the car serves in a browser are listed once, in `config/apps.yaml`: the 8080 page's tiles and ports, `racecar service`, the restarts of `racecar update`, the driving-app rule of `racecar map`, `setup_dashboards.sh` and each app's own port read it (`neoracer_ros2_driver/apps.py`, which also runs as a script for the shell side). The seven lab dashboard units are rendered from one template, `scripts/dashboards/neoracer-app.service.in`, and now wait for `neoracer-data.service` and read its environment file like the 8080, 8088 and 8091 units; `racecar setup dashboards`, which `racecar update` runs, rewrites the installed units. Ports, tiles and unit names are unchanged. A new app is one entry in the file plus its unit and its lines in `scripts/sudoers.d-neoracer`.
- The pages the car serves share one browser-side kit in `scripts/web/`: `ui.js` (elements, icons, canvas colors from the theme, live camera frames), `api.js` (POST, and a `/state` poll that pauses while the tab is hidden), `tune.js` (sliders that send at most one `POST /params` per 60 ms) and `logs.js` (the Logs section). Web Teleop, Line Follow, Wall Follow and Camera Label, the map viewer, the terminal, the launch page and the 8080 page run on it. Wall Follow's settings are all sliders and apply while dragging (Apply is gone; Save keeps the live values), static mode shows `look_angle`, and Line Follow's `min_area` is a slider.
- The Web Teleop, Line Follow and Wall Follow dashboards share their tuning and run logs (`scripts/labkit.py`). Save works the same on all three: values rewritten in place with comments kept, and settings the saved file lacks appended (Wall Follow did this alone; Web Teleop and Line Follow now do too). Wall Follow's `mode` stays file-only. A NaN or infinite value, posted or in the car profile file, is still skipped and the old value kept, now inside the shared code. The three build `/drive` through the kit as well, which carries the speed cap, the steering sign and, for Line Follow and Wall Follow, the steering angle of 0 while the speed slider is at 0.
- Web Teleop and Wall Follow turn lidar angles by the car's calibrated lidar yaw through helpers in `neoracer_ros2_driver/frames.py` (`laser_mount`, `student_deg`, `raw_rad`, `student_scan`), which the map viewer and the System Health view on the 8080 page read as well; the two dashboards read the yaw through a copy of their own before. A `laser_yaw_deg` missing from the frames reads as 0, the LakiBeam's forward mount. Both pages draw the scan with one shared canvas, `scripts/web/lidar.js`.
- Camera frames on Web Teleop, Line Follow, Camera Label and the System Health view on the 8080 page decode through one module, `neoracer_ros2_driver/imaging.py`, which honors a padded row in a raw frame. The System Health view keeps its half-size decode of the camera's JPEG frames. Upstream's depth readers and depth coloring are not here: the car has no depth camera.
- The Smart Follow dashboard runs on the same shared pieces as Web Teleop, Line Follow and Wall Follow: its tuning and run logs through `scripts/labkit.py`, its `/drive` message through the kit (the speed cap, the steering sign, steering 0 while the governing slider is at 0), its camera preview through `neoracer_ros2_driver/imaging.py`, its lidar angles through `frames.py` and its page on the browser-side kit with the shared lidar canvas. The shipped `smartfollow.yaml` and the car profile's `dashboards/smartfollow.yaml` keep their `wall:` and `car:` blocks; the service and the page name a setting by block and key (`wall_speed`, `car_speed_kp`), which is what `POST /params` takes. Every setting is a slider and applies while dragging (Apply is gone; Save keeps the live values). Saved settings and logs stay where they were.
- Episodic Policy Search runs on the shared code as well: its hyperparameters load, save and apply through `scripts/labkit.py` (Save rewrites the car profile's `dashboards/eps.yaml` in place with its comments kept; a NaN or infinite value is skipped), its `/drive` goes through the kit with zeros in every phase but a run, its gap follower turns scan angles by the car's calibrated lidar yaw through `neoracer_ros2_driver/frames.py`, and its page runs on the browser-side kit with the hyperparameters as sliders that apply while dragging (Apply is gone; Save keeps the live values). The ledger, the session history and the starting point are unchanged, and a `dashboards/eps.yaml` saved by 0.9.1 loads; a saved value outside a hyperparameter's floor or ceiling is now clamped on load, as a posted one was.
- The Pure Pursuit dashboard runs on the shared pieces too: its settings through `scripts/labkit.py` (saved in the car profile's `dashboards/pursuit.yaml` with the same keys as before, so a car's saved tuning keeps working), its `/drive` message through the kit, its camera frames through `neoracer_ros2_driver/imaging.py`, and its page on the browser-side kit; its own copies of those pieces are gone. Its settings are all sliders and apply while dragging (Apply is gone; Save keeps the live values). The page draws the detection boxes as before.
- `racecar status` reads `~/.config/racecar/networking.env` through the shared KEY=VALUE reader, which also accepts single quotes and spaces around the equals sign.
- `racecar calibrate dynamics` drives nine runs: straight at 0.62, 0.75, 0.875 and 1.0 m/s, in reverse at 0.62, 0.75 and 1.0 m/s (keys `..._rev025`, `..._rev05` and `..._rev10`, with a negative steady speed), and the two circles. A reverse run starts at the far end of the straight path with the car's rear along it and drives backward; the step says to keep 5 m clear behind the car. Each run's bag also records `/encoder/speed`, `/odom`, `/mux_out`, `/battery/voltage` and `/tf`, so the simulator can fit its speed loop to the whole rise and stop. A car calibrated before this release shows the dynamics step with its reverse keys missing in `racecar calibrate` until the tool runs again.
- Setup clones the student library and the labs at the tag `v0.9.2-neobotics` of each repository. The library at that tag is upstream's v0.9.2 library with the NeoRacer's changes: its lidar reader turns its samples by the car's calibrated lidar yaw, read from the base_link to laser transform on `/tf_static`, and uses 0, the LakiBeam's forward mount, until the transform arrives; before, the reader applied no yaw. The labs at that tag are the same files as at `v0.9.0-neobotics`.

### Fixed
- The 8080 page, the map viewer and the seven lab dashboards answer a POST from another site's page with 403 (`webui.AppHandler.refuse_cross_site`, called first in each `do_POST`). A browser names the page that sent a request in the Origin header; the check compares it with the Host header, and a request with no Origin (`curl`, a script) passes. The terminal already checked this on its layout and terminal calls. The method comes from upstream's later release.
- With `odometry.source: integrated`, the integrator behind `/odom/integrated` drops a sample whose speed or yaw rate is not a finite number, keeps the pose and the clock, counts the drop and logs a warning at most once every 5 s. Before, one `nan` token in a state frame held the pose at NaN until the controller restarted. The default `firmware` source is unchanged.
- `racecar log` keeps `log.conf` and `log.state`, and the 8080 page's camera and inference choice keeps `features.conf`, in the car profile with the rest of the car's files, so `RACECAR_CONFIG_DIR` and `XDG_CONFIG_HOME` apply to them; the profile is `~/.config/racecar` by default, so a car that sets neither variable sees no file move. `racecar log config` saves through a rename, and `scripts/launch_teleop.sh` reads the feature choice after the ROS overlay. The 8080 page's Autonomy tile reads the last run from the mode file `racecar map` uses (`RACECAR_AUTONOMY_CONF`), not from a fixed path. `racecar health shake` and `poke` flag the same NVMe and PCIe kernel lines as `racecar health nvme`, which adds `failed`, `Buffer I/O error` and `link reset` to what they watch.
- `racecar health power` reads the battery guard's two levels through the guard's own reader (`battery.load_config`: `config/battery.yaml` from the installed share with the car profile's `params/battery.yaml` on top); it read the source tree's copy while the guard read the installed one. The guard writes its CSV log from its own thread, so a data drive that stalls on a sync holds up the log and not the level or `/battery/estimate`, and the 8080 page hides the battery time and power pills when it loses contact with the car and refreshes as soon as its tab comes back to the front.

## [0.9.1] - 2026-12-08

This release adds a warning-only battery guard, with its words on the terminals, the 8x8 display and every page the car serves, a speed cap, the ESP32 link report, a terminal app on port 8091, `racecar health`, and a clock and network pill on the 8080 page. It drops the old `/battery` topic.

### Added
- `speed_cap` in `config/throttle.yaml` clips the `/motor` speed for every source at all times, 1.0 (off) by default. Unlike `max_speed_forward` it clips instead of scaling, so a command below the cap drives as before. 0.167 holds the car to about 1.0 m/s; the per-car value goes in the car profile, `params/throttle.yaml`. While mapping, the lower of `speed_cap` and `mapping_speed_cap` applies. A cap that is not a finite number above 0 is logged and replaced by its default.
- The controller counts the ESP32 link and reports it on `/diagnostics` once a second as `controller: esp32 link`: the lines accepted, the state frame rate, the longest gap between state frames by the Jetson's clock, parse failures, unknown lines and reconnects (`neoracer_ros2_driver/controller_link.py`). An `esp32 link` row in `racecar status` and a Link chip on the 8080 page read it, and both take the rate of `/imu/fused`, `/odom` and `/encoder/speed` from the report in place of counting those topics. On a read error the controller now closes the port, waits `reconnect_period_sec` (1.0 s; a value that is not a finite number above 0 is logged and replaced by 1.0) and opens it again, in place of leaving its read loop. The board stops the motor 0.5 s after the last `v` line it received, so a read error while driving reads as a stop, and once the port is open again the next `/motor` message drives the car at once.
- `neoracer-battery-guard.service`, upstream's battery guard as a warning-only service, enabled at boot with the core units (`scripts/battery_guard.py`, `neoracer_ros2_driver/battery.py`, `config/battery.yaml`). It reads `/battery/state`, compares the 30 s median voltage with two per-cell levels (`warn_cell_volts`, the first level, and upstream's `floor_cell_volts`, the stronger one: 3.7 V per cell, 11.1 V for the 3S pack, and 3.65 V per cell, 10.95 V) and publishes the level on `/battery/estimate` (`diagnostic_msgs/DiagnosticStatus`, latched, 1 Hz) with the voltage and the cell count; the charge, power and time left stay empty, because the board reports no current. A level clears once the median has stayed 0.05 V per cell (0.15 V on the 3S pack) above it for 60 s, so a pack that reads near a level under load does not cycle in and out of it. Readings outside 3.0 to 4.3 V per cell, such as the board's reading on USB power alone, never warn and never count in the median. A yellow line goes to every terminal of the racecar user at the first level, `Low battery: Charge or swap the battery.`, and a red one at the stronger level, `Low battery: Charge now.` (`scripts/battery_alert.py`). The same line is sent to the tmux status bar, which the car's tmux 3.2a does not draw. Nothing counts down, stops or powers off: the board stops the motor by itself below 10.8 V. Each reading goes to `<data root>/health/battery/<start>_guard.csv`. `racecar status` and `racecar service` list the unit. A bench check with the service stopped: `python3 scripts/battery_guard.py --warn-cell-volts 4.3`, or `--floor-cell-volts 4.3` for the stronger level.
- The battery guard's levels show on the 8x8 display: LOW and BATT in turn at the first level, CHARGE and NOW at the stronger one, each word for 0.5 s a letter plus one letter's time, with three trailing spaces as the gap (`LETTER_SEC` in `scripts/battery_display.py`). The guard publishes the word on `/dotmatrix/alert` (`std_msgs/String`) at once when it changes and every 0.5 s while it holds, and `led_matrix_node` writes it ahead of `/dotmatrix/text` until `alert_timeout_sec` (2 s, `config/led_matrix.yaml`) has passed since the last word, then writes the last student text, or `idle_text`, back; an `alert_timeout_sec` that is not a finite number above 0 is logged and replaced by 2 s. The node now writes a text to the panel only when it differs from the last text written, because the panel restarts its scroll on every write. Upstream's pixel frames and its LED strip flash on `/led/alert` are not ported: the panel takes text only, and the car has no strip.
- The 8080 page shows the battery guard's level: the badge in the bar reads Low battery at the first level and Charge now at the stronger one, and a banner at the top of the page carries the level's line (`Low battery: Charge or swap the battery.`, or `Charge now: the battery is nearly empty. The motor stops below 10.8 V.`), yellow at the first level and red at the stronger one. The launch page, the map viewer, System Health and the seven lab dashboards load `/ui/battery.js`, which reads `GET /api/battery` on the 8080 page (with a CORS header for the car's own app ports) and shows the same banner. Upstream's time and power pills are in the bar, hidden until an estimate carries minutes and power, which needs a current reading the board does not give. The battery card keeps the voltage and the 3S percent and reads Empty below 10.8 V, where the board has stopped the motor; the card's CHARGE NOW word now means the guard's stronger level, 10.95 V, no longer 10.8 V. Upstream's Turn Off tile, `POST /api/shutdown`, the Cancel shutdown button and `POST /api/battery/cancel` are not ported: nothing counts down and nothing powers off. Hover tips on the page end without a period.
- The 8080 page's bar shows the car's clock, with its time zone, and a network pill: the name of a Wi-Fi network the car has joined, Ethernet when a wired link is up, Access point when only the hotspot is, or No network. A click on the pill lists every Ethernet and Wi-Fi interface with its state and its first IPv4 address: on the NeoRacer the Wi-Fi interface, the router link `nr_eth0`, the lidar link `usb0` and the Jetson's RJ45 port. `/api/status` carries the rows as `network`, read from NetworkManager and `ip` every 15 s while a page is open and once when a page opens after a quiet spell, and the car's time as `clock`. On a phone the bar puts the title beside the logo and the badges and buttons on a row under it, on every page the car serves. On a NeoRacer the router link is nearly always up, so the pill reads Ethernet and names the hotspot only when nothing else is up.
- The terminal app on port 8091 (`scripts/terminal.py`, `neoracer-terminal.service`): shells on the car in the browser, behind the racecar user's password (PAM service `neoracer-terminal`, installed as `/etc/pam.d/neoracer-terminal`). A wrong password is answered after at least 3 s; five wrong passwords from one address, each within a minute of the one before, lock that address for a minute, and twenty from any addresses within a minute lock the login for everyone for a minute. Each terminal is a tmux session on the socket `neoracer-terminal`, so it survives a reload and can be attached from SSH with `tmux -L neoracer-terminal attach -t rcn-<id>`; new terminals start in `~/jupyter_ws`. Logins come from the car's access point (`10.42.0.0/24`) or its router link (`192.168.10.0/24`) only, unless `~/.config/racecar/car.yaml` sets `terminal: {allow_lan: true}`. Split, resize, maximize, close and Reset; Ctrl+Shift+E, O, X and D; the layout is saved on the car, so a reload or another device shows the same terminals. Presets with start commands (four built in, the car's own saved on the car, export and import), and Export of a terminal's text to `terminal/` under the data root. The Terminal tile in Core on the 8080 page starts the unit, which setup installs without enabling it; the page's readiness probe reads the app's whole answer, so the app is not cut off mid-write, and the app logs a connection the browser dropped as one line, not a traceback. `racecar status` and `racecar service` list it, and `/etc/sudoers.d/neoracer` gains its start, stop and restart. `ttyd` and `python3-pampy` join the setup packages, and setup turns off the package's own `ttyd.service`. Upstream's `fill-character` tmux setting is left out, because the car's tmux 3.2a has no such option.
- `racecar health` (`scripts/health.py`), upstream's hardware checks over time with a saved report. `power` samples the Jetson module's input rail from the Jetson's INA3221 power monitor about 20 times a second for 30 s against 4.75 V, the module's minimum in NVIDIA's Jetson Orin Nano Series data sheet, with a warning under 4.85 V, reads the SoC's over-current counters before and after, the ARM clock and the battery against the guard's two levels; `link` reads the controller's ESP32 link report for 30 s (the frame rate against 200 Hz, the longest gap, and the parse failures, unknown lines and reconnects new during the sample); `nvme` writes and reads back 256 MB in the data root, and reads the free space, the drive's temperature when the kernel exposes it, and this boot's kernel log for NVMe, PCIe and USB errors. Each run writes `report.md`, `report.json` and `samples.csv` under `<data root>/health/<time>/` and exits 1 on a FAIL. `racecar status` gains an `nvme` temperature row and the 8080 page's Data chip the drive's temperature, both only on a kernel that exposes the drive's hwmon entry (the car's does not), and the page's health chips refresh every 15 s. Upstream's PMIC rows, Power chip, SMART rows and nvme sudoers rule are not ported: the Jetson has no PMIC, and the port reads no SMART data and uses no nvme-cli. The kernel-log row skips the Jetson's `nvme: Shutdown timeout` boot notice. On every NeoRacer boot seen so far it fails on one line from the LED matrix's USB port, for example `usb 1-2.1.1: device descriptor read/64, error -32` (the port differs by car): the LED matrix fails its first USB descriptor read at boot and comes up on the kernel's retry, so `racecar health nvme` and a full `racecar health` read FAIL on that row and exit 1 while every other row stands.
- `racecar health shake` and `poke` (`scripts/health_watch.py`): timed steps, the car shaken on each axis and its top tray tapped, or each connector in `config/health.yaml` pressed as its prompt says, while the Jetson's input rail, the SoC's over-current counters, USB, NVMe and PCIe errors in the kernel log, a data-root write each second, gaps over 50 ms between `/imu/fused` frames, parse failures and reconnects in the controller's link report, and the `/scan` rate are watched. Each fault is charged to the step it fell in, and the report gains an events table. The connector list names the drive board's USB lead, the lidar's Ethernet cable, the camera's USB lead, the LED matrix's lead, the handset receiver's lead and the battery plug; the board's lead and the battery plug are pressed only, never wiggled or pulled. The car profile's `params/health.yaml` replaces the list. `racecar health` and `racecar health all` still run power, link and nvme. An `ESP32 link` event in the first minute after teleop starts can come from the start-up load; repeat the test a minute later.

### Changed
- `racecar update` restarts the on-demand units that are running, the terminal app or a lab dashboard started from the 8080 page, after the enabled units, and names them on a line of their own, so a unit left running does not keep the old code until someone stops it. The terminal app's restart ends the shells in it. A stopped one stays stopped, as before.
- The four upstream-derived lab dashboards (Web Teleop, Line Follow, Wall Follow, Camera Label) have typed signatures, and the calibration tools share one `stack_config_dir()` and one message when `racecar build` has not run. `racecar lint` passes on the whole package.
- The calibration steps that drive the car (`racecar calibrate lidar`, `steering` and `dynamics`) read `speed_cap` with the other throttle limits. A step whose speed is above the cap stops before any node starts, and its message names the cap and the car profile's `params/throttle.yaml`, where to raise it, and says to restart teleop after. The steps read the cap from the files, not from the running node, so a cap changed without a restart passes the step while the node still clips.
- `mux_node`, `throttle_node` and the controller spin through `neoracer_ros2_driver/spin.py`, which takes rclpy's `EventsExecutor` where `rclpy.experimental` exists and the default executor otherwise; on Humble the default executor runs. The controller publishes `/imu/fused`, `/odom` and `/encoder/speed` only while each has a subscriber, read once a second, so a new subscriber gets its first message within about 2 s and the full rate from then on; every other topic, `/battery/state`, `/diagnostics` and the transform publish as before. Topics, rates and messages are unchanged. Measured on a car, the gate saves no CPU at idle: the watchdog holds `/imu/fused` for its whole run, and the controller's cost is in reading the 200 Hz serial stream, not in publishing. `/odom` and `/encoder/speed` do stop while nothing reads them. A program's `rc.physics` reads zeros until its first message, about 2 s after it starts.

### Fixed
- A `max_speed_forward`, `max_speed_backward`, `max_steering`, `mapping_speed_cap` or `mapping_steering_cap` in `config/throttle.yaml` or the car profile that is not a finite number above 0 is logged and replaced by its default, and the controller does the same for `max_speed_mps` and `max_steering_angle_deg`. Before, a NaN scale turned every command into full speed or full lock as soon as the mode switch was DOWN.
- `racecar status` reads each unit's state through `systemctl show`, so a stopped or disabled unit, such as the terminal app between uses, reads as inactive rather than as `unit not installed`, and the summary stays OK. This is upstream's 0.9.3 fix, taken early.
- A NaN or infinite `/drive` speed or steering angle no longer drives the car at full speed or full lock. The throttle node reads such a value as 0, and the controller does the same for `/motor`, each field on its own, so a NaN steering angle steers straight and keeps the speed (`neoracer_ros2_driver/limits.py`). Before, the clamp turned NaN and +infinity into 1.0 and -infinity into -1.0.
- A NaN or infinite value posted to a lab dashboard's `/params` route, or written in its car profile file, is skipped and the old value stays. Before, the dashboard's clamp turned it into its top: speed 1.0 or a full lock.
- `racecar service start autonomy` and `restart autonomy` read the handset's speed switch before a mapping run starts, as `racecar map start` and a mapping `racecar map resume` do, and stop with the same message when it is not UP. Teleop must be running for a mapping run to start this way, where before the start brought teleop up with it. A localization run starts with no check.
- A `steering_trim_deg` in `config/controller.yaml` or the car profile that is not a finite number is logged and replaced by 0, and the controller reads a NaN or infinite trim as 0. Before, a NaN trim reached the board as `v 0.000 nan`. The parameter guards the controller, the throttle node and `led_matrix_node` share live in `neoracer_ros2_driver/params.py`.
- The throttle node's caps and scales and `led_matrix_node`'s `alert_timeout_sec` take an integer value, such as `speed_cap: 1` in the car profile's `params/throttle.yaml`. Before, the node stopped at start over the missing `.0`, before its guard ran, and `/motor` never appeared. A value that is not a number, such as `max_speed_forward: true` or a quoted number, is logged and replaced by the default; before, `true` read as 1.0, full scale.
- The `hotspot` row of `racecar status` names the network the radio broadcasts, read from NetworkManager's hotspot profile, and falls back to the configured `RACECAR_AP_SSID`. Before, it printed the configured name, which can differ from the one broadcast.
- The Wall Follow, Smart Follow, Line Follow and Pursuit dashboards publish a steering angle of 0 while the speed slider that governs the published speed is at 0, so the servo holds still when the unit starts. The page's overlay, chart and log keep the controller's own command.

### Removed
- `/battery`, the old battery topic, which 0.9.0 kept one more release for the 8080 page. The page reads `/battery/state`, the topic the student library and the battery guard read, and the controller publishes `/battery/state` and `/battery/voltage` from the board's battery line.

## [0.9.0] - 2026-11-27

This release v0.9.0 adds mapping and localization, guided calibration, a whole-car status check and bag recording to the NeoRacer. The 8080 page becomes an apps page, the seven lab dashboards now ship in the driver, and setup installs all of it.

The version jumps from 0.6.1 to 0.9.0. From this release, the version number follows the upstream release the driver ports. A NeoRacer-only fix between two ports gets a `v0.9.0-neo.N` tag and a line under the current version, and the package version stays the same.

### Added
- Mapping and localization. `autonomy_node` reports `/autonomy/status` and `/autonomy/pose` and serves `/autonomy/save_map`, `/autonomy/autosave` and `/autonomy/global_localization`. In localization, it counts the car as localized from the pose spread and how well the scan fits the map. `racecar launch autonomy` runs it with slam_toolbox for mapping, or with AMCL and the map server, or the slam_toolbox localizer, for localization on a saved map, configured for the LakiBeam1 from 0.12 to 15 m.
- `neoracer-autonomy.service` runs the autonomy launch beside teleop from `~/.config/racecar/autonomy.conf`. It autosaves the map before it stops, and after a crash a mapping run carries on from its last autosave. It starts on demand, never at boot.
- `racecar map` with start, save, stop, resume, load, recover, status, list, info and foxglove. A mapping start or resume runs only with the handset's speed switch UP (slow). Starting, loading or resuming stops the lab dashboards that publish `/drive`.
- The map viewer on port 8088 (`neoracer-mapview.service`). It shows the map, the car, its trail and the live scan, and its buttons run the `racecar map` start, save, stop, load and recover commands, Set pose and Find me. It publishes no `/drive`, and it holds no ROS subscriptions while no browser has it open.
- While mapping, the throttle node caps the commanded speed at `mapping_speed_cap` (0.083, about 0.5 m/s), and the inference node stops reading the camera. The model stays loaded but runs on no frames, so slam_toolbox gets the CPU time.
- `foxglove:=true` on the autonomy launch starts a Foxglove bridge on port 8765. Upstream's Lichtblick layout ships as `config/foxglove_layout.json`, to import in Lichtblick. Apps that connect to it can watch but cannot publish.
- SLAM validation tools in `scripts/validation/`. `slam_session.py` runs and records a mapping or localization session and writes a report under the data root, and `replay` runs a recording again with other settings. The report measures map to odom drift from the car's first move.
- `racecar calibrate`, a guided session for the lidar yaw, odometry, steering trim and, when named, dynamics, with `status` and `check`. Results go to the car profile. The steering trim goes to the ESP32 board, which also applies it to manual driving. The steering and dynamics steps, and the lidar step's driving method, drive the car themselves. Each starts only after the mode switch goes UP and then DOWN, and it stops when the switch goes UP. A person drives the odometry step with the handset, mode switch UP.
- `scripts/analyze_odom.py` grades an odometry run from a recording: a straight run, a circle back to a mark, or laps.
- `/odom/integrated` at 50 Hz, with `odometry.source` choosing the ESP32's own pose (the default) or upstream's integrator. The controller publishes `odom -> base_link`.
- A static frame tree for the NeoRacer, with `base_link` as the base frame. The positions come from the CAD, the heights add a lift measured with tape, and the IMU's position is an estimate. Teleop starts `robot_state_publisher`, which also publishes `/robot_description`, so the lidar, IMU and camera frames are on TF whenever teleop runs. The lidar's yaw comes from `laser_yaw_deg`.
- `/battery/state`, the battery topic the student library reads, with current reported as NaN. `/rc/link`, true while the ESP32 receives the handset's channels.
- `imu.accel_gyro_axis_order`, `imu.accel_gyro_axis_sign`, `imu.mag_axis_order` and `imu.mag_axis_sign` remap `/imu/fused` and `/mag` for a board mounted another way. The shipped values change nothing.
- The controller's `board.steering_trim_deg` parameter reads the ESP32's steering trim at start and sets it on a change. A change is accepted only after the `/motor` speed has been 0 for 1 s.
- `racecar status`, a whole-car check of the devices, sensors, actuators, autonomy, Jetson, services and network. It replaces the lists of USB devices, device links and ROS nodes the command printed before. It reads OK, WARN, FAIL or SKIP for each check and exits 1 when a check fails. With `--strict` it also exits 1 on a WARN.
- `racecar log`, which records every topic as MCAP under the data root and keeps recording after the SSH session ends. It also lists and analyzes recordings.
- The car profile at `~/.config/racecar`. It holds this car's overrides of `config/`, the lab dashboards' tuning and the calibration, with export and import between cars. When a calibration or a dashboard Save replaces a file in the profile, the old copy goes under `history/`. `racecar profile` manages it, and setup moves old `config/*.local.yaml` files into it.
- The data root `~/neoracer_data` for bags, images, datasets, maps, validation sessions and dashboard logs. It sits outside the folders the installer removes, programs find it through `RACECAR_DATA_DIR`, and `racecar data` prints it. `~/jupyter_ws/data` and `~/jupyter_ws/maps` link into it.
- The 8080 apps page. Its tiles open JupyterLab, the map viewer and the seven lab dashboards, and starting one driving app stops the others after a question. It switches the camera and detections, resumes or stops the last autonomy run, and shows the car's status. Turning the camera or detections on or off restarts teleop, and a running mapping or localization run stops first and resumes after the restart, unless a driving app is open by then. System Health at `/health` shows the Jetson's readings and live sensor panels.
- The seven lab dashboards ship in `scripts/dashboards/`: Wall Follow (8081), Camera Label (8082), Pure Pursuit (8083), Episodic Policy Search (8084), Smart Follow (8085), Line Follow (8086) and Web Teleop (8087). Wall Follow, Line Follow, Camera Label and Web Teleop are upstream's dashboards, adapted to the NeoRacer's lidar, data folders and look. Pure Pursuit, Episodic Policy Search and Smart Follow are the NeoRacer's own, which upstream retired in 0.8.1. Save writes a car's tuning to the car profile, and logs go under the data root, so a driver update keeps both. Camera Label saves its dataset to `datasets/camlabel` under the data root.
- `/etc/sudoers.d/neoracer` lets the racecar user start, stop and restart the NeoRacer services without a password. Setup checks it with `visudo -c` before installing it.
- Hardware tests for the lidar, ESP32, handset, camera and the Jetson's inference stack, run on the car with `python3 -m pytest -m hardware test/test_hardware.py`. A topic contract test checks every topic, service and frame the student library and the dashboards use against the driver's own sources, including their QoS.
- `racecar lint` runs ruff, black and mypy.
- `scripts/sysinfo.py` reads the Jetson for the watchdog, `racecar status` and the pages: the junction temperature, over-current throttling, power mode, board power, fan and GPU.

### Changed
- The FlySky channels are read as the SBUS counts the ESP32 sends (240, 1023 and 1807). A centred stick reads 0 instead of about -0.95. The mode switch is read on radio Ch7: up or middle sets LB and down sets RB on `/joy`. LB or RB stays set for as long as the switch stays in place. On 0.6.x neither button was ever set, so a program that waits for RB now starts as soon as the switch is DOWN. Steering on `/joy` reads +1 with the stick left.
- `base_link`, the floor point under the rear axle, is the base frame, and the controller's odometry names it.
- Detections are off at every boot, where 0.3.2 to 0.6.1 turned them on. Until they are on, `rc.vision` returns no detections, and Pure Pursuit and Smart Follow have no target. The apps page shows a prompt to turn them on when one of those two starts, and `racecar teleop inference_enable:=true` turns them on for one launch.
- The watchdog restarts a stopped node at once, then waits longer before each next restart. After five restarts that each fail within 60 s, it stops restarting that node. It leaves alone a node whose device is unplugged or that was switched off.
- Setup installs everything above. It enables the map viewer, installs the autonomy service without enabling it, installs the sudoers file and the lab dashboards, and adds the ROS packages mapping and localization need. It clones the student library at the tag `v0.9.0-neobotics`. It runs only as the racecar user from `~/ros2_ws/src/neoracer_ros2_driver`.
- Setup enables a core service only at its first install. A service turned off with `racecar service disable` stays off across setup runs and updates.
- `racecar setup networking --reset` also deletes the access point connection. The car has no access point until `racecar setup networking` runs again. In an SSH session over the access point, it asks before it deletes anything.
- Setup clones the labs at the tag `v0.9.0-neobotics` of neoracer-labs, as it does the student library. `LABS_PIN=` names another tag or branch.
- `racecar service` runs one driving lab dashboard at a time, and `racecar service status` shows each page's address. A bare restart and `racecar update` restart at most one driving dashboard.
- The student library is pinned at `v0.9.0-neobotics` of [racecar-neo-library](https://github.com/Neobotics-Foundation-Inc/racecar-neo-library): upstream's v0.9.0 library with the NeoRacer's changes. It replaces the library's earlier `rc.slam` with upstream's, which reads `/autonomy/status` and `/autonomy/pose`. Code that calls the earlier `update`, `reset`, `load_map` or `save_map(name)` no longer runs. The library reads the battery from `/battery/state` and adds `rc_utils.get_data_dir()`.
- `racecar update` leaves the labs in `~/jupyter_ws/neoracer-os/labs` as they are. `racecar update --labs` copies them to a dated backup folder beside them and then refreshes them. Setup still replaces the student library on every run. It keeps a library selected with `racecar library --select`.
- The mux is upstream's, with the NeoRacer's `/drive` passthrough kept. It still forwards any fresh `/drive` and publishes zero once it is older than 0.5 s, and the handset's mode switch, read by the ESP32, still selects who drives. Upstream's FlySky authority ships switched off.
- The teleop launch takes the control nodes' config files as arguments. `launch_teleop.sh` points `~/logs/latest` at the new log folder with one rename, so the link never goes missing during a restart.

### Removed
- `racecar mapping` and `racecar navigation`, which ran the vendor SLAM and Nav2 packages. Setup changes `~/osracer_ws` only for the shared lidar, as it did before 0.9.0. `racecar ws osracer` still switches a shell to it, and maps made with the vendor stack stay there.
- The vendor robot description, the vendor SLAM and Nav2 includes, the vendor EKF, the complementary filter and `twist_bridge_node` from the autonomy launch. Its `slam:=` and `nav:=` arguments give way to upstream's `mode:=`, `map:=`, `pose:=` and `localizer:=`.
- The seven lab dashboard repositories that setup cloned. Setup copies each old clone's tuning into the car profile, moves its logs under the data root, and then moves the clone to `scripts/dashboards/.migrated/`. It also moves Camera Label's dataset from `~/data/camlabel` to the data root.
- The node graph and the vendor autonomy rows of the old 8080 page.
- `rc.nav` from the student library. The driver ships no navigation until a later upstream release.

### Deprecated
- `/battery` and the `base_footprint` frame stay for one more release, for code that still reads them. `racecar status` reads `/battery/voltage`, so it stays.

### Fixed
- Stop on Line Follow, the speed slider at 0 on Pure Pursuit, and the car-follow speed slider at 0 on Smart Follow now stop a car that holds its last command after it loses the line or the target.
- Wall Follow, Episodic Policy Search and Smart Follow keep their heading search within 135 degrees of the nose on each side. Before, a wide setting searched the lidar's blind rear, which reads as open space.
- A notebook that calls `rc.go_async()` drives the car with `rc.drive.set_speed_angle()`. The library that 0.6.x cars install ran its own trigger drive beside the notebook and sent speed 0.
- The udev rules create `/dev/osrbot_base` and `/dev/osrbot_led_matrix` for the NeoRacer V1 board and its LED matrix on their own.
- `racecar build` removes links left by deleted files before it builds.
- `racecar setup networking` saves `--lidar-host`, `--wifi-iface` and `--eth-iface`. Before, setup never read them.
- Setup installs `ros-humble-vision-msgs`, which the inference node and three lab dashboards import.

### Notes
- A car on 0.6.x updates with `racecar update`. Setup moves the car's per-car files into the car profile. It copies the tuning from the old dashboard clones, moves their logs under the data root, then moves the clones to `scripts/dashboards/.migrated/`. That folder can be deleted once the car profile and the data root hold what the car needs. After the first update, open a new terminal so the shell loads the 0.9.0 commands, such as `racecar map` and `racecar calibrate`. The first update leaves the car's labs as they are. In the new terminal, run `racecar update --labs` to get the 0.9.0 labs.
- After the update, run `racecar calibrate` once on each car. It measures the lidar yaw, the odometry and the steering trim.
- Setup disables each lab dashboard whose old clone it moves aside, so it no longer starts at boot. `racecar service enable <name>` turns one back on.
- Switching the handset off does not stop the car. With the handset off or out of range, the ESP32 follows the Jetson, as it does with the mode switch DOWN. With the switch DOWN, the ESP32 keeps repeating the last channel values, so `/rc/link` stays true and RB stays set. Flip the mode switch UP to stop the car. The program keeps running until it is stopped.
- FlySky authority stays off in `config/mux.yaml`, so the mux never reads the handset. Keep it off on a NeoRacer. The handset's mode switch reads the other way from upstream's, so with it on and `autonomy_passthrough` off, switch DOWN would send the sticks through the Jetson.
- The mapping speed cap acts on commands from the Jetson only. When a person drives by hand, the ESP32 caps the sticks at 15 percent, about 0.9 m/s, only while the speed switch is UP. `racecar map` reads the switch once, when a run starts.
- `racecar service start autonomy` starts the last autonomy run with no speed switch check, where `racecar map start` and a mapping `racecar map resume` check it. `racecar service start` with a driving dashboard leaves a mapping or localization run going, where the apps page stops that run first, after a question, and saves a mapping run. The mapping speed cap still holds the dashboard's `/drive`.
- The odometry step's scales act only when `odometry.source` is `integrated`. With the default `firmware` source, `/odom` and `/odom/integrated` carry the ESP32's own pose, and the step reports its error without changing it.
- `rc.lidar`, Episodic Policy Search and Smart Follow do not apply the lidar yaw that `racecar calibrate` writes. The frame tree, SLAM, the map viewer, System Health, Wall Follow and Web Teleop do.
- If the autonomy node ends without a clean stop, the mapping speed cap and the inference pause stay on. `racecar service restart teleop` lifts both.
- The Foxglove bridge works with Lichtblick 1.22 or later.
- A car whose handset sends other counts sets its own in the car profile.
- Two upstream 0.9.0 bugs are fixed on the NeoRacer: a recording no longer takes over the terminal that started it, and `autonomy_node` no longer aborts at exit after Ctrl-C.
- Not ported, because the NeoRacer has different hardware: upstream's Teensy board and IMU fusion nodes, Pi network tools, safety override, and the IMU, magnetometer and RealSense calibrations.

## [0.6.1] - 2026-10-26

On a fresh Jetson image the first command of `setup_ros2.sh` was an
`apt-get install`, run before any `apt-get update`, and it failed with
`Unable to fetch some archives` because the image's package lists were stale.
Seen setting up a new car (Ansh, 2026-10-26).

### Fixed
- `scripts/setup_ros2.sh` refreshes the package lists before installing the bootstrap tools, so a new car's first run no longer stops at the ROS2 Humble install.

## [0.6.0] - 2026-09-04

Adds `teleop_dashboard` to the labs setup clones. It is the seventh lab and the
first that drives the car by hand: buttons and keys in a browser instead of a
controller, with the camera, the lidar, and the encoder on the same page, so a
student can feel out a track and read the car's response before automating it.

### Added
- `webteleop` (port 8087), the seventh lab dashboard: `scripts/setup_services.sh` clones `teleop_dashboard` into `scripts/dashboards/` and runs its `setup.sh`, and `racecar service start|stop|restart|enable|disable|logs webteleop` drives it like the others. Tab completion and `racecar service status` cover it. Four pad buttons, bound to WASD and the arrow keys and pressable two at once, set a forward/back and left/right command scaled by `speed` and `angle` sliders; a command older than `cmd_timeout` drives zero, so a closed tab or a dropped link coasts to a stop. It reads `/camera/color`, `/scan`, and `/odom` and publishes `/drive`.

### Changed
- The one-at-a-time rule now names six `/drive` publishers rather than five. webteleop drives the car whenever a button is down, so wallfollow, pursuit, eps, smartfollow, linefollow, and webteleop each exclude the other five.

### Notes
- The unit and CLI name is `webteleop`, not `teleop`, because `neoracer-teleop.service` is the core stack this dashboard rides on and `racecar service start <name>` maps straight to `neoracer-<name>`. The repository keeps the `teleop_dashboard` name; the `name:repo` pair in `DASHBOARDS` is what joins the two.

## [0.5.0] - 2026-09-04

Adds `linefollow_dashboard` to the labs setup clones. It is the sixth lab and
the first driven by the camera alone: the oneshot lab's `hsv-p_tuner.py` served
as a web page, so a student tunes the color threshold, the crop band, and the PD
steering from trackbars and reads the follower's stability off a live trace
instead of the car's desktop.

### Added
- `linefollow` (port 8086), the sixth lab dashboard: `scripts/setup_services.sh` clones `linefollow_dashboard` into `scripts/dashboards/` and runs its `setup.sh`, and `racecar service start|stop|restart|enable|disable|logs linefollow` drives it like the others. Tab completion and `racecar service status` cover it. It thresholds `/camera/color` in HSV, crops a band across the floor, takes the largest contour's center as the line, and steers with a PD on its offset from the frame center; throttle is constant or bled off in proportion to the offset. It reads `/camera/color` and `/odom` and publishes `/drive`.

### Changed
- The one-at-a-time rule now names five `/drive` publishers rather than four. linefollow drives the car whenever it is up, so wallfollow, pursuit, eps, smartfollow, and linefollow each exclude the other four.
- The `idle_text` comments in `led_matrix_node`, `config/led_matrix.yaml`, and `test/test_led_matrix.py` are cut to the point each one makes. No behavior change.
- The README's unsupported-hardware paragraph names `rc.display.clear()` alongside `show_text()` as a call that works on this panel. `clear()` returns it to the idle frame; the student library added it in `racecar-neo-library`.

## [0.4.3] - 2026-08-11

Gives the dot-matrix panel's idle frame an owner. The `N` on an untouched car
was the panel firmware's power-on state, not anything the stack maintained: the
node held the port open and wrote only what arrived on `/dotmatrix/text`, so the
first `show_text()` of a session replaced `N` for good and a lab that ended on a
blank frame left the car blank until the panel was power-cycled.

### Added
- `idle_text` parameter on `led_matrix_node` (default `"N"`, set in `config/led_matrix.yaml`): the frame the panel carries when no lab is driving it. Written once the serial port is open and again in `destroy_node()` before the port closes, so a stack restart returns the display to a known state. Set it to `" "` for a blank idle panel.
- `_write()` on `led_matrix_node`, the single serial path the subscription callback and both idle writes share. It no-ops when the port is closed, so an idle write during teardown cannot raise past `destroy_node()`.
- `test/test_led_matrix.py`: nine tests over a fake serial port, covering the startup and shutdown idle writes, newline handling, a write failure mid-session, the parameter overrides, and the signal handling `main()` installs.

### Fixed
- `led_matrix_node` exits on SIGTERM instead of running to systemd's stop timeout and dying on SIGKILL. `rclpy.init` now takes `signal_handler_options=ALL`, so SIGTERM goes through rclpy's handler and breaks the executor's wait set; `main()` catches `ExternalShutdownException` alongside `KeyboardInterrupt`. Without this the shutdown idle write is unreachable in service use, since only an interactive Ctrl-C reached `destroy_node()`. A plain `signal.signal()` handler does not work here: the Python handler does not run until `rcl_wait` returns, which for an idle node is never.

### Notes
- The idle frame is restored at node startup and shutdown only; there is no timeout that reclaims the panel from a running lab. A lab that intentionally holds a blank frame, such as `ultimate-wall-follower`, keeps it. Restoring mid-session is `racecar service restart led_matrix`, or a `show_text()` from the lab itself.
- rcl rejects a valueless parameter in a params file, so `idle_text:` with nothing after it is a launch failure rather than a way to switch the idle writes off; `" "` is how to ask for a blank panel. A `-p idle_text:=` style override can still resolve to no value, and the node treats that as "leave the panel alone" instead of failing at startup.

## [0.4.2] - 2026-08-07

Adds `smartfollow_dashboard` to the labs setup clones. It is the fifth lab and
the first that composes two earlier ones: students tune wallfollow and pursuit,
then run both gains together in one controller.

### Added
- `smartfollow` (port 8085), the fifth lab dashboard: `scripts/setup_services.sh` clones `smartfollow_dashboard` into `scripts/dashboards/` and runs its `setup.sh`, and `racecar service start|stop|restart|enable|disable|logs smartfollow` drives it like the others. Tab completion and `racecar service status` cover it. It runs the wallfollow dynamic gap follower on `/scan` and the pursuit controller on `/edgetpu/inference` at once, arbitrating between them: a target seen within `target_hold` seconds gets the car, otherwise the wall follower drives. It reads `/scan`, `/odom`, `/camera/color`, and `/edgetpu/inference` and publishes `/drive`.

### Changed
- The one-at-a-time rule now names four `/drive` publishers rather than three. smartfollow drives the car whenever it is up, so wallfollow, pursuit, eps, and smartfollow each exclude the other three.

## [0.4.1] - 2026-08-07

Adds `eps_dashboard` to the labs setup clones. It follows the contract the
other three already meet, so the driver's side of it is the service name, the
port, and the entry in the clone list.

### Added
- `eps` (port 8084), the fourth lab dashboard: `scripts/setup_services.sh` clones `eps_dashboard` into `scripts/dashboards/` and runs its `setup.sh`, and `racecar service start|stop|restart|enable|disable|logs eps` drives it like the others. Tab completion and `racecar service status` cover it. A (1+1) evolution strategy tunes the gap follower's four PID coefficients from one success or fail press per episode; it reads `/scan` and `/odom` and publishes `/drive`.

### Changed
- The one-at-a-time rule now names three `/drive` publishers rather than two. eps drives the car for the length of an episode, so wallfollow, pursuit, and eps each exclude the other two.

### Fixed
- `test_flake8` and `test_pep257` exclude `scripts/dashboards/`. The linters walked the dashboard checkouts, so a car that had run setup failed the driver's suite on style in code this repository does not own; each dashboard is linted in its own repository. Present since the checkouts landed in 0.4.0, and eps would have been a fourth source of it.

## [0.4.0] - 2026-08-06

Brings the three lab dashboards onto the car as part of setup. They were
installed by hand per car, each from a `scp` of its repository, which left every
car's set of labs slightly different and none of them visible to the driver.
Setup now clones them and installs their units; `racecar service` drives them
like any other service.

### Added
- `scripts/setup_services.sh` clones `camlabel_dashboard`, `wallfollow_dashboard`, and `pursuit_dashboard` into `scripts/dashboards/` and runs each one's `setup.sh` to install its unit. Each checkout tracks its default branch, so a lab is revised without a driver release.
- `racecar service start|stop|restart|enable|disable|logs <name>` accepts `camlabel`, `wallfollow`, and `pursuit` alongside the core units, and `racecar service status` lists them under their own heading. Tab completion covers the new names.
- `_rc_enabled_units` and `_rc_unit_installed` in `racecar-tool.sh`, the enable-state and installed-state queries the service actions share.

### Removed
- `neoracer-autonomy.service` is held: setup no longer installs it, and a setup run disables and removes it from a car that has it from an earlier release. The service does not work yet, so leaving it enabled meant every car booting a unit that fails; development is paused until further notice. The unit file stays in `scripts/`, and the hold lifts by moving the name from `HELD` back into `SERVICES`. SLAM and Nav2 are unaffected, still on demand through `racecar mapping` and `racecar navigation`; the base runs from `scripts/launch_autonomy.sh` in a terminal meanwhile.
- `autonomy` drops out of the `racecar service` unit list, its tab completion, and the blanket start/stop/enable/disable set. The autonomy checks in `racecar compile` and the SLAM/Nav2 environment now look for the `launch_autonomy.sh` process rather than the unit.

### Changed
- The dashboards install disabled and are started per session. Each holds the camera or the GPU for its whole run, and wallfollow and pursuit both publish `/drive`, where a second publisher fights the mux; one at a time is the working assumption, so none of them belong on the boot path.
- `racecar service restart` with no unit named now restarts only units that are enabled, dashboards included, instead of every unit in the list. `systemctl restart` starts a stopped unit, so the old behavior would have put a disabled lab dashboard on the graph on every field update.
- `racecar update` restarts the same enabled-only set rather than a hardcoded list of five.
- `racecar service enable` and `disable` with no unit named still cover the core stack only. A dashboard is enabled by name, which keeps the opt-in explicit: `racecar service enable camlabel`.
- `racecar service start|stop|restart <name>` reports an uninstalled unit and points at `racecar service install`, rather than passing systemd's error through.
- `racecar service status` prints `not installed` for an absent unit instead of systemd's "Failed to get unit file state" string.
- The dashboard checkouts are fast-forwarded, never reset. A car's tuned `wallfollow.yaml` or `pursuit.yaml` lives in the checkout, and a checkout that cannot fast-forward is reported and left alone rather than overwritten.
- `scripts/dashboards/` is gitignored. The driver ships the wiring rather than a vendored copy, and `racecar update`'s `git reset --hard` leaves the untracked checkouts in place.
- A dashboard that fails to clone or install no longer fails the setup run: the core stack finishes and the run ends by naming what to re-run once the car has internet.

### Fixed
- `pursuit.py` exits on SIGTERM instead of blocking in `serve_forever()` until systemd's stop timeout SIGKILLs it. Fixed in `pursuit_dashboard` and carried here as the version the driver installs; camlabel and wallfollow already had it.

## [0.3.2] - 2026-08-05

Aligns the topic contract with `MITRacecarNeo/racecar_neo_ros2_driver`, the
reference platform. The student library now reads one set of topic names on
both cars, so a lab written for either runs on the other unchanged; where the
NeoRacer has no matching hardware, the API is present and says so.

### Added
- `/encoder/speed` and `/battery/voltage` (std_msgs/Float32) and `/rc/channels` (std_msgs/Float32MultiArray) from `controller`: the scalar sensor topics `rc.physics` reads on the reference platform. Same data the ESP32 already reported through `/odom`, `/battery`, and `/joy`, under the names the reference publishes. `/rc/channels` carries every FlySky channel in firmware order, normalized by the same calibration `/joy` uses; the library reads the first eight.
- `controller_lib.rc_to_channels`, the pure normalization behind `/rc/channels`, with three unit tests.
- `racecar compile [model]`: TensorRT export as one command. With no argument it reads `model_path` and `imgsz` from `config/inference.yaml`, so the engine is built at the size it will be served at; a bare filename resolves in `models/`, and the engine is placed there whatever the source path. `--imgsz=`, `--device=`, and `--no-half` override the export, `--force` rebuilds over an existing engine. Refuses to start while teleop or autonomy is running, since the builder peaks near 3 GB of the Orin's 8 GB and the stack is already holding half of it.

### Changed
- `models/yolo26n.engine` is committed and is the `model_path` default, so a fresh clone runs at TensorRT speed (about 2.4x the `.pt`) without the roughly eight-minute build. The fleet shares one configuration -- Orin SM 8.7, TensorRT 10.3.0.30, JetPack L4T R36.4.3 -- which is what makes a single engine valid on every car. It adds 8.1 MB to the repository, against a 7.7 MB `.git` before it.
- `inference_node` falls back to the `.pt` beside an `.engine` it cannot use, logging a `WARN` that names the reason, instead of exiting. A car that has drifted from the fleet configuration keeps publishing detections at the slower `.pt` latency until `racecar compile` is run there. Ultralytics defers engine deserialization to the first inference, so the failure appears during warmup rather than at load; both routes go through the same fallback.
- `inference_lib.fallback_weights` resolves that sibling path, with three unit tests.
- `inference` defaults to true in `teleop.launch.py`, so `/edgetpu/inference` is on the graph without a launch argument and the student library's `rc.vision` works out of the box. This reverses the 0.3.1 default; the GPU cost that motivated that call has not changed, so pass `inference_enable:=false` on a car that never reads detections or to free the GPU for a `racecar compile` build.
- The dashboard's YOLO inference card is no longer `optional`, since a missing detection topic now means something is wrong rather than a subsystem being off. It stays unsupervised: the watchdog does not restart it, and a car where `racecar setup ml` never ran shows it red.
- Sensor topics renamed to the reference contract: `/camera` -> `/camera/color`, `/imu` -> `/imu/fused`, `/detections` -> `/edgetpu/inference`, `/detections/image` -> `/edgetpu/inference/image`, `/led_matrix/command` -> `/dotmatrix/text`. Anything reading the old names breaks at once rather than going quietly stale; there is no aliasing period.
- `/edgetpu/inference` names an accelerator this car does not have. It is kept because the reference hardcodes it and the library subscribes to it, so a NeoRacer-specific name would cost portability for nothing.
- `publish_mag` now defaults true. `rc.physics.get_magnetic_field()` returned a hardcoded zero vector while the firmware's `m` frame went nowhere.
- `autonomy.launch.py` remaps the complementary filter's `imu/data_raw` onto the absolute `/imu/fused` rather than the relative `imu` it resolved before. The EKF still reads `imu_filter`, so `chassis_ekf_params.yaml` is untouched.
- The reference repo contradicts itself on the color stream: `docs/realsense_topics.md` and one README line say `/camera/forward`, while `edgetpu.yaml`, `realsense.launch.py`, `dashboard.py`, and `watchdog.py` all say `/camera/color`. The code is the contract.
- `models/*.pt` is committed rather than gitignored, so a fresh clone runs inference without a download. The ONNX intermediate and the `.engine` stay ignored: an engine is built against one board's GPU and TensorRT and does not load on another, so each car still builds its own with `racecar compile`.
- `config/inference.yaml` defaults to `yolo26n.pt`, which every clone has. Point it at `yolo26n.engine` per car after compiling; the engine is 2.4x faster in service but cannot be a committed default while it stays per-car.
- TensorRT validated on-car through `teleop.launch.py inference_enable:=true`: `yolo26n.engine` averages 20.9 ms on `/diagnostics` against the fp32 model's 50.1 ms under the same load, with boxes matching fp32 to within a pixel or two at slightly higher scores. Standalone at 640: inference 35.5 -> 12.7 ms, end-to-end 39.6 -> 19.5 ms (25.2 -> 51.2 fps). The 640 build took 471.6 s.
- README benchmark table re-measured on YOLO26n, replacing the YOLO11n figures, and split into idle and full-stack columns since the two differ by more than the backend does.
- Export documentation in `README.md` and `models/README.md` leads with `racecar compile` and keeps the raw `yolo export` line as the manual equivalent; both switch from `yolo11n` to `yolo26n`.

### Fixed
- `neoracer-jupyter.service` sources `setup.bash` instead of hardcoding the ROS environment, matching the dashboard and watchdog units. The hardcoded `PYTHONPATH` listed `/opt/ros/humble/lib/python3.10/site-packages` but not `/opt/ros/humble/local/lib/python3.10/dist-packages`, where `rclpy` actually is, so every notebook failed on `import rclpy` unless its kernel happened to inherit a sourced shell. Predates this release; found while testing the topic rename from a notebook.

## [0.3.1] - 2026-08-04

Puts the 0.3.0 GPU stack to work: a detection node turns camera frames into
`/detections` on the graph, so student code and downstream perception read boxes
instead of each re-running a model on the same frames.

### Added
- `inference_node`: subscribes `/camera`, publishes `vision_msgs/Detection2DArray` on `/detections`. Adapted from the MIT `racecar_neo_ros2_driver` EdgeTPU node, retargeted from pycoral/Coral to Ultralytics on the Orin's integrated GPU. Loads either a `.pt` file or a TensorRT `.engine` through the same call, decodes the camera's JPEG passthrough directly, and takes class names from the weights, so there is no separate labels file to keep in sync.
- `inference_lib.py`: frame decode, weights-path resolution, and box geometry as pure functions, with 17 unit tests in `test/test_inference.py` that need neither a ROS graph nor a GPU.
- `config/inference.yaml`, `launch/inference.launch.py`, and a `models/` drop point with the TensorRT export recipe. `racecar launch inference` runs the node on its own.
- `inference_enable` arg on `teleop.launch.py`, defaulting to false: the model holds GPU memory for the life of the stack, which is wasted on a car whose student code never reads `/detections`.
- Optional annotated overlay on `/detections/image`, JPEG-encoded like `/camera` and drawn only while something is subscribed.
- Inference health on `/diagnostics`: per-frame and averaged latency, detection counts, and frame staleness. Dashboard gains a YOLO inference card.

### Changed
- The detection subscription keeps a depth-1 best-effort queue rather than the shared sensor-data profile. Inference at ~45 ms cannot follow a 60 fps camera, and a deeper queue would hand the model progressively staler frames; dropping to the newest one keeps detections on the present. `max_rate_hz` caps the work below that, leaving GPU headroom for the rest of the stack.
- `package.xml` declares `vision_msgs` and `diagnostic_msgs`. Ultralytics and torch stay outside rosdep, which has no key for the Tegra builds `scripts/setup_ml.sh` installs.

## [0.3.0] - 2026-08-04

GPU release: the Orin's integrated GPU becomes usable from setup, with PyTorch
for training and TensorRT for deployment. Also carries the package flattening
that landed after 0.2.0.

### Added
- Setup phase 6, `scripts/setup_ml.sh`: the on-board GPU stack. Installs PyTorch 2.8.0 and torchvision 0.23.0 built for Tegra, Ultralytics, and the ONNX tooling behind `YOLO.export(format='engine')`, then verifies the TensorRT bindings JetPack already ships. Reachable on its own as `racecar setup ml`. Wheels come from the jetson-ai-lab index keyed by the CUDA version read off the running image, not from PyPI, whose aarch64 torch builds are CPU-only or target datacenter GPUs and will not drive the Orin's integrated GPU.
- CUDA toolchain block in `setup_user_env.sh`: puts `nvcc` and `trtexec` on PATH and exports `CUDA_HOME`. JetPack installs both and leaves neither reachable from a login shell.

### Changed
- numpy in the user site moves to the last 1.x release. Ultralytics floors it at 1.23 and apt ships 1.21.5; numpy 2 is excluded because ROS 2 Humble's binary extensions (`cv_bridge`, `sensor_msgs_py`) are built against the numpy 1 C ABI.
- `cv2` resolves to pip's opencv-python 4.11 rather than apt's 4.5.4, pulled in by Ultralytics' floor of 4.6. `cv_bridge` links its own OpenCV in C++ and is unaffected; the camera node's V4L2 capture path is present in the pip build.
- Flattened the package to the repository root, matching the `racecar_neo_ros2_driver` layout: `config/`, `launch/`, `resource/`, `test/`, `package.xml`, `setup.py`, and `setup.cfg` moved up out of `neoracer_ros2_driver/`, which now holds only the Python module. Reverses the multi-package nesting introduced in 0.2.0, which no longer has a second package to justify it since the lidar driver moved to a pinned fork.

### Fixed
- `colcon test` died during plugin loading on any car that had run the Jupyter phase, before collecting a test. jupyterlab pulls anyio, whose pytest plugin imports `_pytest.scope` (pytest 7+), and Jammy's apt pytest is 6.2.5. `setup_jupyter.sh` now puts a 7.x in the user site alongside the dependency that needs it, held below 8 for ament_cmake_pytest.
- `racecar launch <TAB>` completion listed nothing. It looked for launch files in the repository root while they lived one level down; flattening puts them where the completion already expected.
- Four over-length lines in `scripts/dashboard.py`. `scripts/` was outside the lint scope while the package was nested and is inside it now.

## [0.2.0] - 2026-08-03

Autonomy release: SLAM/Nav2 fused behind the mux, EKF odometry, and the lidar
driver moved out of this repo to a pinned fork. Consolidates upstream work that
shipped without changelog entries between 0.1.0 and this tag.

### Added
- Autonomy layer: osracer SLAM/Nav2 fused behind the mux, with SLAM and navigation mutually exclusive and Python-cased args for Nav2 bringup (`autonomy.launch.py`, `neoracer-autonomy.service`, `launch_autonomy.sh`).
- EKF in the autonomy base; selectable mapping backends and navigation planners.
- `twist_bridge` node: `/cmd_vel` to `/drive` bridge, relays `/odom` to `/odometry/filtered` for osracer consumers, clean shutdown under systemd SIGTERM.
- `controller` broadcasts the `odom` to `base_footprint` TF.
- `controller` publishes `/battery` from the V1.1 firmware `b` frame; dashboard gains a battery card.
- Lidar all-inf scan watchdog and remote-logger crash fix, carried by the Neobotics `Lakibeam_ROS2_Driver` fork; `docs/lidar_scan_health.md`.
- `racecar mapping` / `racecar navigation` for on-demand SLAM/Nav, plus a `racecar update` that does repo reset, full setup, and service restart in one command.
- Dashboard: live node graph view (rqt-style), autonomy monitoring, EKF and IMU filter cards.
- Setup auto-installs the student library and labs on a fresh car; labs refresh preserves student files.

### Changed
- Restructured to a multi-package layout; the Python package moved into `neoracer_ros2_driver/`.
- Camera publishes native MJPG passthrough at 60 fps (no decode/re-encode).
- Throttle unlocks the full ESC swing for speed; steering stays at 0.625.
- `mux` gained autonomy passthrough for hardware-switched (FlySky) cars.
- Networking configures the Ethernet dual-IP through NetworkManager rather than netplan, creates a DHCP autoconnect profile for the native RJ45, and defaults to the real car values (`nr_eth0`, `192.168.10.100`).
- `racecar service start/stop/restart` with no unit now acts on all four services.
- Dashboard redesigned on the Neobotics 4-colour palette (white page, blue LED, kernel type, quiet status footer, solid status colours).
- One shared lakibeam across the neoracer and osracer workspaces; osracer's lidar points at the USB-C sensor IP (`192.168.8.2`).
- Student library installs from the Neobotics fork's `main` branch.

### Fixed
- `controller` parses the V1.1 firmware state frame; `/imu` and `/odom` were silently dead.
- `controller` tolerates integer YAML values for float parameters.
- Lidar remote logger nullptr crash; sensor config push re-enabled behind a bounded readiness wait.
- Dashboard survives unreadable thermal zones (`cv*` EAGAIN killed the monitor).
- Networking setup no longer aborts the run when a Cudy port is dark.
- Setup only passes `--break-system-packages` when pip supports it.

### Removed
- The third-party `lakibeam1` driver is no longer kept in this repo (52 files, including a bundled rapidjson). `setup_workspace.sh` clones it into `src/lakibeam1` from the Neobotics fork at a pinned tag instead, and re-points a factory image's upstream clone at the fork.

## [0.1.0] - 2026-06-06

Migration of the MIT racecar_neo_ros2_driver (1/14 RACECAR Neo, Raspberry Pi 5)
to the Neoracer (1/12 scale, Jetson Orin Nano, ROS 2 Humble). Satisfies the
Neobotics student-library topic contract and keeps the fleet toolchain.

### Added
- ESP32 bridge `controller`: subscribes `/motor`; publishes `/imu`, `/odom`, and `/joy` synthesized from FlySky RC channels (parameterized RC-to-Joy mapping in `controller_lib.py`, with unit tests).
- `led_matrix` node: USB-UART passthrough to the 8x8 display on `/led_matrix/command`.
- Fleet toolchain retargeted for Jetson/Humble: 7-phase setup orchestrator, `racecar` tool, watchdog, web dashboard, systemd services, networking.
- udev rules for `/dev/osrbot_base`, `/dev/osrbot_led_matrix`, `/dev/osrbot_usb_cam`.
- Docs: `docs/architecture.md`, `docs/esp32_protocol.md`, on-car checklist.

### Changed
- Control pipeline (`gamepad` to `mux` to `throttle` to `/motor`) retained so FlySky (manual) and the student library (`/drive`, autonomy) share one arbitrated, speed-capped path; a 3-position FlySky switch selects the mode.
- Camera: single `/camera` publisher (USB webcam, JPEG-in-Image), hardened with a stable device symlink, MJPG request, and reconnect.
- LIDAR: `lakibeam1` cloned into `src/` by `setup_workspace.sh` (sibling package); default `sensorip` `192.168.8.2` (USB-C). Replaces RPLIDAR/`sllidar`.
- Dashboard health check reads Jetson thermals; services target ROS Humble (Python 3.10).

### Removed
- LSM9DS1 I2C IMU node and Pololu Maestro PWM node (folded into the ESP32 bridge).
- Rear camera, MAX7219 SPI dotmatrix node, Coral EdgeTPU node.
- Raspberry Pi-specific setup (raspi-config) and PMIC/RTC health checks.
