# Lab dashboards

Internals of the seven lab dashboards in `scripts/dashboards/`: wallfollow
(8081), camlabel (8082), pursuit (8083), eps (8084), smartfollow (8085),
linefollow (8086) and webteleop (8087). Each one is an entry in
`config/apps.yaml`, the app registry (`docs/architecture.md`, "App registry"),
and its README describes its page and parameters. Install and use: README,
"Lab dashboards". Unit install: `scripts/setup_dashboards.sh`.

webteleop, linefollow, wallfollow and camlabel are upstream's v0.9.0
dashboards, which began as copies of the NeoRacer ones, adapted to the
NeoRacer's camera, lidar and display. pursuit, eps and smartfollow are the
NeoRacer's own; upstream retired them in 0.8.1.

## Contents

- [Shared structure](#shared-structure)
- [Tuning and logs](#tuning-and-logs)
- [Lidar convention](#lidar-convention)
- [Units](#units)
- [New app checklist](#new-app-checklist)
- [Cars set up before the move](#cars-set-up-before-the-move)
- [webteleop](#webteleop)
- [linefollow](#linefollow)
- [wallfollow](#wallfollow)
- [camlabel, pursuit, eps and smartfollow](#camlabel-pursuit-eps-and-smartfollow)
- [Tests](#tests)

## Shared structure

Each dashboard is one Python process: a ROS node plus a stdlib HTTP server,
with the whole browser side in one HTML file.

| Piece | Responsibility |
|---|---|
| `<name>.py` | The node (subscriptions, the `/drive` timer), the HTTP handler, and pure helpers the tests reach without a node |
| `<name>.html` | The page: controls, canvases, charts; polls `GET /state` |
| `<name>.yaml` | Shipped defaults for every tunable |
| `README.md` | The page, the parameters and the safety notes |

Each dashboard is an entry in `config/apps.yaml` with its `dir` and `script`;
its unit is rendered from `scripts/dashboards/neoracer-app.service.in`.

Every page loads the shared NeoRacer styles, fonts, logos, charts and theme
from `ui/`, which each server answers through `scripts/webui.py`; the links
are relative, and `webui.AppHandler.page` puts `<base href>` and `route.js`
first in the head, so a page works at `http://<car>/<name>/` through nginx and
on its own port. Each page
has the Dark and Light themes, `lost.js` covers a page whose server has
stopped with a link back to the apps page, and `battery.js` asks that
page for the battery guard's level and shows its banner while the battery is
low. Web teleop, wall follow and smart follow draw the lidar with `lidar.js`,
one top-down view with the car in the middle, nose up, rings every meter and
the wheel to zoom.

`/drive` comes from a timer, never from a browser post. In webteleop a
command older than `cmd_timeout` reads as released, so a closed tab, a
dropped link, or a page that lost focus with a key down coasts to a stop
instead of driving the last command forever.

Steering is negated on publish: the pages and controllers use the student
convention, positive right, and positive on `/drive` turns the NeoRacer left
(REP-103, verified on the car). Speed on `/drive` is capped at 1.0 in every
dashboard. In wallfollow, smartfollow, linefollow and pursuit the steering on
`/drive` is 0 while the speed slider that governs the published speed is at
0, so the servo holds still until the car is asked to move; the page's
overlay, chart and log keep the controller's own command, so a car on a
stand still shows its numbers. In webteleop, linefollow and wallfollow the
cap, the sign and that rule live in `labkit.drive_msg` (`clamp_speed`,
`MAX_SPEED`); webteleop passes `reverse=True` for its back button, the other
two pass `stopped`. Each of the six dashboards that publish `/drive`
(webteleop, linefollow, wallfollow, pursuit, smartfollow and eps) builds its
gate once with `labkit.drive_gate(<id>)` and calls its `allow(moving)` before
every publish (`neoracer_ros2_driver/drive_lease.py`). One source publishes
`/drive` at a time. The app takes the lease when it starts and holds it while
it runs. Its page says "X is driving." (`scripts/web/driving.js`) while
another source holds it. The NeoRacer mux forwards `/drive` with no software
deadman; the
handset's mode switch is the physical gate, and every shipped yaml has its
speed at 0.0. With the handset off or out of range the ESP32 follows `/drive`
too, so the handset stays on while a dashboard drives.

The handler is a `webui.AppHandler` and `main` ends in `webui.serve()`
(`scripts/webui.py`, the same for every app): HTTP/1.1 keep-alive, the
request body read before `do_POST`, a `do_POST` that starts with
`self.refuse_cross_site()` (a POST from another site's page gets 403), `/ui/`
assets, pages with `{{asset}}` and `{{home}}` filled in, a threaded server,
and a ROS spin thread that survives an error. Three threads share the state:
the ROS executor, the HTTP request threads, and the main thread in
`serve_forever`. Everything shared sits behind one `_lock`, never held
across an encode or a network write.

The page side is shared too (`scripts/web/`): the app-page section of
`neoracer.css` (`nr-frame`, `nr-lidar`, `nr-zoom`, `nr-readout`, `nr-slider`)
and the `#nr-toast` element it styles, `ui.js` (`NrUi`:
element, escape, icons, pills, canvas colors from the CSS tokens, live camera
frames, toasts), `api.js` (`NrApi`: POST JSON, and a `/state` poll with one
request in flight that stops while the tab is hidden), `tune.js`
(`NrTune.sliders`: live sliders that send at most one `POST /params` per
60 ms and follow what the app clamped) and `logs.js` (`NrLogs.mount`: the
Logs section). Web teleop, line follow, wall follow, camera label, pursuit,
smart follow and eps run on it.
A page keeps its grid columns and what only it draws. Every page also gets
the footer (`footer.js`: NeoRacer OS, the driver version, and the board's
firmware version from the home page's `/api/about` once the controller has
read it) and the home shortcut (`home.js`: the logo closes the tab, or loads
the home page) from `webui.read_page`, so no page links them. Both reach the
home page through `NrRoute.app('home', ...)`, at the address the page was
opened on.

## Tuning and logs

webteleop, linefollow, wallfollow and smartfollow take both from
`scripts/labkit.py`: each makes a `Tuning` (its tunables, a clamp function,
whole-number and file-only keys) and a `RunLog` (its CSV header) and passes
them its `_lock`; pursuit and eps make a `Tuning` the same way and keep no
run log.

Tuning loads the shipped `<name>.yaml`, then `dashboards/<name>.yaml` in the
car profile (`~/.config/racecar`, `neoracer_ros2_driver/car_profile.py`) on
top when it exists. Save writes only the profile file (seeded from the
defaults on the first save): it rewrites the numbers in place so the comments
survive, and appends any tunable the file lacks, so a file saved before a
setting existed gains it. Wall follow's `mode` is never written; it is chosen
by editing the file. The file it replaces goes to the profile's `history/`.
The shipped file stays unchanged, so a driver update keeps a car's tuning.
Slider changes become marks on the charts; a drag of one slider within 1 s is
one mark. smartfollow's `wall` and `car` blocks and eps's `nominal` block
merge key by key; smartfollow reads and writes them through `BlockTuning`, a
`Tuning` that keeps the block layout at the file and names a setting by its
block and key (`wall_speed`) in memory and on the wire. A value that reads as
NaN or infinity, in either yaml file
or in a posted form, is skipped (`limits.drop_non_finite`, inside
`Tuning.load` and `Tuning.update` on the kit, and in eps's own `/init`
handler), so the shipped or the old value stays where the clamp
would have turned it into its top.

The names are the scripts' own: webteleop's file is `dashboards/teleop.yaml`.
camlabel has no Save; its preview settings take the profile's
`dashboards/camlabel.yaml` on top in the same way.

CSV logs go to `dashboards/<name>/` under the data root (`~/neoracer_data`,
`neoracer_ros2_driver/data_root.py`) as `LogN.csv`: the header, the marks
inside the saved window as `# mark` lines, then the rows behind the live
chart. `GET /logs`, `GET /logs/<name>` and `POST /logs/save` list, send and
save them. eps keeps its ledger there too, and camlabel's dataset is
`datasets/camlabel/` under the data root.

## Lidar convention

Lab angles are 0 at the nose and positive to the car's right. A ray at raw
scan angle r points r + yaw counterclockwise from the nose, where yaw is the
lidar's mount from the car's frames (`laser_yaw_deg` in `config/frames.yaml`,
with the car profile's `params/frames.yaml` on top, where the lidar
calibration writes it), so:

```
lab_deg = -(raw_deg + laser_yaw_deg)      wrapped to -180..180
```

The NeoRacer's LakiBeam faces forward over 360 degrees at 1440 points, with
the rear 90 degrees always blank (inf): the shipped yaw is 0, the calibrated
one within a few degrees of it, and a missing value reads as 0. An object in
front reports at raw 0, one off the car's right at raw -90. Upstream's
RPLIDAR faces aft, so upstream ships 180 and defaults to it. Helpers in
`neoracer_ros2_driver/frames.py`: `laser_mount()`, `student_deg()`,
`raw_rad()` and `student_scan()`; webteleop, wallfollow, smartfollow and eps
read the yaw once at start (`LASER_YAW`), and the map viewer and the 8080 page's System Health
view (`scripts/overview.py`) read the same mount. Indices and angles come
from each message's `angle_min` and `angle_increment`, so nothing assumes a
sweep width; the blank rear rays read as open space. webteleop, wallfollow
and smartfollow read the lidar and draw it with `scripts/web/lidar.js`; eps
reads it through the same helpers and draws no scan; linefollow,
camlabel and pursuit do not read the lidar. The student library's
`LidarReal` turns its samples by the same yaw, read from the base_link to
laser transform on `/tf_static`.

## Units

`setup_dashboards.sh` reads the dashboards from the registry
(`apps.py list --where dir`) and renders one unit per entry from
`scripts/dashboards/neoracer-app.service.in`, substituting the app's name,
port, folder and script for `@NAME@`, `@PORT@`, `@DIR@` and `@SCRIPT@`, and
installs it to `/etc/systemd/system/`. The renderer checks for every token
and `Environment=HOME=` first and does not install a template that has
changed shape. A rendered unit starts through `scripts/ros_exec.sh`, which
sources ROS 2 Humble and the workspace. Like the 8080, 8088 and 8091 units, a
rendered unit names
`neoracer-data.service` in `Wants` and `After` and reads
`/run/racecar/environment`, so the data root is known when the dashboard
starts. A first install is stopped and disabled; an installed unit keeps its
enable state, and one that is running when its unit file changes is restarted
on the new file. On a car set up before the dashboards moved into the driver,
setup disables each dashboard whose old clone it moves aside, because the old
setup enabled it at boot. Upstream's discovery range line is not added.
`setup_services.sh` runs the script, so `racecar service install`,
`setup_all.sh` and `racecar update` install the dashboards with no network.
Set `RACECAR_DASHBOARDS=0` to skip them.

## New app checklist

Port numbers, unit names and the one-at-a-time rule come from the registry;
a hard-coded port or unit list is a bug.

1. Registry: an entry in `config/apps.yaml` (id, name, icon from
   `scripts/web/icons.svg`, port, group, unit `neoracer-<id>`, `exclusive`
   when it publishes `/drive`, `startable`, `needs`). A lab dashboard adds
   `dir` and `script`, and `setup_dashboards.sh` renders its unit from
   `neoracer-app.service.in`; another app ships its own unit in `scripts/`.
2. Start from 8080: a startable app's unit gets its start, stop and restart
   lines in `scripts/sudoers.d-neoracer` (`test/test_apps.py` fails until it
   does).
3. Server: `PORT = apps.port('<id>')`; the page and the handler follow the
   shared structure above, and `do_POST` starts with
   `if self.refuse_cross_site(): return` (`test/test_webui.py` checks the
   8080 page, the map viewer and every lab in the registry for the call).
4. Tests: a `test/test_dashboard_<id>.py` for the app's own logic; the
   registry tests in `test_apps.py` and the asset and page-kit tests in
   `test_webui.py` cover the rest.
5. A lab dashboard: `labkit.Tuning` and `labkit.RunLog` with the app's lock,
   `labkit.drive_msg` for every `/drive` message, and a gate built once with
   `labkit.drive_gate(<id>)`. Publish only when the gate's `allow(moving)`
   returns True. The page loads `driving.js` (`test/test_drive_lease.py` lists
   every `/drive` publisher).
6. Page: link `neoracer.css`, `theme.js`, `ui.js`, `api.js` and what it uses
   of `charts.js`, `tune.js`, `logs.js`, `lidar.js`, `lost.js` and
   `battery.js` as `/ui/<file>?v={{asset}}`; set `data-app` on `<html>`;
   lay out with `nr-main` and `nr-panel`; poll with `NrApi.poll`; draw
   canvas colors from `NrUi.token`. Keep in the page only its grid and what
   only it draws. The footer and the home shortcut arrive through
   `webui.read_page`; a page links neither.

## Cars set up before the move

Before the dashboards moved into the driver, `setup_services.sh` cloned each
one's repository to `scripts/dashboards/<repo>_dashboard/`
(`wallfollow_dashboard`, `camlabel_dashboard`, `pursuit_dashboard`,
`eps_dashboard`, `smartfollow_dashboard`, `linefollow_dashboard`,
`teleop_dashboard`), and each dashboard saved its tuning into its own yaml in
that checkout. The in-tree folders have other names, so a driver update
(`git reset --hard` in `racecar update`, or a branch switch) leaves those
checkouts and their tuning as they are; they stay gitignored and outside the
lint.

Once every unit has installed, `setup_dashboards.sh` runs
`scripts/dashboards/checkouts.py`. The units go first, so no unit is left
pointing at a checkout that has moved: when an install fails, the old
checkouts stay where they are, and the old units still run them, until the
next run. For each old checkout, `checkouts.py`:

1. Copies the values the car tuned into the car profile's
   `dashboards/<name>.yaml`, written over the new shipped defaults so new
   keys and comments come along. A tuned value is a number that differs from
   the yaml the checkout last took from its repository: the merge base with
   its upstream branch, so a commit made on the car still counts as tuning,
   or the new defaults when the checkout has no git history. A spelled-out
   wallfollow `mode` counts as its number. Text values such as topics are
   named in the output, not copied. A profile file that already exists is
   left alone, and the output says so; so is a yaml that cannot be read.
2. Moves `logs/*.csv`, and eps's `ledger*.jsonl` and `.init_set`, to
   `dashboards/<name>/` under the data root, never over a file already there.
   eps's ledger stays with the checkout when the profile already had its
   own eps.yaml, because the ledger's gains are relative to the old
   starting point.
3. Moves the checkout to `scripts/dashboards/.migrated/`.

It also moves camlabel's dataset from `~/data/camlabel/`, where the old
camlabel kept it and where the installer's erase list reaches, to
`datasets/camlabel/` under the data root, but only while the data root holds
no dataset: two datasets are never merged, because their image numbers would
collide. Nothing is deleted, a checkout that cannot be moved is left in place
and reported, and a second run finds nothing to move. The old units have the
same `neoracer-<id>` names, so the new units replace them. Setup disables
each one before its checkout moves, because the old setup enabled it at boot.

The driver does not use `scripts/dashboards/.migrated/` after the move. The
folder is kept because an old checkout can hold something the steps above do
not carry, such as a code change. Once the car profile and the data root hold
what you need, you can delete it.

## webteleop

Drive from buttons, the keyboard, or a joystick (phones and tablets, or
Joystick mode on a laptop), with the camera, the lidar, the encoder, the
IMU, the battery and the compass in view, and a text box for the dot
matrix.

```
/camera/color ─▶ _image_cb ──▶ imaging.bgr, fit_width, jpeg ─▶ _preview ─▶ GET /frame

/edgetpu/inference ─▶ _det_cb ──▶ normalize against _state['res'] ─┐
/scan ─────────────▶ _scan_cb ─▶ frames.student_scan (thin by 3) ─┤
/odom ─────────────▶ _odom_cb ────────────────────────────────────┼─▶ _state ─▶ GET /state
                                                                   │
browser buttons/keys ─▶ POST /cmd ─▶ _cmd ─┐                       │
                                            ├─▶ _actuate (15 Hz) ──┘
                            tuning ─────────┘         │
                                                      ▼
                                              /drive  AckermannDriveStamped
```

- The camera node publishes the USB camera's own JPEG frames; the NeoRacer
  has no depth stream, so upstream's depth preview is not here.
- Detections leave as fractions of the frame and are scaled in the browser to
  the drawn preview. They expire after `DET_TIMEOUT_S`, so a stale box never
  sits on a live frame. Inference is off at boot, so the overlay is empty
  until detections are turned on.
- `/imu/fused` and `/mag` are raw subscriptions that keep only the newest
  message; `_actuate` decodes them at 15 Hz into `_sense` (10 s of
  acceleration, angular velocity, and field) and the state. The
  magnetometer's axes have not been checked on a car yet, so the compass
  heading is to be confirmed.
- `/battery/state` arrives at about 0.5 Hz (`build_battery_state` in `controller.py`). The NeoRacer has no current sensor and
  publishes current as NaN; `battery_reading` turns it into None, because
  JSON cannot carry NaN and the page would stop updating.
- POST /text records text for the 8x8 dot matrix, and `_actuate` sends it on
  `/dotmatrix/text` once. The panel holds and scrolls the last text and
  restarts the scroll on every write, so `led_matrix_node` writes a text only
  when it differs from the last one written. The NeoRacer's matrix takes no
  pixels and the car has no LED strip, so upstream's pixel and LED editors
  are not here.
- Charts are drawn by the shared `/ui/charts.js`, the lidar view by the
  shared `/ui/lidar.js`.

## linefollow

Follow a colored line with the camera; HSV thresholds tuned in the page.

```
/camera/color ─▶ _image_cb ─▶ resize to process_width ─▶ HSV ─▶ inRange(low, high)
                                                                     │
                                       ┌─────────────────────────────┤
                                       ▼                             ▼
                              crop to the crop area         mask preview JPEG
                                       │                             │
                        largest contour above min_area               ▼
                                       │                        GET /frame/mask
                              its center column
                                       │
                         error = (center - width/2) / (width/2)   -1 .. +1
                                       │
                    ┌──────────────────┴───────────────────┐
                    ▼                                      ▼
        steer = angle_kp * error                 annotated color JPEG
              + angle_kd * d(error)                        │
        speed = speed - speed_kp * |error|                 ▼
                    │                           GET /frame/color
                    ▼
          _actuate (15 Hz) ─▶ /drive  AckermannDriveStamped

/odom ─▶ _odom_cb ─▶ measured speed ─▶ _state ─▶ GET /state
```

- With no contour in the crop area the last command is held, speed
  included, but never above the speed slider, so the page's Stop also stops
  a car that has lost the line. Stop also drops the held throttle, so a
  slider raised again leaves the car still until the line is back.
- The mask preview shows the whole frame, not only the crop area: a threshold can
  only be judged against everything the camera sees.
- The offset chart's axis is fixed at -1 to 1, so a small wobble looks small.

## wallfollow

Follow walls with the lidar; two controllers, chosen by `mode` in the yaml (no
switch in the page, since they read the tune panel differently).

```
                          tuning  mode: 0 static | 1 dynamic
                                    │
/scan ─▶ _scan_cb ─▶ _student_deg ──┤
                                    │
      ┌─────────────────────────────┴───────────────────────────┐
      ▼                                                         ▼
   STATIC                                                    DYNAMIC
   _mean_at(+look_angle, window)          candidate headings every SEARCH_STEP
   _mean_at(-look_angle, window)          across +/- width of the nose
      │                                              │
   error = right - left  (setpoint 0)      obstacles inflated by HALF_CLEAR
      │                                    score = clearance
      │                                          - CENTER_BIAS * |deg|
      │                                          + side_weight * deg
      │                                              │
      │                                    error = best heading
      └──────────────────────┬───────────────────────┘
                             ▼
        steer = kp * error + kd * d(error)          overlay ─▶ _state
        speed = slider, bent toward a road-shaped           │
                target by speed_kp and speed_kd             ▼
                             │                        GET /state
                             ▼
                  /drive  AckermannDriveStamped

/odom ─▶ _odom_cb ─▶ measured speed ─▶ _state
```

- Distances are capped at `lookahead`, so an open doorway reads as `lookahead`
  rather than 12 m of empty room and does not dominate the score.
- The lidar view (the shared `/ui/lidar.js`) draws the rays the controller
  used and the heading it chose as its overlay, so a wrong turn is diagnosed
  by seeing which ray it used.

## camlabel, pursuit, eps and smartfollow

- camlabel collects camera frames and labels them into a YOLO dataset under
  the data root; it only reads the camera, so it runs alongside a driving
  dashboard.
- pursuit chases the largest confident detection with PD steering and a
  throttle that brakes toward `safety_area`, and keeps its last command when
  the target is lost, never above the speed slider, so a slider at 0 stops
  the car at once. A slider at 0 also drops the held throttle, so a slider
  raised again leaves the car still until a target is seen. It runs on the
  kits as wall follow does: `labkit.Tuning` for its settings (saved in the
  profile's `dashboards/pursuit.yaml`, the same keys as before),
  `labkit.drive_msg` with `stopped` for `/drive`, `imaging.bgr` for the
  camera, and the page kit's sliders, poll and live frames on its page; the
  page keeps only the detection overlay it draws on the camera canvas. Its
  settings are all sliders and apply while dragging; Save keeps the live
  values.
- eps learns the dynamic gap follower's four gains with a (1+1) evolution
  strategy from one Success or Fail press per run; its ledger resumes a
  session after a restart. Its hyperparameters are a `labkit.Tuning`
  (sliders on the page through `/params`, Save and Load through the kit, the
  `nominal` block merged key by key in its clamp function), its `/drive` goes
  through `labkit.drive_msg` with zeros in every phase but a run, and its gap
  follower turns scan angles by the lidar yaw through `frames.raw_rad`. The
  ledger, the session history and the starting point are its own: the
  starting point writes the `nominal` block, which the kit's save does not
  reach, and locks until Reset.
- smartfollow runs wallfollow's dynamic gap follower and pursuit's car
  follower side by side, with an arbiter that hands the car to the car
  follower while a target was seen within `target_hold`.

Their READMEs have the details.

## Tests

`test/test_dashboard_teleop.py`, `test_dashboard_linefollow.py`,
`test_dashboard_wallfollow.py` (upstream's, adapted to the NeoRacer),
`test_dashboard_camlabel.py`, `test_dashboard_pursuit.py`,
`test_dashboard_eps.py` and `test_dashboard_smartfollow.py` load each module
by name through `load_dashboard` and need no ROS graph, camera, or browser.
`test/test_labkit.py` covers the kit on its own: marks, `rewrite_numbers`,
tuning load, save and update (a NaN posted or saved leaves the old value),
run logs, `clamp_speed` and `drive_msg`. The dashboard install tests in
`test/test_setup_scripts.py` run
`setup_dashboards.sh` against a temporary unit folder and `checkouts.py`
against old checkouts built in a temporary folder.
