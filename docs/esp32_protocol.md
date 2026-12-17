# ESP32 (OSRbot) serial protocol

The Seeed OSRbot ESP32 (`/dev/osrbot_base`) is a native USB-CDC device, so the
serial baud rate is irrelevant - data streams regardless of the configured baud.
The `controller` node owns the link; the parsing/mapping lives in
`neoracer_ros2_driver/controller_lib.py` (pure, unit-tested) and the node wiring
in `controller.py`.

## Inbound (ESP32 -> host), newline-terminated ASCII

The cars run firmware `NEORACER_V1.2` (protocol 1.1, the same line formats as
V1.1). It streams one combined state frame; older firmware streamed IMU and
odometry as separate lines. The driver parses both.

| Prefix | Format | Meaning | Published as |
|--------|--------|---------|--------------|
| `s` | `s px py pz vx vy vz yaw qx qy qz qw ax ay az gx gy gz` | state @ ~200 Hz: odometry + IMU in one frame (V1.1) | `/odom` + `/imu/fused` + `/encoder/speed` + `/odom/integrated` |
| `b` | `b volts` | battery voltage @ ~0.5 Hz (V1.1) | `/battery/state` (sensor_msgs/BatteryState: voltage, 3S charge fraction, current NaN) + `/battery/voltage` |
| `i` | `i qx qy qz qw ax ay az gx gy gz` | IMU: quaternion, accel (m/s^2), gyro (rad/s) (legacy, pre-V1.1) | `/imu/fused` (sensor_msgs/Imu) |
| `o` | `o px py pz vx vy vz yaw` | odometry: position (m), velocity (m/s), yaw (rad) (legacy, pre-V1.1) | `/odom` (nav_msgs/Odometry) + `/encoder/speed` |
| `r` | `r c1 c2 ... c10` | FlySky RC channels @ ~10 Hz, raw SBUS counts 0 to 2047 (`-1` on every channel = firmware failsafe) | `/joy` (sensor_msgs/Joy) + `/rc/channels` + `/rc/link` (std_msgs/Bool, true while every channel is an SBUS count, false while the firmware sends `-1`) |
| `m` | `m x y z` | magnetometer (Gauss) | `/mag` (sensor_msgs/MagneticField) |

The firmware also emits admin chatter (`FW...`, `DIAG...`, `LINK...`, `link`
acks, `OK`, `ERROR`); the driver ignores it, apart from the `FW_VERSION:` reply
to `fw version` (below), which is a board reply. Any other unknown prefix is
logged once per tag and counted in the controller's link report on
`/diagnostics` (`unknown_lines`). If you see "firmware protocol may be newer
than this driver", the firmware grew a frame this parser does not know yet. A
known prefix with the wrong field count, or a field that is not a number,
counts as a parse failure (`parse_failures`).

Example lines (captured live):
```
s 0.0000 0.0000 0.0000 0.0000 0.0000 0.0000 0.0095 -0.0033 0.0020 0.0048 1.0000 -0.0418 -0.0636 9.9448 -0.0007 -0.0008 -0.0047
b 10.83
m 0.9402 0.0672 -1.2045
r -1 -1 -1 -1 -1 -1 -1 -1 -1 -1        # firmware failsafe -> all channels -1
```

## Outbound (host -> ESP32)

```
v <speed_mps> <steering_deg>\n
```
Sent from `controller.motor_callback`, mapped from the normalized `/motor`
command, where a NaN or infinite field reads as 0 first (`limits.finite`):
`speed_mps = clamp(speed,-1,1) * max_speed_mps`, `steering_deg =
clamp(steering_angle,-1,1) * max_steering_angle_deg + steering_trim_deg`.

The firmware does not hand the car back to the transmitter when `v` lines stop.
If no `v` line arrives for 500 ms, it sets the target speed to 0 and centres the
steering, and the car coasts to a stop. The handset's mode switch alone
selects who drives (radio Ch7, SBUS index 6):

- **Switch up, or the middle position** (a count below 1500): manual. The ESP32
  drives from the sticks and ignores every `v` line.
- **Switch down** (1500 or more): autonomy. The ESP32 follows the `v` lines.
- **Handset off or out of range with the switch up**: after about 200 ms without
  SBUS frames, or on receiver failsafe, the ESP32 hands the car to the `v` lines,
  and the `r` line reads `-1` on every channel.
- **Handset off or out of range with the switch down**: the loss is not detected.
  The dev car's receiver stops sending frames when the handset is off, and with
  the switch down the firmware does not check for missing frames. The `r` line
  repeats the last values, `/rc/link` stays true, and the ESP32 keeps following
  `v` lines. A receiver that sends a failsafe frame instead gives `-1` on every
  channel.
- **Handset back on**: for about 2.5 s every channel reads 1023, which counts as
  manual, and then the live values return.

## Board commands: the steering trim

The board keeps a steering trim in degrees (positive steers left) and adds it
to every steering pulse, from the `v` lines and from the handset. It is saved
on the board, so it survives a power cycle but not a full flash.

| Command | Reply |
|---|---|
| `trim get` | `TRIM: -1.00deg center_pwm=1483us range=-5.0..5.0deg` |
| `trim set <deg>` | `OK: steering trim=-1.50deg save queued`, or `ERROR: ...` when the number does not parse or the save queue is full (the trim is then active but not saved) |

The controller sends these lines between `v` lines and reads the replies; it
does not publish them. `board.steering_trim_deg` on `controller_node` shows the
board's trim:

- The controller sends these commands only when the car is still: the
  `/motor` speed has been 0 for at least 1 s. While it waits for a reply it
  sends no `v` lines, and `trim set` moves the steering to the new centre at
  once.
- At start the controller sends `trim get` every 2 s, up to five times, and
  sets the parameter from the reply. An attempt while the car drives waits
  for the next one and is not counted. Until the board answers, or when it
  never answers, the parameter is NaN and cannot be set.
- Setting it (`ros2 param set /controller_node board.steering_trim_deg -1.5`,
  or `racecar calibrate steering`) sends `trim set`, then `trim get`, and the
  change is accepted only when the board answers OK and reads the new value
  back to two decimals. Each reply is awaited for 0.3 s. A change while the
  car drives is rejected before anything is sent.
- A value that is not a finite number of degrees inside the board's range is
  rejected before anything is sent: the firmware clamps the range but saves
  NaN as it is.
- When a write is rejected after the board changed, the controller sets the
  old trim back. If that fails too, the controller reads the board's trim
  again, as at start, and the trim cannot be set until it has.
- A board that holds NaN (full lock) shows NaN, and the controller log says
  so. Setting a finite trim replaces it; NaN is never sent back.

The driver's own `steering_trim_deg` stays 0; a car that had one gets it folded
into the board's trim by `racecar calibrate steering`.

## Board commands: the firmware version

| Command | Reply |
|---|---|
| `fw version` | `FW_VERSION: ProjectVer=NEORACER_V1.2-20260714-gab06ac4, Proto=1.1` |

`ProjectVer` names the firmware build and `Proto` the version of the line
protocol above. The controller sends `fw version` once after the port opens
and again after each reopen, on the start schedule of `trim get` and under
the same stillness rule: the version is asked once the trim read is over, on
the same tick, with its own five attempts 2 s apart. It latches the text
after the prefix on `/controller/firmware` (`std_msgs/String`, latched, so a
reader that starts later gets it): `ProjectVer=..., Proto=...`. The link
report on `/diagnostics` carries the two values as `firmware` and `protocol`,
empty until the board answers. A board that does not answer is logged once,
and nothing else changes. The topic carries nothing until the board answers;
there is no placeholder value. No version is hard-coded, so an older board
shows what it answers, or nothing. The driver sends no other `fw` line.

## IMU axes

`/imu/fused` and `/mag` are published in REP-103 body axes: x forward, y left,
z up. The controller applies `out[i] = sign[i] * in[order[i]]` to the
firmware's accel, gyro and magnetometer values, with the
`imu.accel_gyro_axis_order` / `_sign` and `imu.mag_axis_order` / `_sign`
parameters in `config/controller.yaml`. The shipped values are the identity:
the firmware's axes are already REP-103 on the NeoRacer. Read on the dev car
on 2026-11-12, `/imu/fused`:

| Pose | accel x | accel y | accel z | Expected |
|---|---|---|---|---|
| Level, still | -0.03 | -0.06 | +10.00 | z up, about +9.81 |
| Nose down, about 27 deg | -4.50 | -0.01 | +8.97 | x negative |
| Left side down | -0.84 | -4.92 | +8.36 | y negative |
| Turning left, seen from above | | | | gyro z positive: read up to +0.45 rad/s |

Gravity reads 9.7 to 10.0 m/s^2 across these poses, about 2 percent above
9.81 when level; no accelerometer scale is applied. The magnetometer's axes
have not been checked yet. A board mounted another way is fixed in the car
profile with no code change for `/imu/fused` and `/mag`; the firmware's
`/odom` yaw stays in the board's own axes. A non-identity accel/gyro remap marks the
firmware's orientation unknown (`orientation_covariance[0] = -1`), because the
firmware fuses it in the board's own axes.

## Integrated odometry

The controller publishes `/odom/integrated` (nav_msgs/Odometry) at 50 Hz from
the `s` frame, with the parameters in `config/odom.yaml`. Per-car values go in
the car profile, `params/odom.yaml`. `odometry.source` picks the pose:

- `firmware` (the default): the frame's own `px`, `py` and `yaw`, which the
  ESP32 integrates on board, scales with `odom scale set` and bias-corrects
  when the car is stopped. The twist carries `vx` and the `/imu/fused` yaw rate.
- `integrated`: `odometry.py` integrates `vx` (times `odometry.speed_scale`)
  and the `/imu/fused` gyro z (times `odometry.yaw_rate_sign` and
  `odometry.yaw_rate_scale`), with a gyro bias estimate while the wheels are
  stopped and an optional turn correction (`odometry.turn_gain`, with the
  spec's 287.64 mm wheelbase). `vx` already carries the firmware's
  `odom scale set` factor. The integrator drops and counts a sample whose
  speed, yaw rate or time is not a finite number and keeps the pose and the
  clock; the controller logs a warning with the count, at most one every 5 s.

Both sources stamp the message with the `/imu/fused` stamp of the frame. The
controller also publishes this topic's `odom -> base_link` transform with the
same stamp (`odometry.publish_tf: true`), which slam_toolbox and AMCL in the
autonomy launch read. The older transform from `/odom` (`publish_tf` in
`config/controller.yaml`) stays off, so `base_link` has one parent. Firmware
`/odom` is unchanged.
Older firmware that sends separate `i` and `o` frames gets no
`/odom/integrated`; the controller logs that once.

A bad `odometry.source`, `odometry.yaw_rate_axis`, `odometry.publish_rate_hz`,
`odometry.stale_input_sec`, `odometry.bias_tau_sec` or `odometry.zero_hold_sec`
is logged as an error and replaced by its default. Upstream's node stops
instead, but this node also carries the drive commands. A value of the wrong
type, for example 2.0 for the axis, still stops the node at startup. If
`publish_tf` in `controller.yaml` and `odometry.publish_tf` are both on, only
`/odom/integrated` writes `odom -> base_link`, and the controller logs a
warning. The `/imu/fused` gyro is already bias-corrected by the ESP32; the
stopped-car estimate removes what is left.

## FlySky RC -> `/joy` mapping

The 10 `r` channels are converted to a Joy message that satisfies three
consumers at once - `gamepad_node` (reads `axes[1]`/`axes[3]`), `mux_node`
(reads `buttons[4]`/`buttons[5]`, treats `axes[2,5]` as resting at +1.0), and the
student controller API (Xbox-style layout). Everything is parameterized in
`config/controller.yaml`:

- `rc_min/center/max` (240/1023/1807, raw SBUS counts measured on the dev car's
  handset, the FlySky model every NeoRacer ships with) + `rc_deadband` calibrate each channel to `[-1, 1]`; a reading below
  `rc_failsafe_below` (0, so only the firmware's `-1`) -> neutral. Switches read
  240, 1023 or 1807, so `-1.0`, `0.0` or `1.0` on `/rc/channels`.
- `throttle_channel` (2) -> `axes[1]`, forward +1. `steering_channel` (0) ->
  `axes[3]` with `steering_sign` -1, so stick left reads +1 as on a ROS gamepad.
  The student library negates `axes[3]` for its x, so right reads +1 there.
  `/rc/channels` keeps the handset's own direction: stick right reads +1.
- `mode_channel` (6, the mode switch) follows the firmware's two states: switch
  up or middle -> manual (`buttons[4]`), switch down -> autonomy (`buttons[5]`).
  The mux runs with `autonomy_passthrough` on, so these buttons do not gate
  driving; the firmware does.

The channel indices above are the NeoRacer handset's, checked on the dev car. A
car with a different handset sets its own `*_channel` values in the car profile,
`params/controller.yaml`: start the controller, run `ros2 topic echo /joy` while
moving each stick and switch, and adjust until throttle, steering and the mode
switch land on the right axes and buttons.
