# Health checks

These checks show that every part of the car works. Run them on a new car
after the installation, and whenever the car behaves oddly.

## Contents

- [Status check](#status-check)
- [Parked checks](#parked-checks)
- [Health run](#health-run)
- [Loose contact checks](#loose-contact-checks)
- [Reports](#reports)

## Status check {#status-check}

`racecar status` takes one reading of every part and prints a row each.

```sh
racecar status            # every section, with a sampling window for the topics
racecar status --quick    # every section but the topic sampling
```

Each row starts with a mark:

| Mark | Meaning |
| ---- | ------- |
| `[ OK ]` | The part works. |
| `[WARN]` | The part works, with a problem to look at. The detail names it. |
| `[FAIL]` | The part does not work. The detail names the fix. |

Pass: no `[FAIL]` row.

Fail: follow the detail on the row.

## Parked checks {#parked-checks}

`racecar check` tests that the car is fit to map and drive, with the car
still. It takes about 5 seconds. Teleop must be running.

1. Put the car on a stand or on a flat floor.
2. Keep your hands off the car.
3. Run `racecar check`.

```sh
racecar check              # calibration, IMU, odometry, lidar, rates, teleop, battery
racecar check --all        # the same, then the power, link and drive checks
racecar check imu lidar    # only the named checks
```

The Checks page of the Car Profile app runs the same checks, each alone or
with Run all, and the shake and poke checks with their own buttons.

Pass: `RESULT OK`, or `WARN` with something to look at.

Fail: each row that is not OK names its repair. A missing calibration is a
step on the [Calibration](calibration.md#sensor-calibration) page. The IMU
and odometry rows read the drive board, which no step on the Jetson
calibrates: a row that is not OK asks for a still car and another run, and
a steady gravity error points at the board's IMU.

## Health run {#health-run}

`racecar health` tests the Jetson's power and the link to the drive board
for 30 seconds each, then the data drive. Teleop must be running.

1. Put the car on a stand so all four wheels are off the ground.
2. Connect a charged battery.
3. Run `racecar health`.
4. Leave the car still until it finishes.

```sh
racecar health          # power, link, then nvme
racecar health power    # the Jetson's input rail, throttling, the battery
racecar health link     # the serial link to the drive board
racecar health nvme     # the data drive
```

| Check | Fails when | Fix |
| ----- | ---------- | --- |
| `power` | the input rail drops under 4.75 V, an over-current event happens during the run, or the battery is under 10.95 V | Charge the battery. Check the Jetson's power lead. |
| `link` | no link report, a gap over 50 ms, a parse failure or a reconnect during the sample | Check the USB lead between the Jetson and the drive board with the car shut down. Never unplug it under power. |
| `nvme` | no drive, a write that does not read back, or a drive error in the kernel log | Check the drive's seating with the car shut down. |

Pass: the run ends with `OK`. A `WARN` row is a pass with something to look
at.

## Loose contact checks {#loose-contact-checks}

`shake` and `poke` look for a loose contact. Each asks for one movement at a
time. Press Enter to start each movement. Keep the car still for the first
5 seconds.

Shake:

1. Hold the car in your hands with the wheels off the ground.
2. Run `racecar health shake`.
3. Shake the car along each axis when the step asks: left and right,
   forward and back, up and down.
4. Tap the top tray when the step asks.

Poke:

1. Put the car on a stand.
2. Run `racecar health poke`.
3. Press and wiggle each connector the step names, one at a time. Press
   only, never pull, the drive board's USB lead and the battery plug.

Pass: no step reports a fault.

Fail: the step names the fault and the connector or part. Reseat that
connector with the car shut down and run the check again.

## Reports {#reports}

Each run saves a report to `health/<time>/` under the data root
(`~/neoracer_data`): `report.md` to read, `report.json` for tools, and
`samples.csv` with every input rail reading.
