# Calibration

The calibration steps measure the lidar yaw, the odometry scales, the
steering trim and, for the simulator, the vehicle dynamics. The results
live in the car profile under `~/.config/racecar`, so a driver update keeps
them.

## Contents

- [Sensor calibration](#sensor-calibration)
- [Calibration check](#calibration-check)
- [Steering trim](#steering-trim)
- [Vehicle dynamics](#vehicle-dynamics)

## Sensor calibration {#sensor-calibration}

`racecar calibrate` runs the steps in order: the lidar yaw, the odometry,
then the steering. Each step says how to place the car. Teleop must be
running.

```sh
racecar calibrate           # the guided session: lidar, odom, steering
racecar calibrate status    # what is calibrated, when, and the values
racecar calibrate lidar     # one step by name
```

The Calibration page of the Car Profile app
(`http://<car>/profile/calibration`) runs one step at a time from a
browser. Pick a step's tile, then follow the panel at the top of the page.
A tile turns green when its calibration is done and its check passed. A
result that fails its check is not saved, and the panel turns red. The
lidar, steering and dynamics steps drive the car from the page as they do
from a terminal: flip the handset's mode switch DOWN (autonomy) to let the
car drive when the panel asks. Flip it UP (manual) to stop it.

| Step | Measures | Place |
| ---- | -------- | ----- |
| `lidar` | the lidar yaw against the direction of travel; the car drives forward for 2.5 seconds at 0.5 m/s and back | a clear straight path of about 2 meters with walls or furniture nearby |
| `odom` | the gyro yaw scale from three circles and the speed scale from a straight run, both against the lidar | a clear area for the circles, then at least 2 m of straight run toward a wall 3 to 5 m away |
| `steering` | the drift at steering 0 against the lidar, written to the drive board as its trim | a clear area of about 3 by 3 meters |

You drive the odometry runs with the handset, mode switch up (manual). The
lidar and steering steps drive the car by themselves. Start with the mode
switch up and flip it down when the step asks. Flip it up to stop. Turning
the handset off does not stop the car.

Pass: `racecar calibrate status` shows each step as calibrated with its
date.

## Calibration check {#calibration-check}

`racecar calibrate check` runs each step's check against the live sensors
and reports without writing. The lidar and steering checks drive the car
as their steps do. Start with the mode switch up, flip it down when the
check asks, and flip it up to stop.

```sh
racecar calibrate check          # every step with a check
racecar calibrate check odom     # one step
```

Pass: every check passes.

Fail: run the failing step again.

## Steering trim {#steering-trim}

The steering step writes the trim into the drive board's firmware, where it
also trims manual driving. The car profile's `params/steering.yaml` keeps a
copy. `racecar calibrate status` shows the board's trim beside that copy, so
a new board shows as a difference. Run the steering step again after a
board swap.

## Vehicle dynamics {#vehicle-dynamics}

`racecar calibrate dynamics` runs only when named. It drives nine runs,
straight, in reverse and in full-lock circles, and writes the values the
simulator reads to `params/dynamics.yaml`. It needs a clear straight path of
about 5 meters and a clear area of about 3 by 3 meters, with 5 meters clear
behind the car for the reverse runs. The car drives itself on every run.
Each run starts about 5 seconds after the mode switch goes from up to down.
Flip it up to stop.
