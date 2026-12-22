# NeoRacer handbook

This handbook sets up a NeoRacer and keeps it working. Follow the pages in
order on a new car. Each step says what to run and what a pass looks like.

## Power safety {#power-safety}

- Never leave the car on battery when nobody is with it.
- Shut the Jetson down before you unplug the battery: `sudo shutdown now`.
- Unplug the battery before you fit or remove a part.

## Pages

1. [Installation](installation.md): the installer, the setup phases and the
   guided car setup.
2. [Health checks](health.md): the checks that show every part of the car
   works.
3. [Calibration](calibration.md): the lidar, the odometry, the steering and
   the vehicle dynamics.
4. [Upgrade](upgrade.md): moving a car that is set up onto a new driver
   release.

## Setup order

| Step | Task | Page |
| ---- | ---- | ---- |
| 1 | JetPack on the Jetson | [Installation](installation.md#jetpack) |
| 2 | Driver install | [Installation](installation.md#driver-install) |
| 3 | Car identity | [Installation](installation.md#identity) |
| 4 | Hardware connection check | [Installation](installation.md#hardware) |
| 5 | Access point | [Installation](installation.md#access_point) |
| 6 | Reboot | [Installation](installation.md#reboot) |
| 7 | Board firmware | [Installation](installation.md#firmware) |
| 8 | Student library | [Installation](installation.md#extras) |
| 9 | Car geometry | [Installation](installation.md#measurements) |
| 10 | Sensor calibration | [Calibration](calibration.md#sensor-calibration) |
| 11 | Hardware health check | [Health checks](health.md#health-run) |
| 12 | Car record | [Installation](installation.md#record) |
| 13 | Profile backup | [Installation](installation.md#finish) |
