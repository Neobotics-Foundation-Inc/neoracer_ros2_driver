# Installation

This page takes a NeoRacer from a flashed Jetson to a finished car profile.
A factory car arrives with JetPack and the driver on it. On such a car,
start at [Guided car setup](#car-setup).

## Contents

- [JetPack](#jetpack)
- [Driver install](#driver-install)
- [Setup phases](#setup-phases)
- [Guided car setup](#car-setup)

## JetPack {#jetpack}

The car runs JetPack 6.x (Ubuntu 22.04, ROS 2 Humble) on a Jetson Orin
Nano. The `racecar` user is fixed: the shell tool, the device groups and
the services name it.

1. Flash JetPack 6.2 as Seeed's
   [reComputer J4012 flashing guide](https://wiki.seeedstudio.com/reComputer_J4012_Flash_Jetpack/)
   shows.
2. In the first-boot wizard, set the username to `racecar`.
3. Set the hostname to `neoracer`.
4. Set a password.
5. Connect the car to a network with internet.

## Driver install {#driver-install}

The installer puts the driver and everything it needs on a car from a
clean slate. It erases `~/ros2_ws` and `~/logs`. It keeps `~/neoracer_data`
and the car profile in `~/.config/racecar`. It asks whether `~/jupyter_ws`
is kept. The run takes 30 to 60 minutes on wall power.

Open a terminal on the car and run:

```sh
cd ~
git clone https://github.com/Neobotics-Foundation-Inc/neoracer-installer.git
bash neoracer-installer/scripts/install.sh
```

1. Enter the password once when asked.
2. Choose 1 to keep `~/jupyter_ws`, or 2 to move it to a dated backup
   folder and install the newest labs.
3. Type `yes` to confirm the erase.
4. Reboot when the script says so: `sudo reboot`.

A car that already runs the driver takes a new release with
`racecar update` instead; see [Upgrade](upgrade.md).

Pass: after the reboot, `racecar status --quick` has no `[FAIL]` row and
`http://neoracer.local/` opens the home page.

## Setup phases {#setup-phases}

The installer and `racecar update` run `scripts/setup_all.sh`, nine phases
under `scripts/`:

| Phase | Script | Installs |
| ----- | ------ | -------- |
| 1 | `setup_ros2.sh` | the ROS 2 Humble packages |
| 2 | `setup_dev_tools.sh` | build tools, Python hardware libraries, the terminal app's tools |
| 3 | `setup_user_env.sh` | device groups, the `racecar` shell tool in `.bashrc` |
| 4 | `setup_udev.sh` | the udev rules for the car's devices |
| 5 | `setup_workspace.sh` | the lidar driver and the workspace build |
| 6 | `setup_ml.sh` | the GPU stack for object detection |
| 7 | `setup_jupyter.sh` | JupyterLab, the student library and the labs |
| 8 | `setup_services.sh` | the systemd units and the sudoers drop-in |
| 9 | `setup_web.sh` | nginx on port 80, every app at `http://<car>/<name>/` |

A failed phase stops the run and prints the command that resumes there:
`bash scripts/setup_all.sh --from N`. A phase runs on its own too:
`racecar setup services` installs the units again, and `racecar setup web`
writes the web site again after an app is added.

## Guided car setup {#car-setup}

`racecar setup car` takes the car the rest of the way. It shows a
checklist, then runs the next open step. Run it in a terminal on the car.

The Setup page of the Car Profile app (`http://<car>/profile/setup`) runs
the same steps from a browser. Tap a tile to run a step or fill in its
answers. When the student library step asks for the password, type the
car's password in the box that opens. The page sends it to the car over
plain HTTP on the car's own network, as the Terminal app's login does. One
step runs at a time, from the page or the terminal.

```sh
racecar setup car             # the checklist, then the next open step
racecar setup car status      # the checklist only
racecar setup car STEP        # run one step again
racecar setup car done STEP   # mark a step done by hand
```

Every step checks the car first, so a step already done shows `[DONE]`.
Stop at any point and run `racecar setup car` again later to continue.
The 8080 home page shows how many steps are open, with a link to the Setup
page. Every app works while steps are open.

### Car identity {#identity}

The step asks the car name and an optional nickname. The pages show the
nickname beside the hostname. The step does not change the hostname.

Pass: the checklist shows the name.

### Hardware connection check {#hardware}

The step checks that every device on the devices rows of `racecar status`
answers.

Pass: no device is missing.

Fail: the detail names each missing device. Shut the car down, check the
cable of each missing part, and run the step again. Do not unplug the drive
board's USB lead under power.

### Access point {#access_point}

The step checks that the car's access point, the connection `neoracer-ap`,
is up. The access point is optional. `racecar setup networking` sets it up.
`racecar setup car done access_point` closes the step without one.

Pass: the connection is up, or the step is marked done.

### Reboot {#reboot}

Nothing on the NeoRacer waits for a reboot after the one that ends the
install, so the step reads done.

### Board firmware {#firmware}

The step reads the drive board's firmware version from the controller
(`/controller/firmware`). The driver never flashes the board.

Pass: the detail shows the version.

Fail: the controller has not read a version. Check that teleop runs with
`racecar service status`, then run the step again.

### Student library {#extras}

The step installs the student library and the labs if they are missing
(`racecar library install`). It needs the internet and may ask for the
password; on the Setup page, type it in the box that opens.

Pass: the library is installed.

### Car geometry {#measurements}

The step shows the stock positions of the lidar, the camera and the IMU.
Keep them for a car built to the stock design. If your car differs, enter
your own measurements in millimeters. They go to the car profile's
`params/frames.yaml`.

Pass: you kept the stock values or entered your own.

### Sensor calibration {#calibration}

The step runs `racecar calibrate`, then `racecar calibrate check`. Follow
the [sensor calibration](calibration.md#sensor-calibration) section of the
calibration page.

Pass: every required calibration is stored.

### Hardware health check {#health}

The step runs `racecar health`. See [Health run](health.md#health-run).

Pass: the last report passed.

### Car record {#record}

The step asks for the labels of the car's parts: the drive board, the
motor, the steering servo, the battery, the lidar, the camera, the display,
the handset and the computer. The stock parts are the defaults. Press Enter
to keep a default. The motor and the servo may stay empty.

Pass: every other field is filled.

### Profile backup {#finish}

The step saves the car profile to the data root and prints
`racecar status --quick`. Keep this backup. `racecar profile import FILE` restores
it on a new install.

Pass: the backup file exists.
