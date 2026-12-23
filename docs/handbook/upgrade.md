# Upgrade

This page moves a car that is already set up onto a new driver release.
The car profile (settings and calibration) and the data root stay as they
are.

## Before the upgrade {#upgrade-before}

1. Connect the car to a network with internet.
2. Put the car on a stand, or park it.
3. Save the car profile: `racecar profile export ~/profile-backup.tar.gz`.

## Upgrade steps {#upgrade-steps}

`racecar update` resets the driver folder to the latest release on `main`,
which discards local edits there, runs the setup phases and restarts every enabled service, then every on-demand unit
that is running. Run it from SSH or the car's console, not from a terminal
the update restarts.

```sh
racecar update          # the driver, the setup phases, the services
racecar update --labs   # the same, and the labs again from their tag
```

Then run `racecar setup car status`.

Navigation (`racecar nav`) starts once `racecar calibrate steering` has
written the steering table. Until then a loaded map localizes without Nav2.

Pass: every setup step shows `[DONE]`, and `racecar status` has no `[FAIL]`
row.

Fail: a step shows `[OPEN]` when the release added a step or changed what
it checks. Run `racecar setup car` to finish it.

## Rollback {#upgrade-back}

1. In `~/ros2_ws/src/neoracer_ros2_driver`, fetch the release tags with
   `git fetch --tags`, then check out the previous release:
   `git checkout vX.Y.Z`.
2. Run `racecar build`.
3. Reboot the car: `sudo reboot`.
4. If a setting is lost, restore the profile:
   `racecar profile import ~/profile-backup.tar.gz`.
