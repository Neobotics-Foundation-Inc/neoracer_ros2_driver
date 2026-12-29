# EPS Dashboard

Episodic Policy Search for the NeoRacer, on port 8084. The gap follower from the wallfollow dashboard is the plant; a (1+1) evolution strategy learns its four PID coefficients from one Success or Fail press per episode. Sustained success raises the speed a notch; the lab's result is the highest speed the car holds and how many attempts it took.

## Service control

Installed with the driver (`racecar service install`, which runs `scripts/setup_dashboards.sh`), stopped and disabled.
Dashboard: `http://<car-ip>:8084`.

| Command | Does |
|---|---|
| `racecar service start eps` | start now |
| `racecar service stop eps` | stop |
| `racecar service enable eps` | start at every boot |
| `racecar service logs eps` | follow the log |

One source publishes /drive at a time; see [Known conflicts on the car](#known-conflicts-on-the-car).

## Workflow

1. Students enter starting gains and speed in the Starting point card and press Set. It locks immediately; only Reset unlocks it.
2. Start run arms a mutated gain proposal and drives it. Success or Fail ends the run and is the entire training signal; Discard voids a spoiled run, Undo takes back exactly one label.
3. Success accepts the proposal and grows the mutation size sigma; failure keeps the old gains and shrinks it. confirm_runs successes in a row raise the speed; patience fails in a row back it off.
4. A pass must also keep pace: slower than the best lap at that speed times duration_slack scores as slow and is rejected. Green, gold, red dots on the staircase chart.
5. Reset archives the ledger, clears the charts, and returns gains and speed to the starting point.

## Speed control

The staircase speed is the constant throttle while the learned speed gains are zero. With nonzero speed gains, the speed times max_mps, scaled by the road actually available ahead, becomes an m/s target, and speed_kp and speed_kd bend the throttle toward it using the measured speed from /odom, so battery and surface changes are corrected. Odometry silent for half a second drops the correction and leaves the constant throttle.

## Hyperparameters

The Hyperparameters panel is sliders that apply while dragging, in three groups: learning rate, speed staircase and cost function. Hover a slider for what it does. The app keeps sigma_min under sigma_max and speed_floor under speed_max, keeps patience and confirm_runs at 1 or more, pulls the live sigma into the new range at once, and the sliders follow what it holds. Save writes the live values to the car profile's eps.yaml and Load reads it back.

## Files

eps.yaml holds the shipped learner hyperparameters, the plant settings, and the nominal gain vector that scales the search. Save and Set starting point write this car's values to the car profile, `~/.config/racecar/dashboards/eps.yaml`, which loads on top; a driver update leaves that file alone. The hyperparameters load and save through the driver's shared tuning code (`scripts/labkit.py`), as the other lab dashboards' settings do: Save rewrites the numbers in place, so the comments survive, and a value that is not a finite number, in the file or in a post, is skipped and the old value kept. Set starting point writes the nominal block itself, which the shared save does not reach.

ledger.jsonl is the session record, one row per label with the full learner state, so a restart resumes where the session left off. It lives in `dashboards/eps/` under the data root (`~/neoracer_data`), with the lock of the starting point beside it; Reset archives it there as ledger_TIMESTAMP.jsonl.

## Known conflicts on the car

One source publishes /drive at a time: the drive lease (`neoracer_ros2_driver/drive_lease.py`). This service takes the lease when it starts and holds it while it runs. Started while another source holds it, it publishes nothing and the page says "X is driving." until that source lets go. While this service runs, the mux drops a student program's commands.

- The wallfollow, pursuit, smartfollow, linefollow and webteleop dashboards all publish /drive. Starting this one from the 8080 page or with `racecar service start eps` stops the one that is running first.
- A leftover Jupyter kernel that ever created a racecar object keeps publishing /drive, and the 8080 page holds the lease for it as Program. Shut the kernel down, or restart the jupyter service to clear them.

Check with `racecar status`: the `driving` row under services names the holder, and `ros2 topic info -v /drive` lists the publishers.

## Tests

`test/test_dashboard_eps.py` in the driver; no ROS graph, lidar, or browser needed.

## Safety

The NeoRacer mux forwards /drive with no software deadman; the handset's mode switch is the physical gate: with the handset on, the ESP32 follows /drive only with the switch down. With the handset off or out of range it follows /drive too, so keep the handset on and flip the switch up to stop the car. The car drives only while an episode is RUNNING, every other phase publishes zeros, speed_max caps the staircase, and proposals are clamped to 0.5x..2x of the starting gains.
