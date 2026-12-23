# Pure Pursuit Dashboard

Target-following as a service for the NeoRacer, on port 8083. The car chases whatever the driver's YOLO inference node detects: PD steering on the target's horizontal offset, throttle that brakes as the target's bounding box grows toward a stop size.

## Contents

- [Service control](#service-control)
- [Detection and control](#detection-and-control)
- [Tuning](#tuning)
- [Known conflicts on the car](#known-conflicts-on-the-car)
- [Tests](#tests)
- [Safety](#safety)

## Service control

Installed with the driver (`racecar service install`, which runs `scripts/setup_dashboards.sh`), stopped and disabled.
Dashboard: `http://<car-ip>:8083`.

| Command | Does |
|---|---|
| `racecar service start pursuit` | start now |
| `racecar service stop pursuit` | stop |
| `racecar service enable pursuit` | start at every boot |
| `racecar service logs pursuit` | follow the log |

Saved tuning goes to the car profile, `~/.config/racecar/dashboards/pursuit.yaml`, which loads on top of the shipped `pursuit.yaml`. The shipped file keeps the defaults, so a driver update keeps the car's tuning.

## Detection and control

Detections come from the driver inference node (vision_msgs/Detection2DArray on /edgetpu/inference). The inference node is off at boot, so turn detections on before starting pursuit; with it off, the camera view shows no boxes and the car never moves. Detections below score_threshold are dropped, the best-scoring max_detections remain as candidates, and the largest box is the target. The model being served and the camera frame rate show in the summary; the model is whatever model_path the driver's inference.yaml points to, with the car profile's `params/inference.yaml` on top.

If no object is found the car KEEPS THE LAST ACTUATED COMMAND, speed and angle both, republished continuously. It does not stop on its own except by the safety_area brake. The held throttle never exceeds the speed slider, so the slider at zero stops the car at once, target or not, and holds the steering at 0 while the page still shows the controller's own angle. The slider at zero also drops the held throttle, so a slider raised again leaves the car still until a target is seen. The handset's mode switch is the physical gate.

## Tuning

All on the dashboard, live, as sliders that apply while dragging: speed (throttle cap), speed_kp (stopping gain), safety_area (bbox area fraction where the car fully stops; the yellow dashed outline on the camera view is this size), angle_kp, angle_kd, score_threshold, max_detections. Save writes the values the car is running to the car profile's pursuit.yaml; Reset and Load re-read it. The settings code, the `/drive` message and the camera decode are the driver's shared ones (`scripts/labkit.py`, `neoracer_ros2_driver/imaging.py`), the same as the wall follow dashboard uses.

## Known conflicts on the car

One source publishes /drive at a time: the drive lease (`neoracer_ros2_driver/drive_lease.py`). This service takes the lease when it starts and holds it while it runs. Started while another source holds it, it publishes nothing and the page says "X is driving." until that source lets go. While this service runs, the mux drops a student program's commands.

- The wallfollow, eps, smartfollow, linefollow and webteleop dashboards all publish /drive. Starting this one from the 8080 page or with `racecar service start pursuit` stops the one that is running first.
- A leftover Jupyter kernel that ever created a racecar object keeps publishing /drive, and the 8080 page holds the lease for it as Program. Shut the kernel down, or restart the jupyter service to clear them.

Check with `racecar status`: the `driving` row under services names the holder, and `ros2 topic info -v /drive` lists the publishers.

## Tests

`test/test_dashboard_pursuit.py` in the driver; no ROS graph, camera, or browser needed.

## Safety

The NeoRacer mux forwards /drive with no software deadman; the handset's mode switch is the physical gate: with the handset on, the ESP32 follows /drive only with the switch down. With the handset off or out of range it follows /drive too, so keep the handset on and flip the switch up to stop the car. The shipped yaml has speed 0.0, so the car cannot drive until the slider is raised. Speed is hard capped at 1.0. Remember the keep-last rule: a car that loses its target mid-turn keeps turning until the switch is flipped or the box reappears.
