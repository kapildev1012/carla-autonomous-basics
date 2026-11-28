# CARLA Autonomous Driving Basics

A first set of experiments in the [CARLA](https://carla.org) simulator (0.9.15):
spawning a car, reading a camera, and then driving it with my own controllers.

| Script | What it does |
|---|---|
| `scripts/01_spawn_and_camera.py` | Spawn a Tesla Model 3 on autopilot, attach a bonnet RGB camera, save frames, follow it with the spectator |
| `scripts/02_pid_pure_pursuit.py` | Build a 2 m waypoint route from the map, drive it with **PID speed control** + **Pure Pursuit steering** in synchronous mode (20 Hz), log a CSV |
| `scripts/controllers.py` | The PID (with anti-windup) and Pure Pursuit controllers — no CARLA dependency |
| `scripts/bicycle_test.py` | Tests the same controllers on a kinematic bicycle model, so they can be tuned without the simulator |
| `scripts/plot_carla_log.py` | Plots speed and cross-track error from a CARLA run |

## Offline controller check (kinematic bicycle model)

![bicycle](results/bicycle_test.png)

Starting 2 m off the path, the car settles onto it in about 3 s, holds 30 km/h,
and keeps the RMS cross-track error around 0.08 m. The spike near t = 10 s is a
small kink in the test path where the bend joins the S-curve.

## Run in CARLA

```bash
# terminal 1
./CarlaUE4.sh -quality-level=Low
# terminal 2
bash install.sh   # pip packages + downloads CARLA 0.9.15
python3 scripts/01_spawn_and_camera.py --frames 200
python3 scripts/02_pid_pure_pursuit.py --speed 30 --length 400
python3 scripts/plot_carla_log.py results/carla_log.csv
```

## Next steps
* Replace Pure Pursuit with Stanley or an MPC lateral controller and compare the error.
* Add a second car and an adaptive-cruise (distance-keeping) controller — a 2-vehicle platoon.
* Use the camera frames for lane detection with OpenCV.

Author: Kapil Dev
