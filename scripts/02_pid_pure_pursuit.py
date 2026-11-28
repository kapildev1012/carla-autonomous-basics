"""
Step 2: drive a car along a route with my own controllers instead of autopilot.
  * route  : chain of lane-centre waypoints from the CARLA map (2 m apart)
  * speed  : PID on (target speed - current speed) -> throttle / brake
  * steer  : Pure Pursuit on the route
Runs in synchronous mode (fixed 20 Hz) so results are repeatable, and logs a CSV.

    python3 scripts/02_pid_pure_pursuit.py --speed 30 --length 400
    python3 scripts/plot_carla_log.py results/carla_log.csv
"""
import argparse
import csv
import math
import os

import carla

from controllers import PID, PurePursuit


def build_route(world_map, start_tf, length_m, step=2.0):
    wp = world_map.get_waypoint(start_tf.location, project_to_road=True,
                                lane_type=carla.LaneType.Driving)
    route = [wp]
    while len(route) * step < length_m:
        nxt = route[-1].next(step)
        if not nxt:
            break
        route.append(nxt[0])          # always take the first branch at junctions
    return route


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--speed", type=float, default=30.0, help="target speed km/h")
    ap.add_argument("--length", type=float, default=400.0, help="route length m")
    ap.add_argument("--spawn", type=int, default=0, help="spawn point index")
    args = ap.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(10.0)
    world = client.get_world()
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    world.apply_settings(settings)

    spawn = world.get_map().get_spawn_points()[args.spawn]
    vehicle = world.spawn_actor(world.get_blueprint_library().find("vehicle.tesla.model3"), spawn)
    route = build_route(world.get_map(), spawn, args.length)
    path = [(w.transform.location.x, w.transform.location.y) for w in route]
    for w in route[::5]:                                  # draw the route in the simulator
        world.debug.draw_point(w.transform.location + carla.Location(z=0.3), 0.08,
                               carla.Color(0, 255, 0), life_time=60.0)

    pid, pp = PID(0.8, 0.1, 0.05), PurePursuit(wheelbase=2.9)
    max_steer = math.radians(70)        # Model 3 front-wheel limit used to normalise steer
    os.makedirs("results", exist_ok=True)
    log = open("results/carla_log.csv", "w", newline="")
    writer = csv.writer(log)
    writer.writerow(["t", "x", "y", "speed_kmh", "target_kmh", "cte", "steer", "throttle", "brake"])

    idx, t, dt = 0, 0.0, settings.fixed_delta_seconds
    spectator = world.get_spectator()
    try:
        while idx < len(path) - 3:
            world.tick()
            tf = vehicle.get_transform()
            vel = vehicle.get_velocity()
            speed = math.sqrt(vel.x ** 2 + vel.y ** 2)
            yaw = math.radians(tf.rotation.yaw)

            u = pid.step(args.speed / 3.6 - speed, dt)
            delta, idx, cte = pp.steer(path, tf.location.x, tf.location.y, yaw, speed, idx)
            ctrl = carla.VehicleControl(
                throttle=max(0.0, u), brake=max(0.0, -u),
                steer=max(-1.0, min(1.0, delta / max_steer)))
            vehicle.apply_control(ctrl)

            spectator.set_transform(carla.Transform(
                tf.location + carla.Location(z=30), carla.Rotation(pitch=-90)))
            writer.writerow([f"{t:.2f}", f"{tf.location.x:.2f}", f"{tf.location.y:.2f}",
                             f"{speed * 3.6:.2f}", args.speed, f"{cte:.3f}",
                             f"{ctrl.steer:.3f}", f"{ctrl.throttle:.3f}", f"{ctrl.brake:.3f}"])
            t += dt
        print(f"Route finished in {t:.1f} s, log in results/carla_log.csv")
    finally:
        log.close()
        vehicle.destroy()
        world.apply_settings(original)


if __name__ == "__main__":
    main()
