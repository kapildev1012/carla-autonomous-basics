"""
Step 1: connect to CARLA, spawn a car on autopilot, attach an RGB camera and
save frames to disk. The spectator camera follows the car.

    ./CarlaUE4.sh                       # start the simulator first (CARLA 0.9.15)
    python3 scripts/01_spawn_and_camera.py --frames 200
"""
import argparse
import os
import random
import time

import carla


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--frames", type=int, default=200)
    ap.add_argument("--out", default="results/camera")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    client = carla.Client(args.host, args.port)
    client.set_timeout(10.0)
    world = client.get_world()
    bp_lib = world.get_blueprint_library()

    vehicle_bp = bp_lib.find("vehicle.tesla.model3")
    spawn = random.choice(world.get_map().get_spawn_points())
    vehicle = world.try_spawn_actor(vehicle_bp, spawn)
    if vehicle is None:
        raise RuntimeError("Spawn point busy, run again")

    cam_bp = bp_lib.find("sensor.camera.rgb")
    cam_bp.set_attribute("image_size_x", "800")
    cam_bp.set_attribute("image_size_y", "450")
    cam_bp.set_attribute("fov", "90")
    cam_tf = carla.Transform(carla.Location(x=1.5, z=1.6))          # on the bonnet
    camera = world.spawn_actor(cam_bp, cam_tf, attach_to=vehicle)

    saved = {"n": 0}

    def on_image(image):
        if saved["n"] < args.frames and image.frame % 5 == 0:
            image.save_to_disk(os.path.join(args.out, f"{image.frame:06d}.png"))
            saved["n"] += 1

    camera.listen(on_image)
    vehicle.set_autopilot(True)          # uses CARLA's Traffic Manager
    spectator = world.get_spectator()
    print(f"Spawned {vehicle.type_id} at {spawn.location}; saving {args.frames} frames ...")

    try:
        while saved["n"] < args.frames:
            tf = vehicle.get_transform()
            spectator.set_transform(carla.Transform(
                tf.location - tf.get_forward_vector() * 8 + carla.Location(z=4),
                carla.Rotation(pitch=-15, yaw=tf.rotation.yaw)))
            v = vehicle.get_velocity()
            print(f"\rspeed {3.6 * (v.x**2 + v.y**2 + v.z**2) ** 0.5:5.1f} km/h | frames {saved['n']}", end="")
            time.sleep(0.05)
    finally:
        camera.stop()
        camera.destroy()
        vehicle.destroy()
        print("\ncleaned up")


if __name__ == "__main__":
    main()
