"""Launch a single Go2 in a small mapping scene. Run from the repository root."""

import argparse
from contextlib import ExitStack
from time import monotonic, sleep

PHYSICS_DT = 0.005
DECIMATION = 5
CONTROL_DT = PHYSICS_DT * DECIMATION
STEP_NS = round(CONTROL_DT * 1e9)
CAMERA_INTERVAL = 4  # 40 Hz control, 10 Hz RGB


def create_scene(sim_utils):
    from isaaclab.assets import Articulation
    from isaaclab.sensors import RayCaster, RayCasterCfg, patterns
    from isaaclab_assets.robots.unitree import UNITREE_GO2_CFG

    from .sensors import BASE_PATH

    ground = sim_utils.GroundPlaneCfg()
    ground.func("/World/ground", ground)
    light = sim_utils.DomeLightCfg(intensity=1500.0)
    light.func("/World/light", light)

    # Static walls and asymmetric landmarks keep the starting footprint clear.
    boxes = [
        (0.0, -4.0, 12.0, 0.2), (0.0, 4.0, 12.0, 0.2),
        (-6.0, 0.0, 0.2, 8.0), (6.0, 0.0, 0.2, 8.0),
        (3.0, 1.5, 0.8, 2.0), (-2.0, -1.8, 1.5, 0.6), (-3.5, 2.0, 0.7, 0.7),
    ]
    for index, (x, y, dx, dy) in enumerate(boxes):
        box = sim_utils.CuboidCfg(
            size=(dx, dy, 1.5), collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.26, 0.46, 0.64)),
        )
        box.func(f"/World/box_{index}", box, translation=(x, y, 0.75))

    robot = Articulation(UNITREE_GO2_CFG.replace(prim_path="/World/Go2"))
    # The locomotion policy samples the ground. Navigation uses a separate RTX scan.
    scanner = RayCaster(RayCasterCfg(
        prim_path=BASE_PATH, update_period=CONTROL_DT,
        offset=RayCasterCfg.OffsetCfg(pos=(0.0, 0.0, 20.0)),
        ray_alignment="yaw",
        pattern_cfg=patterns.GridPatternCfg(resolution=0.1, size=(1.6, 1.0)),
        mesh_prim_paths=["/World/ground"],
    ))
    return robot, scanner


def keyboard_input():
    import carb.input
    import omni.appwindow

    interface = carb.input.acquire_input_interface()
    keyboard = omni.appwindow.get_default_app_window().get_keyboard()
    keys = carb.input.KeyboardInput

    def read():
        def axis(positive, negative):
            return (interface.get_keyboard_value(keyboard, positive)
                    - interface.get_keyboard_value(keyboard, negative))

        return axis(keys.W, keys.S), axis(keys.A, keys.D), axis(keys.Z, keys.C)

    return read


def run(app, args, stack):
    import rclpy
    import torch
    import isaaclab.sim as sim_utils

    from .bridge import Go2Bridge, point_cloud
    from .policy import load_actor, observation
    from .sensors import Sensors

    actor = load_actor(args.device)
    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(
        dt=PHYSICS_DT, render_interval=DECIMATION, device=args.device,
    ))
    sim.set_camera_view(eye=(-4.5, -3.0, 3.5), target=(0.0, 0.0, 0.3))
    robot, scanner = create_scene(sim_utils)
    sim.reset()
    data = robot.data
    robot.write_root_pose_to_sim(data.default_root_state[:, :7].clone())
    robot.write_root_velocity_to_sim(data.default_root_state[:, 7:].clone())
    robot.write_joint_state_to_sim(data.default_joint_pos.clone(), data.default_joint_vel.clone())
    robot.reset()
    scanner.reset()
    sensors = Sensors(camera=not args.no_camera)
    stack.callback(sensors.close)
    read_keys = keyboard_input() if sim.has_gui() else None

    rclpy.init(args=[])
    stack.callback(rclpy.try_shutdown)
    bridge = Go2Bridge(camera=not args.no_camera)
    stack.callback(bridge.destroy_node)
    previous = torch.zeros_like(data.default_joint_pos)
    step = clouds = images = 0
    print("Go2 ready. Use W/S, A/D, Z/C or /unitree_go2/cmd_vel.", flush=True)
    while app.is_running() and rclpy.ok() and not sim.is_stopped():
        start = monotonic()
        velocity = bridge.velocity()
        if read_keys:
            keys = read_keys()
            if any(keys):
                velocity = keys
        command = previous.new_tensor([velocity])
        with torch.no_grad():
            previous = actor(observation(data, scanner.data, command, previous))
            robot.set_joint_position_target(data.default_joint_pos + 0.25 * previous)
            for _ in range(DECIMATION):
                robot.write_data_to_sim()
                sim.step(render=False)
                robot.update(PHYSICS_DT)
            scanner.update(CONTROL_DT)
            sim.render()

        step += 1
        stamp = bridge.publish_state(step * STEP_NS, data)
        # RTX emits a completed rotation for one render frame. Its phase can
        # differ from the controller's after renderer warm-up.
        points = sensors.points()
        if points is not None:
            bridge.cloud_pub.publish(point_cloud(stamp, points))
            clouds += 1
        if step % CAMERA_INTERVAL == 0:
            rgb = sensors.rgb()
            if rgb is not None:
                bridge.publish_image(stamp, rgb)
                images += 1
        if args.smoke_test and step == 200:
            if not clouds or (not args.no_camera and not images):
                raise RuntimeError(f"Missing sensor output after {step} steps ({clouds} clouds, {images} images)")
            if not torch.isfinite(data.root_state_w).all() or data.root_pos_w[0, 2] < 0.15:
                raise RuntimeError("Go2 did not remain upright. Check the robot asset and policy.")
            print(f"Smoke test passed. {step} steps, {clouds} clouds, {images} images.", flush=True)
            return
        sleep(max(0.0, CONTROL_DT - (monotonic() - start)))
    if args.smoke_test:
        raise RuntimeError("Simulation stopped before the smoke test completed")


def main():
    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-camera", action="store_true", help="Disable RGB. RTX lidar stays enabled.")
    parser.add_argument("--smoke-test", action="store_true", help="Check five seconds of simulation and exit.")
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    args.enable_cameras = True  # The RTX lidar needs rendering even in headless mode.
    launcher = AppLauncher(args, fast_shutdown=False)
    app = launcher.app
    with ExitStack() as stack:
        stack.callback(app.close)
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("isaacsim.ros2.bridge")
        app.update()
        run(app, args, stack)


if __name__ == "__main__":
    main()
