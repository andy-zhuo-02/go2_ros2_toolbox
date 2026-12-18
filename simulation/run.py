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
    from isaaclab.utils import clone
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
            size=(dx, dy, 1.5), collision_props=sim_utils.UsdPhysicsCollisionCfg(collision_enabled=True),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.26, 0.46, 0.64)),
        )
        box.func(f"/World/box_{index}", box, translation=(x, y, 0.75))

    robot_cfg = clone(UNITREE_GO2_CFG)
    robot_cfg.prim_path = "/World/Go2"
    # Preserve the previous simulator's motor limits. Lab 3's stock
    # Go2 now models a different knee reduction.
    legs = robot_cfg.actuators["base_legs"]
    legs.actuator_effort_limit = legs.saturation_effort = 23.5
    legs.actuator_velocity_limit = 30.0
    robot = Articulation(cfg=robot_cfg)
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

        return axis(keys.W, keys.S), 0.0, axis(keys.Z, keys.C)

    return read


def run(sim, args, stack):
    import omni.timeline
    import rclpy
    import torch
    import isaaclab.sim as sim_utils
    from isaaclab_physx.renderers.isaac_rtx_renderer_utils import (
        ensure_isaac_rtx_render_update, ensure_rtx_hydra_engine_attached,
    )

    from .bridge import Go2Bridge, point_cloud
    from .policy import load_actor, observation
    from .sensors import Sensors

    actor = load_actor(sim.device)
    if sim.has_gui:
        sim.set_camera_view(eye=(2.1, -3.5, 5.6), target=(2.1, 0.6, 0.2))
    else:
        sim.set_camera_view(eye=(-4.5, -3.0, 3.5), target=(0.0, 0.0, 0.3))
    robot, scanner = create_scene(sim_utils)
    # Kit's default short timeline loops during a run. RTX lidar stops
    # delivering scans after the first wrap even while PhysX keeps stepping.
    timeline = omni.timeline.get_timeline_interface()
    timeline.set_end_time(max(timeline.get_end_time(), 86400.0))
    sim.reset()
    data = robot.data
    robot.write_root_pose_to_sim_index(root_pose=data.default_root_pose.torch.clone())
    robot.write_root_velocity_to_sim_index(root_velocity=data.default_root_vel.torch.clone())
    robot.write_joint_position_to_sim_index(position=data.default_joint_pos.torch.clone())
    robot.write_joint_velocity_to_sim_index(velocity=data.default_joint_vel.torch.clone())
    robot.reset()
    scanner.reset()
    ensure_rtx_hydra_engine_attached()
    sensors = Sensors(camera=not args.no_camera)
    stack.callback(sensors.close)
    read_keys = keyboard_input() if sim.has_gui else None

    rclpy.init(args=[])
    stack.callback(rclpy.try_shutdown)
    bridge = Go2Bridge(camera=not args.no_camera)
    stack.callback(bridge.destroy_node)
    previous = torch.zeros_like(data.default_joint_pos.torch)
    step = clouds = images = last_cloud_step = 0
    print("Go2 ready. Use W/S, Z/C or /unitree_go2/cmd_vel.", flush=True)
    while sim.is_running() and rclpy.ok() and not sim.is_stopped():
        start = monotonic()
        velocity = bridge.velocity()
        if read_keys:
            keys = read_keys()
            if any(keys):
                velocity = keys
        command = previous.new_tensor([velocity])
        with torch.no_grad():
            previous = actor(observation(data, scanner.data, command, previous))
            robot.actuators.target_command.set_position_index(
                value=data.default_joint_pos.torch + 0.25 * previous
            )
            for _ in range(DECIMATION):
                robot.write_data_to_sim()
                sim.step(render=False)
                robot.update(PHYSICS_DT)
            scanner.update(CONTROL_DT)
            sim.render()
            # Native RTX sensors don't appear in Lab's camera configuration.
            # The helper also handles headless rendering and deduplicates Kit updates.
            ensure_isaac_rtx_render_update(force=True)

        if not rclpy.ok():
            break
        step += 1
        stamp = bridge.publish_state(
            step * STEP_NS, data.root_link_pose_w.torch[0].tolist(),
            data.root_lin_vel_b.torch[0].tolist(), data.root_ang_vel_b.torch[0].tolist(),
        )
        # RTX emits a completed rotation for one render frame. Its phase can
        # differ from the controller's after renderer warm-up.
        points = sensors.points()
        if points is not None:
            bridge.cloud_pub.publish(point_cloud(stamp, points))
            clouds += 1
            last_cloud_step = step
        if step % CAMERA_INTERVAL == 0:
            rgb = sensors.rgb()
            if rgb is not None:
                bridge.publish_image(stamp, rgb)
                images += 1
        if args.smoke_test and step == 200:
            if clouds < 20 or step - last_cloud_step > 20 or (not args.no_camera and not images):
                raise RuntimeError(f"Insufficient or stale sensor output after {step} steps ({clouds} clouds, {images} images)")
            pose = data.root_link_pose_w.torch
            if not torch.isfinite(pose).all() or pose[0, 2] < 0.15 or data.projected_gravity_b.torch[0, 2] > -0.5:
                raise RuntimeError("Go2 did not remain upright. Check the robot asset and policy.")
            print(f"Smoke test passed. {step} steps, {clouds} clouds, {images} images.", flush=True)
            return
        sleep(max(0.0, CONTROL_DT - (monotonic() - start)))
    if args.smoke_test:
        raise RuntimeError("Simulation stopped before the smoke test completed")


def main():
    from isaaclab.app import add_launcher_args, launch_simulation
    from isaaclab.sim import SimulationCfg, SimulationContext
    from isaaclab_physx.physics import PhysxCfg

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-camera", action="store_true", help="Disable RGB. RTX lidar stays enabled.")
    parser.add_argument("--smoke-test", action="store_true", help="Check five seconds of simulation and exit.")
    parser.add_argument("--headless", action="store_true", help="Render sensors without a Kit window.")
    add_launcher_args(parser)
    args = parser.parse_args()
    # Isaac Lab's minimal headless experience registers these extensions
    # without enabling them. Load them before importing their Python APIs.
    args.kit_args = (
        "--enable isaacsim.core.experimental.utils --enable isaacsim.sensors.experimental.rtx "
        "--/renderer/raytracingMotion/enabled=true " + (args.kit_args or "")
    )
    args.require_kit = True
    args.enable_cameras = True
    if args.visualizer is None:
        args.visualizer = [] if args.headless else ["kit"]
    cfg = SimulationCfg(
        physics=PhysxCfg(), dt=PHYSICS_DT, render_interval=DECIMATION, device=args.device,
    )
    with launch_simulation(cfg, args), ExitStack() as stack:
        import omni.kit.app
        from isaacsim.core.experimental.utils import app as app_utils

        app_utils.enable_extension("isaacsim.ros2.bridge")
        omni.kit.app.get_app().update()
        sim = SimulationContext(cfg)
        stack.callback(SimulationContext.clear_instance)
        run(sim, args, stack)


if __name__ == "__main__":
    main()
