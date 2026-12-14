"""Go2 sensors for Isaac Sim 5.1. Construct after the robot and Kit are ready."""

import numpy as np

BASE_PATH = "/World/Go2/base"
LIDAR_OFFSET = (0.2, 0.0, 0.2)
CAMERA_OFFSET = (0.4, 0.0, 0.2)


class Sensors:
    def __init__(self, camera: bool):
        import omni.kit.commands
        import omni.replicator.core as rep
        from pxr import Gf

        # The model USD can contain a nested OmniLidar. Render the returned prim.
        ok, lidar = omni.kit.commands.execute(
            "IsaacSensorCreateRtxLidar",
            parent=BASE_PATH,
            path="/lidar",
            config="HESAI_XT32_SD10",
            translation=Gf.Vec3d(*LIDAR_OFFSET),
            **{"omni:sensor:Core:scanRateBaseHz": 10},
        )
        if not ok or not lidar or lidar.GetTypeName() != "OmniLidar":
            raise RuntimeError("Could not load HESAI_XT32_SD10. Check Isaac Sim 5.1 asset access.")

        self._product = rep.create.render_product(lidar.GetPath(), (1, 1))
        self._scan = rep.AnnotatorRegistry.get_annotator("IsaacCreateRTXLidarScanBuffer", device="cpu")
        self._scan.attach([self._product.path])
        self._camera = None
        if camera:
            from isaacsim.sensors.camera import Camera

            # The Camera class uses +X forward and +Z up for a local pose.
            self._camera = Camera(
                prim_path=f"{BASE_PATH}/front_cam",
                translation=np.array(CAMERA_OFFSET),
                orientation=np.array([1.0, 0.0, 0.0, 0.0]),
                resolution=(640, 480),
                annotator_device="cpu",
            )
            self._camera.initialize()
            self._camera.set_focal_length(1.5)

    def points(self) -> np.ndarray | None:
        """Return accumulated XYZ in the lidar frame once a full scan is available."""
        scan = self._scan.get_data()
        xyz = scan.get("data") if isinstance(scan, dict) else scan
        if xyz is None or not xyz.size:
            return None
        return np.ascontiguousarray(xyz, dtype=np.float32).reshape(-1, 3)

    def rgb(self) -> np.ndarray | None:
        if self._camera is None:
            return None
        image = self._camera.get_rgb()
        if image is None or image.shape != (480, 640, 3):
            return None
        return np.ascontiguousarray(image, dtype=np.uint8)

    def close(self) -> None:
        if self._camera is not None:
            self._camera.pause()
            self._camera.destroy()
            self._camera = None
        if self._product is not None:
            self._scan.detach()
            self._product.destroy()
            self._product = None
