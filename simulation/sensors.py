"""Go2 sensors for Isaac Sim 6.2. Construct after the robot and ROS 2 core are ready."""

import numpy as np

BASE_PATH = "/World/Go2/base"
LIDAR_OFFSET = (0.2, 0.0, 0.2)
CAMERA_OFFSET = (0.4, 0.0, 0.2)


class Sensors:
    def __init__(self, camera: bool):
        import omni.replicator.core as rep
        from isaacsim.sensors.experimental.rtx import CameraSensor, Lidar, RtxCamera
        from pxr import UsdGeom

        # Isaac Sim 6 accumulates a rotation on the OmniLidar itself.
        lidar = Lidar.create(
            path=f"{BASE_PATH}/lidar",
            config="HESAI_XT32_SD10",
            translations=[list(LIDAR_OFFSET)],
            orientations=[[1.0, 0.0, 0.0, 0.0]],
            tick_rate=10.0,
            attributes={"omni:sensor:Core:scanRateBaseHz": 10},
            accumulate_outputs=True,
        )
        # HESAI can nest the sensor origin inside the housing. ROS TF uses the
        # housing frame at LIDAR_OFFSET, so account for the vendor's local pose.
        prim = lidar.prims[0]
        housing = prim.GetStage().GetPrimAtPath(lidar.asset_root_path)
        local, _ = UsdGeom.XformCache().ComputeRelativeTransform(prim, housing)
        self._to_housing = np.asarray(local, dtype=np.float32)

        self._product = rep.create.render_product(lidar.paths[0], resolution=(1, 1))
        self._scan = rep.AnnotatorRegistry.get_annotator("IsaacExtractRTXSensorPointCloud", device="cpu")
        self._scan.attach([self._product.path])
        self._camera = None
        if camera:
            # USD camera -Z forward, +Y up -> Go2 +X forward, +Z up (wxyz).
            cam = RtxCamera(
                f"{BASE_PATH}/front_cam",
                translations=[list(CAMERA_OFFSET)],
                orientations=[[0.5, 0.5, -0.5, -0.5]],
            )
            cam.camera.set_focal_lengths(1.5)
            self._camera = CameraSensor(cam, resolution=(480, 640), annotators=["rgb"])

    def points(self) -> np.ndarray | None:
        """Return accumulated XYZ in the lidar frame once a full scan is available."""
        scan = self._scan.get_data()
        xyz = scan.get("data") if isinstance(scan, dict) else scan
        if xyz is None or not xyz.size:
            return None
        xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
        # Misses are zero vectors. Discard them before applying the USD row-vector transform.
        xyz = xyz[np.any(xyz != 0, axis=1) & np.isfinite(xyz).all(axis=1)]
        if not xyz.size:
            return None
        return xyz @ self._to_housing[:3, :3] + self._to_housing[3, :3]

    def rgb(self) -> np.ndarray | None:
        if self._camera is None:
            return None
        image, _ = self._camera.get_data("rgb")
        if image is None or not image.size:
            return None
        pixels = image.numpy()
        if pixels.shape not in ((480, 640, 3), (480, 640, 4)):
            raise RuntimeError(f"Unexpected front camera buffer shape {pixels.shape}")
        return np.ascontiguousarray(pixels[:, :, :3], dtype=np.uint8)

    def close(self) -> None:
        if self._camera is not None:
            self._camera.detach_annotators("rgb")
            self._camera = None
        if self._product is not None:
            self._scan.detach()
            self._product.destroy()
            self._product = None
