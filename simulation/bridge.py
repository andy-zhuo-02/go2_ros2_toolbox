"""ROS 2 messages and TF. Import after enabling isaacsim.ros2.bridge."""

from array import array
from math import atan2, cos, isfinite, sin

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, TransformStamped, Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .sensors import CAMERA_OFFSET, LIDAR_OFFSET

LIDAR_FRAME = "unitree_go2/lidar_frame"
CAMERA_FRAME = "unitree_go2/front_cam"
STOP = (0.0, 0.0, 0.0)


def transform(header, child, translation, rotation):
    msg = TransformStamped(header=header, child_frame_id=child)
    msg.transform.translation = Vector3(x=translation[0], y=translation[1], z=translation[2])
    msg.transform.rotation = rotation
    return msg


def point_cloud(stamp, points):
    xyz = np.ascontiguousarray(points, dtype="<f4")
    fields = [PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
              for i, axis in enumerate("xyz")]
    return PointCloud2(
        header=Header(stamp=stamp, frame_id=LIDAR_FRAME), height=1, width=len(xyz),
        fields=fields, point_step=12, row_step=xyz.nbytes, is_dense=False,
        data=array("B", xyz.tobytes()),
    )


class Go2Bridge(Node):
    """One clock shared by robot state, the lidar and the camera."""

    def __init__(self, camera: bool):
        super().__init__("go2_isaac_sim")
        self.clock_pub = self.create_publisher(Clock, "/clock", 1)
        self.odom_pub = self.create_publisher(Odometry, "/unitree_go2/odom", 5)
        self.pose_pub = self.create_publisher(PoseStamped, "/unitree_go2/pose", 5)
        self.cloud_pub = self.create_publisher(PointCloud2, "/unitree_go2/lidar/point_cloud", 2)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        base = Header(frame_id="base_link")
        transforms = [transform(base, LIDAR_FRAME, LIDAR_OFFSET, Quaternion(w=1.0))]
        if camera:
            self.image_pub = self.create_publisher(Image, "/unitree_go2/front_cam/color_image", 1)
            # REP 103 optical frame (+z forward, +x right, +y down).
            optical = Quaternion(x=-0.5, y=0.5, z=-0.5, w=0.5)
            transforms.append(transform(base, CAMERA_FRAME, CAMERA_OFFSET, optical))
        self.static_tf.sendTransform(transforms)
        self.command = STOP
        self.now_ns = 0
        self.expires_ns = 0
        self.create_subscription(Twist, "/unitree_go2/cmd_vel", self._on_command, 1)

    def _on_command(self, msg):
        values = (msg.linear.x, msg.linear.y, msg.angular.z)
        # The policy takes (forward, lateral, yaw). Validate the entire input
        # before discarding strafe commands, including non-finite lateral input.
        self.command = (msg.linear.x, 0.0, msg.angular.z) if all(map(isfinite, values)) else STOP
        self.expires_ns = self.now_ns + 500_000_000

    def velocity(self):
        rclpy.spin_once(self, timeout_sec=0.0)
        return self.command if self.now_ns < self.expires_ns else STOP

    def publish_state(self, elapsed_ns, link_pose, linear, angular):
        """Publish Lab 3's [x, y, z, qx, qy, qz, qw] and body-frame velocities."""
        self.now_ns = elapsed_ns
        sec, nanosec = divmod(elapsed_ns, 1_000_000_000)
        stamp = Time(sec=sec, nanosec=nanosec)
        self.clock_pub.publish(Clock(clock=stamp))
        header = Header(stamp=stamp, frame_id="odom")
        xyz = link_pose[:3]
        x, y, z, w = link_pose[3:]
        rotation = Quaternion(x=x, y=y, z=z, w=w)
        pose = Pose(position=Point(x=xyz[0], y=xyz[1], z=xyz[2]), orientation=rotation)
        self.pose_pub.publish(PoseStamped(header=header, pose=pose))
        odom = Odometry(header=header, child_frame_id="base_link")
        odom.pose.pose = pose
        vx, vy, vz = linear
        wx, wy, wz = angular
        odom.twist.twist.linear = Vector3(x=vx, y=vy, z=vz)
        odom.twist.twist.angular = Vector3(x=wx, y=wy, z=wz)
        self.odom_pub.publish(odom)
        # Keep the 2-D scan level as the torso pitches and rolls during gait.
        # Raw sensor frames and the published odometry retain the full attitude.
        half_yaw = 0.5 * atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
        level = Quaternion(z=sin(half_yaw), w=cos(half_yaw))
        self.tf.sendTransform([
            transform(header, "base_link", xyz, rotation),
            transform(header, "base_scan", xyz, level),
        ])
        return stamp

    def publish_image(self, stamp, rgb):
        height, width, _ = rgb.shape
        self.image_pub.publish(Image(
            header=Header(stamp=stamp, frame_id=CAMERA_FRAME),
            height=height, width=width, encoding="rgb8", step=width * 3,
            data=array("B", rgb.tobytes()),
        ))
