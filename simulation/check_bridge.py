"""Check ROS 2 transport with synthetic measurements. Run python3 -m simulation.check_bridge."""
import math
import multiprocessing
import os
import secrets
import signal
import subprocess
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix, PackageNotFoundError
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, LaserScan, PointCloud2
from tf2_msgs.msg import TFMessage

from .bridge import Go2Bridge, STOP, point_cloud

T = 5_123_456_789
RGB = np.arange(60, dtype=np.uint8).reshape(4, 5, 3)
XYZ = np.array([[2., 0., 0.], [0., 1., 0.], [0., 2., 1.2]], dtype=np.float32)
MOVE = (0.125, 0.0, 0.375)
POSITION = (1.25, -2.75, 0.375)
# Compose yaw (z=0.6, w=0.8) with roll to verify that the scan stays level.
ROLL = 0.2
S, C = math.sin(ROLL / 2), math.cos(ROLL / 2)
QUAT_XYZW = (0.8 * S, 0.6 * S, 0.6 * C, 0.8 * C)
LINEAR = (0.25, -0.5, 0.0)
ANGULAR = (0.0, 0.125, -0.25)
STATE = (POSITION + QUAT_XYZW, LINEAR, ANGULAR)


def stamp_ns(t):
    return t.sec * 10**9 + t.nanosec


def as_tuple(v):
    return (v.x, v.y, v.z)


def observe(pipe, private_cmd, use_scan):
    # No velocity command ever leaves the random test-only topic.
    rclpy.init(args=[])
    n = rclpy.create_node('fixture_observer')
    messages = {}
    static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    specs = {
        '/clock': (Clock, 1),
        '/unitree_go2/pose': (PoseStamped, 1),
        '/unitree_go2/odom': (Odometry, 1),
        '/unitree_go2/lidar/point_cloud': (PointCloud2, 1),
        '/unitree_go2/front_cam/color_image': (Image, 1),
        '/tf': (TFMessage, 1),
        '/tf_static': (TFMessage, static_qos),
    }
    if use_scan:
        specs['/scan'] = (LaserScan, qos_profile_sensor_data)
    for topic, (msg_type, qos) in specs.items():
        n.create_subscription(msg_type, topic, lambda msg, key=topic: messages.__setitem__(key, msg), qos)
    command = n.create_publisher(Twist, private_cmd, 1)
    deadline = time.monotonic() + 18
    while set(messages) != set(specs) or command.get_subscription_count() == 0:
        rclpy.spin_once(n, timeout_sec=0.1)
        if time.monotonic() > deadline:
            raise TimeoutError(f'Missing {set(specs) - set(messages)} or private command subscription')
    assert command.get_subscription_count() == 1
    assert stamp_ns(messages['/clock'].clock) == T
    pose = messages['/unitree_go2/pose']
    odom = messages['/unitree_go2/odom']
    assert pose.header == odom.header and pose.header.frame_id == 'odom'
    assert stamp_ns(pose.header.stamp) == T and odom.child_frame_id == 'base_link'
    assert pose.pose == odom.pose.pose and as_tuple(pose.pose.position) == POSITION
    q = pose.pose.orientation
    assert (q.x, q.y, q.z, q.w) == QUAT_XYZW
    assert as_tuple(odom.twist.twist.linear) == LINEAR
    assert as_tuple(odom.twist.twist.angular) == ANGULAR
    dynamic = {t.child_frame_id: t for t in messages['/tf'].transforms}
    tf = dynamic['base_link']
    level = dynamic['base_scan']
    assert level.header == pose.header and as_tuple(level.transform.translation) == POSITION
    np.testing.assert_allclose(as_tuple(level.transform.rotation), (0., 0., 0.6), atol=1e-6)
    np.testing.assert_allclose(level.transform.rotation.w, 0.8)
    assert tf.header == pose.header and tf.child_frame_id == 'base_link'
    assert as_tuple(tf.transform.translation) == POSITION and tf.transform.rotation == q
    tf_static = {t.child_frame_id: t for t in messages['/tf_static'].transforms}
    assert set(tf_static) == {'unitree_go2/lidar_frame', 'unitree_go2/front_cam'}
    assert all(t.header.frame_id == 'base_link' for t in tf_static.values())
    assert as_tuple(tf_static['unitree_go2/lidar_frame'].transform.translation) == (0.2, 0., 0.2)
    assert as_tuple(tf_static['unitree_go2/front_cam'].transform.translation) == (0.4, 0., 0.2)
    image = messages['/unitree_go2/front_cam/color_image']
    assert image.header.frame_id == 'unitree_go2/front_cam' and stamp_ns(image.header.stamp) == T
    assert (image.height, image.width, image.step, image.encoding) == (4, 5, 15, 'rgb8')
    assert bytes(image.data) == RGB.tobytes()
    cloud = messages['/unitree_go2/lidar/point_cloud']
    assert cloud.header.frame_id == 'unitree_go2/lidar_frame' and stamp_ns(cloud.header.stamp) == T
    assert (cloud.height, cloud.width, cloud.point_step, cloud.row_step) == (1, 3, 12, 36)
    assert [(f.name, f.offset, f.datatype, f.count) for f in cloud.fields] == [
        ('x', 0, 7, 1), ('y', 4, 7, 1), ('z', 8, 7, 1)]
    assert bytes(cloud.data) == XYZ.tobytes()
    print('PASS: interprocess DDS clock, pose, odometry, dynamic/static TF, RGB and XYZ bytes', flush=True)
    if use_scan:
        scan = messages['/scan']
        assert scan.header.frame_id == 'base_scan' and stamp_ns(scan.header.stamp) == T
        offset = -0.2 * math.sin(ROLL)
        expected = [math.hypot(0.2, math.cos(ROLL) + offset), math.hypot(2.2, offset)]
        np.testing.assert_allclose(sorted(r for r in scan.ranges if math.isfinite(r)), expected, rtol=1e-5)
        print('PASS: ROS pointcloud_to_laserscan transformed ranges, height filtering, frame, timestamp', flush=True)
    pipe.send('ready')
    while pipe.poll(5):
        value = pipe.recv()
        if value == 'stop':
            break
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = value
        command.publish(msg)
    n.destroy_node()
    rclpy.shutdown()


def main():
    if not __debug__:
        raise RuntimeError("Run this test without -O to enable assertions")
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_DOMAIN_ID'] = '91'
    private_cmd = '/go2_offline_' + secrets.token_hex(8) + '/synthetic_twist'
    try:
        get_package_prefix('pointcloud_to_laserscan')
        use_scan = True
    except PackageNotFoundError:
        use_scan = False
        print('SKIP: pointcloud_to_laserscan unavailable', flush=True)
    rclpy.init(args=['--ros-args', '-r', '/unitree_go2/cmd_vel:=' + private_cmd])
    node = Go2Bridge(camera=True)
    assert node.velocity() == STOP
    assert node.count_subscribers(private_cmd) == 1
    converter = None
    ctx = multiprocessing.get_context('spawn')
    server, client = ctx.Pipe()
    observer = ctx.Process(target=observe, args=(client, private_cmd, use_scan))
    observer.start()
    try:
        if use_scan:
            converter = subprocess.Popen(['ros2', 'launch', 'go2_perception', 'go2_sim_pointcloud_process.launch.py'],
                                         start_new_session=True)
        deadline = time.monotonic() + 25
        while not server.poll(0.05):
            if observer.exitcode is not None or time.monotonic() > deadline:
                raise RuntimeError(f'Observer not ready, exit={observer.exitcode}')
            stamp = node.publish_state(T, *STATE)
            node.cloud_pub.publish(point_cloud(stamp, XYZ))
            node.publish_image(stamp, RGB)
            assert node.velocity() == STOP
        assert server.recv() == 'ready'
        def send(value, expected):
            server.send(value)
            deadline = time.monotonic() + 2
            while node.velocity() != expected:
                if time.monotonic() > deadline:
                    raise AssertionError(f'Expected {expected}, received {node.command}')
                time.sleep(0.01)
        send((MOVE[0], -0.25, MOVE[2]), MOVE)
        send((0., 0.4, 0.), STOP)
        send(MOVE, MOVE)
        node.publish_state(T + 499_999_999, *STATE)
        assert node.velocity() == MOVE
        node.publish_state(T + 500_000_000, *STATE)
        assert node.velocity() == STOP
        send(MOVE, MOVE)
        send((math.nan, 0., 0.), STOP)
        send(MOVE, MOVE)
        send((0., -math.inf, 0.), STOP)
        print('PASS: zero lateral command, expiry at exactly 500 ms simulation time, NaN/Inf stop', flush=True)
        server.send('stop')
        observer.join(5)
        assert observer.exitcode == 0
    finally:
        if converter is not None and converter.poll() is None:
            os.killpg(converter.pid, signal.SIGINT)
            converter.wait(timeout=8)
        if observer.is_alive():
            observer.terminate()
            observer.join(3)
        node.destroy_node()
        rclpy.shutdown()
    rclpy.init(args=[])
    node = Go2Bridge(camera=False)
    assert not hasattr(node, 'image_pub')
    assert len(point_cloud(node.publish_state(T, *STATE), np.empty((0, 3))).data) == 0
    node.destroy_node()
    rclpy.shutdown()
    print('PASS: camera disabled and empty point cloud', flush=True)


if __name__ == '__main__':
    main()
