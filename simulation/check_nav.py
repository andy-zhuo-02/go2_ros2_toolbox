"""Exercise the Go2 ROS graph with isolated synthetic lidar data and no Isaac process."""
import os
import signal
import subprocess
import time
from tempfile import NamedTemporaryFile

import numpy as np
import rclpy
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from .bridge import Go2Bridge, point_cloud

POSE = [0., 0., 0.33, 0., 0., 0., 1.]
ZERO = [0., 0., 0.]

# A rectangular room in the plane of the sensor. Offset the points by the lidar mount.
theta = np.linspace(-np.pi, np.pi, 3600)
ranges = np.minimum(4.0 / np.maximum(abs(np.cos(theta)), 1e-5),
                    3.5 / np.maximum(abs(np.sin(theta)), 1e-5))
XYZ = np.column_stack((ranges * np.cos(theta) - 0.2, ranges * np.sin(theta), np.zeros_like(theta)))
NODES = ['slam_toolbox', 'controller_server', 'smoother_server', 'planner_server',
         'route_server', 'behavior_server', 'bt_navigator', 'waypoint_follower',
         'velocity_smoother', 'collision_monitor', 'docking_server']


def main():
    if not __debug__:
        raise RuntimeError("Run without -O to enable assertions")
    os.environ['ROS_DOMAIN_ID'] = '92'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init(args=[])
    bridge = Go2Bridge(camera=False)
    assert not bridge.count_publishers('/unitree_go2/cmd_vel')
    messages = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    bridge.create_subscription(LaserScan, '/scan', lambda msg: messages.update(scan=msg), qos_profile_sensor_data)
    bridge.create_subscription(OccupancyGrid, '/map', lambda msg: messages.update(grid=msg), qos)

    def capture_tf(msg):
        for transform in msg.transforms:
            if transform.header.frame_id == 'map' and transform.child_frame_id == 'odom':
                messages['transform'] = transform

    bridge.create_subscription(TFMessage, '/tf', capture_tf, qos_profile_sensor_data)
    clients = {n: bridge.create_client(GetState, '/' + n + '/get_state') for n in NODES}
    planner = ActionClient(bridge, ComputePathToPose, '/compute_path_to_pose')
    states = {}
    ready = {}
    deadline = time.monotonic() + 68
    plan_goal = plan_result = None
    log = NamedTemporaryFile(prefix='go2-nav-', suffix='.log', mode='w', delete=False)
    print('Launch output:', log.name, flush=True)
    nav = subprocess.Popen(['ros2', 'launch', 'go2_core', 'go2_sim_startup.launch.py', 'rviz:=false'],
                           start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
    try:
        step = 0
        while time.monotonic() < deadline:
            assert nav.poll() is None, f'Launch failed. See {log.name}'
            start = time.monotonic()
            step += 1
            stamp = bridge.publish_state(step * 25_000_000, POSE, ZERO, ZERO)
            if step % 4 == 0:
                bridge.cloud_pub.publish(point_cloud(stamp, XYZ))
            for _ in range(15):
                rclpy.spin_once(bridge, timeout_sec=0.0)
            for n, client in clients.items():
                if n in ready and ready[n].done():
                    s = ready.pop(n).result().current_state.label
                    if states.get(n) != s:
                        print(f'{n} = {s}', flush=True)
                    states[n] = s
                if step % 20 == 0 and n not in ready and client.service_is_ready():
                    ready[n] = client.call_async(GetState.Request())
            if step % 200 == 0:
                print('Observed', list(messages), 'not active', [n for n in NODES if states.get(n) != 'active'], flush=True)
            if set(messages) == {'scan', 'grid', 'transform'} and all(states.get(n) == 'active' for n in NODES):
                if plan_goal is None and planner.server_is_ready():
                    print('PASS: /scan, /map, map->odom and 11 active lifecycle nodes', flush=True)
                    goal = ComputePathToPose.Goal()
                    goal.goal.header.frame_id = 'map'
                    goal.goal.pose.position.x = 1.
                    goal.goal.pose.orientation.w = 1.
                    goal.planner_id = 'GridBased'
                    plan_goal = planner.send_goal_async(goal)
                if plan_goal is not None and plan_goal.done() and plan_result is None:
                    assert plan_goal.result().accepted
                    plan_result = plan_goal.result().get_result_async()
                if plan_result is not None and plan_result.done():
                    result = plan_result.result()
                    assert result.status == 4, str(result)
                    assert len(result.result.path.poses) > 2
                    print('PASS: planned path', len(result.result.path.poses), 'poses', flush=True)
                    break
            time.sleep(max(0., 0.025 - (time.monotonic() - start)))
        else:
            raise TimeoutError((states, list(messages)))
        assert messages['scan'].header.frame_id == 'base_link'
        assert messages['grid'].header.frame_id == 'map'
        assert messages['grid'].info.width > 20 and messages['grid'].info.height > 20
        for topic in ['/cmd_vel_nav', '/cmd_vel_smoothed', '/unitree_go2/cmd_vel', '/unitree_go2/odom']:
            pub = bridge.get_publishers_info_by_topic(topic)
            sub = bridge.get_subscriptions_info_by_topic(topic)
            print(topic, [(p.node_name, p.topic_type) for p in pub], '->', [s.node_name for s in sub], flush=True)
            assert pub and sub
            if 'cmd_vel' in topic:
                assert all(p.topic_type == 'geometry_msgs/msg/Twist' for p in pub)
        assert any(p.node_name == 'collision_monitor' for p in bridge.get_publishers_info_by_topic('/unitree_go2/cmd_vel'))
        assert not bridge.count_publishers('/api/sport/request')
        print('PASS: Twist routing, no sport API publisher', flush=True)
    finally:
        if nav.poll() is None:
            os.killpg(nav.pid, signal.SIGINT)
            nav.wait(timeout=20)
        log.close()
        bridge.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
