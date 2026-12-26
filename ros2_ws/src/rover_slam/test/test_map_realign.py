import math
import threading
import time

import numpy as np
import pytest

from rover_slam.traversability_node import ElevationTraversabilityMap, frame_shift, main


def _yaw_tf(deg, x=0.0, y=0.0):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([x, y, 0.0]), np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def test_frame_shift_measures_turn_and_shift_at_the_rover():
    # the map turns about the rover at odom (10, 0): the heading changes a lot, the rover stays where it was
    old, new = _yaw_tf(0.0), _yaw_tf(90.0, x=10.0, y=-10.0)
    turn, shift = frame_shift(old, new, (10.0, 0.0, 0.0))  # rover in odom
    assert abs(turn - 90.0) < 1e-6 and shift < 1e-6
    # GPS moves the map 3 m without turning it, and the turn wraps at 180 deg
    assert np.allclose(frame_shift(old, _yaw_tf(0.0, x=3.0), (5.0, 2.0, 0.0)), (0.0, 3.0), atol=1e-6)
    assert abs(frame_shift(_yaw_tf(179.0), _yaw_tf(-179.0), (0.0, 0.0, 0.0))[0] - 2.0) < 1e-6


def test_clear_drops_an_obstacle_drawn_with_the_old_heading():
    # a wall about 3 m ahead (odom +x) is drawn before the heading locks, then the map frame turns 90 deg
    tmap = ElevationTraversabilityMap(size_x_m=20.0, size_y_m=20.0, rolling=False)
    xs, ys = np.meshgrid(np.arange(-6.0, 6.0, 0.1), np.arange(-6.0, 6.0, 0.1))
    ground = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    wall = np.array([[3.15, y, z] for y in np.arange(-1.0, 1.0, 0.1) for z in np.arange(0.0, 1.0, 0.1)])
    scan = np.vstack([ground, wall])
    for _ in range(5):
        tmap.update(scan, robot_xyz=(0.0, 0.0, 0.0))
    turned = scan @ _yaw_tf(90.0)[1].T
    tmap.clear()
    for _ in range(5):
        tmap.update(turned, robot_xyz=(0.0, 0.0, 0.0))
    grid = tmap.compute_occupancy()

    def cell(x, y):
        return int(grid[int((y - tmap.origin_y) // tmap.cs), int((x - tmap.origin_x) // tmap.cs)])

    assert cell(0.0, 3.15) == 100  # the wall where it really is
    assert cell(3.15, 0.0) == 0    # and nothing left where it was drawn before


def test_node_starts_over_on_a_big_turn_only(monkeypatch):
    rclpy = pytest.importorskip('rclpy')
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header
    from tf2_ros import TransformBroadcaster

    clears, real = [], ElevationTraversabilityMap.clear
    monkeypatch.setattr(ElevationTraversabilityMap, 'clear', lambda self: (clears.append(1), real(self)))
    turns, real_update = [], ElevationTraversabilityMap.update

    def update(self, pts, *a, **kw):
        ahead = pts[np.argmax(pts[:, 2])][:2] - kw.get('robot_xyz', a[0] if a else None)[:2]  # the post at 2.7 m
        turns.append(math.degrees(math.atan2(ahead[1], ahead[0])))
        return real_update(self, pts, *a, **kw)
    monkeypatch.setattr(ElevationTraversabilityMap, 'update', update)
    args = ['--ros-args']
    for p in ('odom_frame:=map', 'cloud_topic:=/t/cloud', 'output_topic:=/t/grid', 'realign_yaw_deg:=15.0', 'rolling:=false'):
        args += ['-p', p]
    thread = threading.Thread(target=main, args=(args,), daemon=True)
    thread.start()
    while not rclpy.ok():
        time.sleep(0.05)
    node = rclpy.create_node('realign_test')
    tf, pub = TransformBroadcaster(node), node.create_publisher(PointCloud2, '/t/cloud', 10)
    points = [(x * 0.3, y * 0.3, 0.0) for x in range(-9, 9) for y in range(-9, 9)] + [(2.7, 0.0, 0.5)]

    def drive(deg, x, seconds=1.0):
        for i in range(int(seconds / 0.05)):
            stamp, out = node.get_clock().now().to_msg(), []
            for parent, child, yaw, tx in (('odom', 'base_footprint', 0.0, 0.0), ('map', 'odom', deg, x)):
                if parent == 'map' and i % 4 != 3:
                    continue  # comes less often than the scans, so TF blends between two of them
                t = TransformStamped()
                t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
                t.transform.translation.x = float(tx)
                t.transform.rotation.z = math.sin(math.radians(yaw) / 2)
                t.transform.rotation.w = math.cos(math.radians(yaw) / 2)
                out.append(t)
            tf.sendTransform(out)
            pub.publish(create_cloud_xyz32(Header(stamp=stamp, frame_id='base_footprint'), points))
            time.sleep(0.05)
    try:
        drive(0.0, 0.0, 2.0)
        drive(8.0, 5.0)  # heading refinement and GPS wander
        assert not clears and turns
        drive(90.0, 5.0)  # heading lock
        assert len(clears) == 1
        assert all(min(abs(t), abs(t - 90.0)) <= 15.0 for t in turns)  # no scan drawn half way through the turn
    finally:
        node.destroy_node()
        rclpy.shutdown()
        thread.join(5.0)
