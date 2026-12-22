"""Turn a depth sensor's point cloud into obstacles standing on the floor."""
import dataclasses

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener

from .floor import Settings, _drop_specks, analyse
from .votes import VoteGrid


def read_cloud(msg):
    """Return the points as a (rows, cols, 3) array."""
    where = {f.name: f for f in msg.fields}
    if any(where[a].datatype != PointField.FLOAT32 for a in 'xyz'):
        raise ValueError('x, y and z must be 32-bit floats')
    kind = np.dtype({'names': list('xyz'),
                     'formats': [('>' if msg.is_bigendian else '<') + 'f4'] * 3,
                     'offsets': [where[a].offset for a in 'xyz'],
                     'itemsize': msg.point_step})
    raw = np.ndarray((msg.height, msg.width), kind, bytes(msg.data),
                     strides=(msg.row_step, msg.point_step))
    return np.stack([raw[a] for a in 'xyz'], -1).astype(float)


def write_cloud(points, frame, stamp):
    """Make a cloud message from an (n, 3) array."""
    msg = PointCloud2(height=1, width=len(points), point_step=12, row_step=12 * len(points),
                      is_dense=True, data=points.astype('<f4').tobytes())
    msg.header.frame_id, msg.header.stamp = frame, stamp
    msg.fields = [PointField(name=a, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, a in enumerate('xyz')]
    return msg


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class FloorFilter(Node):
    def __init__(self):
        super().__init__('depth_floor_filter')
        self.frame = self.declare_parameter('base_frame', 'base_link').value
        # Drop readings this close to the sensor, such as the robot's own bumper
        self.min_range = self.declare_parameter('min_range', 0.0).value
        # Voting in a frame fixed to the room; '' turns it off
        self.vote_frame = self.declare_parameter('vote_frame', 'odom').value
        self.vote = {k: self.declare_parameter(f'vote_{k}', v).value for k, v in
                     (('cell', 0.02), ('window', 5), ('needed', 4), ('share', 0.5))}
        self.grid = VoteGrid(**self.vote) if self.vote_frame else None
        self.settings = Settings(**{
            f.name: self.declare_parameter(f.name, f.default).value
            for f in dataclasses.fields(Settings)})
        self.add_on_set_parameters_callback(self.on_change)
        self.rng = np.random.default_rng(0)
        self.last = self.get_clock().now()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.obstacles = self.create_publisher(PointCloud2, '~/obstacles', 10)
        self.clearing = self.create_publisher(PointCloud2, '~/clearing', 10)
        self.tilt = self.create_publisher(Vector3Stamped, '~/floor', 10)
        self.create_subscription(PointCloud2, 'cloud', self.on_cloud, qos_profile_sensor_data)
        self.create_timer(1.0, self.check)

    def on_change(self, params):
        names = {f.name for f in dataclasses.fields(Settings)}
        if any(p.name == 'base_frame' for p in params):
            return SetParametersResult(successful=False, reason='set base_frame at launch')
        self.settings = dataclasses.replace(
            self.settings, **{p.name: p.value for p in params if p.name in names})
        vote = dict(self.vote)
        for p in params:
            if p.name == 'min_range':
                self.min_range = p.value
            elif p.name.startswith('vote_') and p.name[5:] in vote:
                vote[p.name[5:]] = p.value
            elif p.name == 'vote_frame':
                self.vote_frame = p.value
        try:
            self.grid = VoteGrid(**vote) if self.vote_frame else None
        except ValueError as e:
            return SetParametersResult(successful=False, reason=str(e))
        self.vote = vote
        return SetParametersResult(successful=True)

    def check(self):
        quiet = (self.get_clock().now() - self.last).nanoseconds / 1e9
        if quiet > 2.0:
            self.get_logger().warning(f'No usable depth pictures for {quiet:.0f} s: blind to low '
                                      'obstacles', throttle_duration_sec=10.0)

    def on_cloud(self, msg):
        try:
            t = self.tf.lookup_transform(self.frame, msg.header.frame_id, Time()).transform
            points = read_cloud(msg)
        except (TransformException, ValueError, KeyError) as e:
            self.get_logger().warning(f"Can't use this cloud: {e}", throttle_duration_sec=5.0)
            return
        move = np.array([t.translation.x, t.translation.y, t.translation.z])
        points = points @ rotation(t.rotation).T + move
        if self.min_range > 0:
            with np.errstate(invalid='ignore'):
                points[np.linalg.norm(points - move, axis=-1) < self.min_range] = np.nan
        r = analyse(points, self.settings, self.rng)
        if r.usable.any():
            self.last = self.get_clock().now()
        obstacle = r.obstacle
        if self.grid is not None:
            obstacle = self.voted(points, r, msg.header.stamp)

        # Publish heights above the real floor, so the robot's lean is taken out
        level = points.copy()
        level[..., 2] = r.height + self.settings.floor_z
        stamp = msg.header.stamp
        self.obstacles.publish(write_cloud(level[obstacle], self.frame, stamp))
        # With no floor in sight a low obstacle could be missed, so don't let
        # this picture wipe out anything that was seen earlier.
        if r.floor:
            self.clearing.publish(write_cloud(level[r.usable], self.frame, stamp))

        out = Vector3Stamped()
        out.header.stamp, out.header.frame_id = stamp, self.frame
        f = r.floor
        v = (np.degrees(np.arctan([f.b, f.a])).tolist() + [f.c - self.settings.floor_z]
             if f else [float('nan')] * 3)
        out.vector.x, out.vector.y, out.vector.z = v
        self.tilt.publish(out)


    def voted(self, points, r, stamp):
        """Keep the obstacles that stay put in the room over several pictures."""
        try:
            try:
                t = self.tf.lookup_transform(self.vote_frame, self.frame, Time.from_msg(stamp))
            except TransformException:  # odometry not caught up yet: use its latest
                t = self.tf.lookup_transform(self.vote_frame, self.frame, Time())
            t = t.transform
            room = points[..., :2] @ rotation(t.rotation)[:2, :2].T + [t.translation.x,
                                                                        t.translation.y]
        except TransformException as e:
            self.get_logger().warning(f'No {self.vote_frame} frame ({e}); voting as if the '
                                      'robot were standing still', throttle_duration_sec=10.0)
            room = points[..., :2]
        u = r.usable
        voted = np.zeros_like(r.obstacle)
        voted[u] = self.grid.update(room[u], r.obstacle[u])
        dist = np.hypot(points[..., 0], points[..., 1])
        return _drop_specks(voted, dist, self.settings.min_neighbours)


def main():
    rclpy.init()
    try:
        rclpy.spin(FloorFilter())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
