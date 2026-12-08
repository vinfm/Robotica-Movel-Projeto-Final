"""Publicador simulado (mock) de TF2 ``part_frame`` para testes isolados sem OpenCV.

Permite validar toda a malha de posicionamento fino e sucção no Gazebo Classic 11
antes da integração final com o nó de visão computacional do outro agente.
"""

from __future__ import annotations

import math
import random
from typing import Optional

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool
import tf2_ros

from .kinematics import Point3D, TransformData, transform_point


def _tf_msg_to_data(tf_msg: TransformStamped) -> TransformData:
    t = tf_msg.transform.translation
    q = tf_msg.transform.rotation
    return TransformData(
        tx=float(t.x),
        ty=float(t.y),
        tz=float(t.z),
        qx=float(q.x),
        qy=float(q.y),
        qz=float(q.z),
        qw=float(q.w),
    )


class MockPartTfPublisher(Node):
    """Publica ``parent_frame -> child_frame`` a partir da pose conhecida no mundo."""

    def __init__(self) -> None:
        super().__init__('mock_part_tf_publisher')

        self.declare_parameter('part_x', -1.10)
        self.declare_parameter('part_y', 0.80)
        self.declare_parameter('part_z', 0.025)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('parent_frame', 'camera_link')
        self.declare_parameter('child_frame', 'part_frame')
        self.declare_parameter('robot_base_frame', 'base_footprint')
        self.declare_parameter('publish_rate_hz', 15.0)
        self.declare_parameter('simulate_camera_fov', True)
        self.declare_parameter('min_visible_x', 0.18)
        self.declare_parameter('max_visible_x', 1.50)
        self.declare_parameter('max_fov_angle_rad', 0.48)
        self.declare_parameter('simulate_occlusion', False)
        self.declare_parameter('noise_stddev_m', 0.002)
        self.declare_parameter('stop_when_grasped', True)
        self.declare_parameter('vacuum_grasping_topic', '/vacuum_gripper/grasping')

        self._part_odom = Point3D(
            x=float(self.get_parameter('part_x').value),
            y=float(self.get_parameter('part_y').value),
            z=float(self.get_parameter('part_z').value),
        )
        self._odom_frame = str(self.get_parameter('odom_frame').value)
        self._parent_frame = str(self.get_parameter('parent_frame').value)
        self._child_frame = str(self.get_parameter('child_frame').value)
        self._robot_base_frame = str(self.get_parameter('robot_base_frame').value)
        self._rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self._sim_fov = bool(self.get_parameter('simulate_camera_fov').value)
        self._min_vis_x = float(self.get_parameter('min_visible_x').value)
        self._max_vis_x = float(self.get_parameter('max_visible_x').value)
        self._max_fov_ang = float(self.get_parameter('max_fov_angle_rad').value)
        self._sim_occlusion = bool(self.get_parameter('simulate_occlusion').value)
        self._noise_std = max(0.0, float(self.get_parameter('noise_stddev_m').value))
        self._stop_when_grasped = bool(self.get_parameter('stop_when_grasped').value)
        grasping_topic = str(self.get_parameter('vacuum_grasping_topic').value)

        self._is_grasping = False
        self._tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._broadcaster = tf2_ros.TransformBroadcaster(self)

        self.create_subscription(Bool, grasping_topic, self._grasping_cb, 10)
        self._timer = self.create_timer(1.0 / max(1.0, self._rate_hz), self._tick)

        self.get_logger().info(
            f'mock_part_tf_publisher ativo: part_odom=({self._part_odom.x:.2f}, '
            f'{self._part_odom.y:.2f}, {self._part_odom.z:.3f}) -> '
            f'{self._parent_frame} -> {self._child_frame}'
        )

    def _grasping_cb(self, msg: Bool) -> None:
        self._is_grasping = bool(msg.data)

    def _tick(self) -> None:
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return

        if self._stop_when_grasped and self._is_grasping:
            return

        try:
            tf_bf_odom = self._tf_buffer.lookup_transform(
                self._robot_base_frame, self._odom_frame, Time()
            )
            part_bf = transform_point(self._part_odom, _tf_msg_to_data(tf_bf_odom))
        except tf2_ros.TransformException:
            return

        if self._sim_fov:
            bearing = abs(math.atan2(part_bf.y, max(part_bf.x, 1e-4)))
            if (
                part_bf.x < self._min_vis_x
                or part_bf.x > self._max_vis_x
                or bearing > self._max_fov_ang
            ):
                return

        try:
            if self._sim_occlusion and part_bf.x < 0.235:
                # Simula viés de oclusão pela ventosa (centróide aparente empurrado para frente)
                tf_cam_bf = self._tf_buffer.lookup_transform(
                    self._parent_frame, self._robot_base_frame, Time()
                )
                biased_bf = Point3D(part_bf.x + 0.025, part_bf.y, part_bf.z)
                part_parent = transform_point(biased_bf, _tf_msg_to_data(tf_cam_bf))
            else:
                tf_cam_odom = self._tf_buffer.lookup_transform(
                    self._parent_frame, self._odom_frame, Time()
                )
                part_parent = transform_point(
                    self._part_odom, _tf_msg_to_data(tf_cam_odom)
                )
        except tf2_ros.TransformException:
            return

        nx = random.gauss(0.0, self._noise_std) if self._noise_std > 0.0 else 0.0
        ny = random.gauss(0.0, self._noise_std) if self._noise_std > 0.0 else 0.0

        tf_out = TransformStamped()
        tf_out.header.stamp = now.to_msg()
        tf_out.header.frame_id = self._parent_frame
        tf_out.child_frame_id = self._child_frame
        tf_out.transform.translation.x = float(part_parent.x + nx)
        tf_out.transform.translation.y = float(part_parent.y + ny)
        tf_out.transform.translation.z = float(part_parent.z)
        tf_out.transform.rotation.w = 1.0
        self._broadcaster.sendTransform(tf_out)


def main(args: Optional[list[str]] = None) -> None:
    """Ponto de entrada do nó ``mock_part_tf_publisher``."""
    rclpy.init(args=args)
    node = MockPartTfPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
