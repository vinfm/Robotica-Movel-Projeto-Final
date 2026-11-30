#!/usr/bin/env python3
"""Exploracao automatizada de coleta de mapa SLAM na collector_house.

Guia o robo diferencial via /odom com controle proporcional suave e guarda
de seguranca baseada em /scan, percorrendo os 6 comodos da casa (incluindo
todas as portas de 0.90 m e a baia storage_zone) e fechando o loop no spawn.
"""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


DEFAULT_WAYPOINTS: List[Tuple[float, float]] = [
    # 1. Sala central e frente da storage_zone (-4.35, 0.65, entrada +X)
    (-3.20, 0.65),
    (-3.65, 0.65),
    (-2.80, 0.65),
    (-2.00, 1.25),
    (-0.65, 1.35),
    (-0.65, 4.45),
    (-1.85, 4.45),
    (-3.95, 4.10),
    (-4.15, 2.50),
    # 2. Sala noroeste via abertura Wall_99 (x=-5.15, y=3.32)
    (-5.65, 3.20),
    (-5.70, 4.10),
    (-5.70, 2.00),
    # 3. Sala sudoeste via porta de 0.90 m Wall_98 (-6.309, 0.925)
    (-6.31, 1.65),
    (-6.31, 0.25),
    (-6.05, -0.70),
    (-6.05, -3.10),
    (-6.60, -3.10),
    (-6.05, -3.10),
    (-6.05, -0.70),
    (-6.31, 0.25),
    (-6.31, 1.65),
    (-5.70, 2.00),
    (-5.65, 3.20),
    (-4.15, 2.50),
    # 4. Contorno sul da mesa central -> porta Wall_91 de 0.90 m (2.300, 0.403)
    (-4.15, 1.72),
    (-3.15, 1.45),
    (-2.60, 1.40),
    (-1.60, 0.35),
    (0.50, 0.40),
    (1.65, 0.40),
    (2.95, 0.40),
    (3.05, 2.50),
    (3.05, 4.63),
    # 5. Sala norte-central via porta de 0.90 m Wall_104 (2.300, 4.632)
    (1.60, 4.63),
    (0.55, 4.20),
    (0.55, 1.90),
    (0.55, 4.20),
    (1.60, 4.63),
    (3.05, 4.63),
    (3.05, 4.10),
    # 6. Sala nordeste (contornando table_marble) -> porta Wall_106 (6.219, -0.175)
    (6.22, 4.10),
    (6.22, 0.80),
    (6.22, -0.95),
    (5.50, -1.60),
    (5.55, -4.30),
    (5.50, -1.60),
    (6.22, -0.95),
    (6.22, 0.80),
    (4.60, 0.40),
    (2.95, 0.40),
    (1.65, 0.40),
    (0.50, 0.40),
    (-1.60, 0.35),
    # Retorno ao spawn (-2.0, 0.8) para fechamento de loop (loop closure)
    (-2.00, 0.80),
]


class AutoExploreMapNode(Node):
    """Percorre uma rota deterministica pelos 6 comodos para gerar o mapa SLAM."""

    def __init__(self) -> None:
        super().__init__('auto_explore_map')

        self.declare_parameter('max_linear_vel', 0.25)
        self.declare_parameter('max_angular_vel', 0.70)
        self.declare_parameter('goal_tolerance', 0.14)
        self.declare_parameter('safety_stop_dist', 0.22)
        self.declare_parameter('final_spin_sec', 3.0)

        self._max_v = float(self.get_parameter('max_linear_vel').value)
        self._max_w = float(self.get_parameter('max_angular_vel').value)
        self._goal_tol = float(self.get_parameter('goal_tolerance').value)
        self._safety_dist = float(self.get_parameter('safety_stop_dist').value)
        self._final_spin_sec = float(self.get_parameter('final_spin_sec').value)

        self._pose: Optional[Tuple[float, float, float]] = None
        self._front_min_dist: float = float('inf')
        self._left_min_dist: float = float('inf')
        self._right_min_dist: float = float('inf')

        self._wp_idx: int = 0
        self._done: bool = False
        self._final_spin_start_ns: Optional[int] = None
        self._last_cmd_v: float = 0.0
        self._last_log_idx: int = -1

        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.create_subscription(
            LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data
        )
        self._timer = self.create_timer(0.05, self._control_step)

        self.get_logger().info(
            f'auto_explore_map iniciado com {len(DEFAULT_WAYPOINTS)} waypoints.'
        )

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._pose = (float(p.x), float(p.y), _yaw_from_quat(q.x, q.y, q.z, q.w))

    def _scan_cb(self, msg: LaserScan) -> None:
        front_min = float('inf')
        left_min = float('inf')
        right_min = float('inf')
        angle = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                a = _wrap_angle(angle)
                if -0.45 <= a <= 0.45:
                    front_min = min(front_min, r)
                elif 0.45 < a <= 1.25:
                    left_min = min(left_min, r)
                elif -1.25 <= a < -0.45:
                    right_min = min(right_min, r)
            angle += msg.angle_increment

        self._front_min_dist = front_min
        self._left_min_dist = left_min
        self._right_min_dist = right_min

    def _publish_cmd(self, v: float, w: float) -> None:
        # Limitador simples de aceleracao linear para manter odometria estavel
        dt = 0.05
        max_dv = 0.50 * dt
        v_limited = max(self._last_cmd_v - max_dv, min(self._last_cmd_v + max_dv, v))
        self._last_cmd_v = v_limited

        cmd = Twist()
        cmd.linear.x = float(v_limited)
        cmd.angular.z = float(w)
        self._cmd_pub.publish(cmd)

    def _stop_robot(self) -> None:
        self._last_cmd_v = 0.0
        self._cmd_pub.publish(Twist())

    def _control_step(self) -> None:
        if self._done or self._pose is None:
            return

        now_ns = self.get_clock().now().nanoseconds
        if now_ns == 0:
            return

        if self._wp_idx >= len(DEFAULT_WAYPOINTS):
            if self._final_spin_start_ns is None:
                self._final_spin_start_ns = now_ns
                self.get_logger().info(
                    'Rota concluida; executando varredura angular final no spawn.'
                )
            elapsed = (now_ns - self._final_spin_start_ns) * 1e-9
            if elapsed < self._final_spin_sec:
                self._publish_cmd(0.0, 0.55)
                return
            self._stop_robot()
            self._done = True
            self.get_logger().info('Exploracao SLAM finalizada com sucesso.')
            return

        tx, ty = DEFAULT_WAYPOINTS[self._wp_idx]
        x, y, yaw = self._pose
        dx = tx - x
        dy = ty - y
        dist = math.hypot(dx, dy)

        if dist <= self._goal_tol:
            self._wp_idx += 1
            return

        if self._wp_idx != self._last_log_idx:
            self._last_log_idx = self._wp_idx
            self.get_logger().info(
                f'Waypoint [{self._wp_idx + 1}/{len(DEFAULT_WAYPOINTS)}]: '
                f'({tx:.2f}, {ty:.2f})'
            )

        heading_err = _wrap_angle(math.atan2(dy, dx) - yaw)

        # Guarda de seguranca LiDAR para evitar colisao caso haja deriva
        if self._front_min_dist < self._safety_dist and abs(heading_err) < 0.7:
            turn_dir = 1.0 if self._left_min_dist >= self._right_min_dist else -1.0
            self._publish_cmd(-0.04, turn_dir * 0.55)
            return

        w_cmd = max(-self._max_w, min(self._max_w, 1.8 * heading_err))
        if abs(heading_err) > 0.45:
            v_cmd = 0.0
        else:
            v_scale = max(0.25, math.cos(heading_err))
            v_dist = min(self._max_v, 0.65 * dist)
            v_cmd = max(0.06, v_dist * v_scale)

        self._publish_cmd(v_cmd, w_cmd)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = AutoExploreMapNode()
    try:
        while rclpy.ok() and not node._done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
