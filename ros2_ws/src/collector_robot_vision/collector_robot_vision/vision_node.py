"""No ROS 2 (/vision_node) de percepcao visual e publicacao de pose via TF2."""

import time
from typing import Dict, List, Optional, Tuple

from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped, TransformStamped
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import (
    Buffer,
    TransformBroadcaster,
    TransformException,
    TransformListener,
)
from visualization_msgs.msg import Marker

from .geometry_projection import (
    CameraIntrinsics,
    LidarScan2D,
    quaternion_to_rotation_matrix,
    rotation_matrix_to_yaw,
    transform_point_to_frame,
)
from .part_detector import ColorHsvSpec, DetectorConfig, PartDetector, default_color_specs
from .rate_limiter import RateGate, normalize_qos_reliability


class VisionNode(Node):
    """Processa imagens RGB da camera, detecta pecas e publica pose/TF2."""

    def __init__(self) -> None:
        super().__init__('vision_node')

        self._declare_parameters()
        self._load_parameters()

        self._bridge = CvBridge()
        self._detector = PartDetector(self._detector_config)
        self._process_rate_gate = RateGate(self._process_rate_hz, tolerance_sec=1e-3)
        self._debug_rate_gate = RateGate(
            self._debug_publish_rate_hz, tolerance_sec=1e-3
        )
        self._intrinsics: Optional[CameraIntrinsics] = None
        self._info_frame_id: str = ''
        self._is_grasping: bool = False
        self._latest_scan_msg: Optional[LaserScan] = None
        self._latest_scan_wall_sec: Optional[float] = None
        self._latest_scan_sim_sec: Optional[float] = None
        self._scan_logged: bool = False

        self._start_wall_sec: float = time.monotonic()
        self._last_image_wall_sec: Optional[float] = None
        self._rx_frame_count: int = 0
        self._processed_frame_count: int = 0
        self._debug_pub_count: int = 0
        self._mask_pub_count: int = 0
        self._stall_active: bool = False
        self._camera_info_logged: bool = False
        self._grasping_seen: bool = False

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._tf_broadcaster = TransformBroadcaster(self)

        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        # Mantem RELIABLE para compatibilidade com RViz2, com depth=1 para evitar
        # fila de retransmissao e backpressure sobre CycloneDDS.
        image_pub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        sub_reliability = (
            ReliabilityPolicy.BEST_EFFORT
            if self._image_qos_mode == 'best_effort'
            else ReliabilityPolicy.RELIABLE
        )
        image_sub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=self._image_qos_depth,
            reliability=sub_reliability,
            durability=DurabilityPolicy.VOLATILE,
        )

        self._detected_pub = self.create_publisher(
            Bool, '/vision/part_detected', reliable_qos
        )
        self._pose_pub = self.create_publisher(
            PoseStamped, self._part_pose_topic, reliable_qos
        )
        self._color_pub = self.create_publisher(
            String, '/vision/part_color', reliable_qos
        )
        self._marker_pub = self.create_publisher(
            Marker, '/vision/part_marker', reliable_qos
        )
        self._debug_pub = self.create_publisher(
            Image, '/vision/debug_image', image_pub_qos
        )
        self._mask_pub = self.create_publisher(
            Image, '/vision/mask', image_pub_qos
        )

        self.create_subscription(
            CameraInfo,
            self._camera_info_topic,
            self._camera_info_callback,
            image_sub_qos,
        )
        self.create_subscription(
            Image,
            self._image_topic,
            self._image_callback,
            image_sub_qos,
        )
        self.create_subscription(
            Bool,
            self._grasping_topic,
            self._grasping_callback,
            reliable_qos,
        )
        if self._enable_lidar_obstacle_filter:
            scan_sub_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.create_subscription(
                LaserScan,
                self._scan_topic,
                self._scan_callback,
                scan_sub_qos,
            )

        self._watchdog_timer = None
        if self._frame_watchdog_timeout_sec > 0.0:
            self._watchdog_clock = Clock(clock_type=ClockType.STEADY_TIME)
            self._watchdog_timer = self.create_timer(
                1.0, self._watchdog_callback, clock=self._watchdog_clock
            )

        self.get_logger().info(
            f'vision_node iniciado: image={self._image_topic}, '
            f'info={self._camera_info_topic}, pose_topic={self._part_pose_topic}, '
            f'base_frame={self._base_frame}, '
            f'tf_parent={self._tf_parent_frame} -> {self._part_frame}, '
            f'target_plane_z={self._detector_config.target_plane_z:.3f} m, '
            f'image_qos={self._image_qos_mode.upper()}(depth={self._image_qos_depth}), '
            f'process_hz={self._process_rate_hz:.1f}, '
            f'debug_hz={self._debug_publish_rate_hz:.1f}, '
            f'watchdog={self._frame_watchdog_timeout_sec:.1f}s, '
            f'lidar_filter={self._enable_lidar_obstacle_filter}'
            f'(scan={self._scan_topic}, margin={self._lidar_obstacle_margin_m:.2f}m)'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('grasping_topic', '/vacuum_gripper/grasping')
        self.declare_parameter('part_pose_topic', '/detected_part/pose')

        self.declare_parameter('image_qos_reliability', 'reliable')
        self.declare_parameter('image_qos_depth', 1)
        self.declare_parameter('process_rate_hz', 15.0)
        self.declare_parameter('debug_publish_rate_hz', 5.0)
        self.declare_parameter('frame_watchdog_timeout_sec', 3.0)

        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('camera_optical_frame', '')
        self.declare_parameter('tf_parent_frame', 'base_footprint')
        self.declare_parameter('part_frame', 'part_frame')

        self.declare_parameter('publish_tf', True)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('publish_mask', True)
        self.declare_parameter('publish_marker', True)

        self.declare_parameter('enabled_colors', ['red', 'green', 'blue'])
        self.declare_parameter('hsv_red_low1', [0, 208, 80])
        self.declare_parameter('hsv_red_high1', [4, 255, 255])
        self.declare_parameter('hsv_red_low2', [176, 208, 80])
        self.declare_parameter('hsv_red_high2', [179, 255, 255])
        self.declare_parameter('hsv_green_low', [50, 190, 75])
        self.declare_parameter('hsv_green_high', [74, 255, 255])
        self.declare_parameter('hsv_blue_low', [110, 190, 75])
        self.declare_parameter('hsv_blue_high', [126, 255, 255])

        self.declare_parameter('blur_kernel_size', 3)
        self.declare_parameter('morph_open_kernel', 5)
        self.declare_parameter('morph_close_kernel', 5)

        self.declare_parameter('min_area_px', 80.0)
        self.declare_parameter('max_area_px', 120000.0)
        self.declare_parameter('min_solidity', 0.65)
        self.declare_parameter('min_aspect_ratio', 0.35)
        self.declare_parameter('max_aspect_ratio', 2.80)

        self.declare_parameter('target_plane_z', 0.025)
        self.declare_parameter('min_range_m', 0.08)
        self.declare_parameter('max_range_m', 2.50)
        self.declare_parameter('min_physical_size_m', 0.015)
        self.declare_parameter('max_physical_size_m', 0.110)
        self.declare_parameter('min_max_physical_dim_m', 0.020)

        self.declare_parameter('enable_lidar_obstacle_filter', True)
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('lidar_obstacle_margin_m', 0.06)
        self.declare_parameter('lidar_angular_window_rad', 0.06)
        self.declare_parameter('scan_timeout_sec', 1.0)
        self.declare_parameter('lidar_fallback_x_base', -0.045)
        self.declare_parameter('lidar_fallback_y_base', 0.0)

        self.declare_parameter('gripper_x_base', 0.165)
        self.declare_parameter('gripper_y_base', 0.0)

        self.declare_parameter('roi_top_ratio', 0.0)
        self.declare_parameter('roi_bottom_ratio', 1.0)
        self.declare_parameter('roi_left_ratio', 0.0)
        self.declare_parameter('roi_right_ratio', 1.0)

        self.declare_parameter('min_confirm_frames', 3)
        self.declare_parameter('ema_alpha', 0.85)
        self.declare_parameter('hysteresis_bonus_m', 0.05)
        self.declare_parameter('max_track_jump_m', 0.20)
        self.declare_parameter('max_lost_sec', 0.25)
        self.declare_parameter('ignore_when_grasping', True)

    @staticmethod
    def _to_hsv_tuple(values: List[int]) -> Tuple[int, int, int]:
        if len(values) != 3:
            raise ValueError(f'Faixa HSV deve ter 3 componentes, recebeu {values}')
        return (int(values[0]), int(values[1]), int(values[2]))

    def _load_parameters(self) -> None:
        self._image_topic = str(self.get_parameter('image_topic').value)
        self._camera_info_topic = str(self.get_parameter('camera_info_topic').value)
        self._grasping_topic = str(self.get_parameter('grasping_topic').value)
        self._part_pose_topic = str(self.get_parameter('part_pose_topic').value)

        raw_qos_mode = str(self.get_parameter('image_qos_reliability').value)
        self._image_qos_mode, valid_qos = normalize_qos_reliability(raw_qos_mode)
        if not valid_qos:
            self.get_logger().warn(
                f"image_qos_reliability='{raw_qos_mode}' invalido; usando 'reliable'."
            )
        self._image_qos_depth = max(1, int(self.get_parameter('image_qos_depth').value))
        self._process_rate_hz = float(self.get_parameter('process_rate_hz').value)
        self._debug_publish_rate_hz = float(
            self.get_parameter('debug_publish_rate_hz').value
        )
        self._frame_watchdog_timeout_sec = float(
            self.get_parameter('frame_watchdog_timeout_sec').value
        )

        self._base_frame = str(self.get_parameter('base_frame').value)
        self._camera_optical_frame = str(
            self.get_parameter('camera_optical_frame').value
        )
        self._tf_parent_frame = str(self.get_parameter('tf_parent_frame').value)
        self._part_frame = str(self.get_parameter('part_frame').value)

        self._publish_tf = bool(self.get_parameter('publish_tf').value)
        self._publish_debug_image = bool(
            self.get_parameter('publish_debug_image').value
        )
        self._publish_mask = bool(self.get_parameter('publish_mask').value)
        self._publish_marker = bool(self.get_parameter('publish_marker').value)

        self._enable_lidar_obstacle_filter = bool(
            self.get_parameter('enable_lidar_obstacle_filter').value
        )
        self._scan_topic = str(self.get_parameter('scan_topic').value)
        self._lidar_obstacle_margin_m = float(
            self.get_parameter('lidar_obstacle_margin_m').value
        )
        self._lidar_angular_window_rad = float(
            self.get_parameter('lidar_angular_window_rad').value
        )
        self._scan_timeout_sec = float(
            self.get_parameter('scan_timeout_sec').value
        )
        self._lidar_fallback_x_base = float(
            self.get_parameter('lidar_fallback_x_base').value
        )
        self._lidar_fallback_y_base = float(
            self.get_parameter('lidar_fallback_y_base').value
        )

        specs: Dict[str, ColorHsvSpec] = default_color_specs()
        red_low1 = self._to_hsv_tuple(list(self.get_parameter('hsv_red_low1').value))
        red_high1 = self._to_hsv_tuple(list(self.get_parameter('hsv_red_high1').value))
        red_low2 = self._to_hsv_tuple(list(self.get_parameter('hsv_red_low2').value))
        red_high2 = self._to_hsv_tuple(list(self.get_parameter('hsv_red_high2').value))
        green_low = self._to_hsv_tuple(list(self.get_parameter('hsv_green_low').value))
        green_high = self._to_hsv_tuple(
            list(self.get_parameter('hsv_green_high').value)
        )
        blue_low = self._to_hsv_tuple(list(self.get_parameter('hsv_blue_low').value))
        blue_high = self._to_hsv_tuple(list(self.get_parameter('hsv_blue_high').value))

        specs['red'] = ColorHsvSpec(
            name='red',
            shape='cube',
            draw_bgr=specs['red'].draw_bgr,
            ranges=((red_low1, red_high1), (red_low2, red_high2)),
        )
        specs['green'] = ColorHsvSpec(
            name='green',
            shape='cylinder',
            draw_bgr=specs['green'].draw_bgr,
            ranges=((green_low, green_high),),
        )
        specs['blue'] = ColorHsvSpec(
            name='blue',
            shape='cube',
            draw_bgr=specs['blue'].draw_bgr,
            ranges=((blue_low, blue_high),),
        )

        enabled_colors = tuple(
            str(c) for c in self.get_parameter('enabled_colors').value
        )

        self._detector_config = DetectorConfig(
            enabled_colors=enabled_colors,
            color_specs=specs,
            blur_kernel_size=int(self.get_parameter('blur_kernel_size').value),
            morph_open_kernel=int(self.get_parameter('morph_open_kernel').value),
            morph_close_kernel=int(self.get_parameter('morph_close_kernel').value),
            min_area_px=float(self.get_parameter('min_area_px').value),
            max_area_px=float(self.get_parameter('max_area_px').value),
            min_solidity=float(self.get_parameter('min_solidity').value),
            min_aspect_ratio=float(self.get_parameter('min_aspect_ratio').value),
            max_aspect_ratio=float(self.get_parameter('max_aspect_ratio').value),
            target_plane_z=float(self.get_parameter('target_plane_z').value),
            min_range_m=float(self.get_parameter('min_range_m').value),
            max_range_m=float(self.get_parameter('max_range_m').value),
            min_physical_size_m=float(
                self.get_parameter('min_physical_size_m').value
            ),
            max_physical_size_m=float(
                self.get_parameter('max_physical_size_m').value
            ),
            min_max_physical_dim_m=float(
                self.get_parameter('min_max_physical_dim_m').value
            ),
            enable_lidar_obstacle_filter=self._enable_lidar_obstacle_filter,
            lidar_obstacle_margin_m=self._lidar_obstacle_margin_m,
            lidar_angular_window_rad=self._lidar_angular_window_rad,
            gripper_x_base=float(self.get_parameter('gripper_x_base').value),
            gripper_y_base=float(self.get_parameter('gripper_y_base').value),
            roi_top_ratio=float(self.get_parameter('roi_top_ratio').value),
            roi_bottom_ratio=float(self.get_parameter('roi_bottom_ratio').value),
            roi_left_ratio=float(self.get_parameter('roi_left_ratio').value),
            roi_right_ratio=float(self.get_parameter('roi_right_ratio').value),
            min_confirm_frames=int(self.get_parameter('min_confirm_frames').value),
            ema_alpha=float(self.get_parameter('ema_alpha').value),
            hysteresis_bonus_m=float(self.get_parameter('hysteresis_bonus_m').value),
            max_track_jump_m=float(self.get_parameter('max_track_jump_m').value),
            max_lost_sec=float(self.get_parameter('max_lost_sec').value),
            ignore_when_grasping=bool(
                self.get_parameter('ignore_when_grasping').value
            ),
        )

    def _camera_info_callback(self, msg: CameraInfo) -> None:
        fx = float(msg.k[0])
        fy = float(msg.k[4])
        cx = float(msg.k[2])
        cy = float(msg.k[5])
        if fx <= 0.0 or fy <= 0.0 or msg.width <= 0 or msg.height <= 0:
            return

        dist = tuple(float(v) for v in msg.d) if len(msg.d) > 0 else None
        self._intrinsics = CameraIntrinsics(
            fx=fx,
            fy=fy,
            cx=cx,
            cy=cy,
            width=int(msg.width),
            height=int(msg.height),
            dist_coeffs=dist,
        )
        if msg.header.frame_id:
            self._info_frame_id = msg.header.frame_id

        if not self._camera_info_logged:
            self.get_logger().info(
                f'CameraInfo recebido: {msg.width}x{msg.height}, '
                f'fx={fx:.1f}, fy={fy:.1f}, frame_id={msg.header.frame_id}'
            )
            self._camera_info_logged = True

    def _grasping_callback(self, msg: Bool) -> None:
        new_state = bool(msg.data)
        if not self._grasping_seen:
            self._grasping_seen = True
            if new_state:
                self.get_logger().info(
                    'Estado inicial de succao: grasping=True (deteccao pausada)'
                )
        elif new_state != self._is_grasping:
            self.get_logger().info(f'Mudanca de estado de succao: grasping={new_state}')
        self._is_grasping = new_state

    def _scan_callback(self, msg: LaserScan) -> None:
        self._latest_scan_msg = msg
        self._latest_scan_wall_sec = time.monotonic()
        if msg.header.stamp.sec > 0 or msg.header.stamp.nanosec > 0:
            self._latest_scan_sim_sec = (
                float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            )
        else:
            self._latest_scan_sim_sec = None

        if not self._scan_logged:
            self.get_logger().info(
                f'LaserScan recebido: frame_id={msg.header.frame_id}, '
                f'raios={len(msg.ranges)}, '
                f'angle=[{msg.angle_min:.2f}, {msg.angle_max:.2f}]'
            )
            self._scan_logged = True

    def _get_active_lidar_scan(
        self, obs_sec: float, wall_now: float
    ) -> Optional[LidarScan2D]:
        if not self._enable_lidar_obstacle_filter or self._latest_scan_msg is None:
            return None

        scan_msg = self._latest_scan_msg
        if self._scan_timeout_sec > 0.0:
            if (
                self._latest_scan_sim_sec is not None
                and obs_sec > 0.0
                and self._latest_scan_sim_sec > 0.0
            ):
                age_sec = abs(obs_sec - self._latest_scan_sim_sec)
            elif self._latest_scan_wall_sec is not None:
                age_sec = wall_now - self._latest_scan_wall_sec
            else:
                return None

            if age_sec > self._scan_timeout_sec:
                self.get_logger().warn(
                    f'LaserScan em {self._scan_topic} expirado ({age_sec:.2f}s > '
                    f'{self._scan_timeout_sec:.2f}s); usando apenas visao neste frame.',
                    throttle_duration_sec=5.0,
                )
                return None

        origin_x = self._lidar_fallback_x_base
        origin_y = self._lidar_fallback_y_base
        yaw_base = 0.0
        scan_frame = scan_msg.header.frame_id
        if scan_frame:
            try:
                tf_msg = self._tf_buffer.lookup_transform(
                    self._base_frame,
                    scan_frame,
                    rclpy.time.Time(),
                )
                trans = tf_msg.transform.translation
                rot = tf_msg.transform.rotation
                origin_x = float(trans.x)
                origin_y = float(trans.y)
                rot_matrix = quaternion_to_rotation_matrix(
                    rot.x, rot.y, rot.z, rot.w
                )
                yaw_base = rotation_matrix_to_yaw(rot_matrix)
            except (TransformException, ValueError) as exc:
                self.get_logger().warn(
                    f'TF {self._base_frame} <- {scan_frame} indisponivel ({exc}); '
                    f'usando fallback ({origin_x:.3f}, {origin_y:.3f}).',
                    throttle_duration_sec=5.0,
                )

        return LidarScan2D(
            ranges=np.asarray(scan_msg.ranges, dtype=np.float32),
            angle_min=float(scan_msg.angle_min),
            angle_max=float(scan_msg.angle_max),
            angle_increment=float(scan_msg.angle_increment),
            range_min=float(scan_msg.range_min),
            range_max=float(scan_msg.range_max),
            origin_x_base=origin_x,
            origin_y_base=origin_y,
            yaw_base=yaw_base,
        )

    def _watchdog_callback(self) -> None:
        now_wall = time.monotonic()
        ref_time = (
            self._last_image_wall_sec
            if self._last_image_wall_sec is not None
            else self._start_wall_sec
        )
        elapsed = now_wall - ref_time
        if elapsed > self._frame_watchdog_timeout_sec:
            self._stall_active = True
            self.get_logger().warn(
                f'Sem frames em {self._image_topic} ha {elapsed:.1f}s '
                f'(recebeu_antes={self._last_image_wall_sec is not None}, '
                f'rx={self._rx_frame_count}, proc={self._processed_frame_count}, '
                f'cam_info={self._intrinsics is not None}, '
                f'grasping={self._is_grasping}, '
                f'debug_subs={self._debug_pub.get_subscription_count()}, '
                f'mask_subs={self._mask_pub.get_subscription_count()})',
                throttle_duration_sec=5.0,
            )

    def _lookup_transform_components(
        self, target_frame: str, source_frame: str
    ) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        try:
            tf_msg = self._tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                rclpy.time.Time(),
            )
        except (TransformException, ValueError) as exc:
            self.get_logger().warn(
                f'Aguardando TF {target_frame} <- {source_frame}: {exc}',
                throttle_duration_sec=5.0,
            )
            return None

        trans = tf_msg.transform.translation
        rot = tf_msg.transform.rotation
        origin = np.array([trans.x, trans.y, trans.z], dtype=np.float64)
        rot_matrix = quaternion_to_rotation_matrix(rot.x, rot.y, rot.z, rot.w)
        return (origin, rot_matrix)

    def _publish_part_tf(
        self,
        stamp,
        point_base: Tuple[float, float, float],
    ) -> None:
        p_base = np.asarray(point_base, dtype=np.float64)
        if self._tf_parent_frame == self._base_frame:
            point_parent = p_base
        else:
            tf_data = self._lookup_transform_components(
                self._base_frame, self._tf_parent_frame
            )
            if tf_data is None:
                return
            origin_parent, rot_parent = tf_data
            point_parent = transform_point_to_frame(p_base, origin_parent, rot_parent)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self._tf_parent_frame
        tf_msg.child_frame_id = self._part_frame
        tf_msg.transform.translation.x = float(point_parent[0])
        tf_msg.transform.translation.y = float(point_parent[1])
        tf_msg.transform.translation.z = float(point_parent[2])
        tf_msg.transform.rotation.w = 1.0
        self._tf_broadcaster.sendTransform(tf_msg)

    def _publish_marker_msg(
        self,
        stamp,
        confirmed: bool,
        color_name: str,
        shape_name: str,
        point_base: Tuple[float, float, float],
    ) -> None:
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = self._base_frame
        marker.ns = 'detected_part'
        marker.id = 0

        if not confirmed:
            marker.action = Marker.DELETE
            self._marker_pub.publish(marker)
            return

        marker.action = Marker.ADD
        marker.type = Marker.CYLINDER if shape_name == 'cylinder' else Marker.CUBE
        marker.pose.position.x = float(point_base[0])
        marker.pose.position.y = float(point_base[1])
        marker.pose.position.z = float(point_base[2])
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.05
        marker.scale.y = 0.05
        marker.scale.z = 0.05

        rgba_map = {
            'red': (0.95, 0.10, 0.10, 0.85),
            'green': (0.10, 0.85, 0.15, 0.85),
            'blue': (0.10, 0.25, 0.95, 0.85),
        }
        r, g, b, a = rgba_map.get(color_name, (1.0, 1.0, 0.0, 0.85))
        marker.color.r = r
        marker.color.g = g
        marker.color.b = b
        marker.color.a = a
        marker.lifetime.nanosec = int(5e8)
        self._marker_pub.publish(marker)

    def _image_callback(self, msg: Image) -> None:
        try:
            self._process_image_msg(msg)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(
                f'Erro inesperado ao processar imagem: {exc}',
                throttle_duration_sec=2.0,
            )

    def _process_image_msg(self, msg: Image) -> None:
        wall_now = time.monotonic()
        self._rx_frame_count += 1
        if self._stall_active:
            prev_wall = (
                self._last_image_wall_sec
                if self._last_image_wall_sec is not None
                else self._start_wall_sec
            )
            self.get_logger().info(
                f'Recepcao de frames em {self._image_topic} retomada apos '
                f'{wall_now - prev_wall:.1f}s'
            )
            self._stall_active = False
        self._last_image_wall_sec = wall_now

        if self._intrinsics is None:
            self.get_logger().info(
                f'Aguardando CameraInfo em {self._camera_info_topic}...',
                throttle_duration_sec=5.0,
            )
            return

        optical_frame = (
            self._camera_optical_frame or msg.header.frame_id or self._info_frame_id
        )
        if not optical_frame:
            self.get_logger().warn(
                'Frame optico da camera nao informado no header nem nos parametros.',
                throttle_duration_sec=5.0,
            )
            return

        tf_data = self._lookup_transform_components(self._base_frame, optical_frame)
        if tf_data is None:
            return
        cam_origin_base, rot_base_from_opt = tf_data

        if msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0:
            now_time = self.get_clock().now()
            obs_stamp = now_time.to_msg()
            obs_sec = now_time.nanoseconds * 1e-9
        else:
            obs_stamp = msg.header.stamp
            obs_sec = float(obs_stamp.sec) + float(obs_stamp.nanosec) * 1e-9

        if not self._process_rate_gate.should_run(obs_sec):
            return

        try:
            bgr_image = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as exc:
            self.get_logger().error(
                f'Falha no cv_bridge ao converter imagem: {exc}',
                throttle_duration_sec=2.0,
            )
            return

        self._processed_frame_count += 1

        debug_wanted = (
            self._publish_debug_image
            and self._debug_pub.get_subscription_count() > 0
        )
        mask_wanted = (
            self._publish_mask
            and self._mask_pub.get_subscription_count() > 0
        )
        if debug_wanted or mask_wanted:
            publish_visuals_now = self._debug_rate_gate.should_run(wall_now)
        else:
            self._debug_rate_gate.reset()
            publish_visuals_now = False

        need_debug = debug_wanted and publish_visuals_now
        need_mask = mask_wanted and publish_visuals_now
        lidar_scan = self._get_active_lidar_scan(obs_sec, wall_now)

        result = self._detector.process(
            bgr_image=bgr_image,
            intrinsics=self._intrinsics,
            cam_origin_base=cam_origin_base,
            rot_base_from_opt=rot_base_from_opt,
            timestamp_sec=obs_sec,
            grasping=self._is_grasping,
            render_debug=need_debug,
            lidar_scan=lidar_scan,
        )

        detected_msg = Bool()
        detected_msg.data = result.confirmed
        self._detected_pub.publish(detected_msg)

        color_msg = String()
        color_msg.data = result.color if result.confirmed else ''
        self._color_pub.publish(color_msg)

        point_base = (result.x_base, result.y_base, result.z_base)
        # Durante HOLDING (selected_candidate is None), mantem part_detected=True
        # sem republicar pose/TF congelada em base_footprint com timestamp novo.
        has_fresh_pose = result.confirmed and result.selected_candidate is not None

        if has_fresh_pose:
            pose_msg = PoseStamped()
            pose_msg.header.stamp = obs_stamp
            pose_msg.header.frame_id = self._base_frame
            pose_msg.pose.position.x = result.x_base
            pose_msg.pose.position.y = result.y_base
            pose_msg.pose.position.z = result.z_base
            pose_msg.pose.orientation.w = 1.0
            self._pose_pub.publish(pose_msg)

            if self._publish_tf:
                self._publish_part_tf(obs_stamp, point_base)

        if self._publish_marker:
            if has_fresh_pose:
                self._publish_marker_msg(
                    stamp=obs_stamp,
                    confirmed=True,
                    color_name=result.color,
                    shape_name=result.shape,
                    point_base=point_base,
                )
            elif not result.confirmed:
                self._publish_marker_msg(
                    stamp=obs_stamp,
                    confirmed=False,
                    color_name=result.color,
                    shape_name=result.shape,
                    point_base=point_base,
                )

        if need_mask:
            try:
                mask_msg = self._bridge.cv2_to_imgmsg(
                    result.combined_mask, encoding='mono8'
                )
                mask_msg.header.stamp = obs_stamp
                mask_msg.header.frame_id = msg.header.frame_id
                self._mask_pub.publish(mask_msg)
                self._mask_pub_count += 1
            except CvBridgeError as exc:
                self.get_logger().error(
                    f'Falha ao publicar mascara: {exc}',
                    throttle_duration_sec=2.0,
                )

        if need_debug and result.debug_image is not None:
            try:
                debug_msg = self._bridge.cv2_to_imgmsg(
                    result.debug_image, encoding='bgr8'
                )
                debug_msg.header.stamp = obs_stamp
                debug_msg.header.frame_id = msg.header.frame_id
                self._debug_pub.publish(debug_msg)
                self._debug_pub_count += 1
            except CvBridgeError as exc:
                self.get_logger().error(
                    f'Falha ao publicar debug_image: {exc}',
                    throttle_duration_sec=2.0,
                )


def main(args=None) -> None:
    """Ponto de entrada do no /vision_node."""
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
