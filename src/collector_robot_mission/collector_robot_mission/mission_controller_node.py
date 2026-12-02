"""Nó ROS 2 (/mission_controller) da Máquina de Estados Global da missão."""

from __future__ import annotations

import math
from typing import Optional

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, ColorRGBA, Int32, String
from std_srvs.srv import SetBool, Trigger
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray

from .exploration_planner import ExplorerConfig, VisualCoverageExplorer
from .mission_state_machine import (
    DEFAULT_PATROL_WAYPOINTS,
    DEFAULT_STORAGE_FALLBACK_SLOT,
    DEFAULT_STORAGE_PRE_ENTRY,
    DEFAULT_STORAGE_SLOTS,
    MissionConfig,
    MissionInput,
    MissionOutput,
    MissionState,
    MissionStateMachine,
    NavStatus,
    PartCandidate,
    Point2D,
    SubPhase,
    Waypoint2D,
    normalize_angle,
    parse_flat_waypoints,
    quaternion_to_yaw,
    transform_point_3d,
    yaw_to_quaternion,
)


def _stamp_to_ns(sec: int, nanosec: int) -> int:
    return int(sec) * 1_000_000_000 + int(nanosec)


def _flatten_waypoints(waypoints: tuple[Waypoint2D, ...]) -> list[float]:
    flat: list[float] = []
    for wp in waypoints:
        flat.extend([float(wp.x), float(wp.y), float(wp.yaw)])
    return flat


class MissionControllerNode(Node):
    """Orquestra Nav2, visão computacional, controle fino e sucção."""

    def __init__(self) -> None:
        super().__init__('mission_controller')

        cfg, auto_start = self._declare_and_load_parameters()
        self._explorer: Optional[VisualCoverageExplorer] = None
        if cfg.exploration_mode == 'nbv_coverage':
            self._explorer = VisualCoverageExplorer(
                ExplorerConfig(
                    storage_center_x=cfg.storage_center_x,
                    storage_center_y=cfg.storage_center_y,
                    storage_size_x=cfg.storage_size_x,
                    storage_size_y=cfg.storage_size_y,
                    storage_exclusion_margin_m=cfg.storage_exclusion_margin_m,
                    min_station_clearance_m=cfg.min_station_clearance_m,
                    min_station_spacing_m=cfg.min_station_spacing_m,
                    camera_min_range_m=cfg.camera_min_range_m,
                    camera_max_range_m=cfg.camera_max_range_m,
                    camera_half_fov_rad=cfg.camera_half_fov_rad,
                    min_station_gain_cells=cfg.min_station_gain_cells,
                    scan_min_local_unseen_cells=cfg.scan_min_local_unseen_cells,
                    coverage_reset_threshold=cfg.coverage_reset_threshold,
                    unreachable_station_ttl_sec=cfg.unreachable_station_ttl_sec,
                )
            )

        self._fsm = MissionStateMachine(
            cfg, enabled=auto_start, explorer=self._explorer
        )

        self._tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # Estado de sensores e módulos conectados
        self._has_odom = False
        self._odom_pose: Optional[Waypoint2D] = None
        self._odom_v = 0.0
        self._odom_omega = 0.0

        self._has_part_detected_topic = False
        self._part_detected_flag = False
        self._part_detected_rx_ns = 0
        self._latest_part_pose: Optional[PoseStamped] = None
        self._latest_part_color = ''

        self._approach_state = 'IDLE'
        self._is_grasping = False

        self._rear_obstacle_dist: Optional[float] = None
        self._min_scan_dist: Optional[float] = None
        self._last_scan_ns = 0
        self._last_robot_pose_map: Optional[Waypoint2D] = None

        # Controle concorrente do ActionClient Nav2
        self._nav_status = NavStatus.IDLE
        self._active_goal_handle = None
        self._goal_seq_id = 0
        self._pending_cancel = False

        # Controle temporal e throttling de publicações
        self._last_tick_ns: Optional[int] = None
        self._last_status_pub_ns = 0
        self._last_marker_pub_ns = 0
        self._last_published_state: Optional[MissionState] = None
        self._last_published_sub: Optional[SubPhase] = None
        self._last_published_count: Optional[int] = None
        self._last_published_cov_pct: Optional[int] = None
        self._last_published_round: Optional[int] = None
        self._last_blacklist_marker_count = 0
        self._last_reason = 'initialized'
        self._was_publishing_cmd_vel = False

        reliable_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Publicadores de estado e diagnóstico
        self._state_pub = self.create_publisher(String, '/mission/state', reliable_qos)
        self._status_pub = self.create_publisher(String, '/mission/status', reliable_qos)
        self._count_pub = self.create_publisher(
            Int32, '/mission/collected_count', reliable_qos
        )
        self._marker_pub = self.create_publisher(
            MarkerArray, '/mission/debug_markers', reliable_qos
        )
        self._cmd_vel_pub = self.create_publisher(Twist, self._cmd_vel_topic, 10)

        # Subscritores (visão, controle fino, sucção, odometria, LiDAR, mapa/keepout)
        self.create_subscription(
            Bool, self._part_detected_topic, self._part_detected_cb, reliable_qos
        )
        self.create_subscription(
            PoseStamped, self._part_pose_topic, self._part_pose_cb, reliable_qos
        )
        self.create_subscription(
            String, self._part_color_topic, self._part_color_cb, reliable_qos
        )
        self.create_subscription(
            String, self._approach_state_topic, self._approach_state_cb, reliable_qos
        )
        self.create_subscription(
            Bool, self._vacuum_grasping_topic, self._grasping_cb, reliable_qos
        )
        self.create_subscription(Odometry, self._odom_topic, self._odom_cb, 10)
        self.create_subscription(
            LaserScan, self._scan_topic, self._scan_cb, qos_profile_sensor_data
        )
        if self._explorer is not None:
            self.create_subscription(
                OccupancyGrid, self._map_topic, self._map_cb, map_qos
            )
            self.create_subscription(
                OccupancyGrid, self._keepout_mask_topic, self._keepout_mask_cb, map_qos
            )

        # Serviço operacional da missão (/mission_controller/set_enabled)
        self.create_service(SetBool, '~/set_enabled', self._set_enabled_cb)

        # Clientes de serviço e Action Nav2
        self._approach_enable_client = self.create_client(
            SetBool, self._approach_set_enabled_service
        )
        self._approach_release_client = self.create_client(
            Trigger, self._approach_release_service
        )
        self._vacuum_switch_client = self.create_client(
            SetBool, self._vacuum_switch_service
        )
        self._nav_client = ActionClient(
            self, NavigateToPose, self._navigate_to_pose_action
        )

        period_sec = 1.0 / max(1.0, self._control_rate_hz)
        self._timer = self.create_timer(period_sec, self._control_loop)

        self.get_logger().info(
            f'mission_controller pronto: mode={cfg.exploration_mode}, '
            f'{len(cfg.patrol_waypoints)} waypoints fallback, '
            f'{len(cfg.storage_slots)} slots em storage_zone '
            f'({cfg.storage_center_x:.2f}, {cfg.storage_center_y:.2f}), '
            f'auto_start={auto_start}'
        )

    def _declare_and_load_parameters(self) -> tuple[MissionConfig, bool]:
        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('auto_start', True)

        # Frames e tópicos/serviços/action
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_footprint')
        self.declare_parameter('part_frame', 'part_frame')
        self.declare_parameter('part_detected_topic', '/vision/part_detected')
        self.declare_parameter('part_pose_topic', '/detected_part/pose')
        self.declare_parameter('part_color_topic', '/vision/part_color')
        self.declare_parameter('approach_state_topic', '/approach_controller/state')
        self.declare_parameter(
            'approach_set_enabled_service', '/approach_controller/set_enabled'
        )
        self.declare_parameter(
            'approach_release_service', '/approach_controller/release'
        )
        self.declare_parameter('vacuum_grasping_topic', '/vacuum_gripper/grasping')
        self.declare_parameter('vacuum_switch_service', '/vacuum_gripper/switch')
        self.declare_parameter('navigate_to_pose_action', '/navigate_to_pose')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('keepout_mask_topic', '/keepout_filter_mask')
        self.declare_parameter('detection_timeout_sec', 0.6)
        self.declare_parameter('retreat_rear_cone_half_angle_rad', 0.52)
        self.declare_parameter('publish_debug_markers', True)

        # Waypoints e slots em listas planas compatíveis com rclpy
        self.declare_parameter(
            'patrol_waypoints_flat', _flatten_waypoints(DEFAULT_PATROL_WAYPOINTS)
        )
        self.declare_parameter(
            'patrol_waypoint_names',
            [wp.name for wp in DEFAULT_PATROL_WAYPOINTS],
        )
        self.declare_parameter(
            'storage_pre_entry',
            [
                float(DEFAULT_STORAGE_PRE_ENTRY.x),
                float(DEFAULT_STORAGE_PRE_ENTRY.y),
                float(DEFAULT_STORAGE_PRE_ENTRY.yaw),
            ],
        )
        self.declare_parameter(
            'storage_slots_flat', _flatten_waypoints(DEFAULT_STORAGE_SLOTS)
        )
        self.declare_parameter(
            'storage_slot_names',
            [wp.name for wp in DEFAULT_STORAGE_SLOTS],
        )
        self.declare_parameter(
            'storage_fallback_slot',
            [
                float(DEFAULT_STORAGE_FALLBACK_SLOT.x),
                float(DEFAULT_STORAGE_FALLBACK_SLOT.y),
                float(DEFAULT_STORAGE_FALLBACK_SLOT.yaw),
            ],
        )

        self._control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        auto_start = bool(self.get_parameter('auto_start').value)

        self._map_frame = str(self.get_parameter('map_frame').value)
        self._robot_base_frame = str(self.get_parameter('robot_base_frame').value)
        self._part_frame = str(self.get_parameter('part_frame').value)
        self._part_detected_topic = str(self.get_parameter('part_detected_topic').value)
        self._part_pose_topic = str(self.get_parameter('part_pose_topic').value)
        self._part_color_topic = str(self.get_parameter('part_color_topic').value)
        self._approach_state_topic = str(
            self.get_parameter('approach_state_topic').value
        )
        self._approach_set_enabled_service = str(
            self.get_parameter('approach_set_enabled_service').value
        )
        self._approach_release_service = str(
            self.get_parameter('approach_release_service').value
        )
        self._vacuum_grasping_topic = str(
            self.get_parameter('vacuum_grasping_topic').value
        )
        self._vacuum_switch_service = str(
            self.get_parameter('vacuum_switch_service').value
        )
        self._navigate_to_pose_action = str(
            self.get_parameter('navigate_to_pose_action').value
        )
        self._cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self._odom_topic = str(self.get_parameter('odom_topic').value)
        self._scan_topic = str(self.get_parameter('scan_topic').value)
        self._map_topic = str(self.get_parameter('map_topic').value)
        self._keepout_mask_topic = str(self.get_parameter('keepout_mask_topic').value)
        self._detection_timeout_sec = float(
            self.get_parameter('detection_timeout_sec').value
        )
        self._retreat_rear_cone_half_angle_rad = float(
            self.get_parameter('retreat_rear_cone_half_angle_rad').value
        )
        self._publish_debug_markers = bool(
            self.get_parameter('publish_debug_markers').value
        )

        patrol_flat = list(self.get_parameter('patrol_waypoints_flat').value)
        patrol_names = list(self.get_parameter('patrol_waypoint_names').value)
        patrol_waypoints = parse_flat_waypoints(patrol_flat, patrol_names, prefix='wp')

        pre_vals = list(self.get_parameter('storage_pre_entry').value)
        if len(pre_vals) != 3:
            raise ValueError(
                f'storage_pre_entry deve ter 3 valores [x, y, yaw]; recebeu {len(pre_vals)}.'
            )
        storage_pre_entry = Waypoint2D(
            x=float(pre_vals[0]),
            y=float(pre_vals[1]),
            yaw=normalize_angle(float(pre_vals[2])),
            name='storage_pre_entry',
        )

        slots_flat = list(self.get_parameter('storage_slots_flat').value)
        slot_names = list(self.get_parameter('storage_slot_names').value)
        storage_slots = parse_flat_waypoints(slots_flat, slot_names, prefix='slot')

        fb_vals = list(self.get_parameter('storage_fallback_slot').value)
        if len(fb_vals) != 3:
            raise ValueError(
                'storage_fallback_slot deve ter 3 valores [x, y, yaw]; '
                f'recebeu {len(fb_vals)}.'
            )
        storage_fallback_slot = Waypoint2D(
            x=float(fb_vals[0]),
            y=float(fb_vals[1]),
            yaw=normalize_angle(float(fb_vals[2])),
            name='slot_fallback_center',
        )

        defaults = MissionConfig()
        scalar_fields = {
            'storage_center_x': float,
            'storage_center_y': float,
            'storage_size_x': float,
            'storage_size_y': float,
            'storage_exclusion_margin_m': float,
            'waypoint_dwell_sec': float,
            'detection_confirm_sec': float,
            'max_trigger_distance_m': float,
            'min_trigger_x_bf_m': float,
            'patrol_goal_timeout_sec': float,
            'nav_retry_delay_sec': float,
            'exploration_mode': str,
            'map_wait_timeout_sec': float,
            'min_station_clearance_m': float,
            'min_station_spacing_m': float,
            'camera_min_range_m': float,
            'camera_max_range_m': float,
            'camera_half_fov_rad': float,
            'min_station_gain_cells': int,
            'scan_min_local_unseen_cells': int,
            'coverage_reset_threshold': float,
            'scan_angular_vel_rad_s': float,
            'scan_max_angle_rad': float,
            'scan_min_wall_clearance_m': float,
            'unreachable_station_ttl_sec': float,
            'blacklist_ttl_sec': float,
            'blacklist_radius_m': float,
            'nav_cancel_timeout_sec': float,
            'stop_settle_sec': float,
            'stop_v_thresh': float,
            'stop_w_thresh': float,
            'approach_start_timeout_sec': float,
            'approach_timeout_sec': float,
            'catch_timeout_sec': float,
            'catch_verify_timeout_sec': float,
            'transport_goal_timeout_sec': float,
            'max_transport_retries': int,
            'pre_entry_skip_radius_m': float,
            'drop_confirm_sec': float,
            'drop_recovery_settle_sec': float,
            'release_confirm_sec': float,
            'release_timeout_sec': float,
            'release_settle_sec': float,
            'retreat_speed_mps': float,
            'retreat_min_distance_m': float,
            'retreat_max_distance_m': float,
            'retreat_exit_clearance_m': float,
            'retreat_timeout_sec': float,
            'retreat_rear_stop_dist_m': float,
            'retreat_stop_sec': float,
            'post_storage_cooldown_sec': float,
        }

        kwargs: dict = {
            'patrol_waypoints': patrol_waypoints,
            'storage_pre_entry': storage_pre_entry,
            'storage_slots': storage_slots,
            'storage_fallback_slot': storage_fallback_slot,
        }
        for name, caster in scalar_fields.items():
            self.declare_parameter(name, getattr(defaults, name))
            kwargs[name] = caster(self.get_parameter(name).value)

        mode = str(kwargs['exploration_mode']).strip().lower()
        if mode not in ('nbv_coverage', 'waypoints'):
            self.get_logger().warning(
                f"exploration_mode='{mode}' inválido; usando 'nbv_coverage'."
            )
            mode = 'nbv_coverage'
        kwargs['exploration_mode'] = mode

        return MissionConfig(**kwargs), auto_start

    # ------------------------------------------------------------------
    # Callbacks de sensores, módulos e serviço da missão
    # ------------------------------------------------------------------
    def _part_detected_cb(self, msg: Bool) -> None:
        self._has_part_detected_topic = True
        self._part_detected_flag = bool(msg.data)
        self._part_detected_rx_ns = self.get_clock().now().nanoseconds

    def _part_pose_cb(self, msg: PoseStamped) -> None:
        self._latest_part_pose = msg

    def _part_color_cb(self, msg: String) -> None:
        self._latest_part_color = str(msg.data)

    def _approach_state_cb(self, msg: String) -> None:
        self._approach_state = str(msg.data).strip() or 'IDLE'

    def _grasping_cb(self, msg: Bool) -> None:
        self._is_grasping = bool(msg.data)

    def _odom_cb(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        self._odom_pose = Waypoint2D(
            x=float(pos.x),
            y=float(pos.y),
            yaw=quaternion_to_yaw(ori.x, ori.y, ori.z, ori.w),
        )
        self._odom_v = float(msg.twist.twist.linear.x)
        self._odom_omega = float(msg.twist.twist.angular.z)
        self._has_odom = True

    def _scan_cb(self, msg: LaserScan) -> None:
        min_valid = max(float(msg.range_min), 0.05)
        max_valid = float(msg.range_max)
        half_cone = self._retreat_rear_cone_half_angle_rad
        best_rear: Optional[float] = None
        best_all: Optional[float] = None
        for idx, rng in enumerate(msg.ranges):
            if not math.isfinite(rng) or rng < min_valid or rng > max_valid:
                continue
            r_val = float(rng)
            if best_all is None or r_val < best_all:
                best_all = r_val
            angle = msg.angle_min + idx * msg.angle_increment
            if abs(normalize_angle(angle - math.pi)) <= half_cone:
                if best_rear is None or r_val < best_rear:
                    best_rear = r_val
        self._rear_obstacle_dist = best_rear
        self._min_scan_dist = best_all
        self._last_scan_ns = self.get_clock().now().nanoseconds

    def _map_cb(self, msg: OccupancyGrid) -> None:
        if self._explorer is None:
            return
        seed = self._last_robot_pose_map or self._lookup_robot_pose_map()
        stations = self._explorer.update_map(
            width=msg.info.width,
            height=msg.info.height,
            resolution=msg.info.resolution,
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y,
            data=msg.data,
            seed_pose=seed,
        )
        self.get_logger().info(
            f'Mapa recebido ({msg.info.width}x{msg.info.height}, '
            f'res={msg.info.resolution:.3f} m): {stations} estações NBV, '
            f'{self._explorer.total_inspectable_cells} células inspecionáveis.'
        )

    def _keepout_mask_cb(self, msg: OccupancyGrid) -> None:
        if self._explorer is None:
            return
        stations = self._explorer.update_keepout_mask(
            width=msg.info.width,
            height=msg.info.height,
            resolution=msg.info.resolution,
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y,
            data=msg.data,
        )
        self.get_logger().info(
            f'Keepout mask recebida ({msg.info.width}x{msg.info.height}): '
            f'{stations} estações NBV (cobertura preservada='
            f'{self._explorer.coverage_ratio * 100.0:.1f}%).'
        )

    def _set_enabled_cb(
        self, request: SetBool.Request, response: SetBool.Response
    ) -> SetBool.Response:
        out = self._fsm.set_enabled(bool(request.data), nav_status=self._nav_status)
        self._execute_output(out)
        self._publish_status(self.get_clock().now(), out, force=True)
        response.success = True
        response.message = (
            'Missão habilitada (PATRULHA).'
            if request.data
            else 'Missão pausada em WAIT_READY.'
        )
        self.get_logger().info(f'set_enabled({request.data}): {response.message}')
        return response

    # ------------------------------------------------------------------
    # Integração Nav2 (Action /navigate_to_pose) com proteção de concorrência
    # ------------------------------------------------------------------
    def _send_nav_goal(self, waypoint: Waypoint2D) -> None:
        if not self._nav_client.server_is_ready():
            self.get_logger().warning(
                f'Action {self._navigate_to_pose_action} indisponível ao enviar '
                f'"{waypoint.name}".',
                throttle_duration_sec=2.0,
            )
            self._nav_status = NavStatus.ABORTED
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = self._map_frame
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(waypoint.x)
        goal_msg.pose.pose.position.y = float(waypoint.y)
        goal_msg.pose.pose.position.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(waypoint.yaw)
        goal_msg.pose.pose.orientation.x = qx
        goal_msg.pose.pose.orientation.y = qy
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw

        self._goal_seq_id += 1
        seq = self._goal_seq_id
        self._active_goal_handle = None
        self._pending_cancel = False
        self._nav_status = NavStatus.ACTIVE

        self.get_logger().info(
            f'Nav2 goal [{seq}] -> "{waypoint.name or "goal"}" '
            f'({waypoint.x:.2f}, {waypoint.y:.2f}, yaw={waypoint.yaw:.2f})'
        )
        send_future = self._nav_client.send_goal_async(goal_msg)
        send_future.add_done_callback(
            lambda fut, goal_seq=seq: self._on_nav_goal_response(fut, goal_seq)
        )

    def _on_nav_goal_response(self, future, goal_seq: int) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001
            if goal_seq == self._goal_seq_id:
                self.get_logger().error(f'Falha no envio da meta Nav2 [{goal_seq}]: {exc}')
                self._nav_status = NavStatus.ABORTED
            return

        if goal_seq != self._goal_seq_id:
            if goal_handle.accepted:
                goal_handle.cancel_goal_async()
            return

        if not goal_handle.accepted:
            self.get_logger().warning(f'Meta Nav2 [{goal_seq}] rejeitada pelo servidor.')
            self._active_goal_handle = None
            self._pending_cancel = False
            self._nav_status = NavStatus.ABORTED
            return

        self._active_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda fut, gs=goal_seq: self._on_nav_result(fut, gs)
        )

        if self._pending_cancel:
            self._pending_cancel = False
            self._cancel_active_nav_goal()

    def _cancel_active_nav_goal(self) -> None:
        if self._active_goal_handle is not None:
            self._nav_status = NavStatus.CANCELING
            seq = self._goal_seq_id
            cancel_future = self._active_goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(
                lambda fut, gs=seq: self._on_nav_cancel_done(fut, gs)
            )
            return

        if self._nav_status == NavStatus.ACTIVE:
            self._pending_cancel = True
            self._nav_status = NavStatus.CANCELING

    def _on_nav_cancel_done(self, future, goal_seq: int) -> None:
        if goal_seq != self._goal_seq_id:
            return
        try:
            future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f'Exceção ao cancelar meta Nav2 [{goal_seq}]: {exc}'
            )

    def _on_nav_result(self, future, goal_seq: int) -> None:
        if goal_seq != self._goal_seq_id:
            return
        self._active_goal_handle = None
        self._pending_cancel = False
        try:
            wrapped = future.result()
            status = wrapped.status
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Falha ao obter resultado Nav2 [{goal_seq}]: {exc}')
            self._nav_status = NavStatus.ABORTED
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            self._nav_status = NavStatus.SUCCEEDED
        elif status == GoalStatus.STATUS_CANCELED:
            self._nav_status = NavStatus.CANCELED
        else:
            self._nav_status = NavStatus.ABORTED

    # ------------------------------------------------------------------
    # Chamadas de serviço para controle fino e vácuo
    # ------------------------------------------------------------------
    def _call_approach_set_enabled(self, enable: bool) -> None:
        if not self._approach_enable_client.service_is_ready():
            self.get_logger().warning(
                f'Serviço {self._approach_set_enabled_service} indisponível.'
            )
            return
        req = SetBool.Request()
        req.data = bool(enable)
        future = self._approach_enable_client.call_async(req)
        future.add_done_callback(
            lambda fut, cmd=enable: self._on_set_bool_response(
                fut, f'approach_set_enabled({cmd})'
            )
        )

    def _call_release_vacuum(self) -> None:
        if self._approach_release_client.service_is_ready():
            req = Trigger.Request()
            future = self._approach_release_client.call_async(req)
            future.add_done_callback(self._on_approach_release_response)
            return
        self._call_vacuum_switch_async(False)

    def _on_approach_release_response(self, future) -> None:
        try:
            res = future.result()
            if res.success:
                self.get_logger().info(f'approach_release -> "{res.message}"')
                return
            self.get_logger().warning(
                f'approach_release retornou falha ("{res.message}"); '
                'usando fallback direto /vacuum_gripper/switch(false).'
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f'Falha em approach_release ({exc}); usando fallback direto.'
            )
        self._call_vacuum_switch_async(False)

    def _call_vacuum_switch_async(self, enable: bool) -> None:
        if not self._vacuum_switch_client.service_is_ready():
            self.get_logger().warning(
                f'Serviço {self._vacuum_switch_service} indisponível.'
            )
            return
        req = SetBool.Request()
        req.data = bool(enable)
        future = self._vacuum_switch_client.call_async(req)
        future.add_done_callback(
            lambda fut, cmd=enable: self._on_set_bool_response(
                fut, f'vacuum_switch({cmd})'
            )
        )

    def _on_set_bool_response(self, future, label: str) -> None:
        try:
            res = future.result()
            self.get_logger().info(
                f'{label} -> success={res.success}, msg="{res.message}"'
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Erro na chamada assíncrona {label}: {exc}')

    # ------------------------------------------------------------------
    # TF2: pose do robô em map e projeção da peça para map
    # ------------------------------------------------------------------
    def _is_stamp_fresh(self, sec: int, nanosec: int, now_ns: int) -> bool:
        stamp_ns = _stamp_to_ns(sec, nanosec)
        if stamp_ns == 0:
            return True
        age_sec = (now_ns - stamp_ns) / 1e9
        return -0.25 <= age_sec <= self._detection_timeout_sec

    def _lookup_robot_pose_map(self) -> Optional[Waypoint2D]:
        try:
            tf_msg = self._tf_buffer.lookup_transform(
                self._map_frame, self._robot_base_frame, Time()
            )
        except tf2_ros.TransformException:
            return None
        t = tf_msg.transform.translation
        q = tf_msg.transform.rotation
        return Waypoint2D(
            x=float(t.x),
            y=float(t.y),
            yaw=quaternion_to_yaw(q.x, q.y, q.z, q.w),
        )

    def _transform_point_between_frames(
        self,
        target_frame: str,
        source_frame: str,
        px: float,
        py: float,
        pz: float,
        stamp,
    ) -> Optional[tuple[float, float, float]]:
        if source_frame == target_frame:
            return (px, py, pz)

        stamp_ns = _stamp_to_ns(stamp.sec, stamp.nanosec)
        lookup_time = Time.from_msg(stamp) if stamp_ns != 0 else Time()
        try:
            tf_msg = self._tf_buffer.lookup_transform(
                target_frame, source_frame, lookup_time
            )
        except tf2_ros.TransformException:
            try:
                tf_msg = self._tf_buffer.lookup_transform(
                    target_frame, source_frame, Time()
                )
            except tf2_ros.TransformException:
                return None

        t = tf_msg.transform.translation
        q = tf_msg.transform.rotation
        return transform_point_3d(
            px,
            py,
            pz,
            float(t.x),
            float(t.y),
            float(t.z),
            float(q.x),
            float(q.y),
            float(q.z),
            float(q.w),
        )

    def _resolve_part_candidate(self, now_ns: int) -> Optional[PartCandidate]:
        if self._has_part_detected_topic:
            if not self._part_detected_flag:
                return None
            if (now_ns - self._part_detected_rx_ns) / 1e9 > self._detection_timeout_sec:
                return None

        # 1. Tenta via /detected_part/pose transformando para map via TF2
        msg = self._latest_part_pose
        if msg is not None and self._is_stamp_fresh(
            msg.header.stamp.sec, msg.header.stamp.nanosec, now_ns
        ):
            src_frame = msg.header.frame_id or self._robot_base_frame
            px = float(msg.pose.position.x)
            py = float(msg.pose.position.y)
            pz = float(msg.pose.position.z)
            pt_map = self._transform_point_between_frames(
                self._map_frame, src_frame, px, py, pz, msg.header.stamp
            )
            if pt_map is not None:
                pt_bf = self._transform_point_between_frames(
                    self._robot_base_frame, src_frame, px, py, pz, msg.header.stamp
                )
                return PartCandidate(
                    point_map=Point2D(pt_map[0], pt_map[1]),
                    point_bf=Point2D(pt_bf[0], pt_bf[1]) if pt_bf is not None else None,
                    color=self._latest_part_color,
                )

        # 2. Fallback via TF direto part_frame -> map
        try:
            tf_map_part = self._tf_buffer.lookup_transform(
                self._map_frame, self._part_frame, Time()
            )
        except tf2_ros.TransformException:
            return None

        if not self._is_stamp_fresh(
            tf_map_part.header.stamp.sec, tf_map_part.header.stamp.nanosec, now_ns
        ):
            return None

        t_map = tf_map_part.transform.translation
        point_bf: Optional[Point2D] = None
        try:
            tf_bf_part = self._tf_buffer.lookup_transform(
                self._robot_base_frame, self._part_frame, Time()
            )
            t_bf = tf_bf_part.transform.translation
            point_bf = Point2D(float(t_bf.x), float(t_bf.y))
        except tf2_ros.TransformException:
            point_bf = None

        return PartCandidate(
            point_map=Point2D(float(t_map.x), float(t_map.y)),
            point_bf=point_bf,
            color=self._latest_part_color,
        )

    # ------------------------------------------------------------------
    # Malha principal da FSM global
    # ------------------------------------------------------------------
    def _control_loop(self) -> None:
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        if now_ns == 0:
            return

        if self._last_tick_ns is None:
            dt = 1.0 / max(1.0, self._control_rate_hz)
        else:
            dt = (now_ns - self._last_tick_ns) / 1e9
            dt = max(0.001, min(0.50, dt))
        self._last_tick_ns = now_ns
        now_sec = now_ns * 1e-9

        robot_pose_map = self._lookup_robot_pose_map()
        if robot_pose_map is not None:
            self._last_robot_pose_map = robot_pose_map
        localization_ready = robot_pose_map is not None
        nav_ready = self._nav_client.server_is_ready()

        if self._explorer is not None and robot_pose_map is not None:
            if self._explorer.is_ready and not self._explorer.has_seed_pose:
                self._explorer.set_seed_pose(robot_pose_map)
            if self._explorer.is_ready and not self._is_grasping:
                self._explorer.mark_camera_fov(
                    robot_pose_map.x, robot_pose_map.y, robot_pose_map.yaw
                )

        part_candidate = self._resolve_part_candidate(now_ns)
        scan_fresh = self._last_scan_ns > 0 and (now_ns - self._last_scan_ns) <= 1_000_000_000
        rear_obs = self._rear_obstacle_dist if scan_fresh else None
        min_obs = self._min_scan_dist if scan_fresh else None

        prev_state = self._fsm.state
        prev_sub = self._fsm.sub_phase

        output = self._fsm.step(
            MissionInput(
                dt=dt,
                now_sec=now_sec,
                nav_ready=nav_ready,
                localization_ready=localization_ready,
                nav_status=self._nav_status,
                robot_pose_map=robot_pose_map,
                odom_pose=self._odom_pose if self._has_odom else None,
                odom_v=self._odom_v,
                odom_omega=self._odom_omega,
                approach_state=self._approach_state,
                is_grasping=self._is_grasping,
                part_candidate=part_candidate,
                rear_obstacle_dist=rear_obs,
                min_obstacle_dist=min_obs,
            )
        )

        self._execute_output(output)

        if output.state != prev_state or output.sub_phase != prev_sub:
            self.get_logger().info(
                f'FSM Global: {prev_state.value}/{prev_sub.value} -> '
                f'{output.state.value}/{output.sub_phase.value} ({output.reason})'
            )
        elif (
            output.state == MissionState.PATRULHA
            and output.sub_phase == SubPhase.WAIT_READY
            and (not nav_ready or not localization_ready)
        ):
            self.get_logger().info(
                f'Aguardando prontidão para iniciar missão: nav_ready={nav_ready}, '
                f'tf_map_bf={localization_ready}...',
                throttle_duration_sec=3.0,
            )

        self._publish_status(now, output)
        self._publish_markers(now, now_sec, robot_pose_map)

    def _execute_output(self, output: MissionOutput) -> None:
        if output.cancel_nav_goal:
            self._cancel_active_nav_goal()

        if output.approach_set_enabled is not None:
            self._call_approach_set_enabled(output.approach_set_enabled)

        if output.release_vacuum:
            self._call_release_vacuum()

        if output.publish_cmd_vel:
            self._publish_twist(output.cmd_v, output.cmd_omega)
            self._was_publishing_cmd_vel = True
        else:
            self._was_publishing_cmd_vel = False

        if output.send_nav_goal is not None:
            self._send_nav_goal(output.send_nav_goal)

    def _publish_twist(self, v: float, omega: float) -> None:
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(omega)
        self._cmd_vel_pub.publish(msg)

    # ------------------------------------------------------------------
    # Publicações de estado e marcadores RViz2
    # ------------------------------------------------------------------
    def _publish_status(
        self, now: Time, output: MissionOutput, force: bool = False
    ) -> None:
        now_ns = now.nanoseconds
        cur_count = self._fsm.collected_count
        nbv_active = self._fsm.using_nbv_exploration and self._explorer is not None
        cov_pct = (
            int(round(self._explorer.coverage_ratio * 100.0))
            if nbv_active and self._explorer is not None
            else None
        )
        cur_round = (
            int(self._explorer.sweep_round)
            if nbv_active and self._explorer is not None
            else None
        )
        changed = (
            output.state != self._last_published_state
            or output.sub_phase != self._last_published_sub
            or cur_count != self._last_published_count
            or cov_pct != self._last_published_cov_pct
            or cur_round != self._last_published_round
            or output.reason != self._last_reason
        )
        periodic_due = (now_ns - self._last_status_pub_ns) >= 500_000_000  # 2 Hz

        if not (force or changed or periodic_due):
            return

        state_msg = String()
        state_msg.data = output.state.value
        self._state_pub.publish(state_msg)

        status_msg = String()
        if nbv_active and cov_pct is not None and cur_round is not None:
            status_msg.data = (
                f'{output.state.value}:{output.sub_phase.value} | '
                f'cov={cov_pct}% | round={cur_round} | collected={cur_count} | '
                f'drops={self._fsm.drop_recovery_count} | reason={output.reason}'
            )
        else:
            wp_total = len(self._fsm.config.patrol_waypoints)
            wp_idx = self._fsm.current_waypoint_index + 1
            status_msg.data = (
                f'{output.state.value}:{output.sub_phase.value} | '
                f'wp={wp_idx}/{wp_total} | collected={cur_count} | '
                f'drops={self._fsm.drop_recovery_count} | reason={output.reason}'
            )
        self._status_pub.publish(status_msg)

        count_msg = Int32()
        count_msg.data = cur_count
        self._count_pub.publish(count_msg)

        self._last_published_state = output.state
        self._last_published_sub = output.sub_phase
        self._last_published_count = cur_count
        self._last_published_cov_pct = cov_pct
        self._last_published_round = cur_round
        self._last_reason = output.reason
        self._last_status_pub_ns = now_ns

    @staticmethod
    def _rect_line_strip(
        marker_id: int,
        namespace: str,
        stamp,
        frame_id: str,
        cx: float,
        cy: float,
        half_x: float,
        half_y: float,
        z: float,
        rgba: tuple[float, float, float, float],
        width: float = 0.03,
    ) -> Marker:
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = frame_id
        m.ns = namespace
        m.id = marker_id
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = width
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        corners = [
            (cx - half_x, cy - half_y),
            (cx + half_x, cy - half_y),
            (cx + half_x, cy + half_y),
            (cx - half_x, cy + half_y),
            (cx - half_x, cy - half_y),
        ]
        for px, py in corners:
            pt = Point()
            pt.x = float(px)
            pt.y = float(py)
            pt.z = float(z)
            m.points.append(pt)
        return m

    def _publish_markers(
        self, now: Time, now_sec: float, robot_pose_map: Optional[Waypoint2D]
    ) -> None:
        if not self._publish_debug_markers or self._marker_pub.get_subscription_count() == 0:
            return
        now_ns = now.nanoseconds
        if (now_ns - self._last_marker_pub_ns) < 1_000_000_000:  # 1 Hz leve
            return
        self._last_marker_pub_ns = now_ns

        stamp = now.to_msg()
        cfg = self._fsm.config
        markers = MarkerArray()
        nbv_active = self._fsm.using_nbv_exploration and self._explorer is not None

        if nbv_active and self._explorer is not None:
            # 1. Cobertura visual (grade grossa 0.25 m em 1 único CUBE_LIST)
            cov_pts = self._explorer.get_coarse_covered_points(cell_size_m=0.25)
            cov_m = Marker()
            cov_m.header.stamp = stamp
            cov_m.header.frame_id = self._map_frame
            cov_m.ns = 'exploration_coverage'
            cov_m.id = 500
            cov_m.type = Marker.CUBE_LIST
            if cov_pts:
                cov_m.action = Marker.ADD
                cov_m.pose.orientation.w = 1.0
                cov_m.scale.x = 0.24
                cov_m.scale.y = 0.24
                cov_m.scale.z = 0.012
                cov_m.color.r, cov_m.color.g, cov_m.color.b, cov_m.color.a = (
                    0.15,
                    0.85,
                    0.35,
                    0.25,
                )
                for cx, cy in cov_pts:
                    pt = Point()
                    pt.x = float(cx)
                    pt.y = float(cy)
                    pt.z = 0.006
                    cov_m.points.append(pt)
            else:
                cov_m.action = Marker.DELETE
            markers.markers.append(cov_m)

            # 2. Estações NBV (1 único SPHERE_LIST: amarelo = pendente, verde = coberta)
            st_status = self._explorer.get_station_status()
            st_m = Marker()
            st_m.header.stamp = stamp
            st_m.header.frame_id = self._map_frame
            st_m.ns = 'exploration_stations'
            st_m.id = 501
            st_m.type = Marker.SPHERE_LIST
            if st_status:
                st_m.action = Marker.ADD
                st_m.pose.orientation.w = 1.0
                st_m.scale.x = 0.16
                st_m.scale.y = 0.16
                st_m.scale.z = 0.16
                for sx, sy, covered, _gain in st_status:
                    pt = Point()
                    pt.x = float(sx)
                    pt.y = float(sy)
                    pt.z = 0.05
                    st_m.points.append(pt)
                    col = ColorRGBA()
                    if covered:
                        col.r, col.g, col.b, col.a = (0.15, 0.90, 0.25, 0.85)
                    else:
                        col.r, col.g, col.b, col.a = (1.0, 0.85, 0.10, 0.90)
                    st_m.colors.append(col)
            else:
                st_m.action = Marker.DELETE
            markers.markers.append(st_m)

            # 3. Alvo NBV atual (seta ciano brilhante)
            tgt = self._fsm.active_patrol_goal
            tgt_m = Marker()
            tgt_m.header.stamp = stamp
            tgt_m.header.frame_id = self._map_frame
            tgt_m.ns = 'exploration_target'
            tgt_m.id = 502
            tgt_m.type = Marker.ARROW
            tgt_m.action = Marker.ADD
            tgt_m.pose.position.x = float(tgt.x)
            tgt_m.pose.position.y = float(tgt.y)
            tgt_m.pose.position.z = 0.08
            qx, qy, qz, qw = yaw_to_quaternion(tgt.yaw)
            tgt_m.pose.orientation.x = qx
            tgt_m.pose.orientation.y = qy
            tgt_m.pose.orientation.z = qz
            tgt_m.pose.orientation.w = qw
            tgt_m.scale.x = 0.45
            tgt_m.scale.y = 0.09
            tgt_m.scale.z = 0.09
            tgt_m.color.r, tgt_m.color.g, tgt_m.color.b, tgt_m.color.a = (
                0.0,
                0.95,
                1.0,
                0.95,
            )
            markers.markers.append(tgt_m)
        else:
            # Modo clássico: waypoints de patrulha fixos
            for idx, wp in enumerate(cfg.patrol_waypoints):
                m = Marker()
                m.header.stamp = stamp
                m.header.frame_id = self._map_frame
                m.ns = 'patrol_waypoints'
                m.id = idx
                m.type = Marker.ARROW
                m.action = Marker.ADD
                m.pose.position.x = float(wp.x)
                m.pose.position.y = float(wp.y)
                m.pose.position.z = 0.05
                qx, qy, qz, qw = yaw_to_quaternion(wp.yaw)
                m.pose.orientation.x = qx
                m.pose.orientation.y = qy
                m.pose.orientation.z = qz
                m.pose.orientation.w = qw
                is_cur = idx == self._fsm.current_waypoint_index
                m.scale.x = 0.42 if is_cur else 0.30
                m.scale.y = 0.08 if is_cur else 0.05
                m.scale.z = 0.08 if is_cur else 0.05
                if is_cur:
                    m.color.r, m.color.g, m.color.b, m.color.a = (0.1, 0.95, 0.2, 0.95)
                else:
                    m.color.r, m.color.g, m.color.b, m.color.a = (0.2, 0.65, 0.95, 0.65)
                markers.markers.append(m)

        # Contorno físico da baia e da zona de exclusão
        markers.markers.append(
            self._rect_line_strip(
                marker_id=100,
                namespace='storage_bay',
                stamp=stamp,
                frame_id=self._map_frame,
                cx=cfg.storage_center_x,
                cy=cfg.storage_center_y,
                half_x=0.5 * cfg.storage_size_x,
                half_y=0.5 * cfg.storage_size_y,
                z=0.03,
                rgba=(0.15, 0.75, 1.0, 0.9),
                width=0.03,
            )
        )
        markers.markers.append(
            self._rect_line_strip(
                marker_id=101,
                namespace='storage_exclusion',
                stamp=stamp,
                frame_id=self._map_frame,
                cx=cfg.storage_center_x,
                cy=cfg.storage_center_y,
                half_x=0.5 * cfg.storage_size_x + cfg.storage_exclusion_margin_m,
                half_y=0.5 * cfg.storage_size_y + cfg.storage_exclusion_margin_m,
                z=0.02,
                rgba=(1.0, 0.65, 0.1, 0.75),
                width=0.025,
            )
        )

        # Pré-entrada em +X
        pre = Marker()
        pre.header.stamp = stamp
        pre.header.frame_id = self._map_frame
        pre.ns = 'storage_pre_entry'
        pre.id = 102
        pre.type = Marker.ARROW
        pre.action = Marker.ADD
        pre.pose.position.x = float(cfg.storage_pre_entry.x)
        pre.pose.position.y = float(cfg.storage_pre_entry.y)
        pre.pose.position.z = 0.06
        qx, qy, qz, qw = yaw_to_quaternion(cfg.storage_pre_entry.yaw)
        pre.pose.orientation.x = qx
        pre.pose.orientation.y = qy
        pre.pose.orientation.z = qz
        pre.pose.orientation.w = qw
        pre.scale.x = 0.38
        pre.scale.y = 0.07
        pre.scale.z = 0.07
        pre.color.r, pre.color.g, pre.color.b, pre.color.a = (0.85, 0.25, 0.95, 0.9)
        markers.markers.append(pre)

        # Slots de depósito
        for idx, slot in enumerate(cfg.storage_slots):
            s = Marker()
            s.header.stamp = stamp
            s.header.frame_id = self._map_frame
            s.ns = 'storage_slots'
            s.id = 200 + idx
            s.type = Marker.SPHERE
            s.action = Marker.ADD
            s.pose.position.x = float(slot.x)
            s.pose.position.y = float(slot.y)
            s.pose.position.z = 0.03
            s.pose.orientation.w = 1.0
            is_cur = idx == self._fsm.storage_slot_index
            s.scale.x = 0.11 if is_cur else 0.07
            s.scale.y = 0.11 if is_cur else 0.07
            s.scale.z = 0.11 if is_cur else 0.07
            if is_cur:
                s.color.r, s.color.g, s.color.b, s.color.a = (1.0, 0.9, 0.1, 0.95)
            else:
                s.color.r, s.color.g, s.color.b, s.color.a = (0.8, 0.8, 0.85, 0.45)
            markers.markers.append(s)

        # Blacklist temporária ativa
        active_bl = self._fsm.blacklist.active_entries(now_sec)
        for idx, entry in enumerate(active_bl):
            bl = Marker()
            bl.header.stamp = stamp
            bl.header.frame_id = self._map_frame
            bl.ns = 'blacklist'
            bl.id = 300 + idx
            bl.type = Marker.CYLINDER
            bl.action = Marker.ADD
            bl.pose.position.x = float(entry.point.x)
            bl.pose.position.y = float(entry.point.y)
            bl.pose.position.z = 0.02
            bl.pose.orientation.w = 1.0
            diam = 2.0 * cfg.blacklist_radius_m
            bl.scale.x = diam
            bl.scale.y = diam
            bl.scale.z = 0.02
            bl.color.r, bl.color.g, bl.color.b, bl.color.a = (0.95, 0.15, 0.15, 0.45)
            markers.markers.append(bl)

        for idx in range(len(active_bl), self._last_blacklist_marker_count):
            del_m = Marker()
            del_m.header.stamp = stamp
            del_m.header.frame_id = self._map_frame
            del_m.ns = 'blacklist'
            del_m.id = 300 + idx
            del_m.action = Marker.DELETE
            markers.markers.append(del_m)
        self._last_blacklist_marker_count = len(active_bl)

        # Texto flutuante com estado global acima do robô
        txt = Marker()
        txt.header.stamp = stamp
        txt.header.frame_id = self._map_frame
        txt.ns = 'mission_state_text'
        txt.id = 400
        txt.type = Marker.TEXT_VIEW_FACING
        if robot_pose_map is not None:
            txt.action = Marker.ADD
            txt.pose.position.x = float(robot_pose_map.x)
            txt.pose.position.y = float(robot_pose_map.y)
            txt.pose.position.z = 0.48
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.16
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = (1.0, 1.0, 1.0, 0.95)
            if nbv_active and self._explorer is not None:
                cov_pct = int(round(self._explorer.coverage_ratio * 100.0))
                txt.text = (
                    f'{self._fsm.state.value} ({self._fsm.sub_phase.value})\n'
                    f'cov: {cov_pct}% (R{self._explorer.sweep_round}) | '
                    f'coletadas: {self._fsm.collected_count}'
                )
            else:
                txt.text = (
                    f'{self._fsm.state.value} ({self._fsm.sub_phase.value})\n'
                    f'coletadas: {self._fsm.collected_count}'
                )
        else:
            txt.action = Marker.DELETE
        markers.markers.append(txt)

        self._marker_pub.publish(markers)

    def shutdown_cleanup(self) -> None:
        """Cancela navegação e zera /cmd_vel apenas se este nó estiver publicando."""
        if self._nav_status in (NavStatus.ACTIVE, NavStatus.CANCELING):
            self._cancel_active_nav_goal()
        if self._was_publishing_cmd_vel:
            self._publish_twist(0.0, 0.0)


def main(args: Optional[list[str]] = None) -> None:
    """Ponto de entrada do nó ``/mission_controller``."""
    rclpy.init(args=args)
    node = MissionControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
