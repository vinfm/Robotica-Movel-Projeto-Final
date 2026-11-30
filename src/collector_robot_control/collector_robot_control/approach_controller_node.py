"""Nó ROS 2 de controle fino de posicionamento e acoplamento por sucção."""

from __future__ import annotations

import math
from typing import Optional

from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray

from .approach_state_machine import (
    ApproachConfig,
    ApproachState,
    ApproachStateMachine,
    ControlInput,
    ControlOutput,
)
from .kinematics import (
    Point3D,
    Pose2D,
    TransformData,
    extract_corridor_obstacles,
    quaternion_to_yaw,
    transform_point,
)

_FALLBACK_SCAN_TF = TransformData(
    tx=-0.045, ty=0.0, tz=0.155, qx=0.0, qy=0.0, qz=0.0, qw=1.0
)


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


def _stamp_to_ns(sec: int, nanosec: int) -> int:
    return int(sec) * 1_000_000_000 + int(nanosec)


class ApproachControllerNode(Node):
    """Controla ``/cmd_vel`` e ``/vacuum_gripper/switch`` durante a coleta fina."""

    def __init__(self) -> None:
        super().__init__('approach_controller')

        cfg = self._declare_and_load_parameters()
        self._fsm = ApproachStateMachine(cfg)

        self._tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # Estado de sensores e comunicação
        self._has_odom = False
        self._odom_pose = Pose2D(0.0, 0.0, 0.0)
        self._odom_v = 0.0
        self._odom_omega = 0.0
        self._is_grasping = False
        self._latest_pose_msg: Optional[PoseStamped] = None

        self._last_visual_stamp_ns: Optional[int] = None
        self._logged_zero_stamp_tf = False
        self._gripper_tf_synced = False
        self._auto_started = False

        self._front_obstacle_x_bf: Optional[float] = None
        self._rear_obstacle_dist_bf: Optional[float] = None
        self._last_scan_stamp_ns: Optional[int] = None
        self._scan_tf_cache: dict[str, TransformData] = {}
        self._logged_scan_tf_fallback: bool = False

        self._last_tick_ns: Optional[int] = None
        self._last_state_pub_ns: int = 0
        self._last_published_state: Optional[ApproachState] = None
        self._last_marker_pub_ns: int = 0
        self._last_locked_visible: Optional[bool] = None

        # Publicadores
        self._cmd_vel_pub = self.create_publisher(Twist, self._cmd_vel_topic, 10)
        self._state_pub = self.create_publisher(String, '~/state', 10)
        self._error_pub = self.create_publisher(Vector3Stamped, '~/debug_error', 10)
        self._marker_pub = self.create_publisher(MarkerArray, '~/debug_markers', 10)

        # Subscritores
        self.create_subscription(Odometry, self._odom_topic, self._odom_cb, 10)
        self.create_subscription(
            Bool, self._vacuum_grasping_topic, self._grasping_cb, 10
        )
        if cfg.enable_scan_safety:
            self.create_subscription(
                LaserScan, self._scan_topic, self._scan_cb, qos_profile_sensor_data
            )
        if self._input_mode in ('pose_topic', 'auto'):
            self.create_subscription(
                PoseStamped, self._pose_topic, self._pose_cb, 10
            )

        # Serviços expostos para integração com a FSM global (/mission_controller)
        self.create_service(SetBool, '~/set_enabled', self._set_enabled_cb)
        self.create_service(Trigger, '~/release', self._release_cb)

        # Cliente assíncrono do plugin de sucção no Gazebo
        self._vacuum_client = self.create_client(
            SetBool, self._vacuum_switch_service
        )

        period_sec = 1.0 / max(1.0, self._control_rate_hz)
        self._timer = self.create_timer(period_sec, self._control_loop)

        self.get_logger().info(
            f'approach_controller pronto (input_mode={self._input_mode}, '
            f'target_frame={self._target_frame}, auto_start={self._auto_start}, '
            f'x_target={cfg.gripper_offset_x + cfg.suction_standoff_x:.3f} m)'
        )

    def _declare_and_load_parameters(self) -> ApproachConfig:
        self.declare_parameter('control_rate_hz', 25.0)
        self.declare_parameter('auto_start', False)
        self.declare_parameter('input_mode', 'auto')
        self.declare_parameter('target_frame', 'part_frame')
        self.declare_parameter('pose_topic', '/detected_part/pose')
        self.declare_parameter('robot_base_frame', 'base_footprint')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('gripper_frame', 'vacuum_gripper_link')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('scan_timeout_sec', 1.0)
        self.declare_parameter('vacuum_switch_service', '/vacuum_gripper/switch')
        self.declare_parameter('vacuum_grasping_topic', '/vacuum_gripper/grasping')
        self.declare_parameter('target_timeout_sec', 0.5)
        self.declare_parameter('publish_debug_markers', True)

        self._control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self._auto_start = bool(self.get_parameter('auto_start').value)
        self._input_mode = str(self.get_parameter('input_mode').value).lower()
        self._target_frame = str(self.get_parameter('target_frame').value)
        self._pose_topic = str(self.get_parameter('pose_topic').value)
        self._robot_base_frame = str(self.get_parameter('robot_base_frame').value)
        self._odom_frame = str(self.get_parameter('odom_frame').value)
        self._gripper_frame = str(self.get_parameter('gripper_frame').value)
        self._cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self._odom_topic = str(self.get_parameter('odom_topic').value)
        self._scan_topic = str(self.get_parameter('scan_topic').value)
        self._scan_timeout_sec = float(
            self.get_parameter('scan_timeout_sec').value
        )
        self._vacuum_switch_service = str(
            self.get_parameter('vacuum_switch_service').value
        )
        self._vacuum_grasping_topic = str(
            self.get_parameter('vacuum_grasping_topic').value
        )
        self._target_timeout_sec = float(
            self.get_parameter('target_timeout_sec').value
        )
        self._publish_debug_markers = bool(
            self.get_parameter('publish_debug_markers').value
        )

        if self._input_mode not in ('tf', 'pose_topic', 'auto'):
            self.get_logger().warning(
                f"input_mode='{self._input_mode}' inválido; usando 'auto'."
            )
            self._input_mode = 'auto'

        defaults = ApproachConfig()
        cfg_fields = {
            'gripper_offset_x': float,
            'gripper_offset_y': float,
            'gripper_offset_z': float,
            'suction_standoff_x': float,
            'min_safe_x': float,
            'x_tolerance': float,
            'y_tolerance': float,
            'yaw_tolerance': float,
            'align_enter_rad': float,
            'align_exit_rad': float,
            'kp_linear': float,
            'kp_angular': float,
            'max_linear_vel_far': float,
            'max_linear_vel_near': float,
            'max_linear_vel_final': float,
            'min_linear_vel': float,
            'max_reverse_vel': float,
            'near_distance_x': float,
            'far_distance_x': float,
            'max_angular_vel': float,
            'max_angular_vel_final': float,
            'min_angular_vel': float,
            'max_linear_accel': float,
            'max_angular_accel': float,
            'enable_odom_lock': bool,
            'lock_distance_x': float,
            'lock_dropout_distance_x': float,
            'min_clean_samples': int,
            'ema_alpha': float,
            'max_jump_m': float,
            'jump_confirm_frames': int,
            'close_backoff_x': float,
            'close_lateral_backoff_y': float,
            'backoff_distance_m': float,
            'backoff_speed': float,
            'backoff_timeout_sec': float,
            'settle_duration_sec': float,
            'settle_max_sec': float,
            'settle_v_thresh': float,
            'settle_w_thresh': float,
            'catch_timeout_sec': float,
            'grasp_confirm_sec': float,
            'wait_target_timeout_sec': float,
            'target_loss_grace_sec': float,
            'final_lock_timeout_sec': float,
            'max_retries': int,
            'enable_scan_safety': bool,
            'safety_corridor_half_width_m': float,
            'front_obstacle_stop_x_bf': float,
            'rear_obstacle_stop_dist_bf': float,
            'max_front_obstacle_retries': int,
        }

        kwargs = {}
        for name, caster in cfg_fields.items():
            default_val = getattr(defaults, name)
            self.declare_parameter(name, default_val)
            kwargs[name] = caster(self.get_parameter(name).value)

        return ApproachConfig(**kwargs)

    # ------------------------------------------------------------------
    # Callbacks de sensores e serviços
    # ------------------------------------------------------------------
    def _odom_cb(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        self._odom_pose = Pose2D(
            x=float(pos.x),
            y=float(pos.y),
            yaw=quaternion_to_yaw(ori.x, ori.y, ori.z, ori.w),
        )
        self._odom_v = float(msg.twist.twist.linear.x)
        self._odom_omega = float(msg.twist.twist.angular.z)
        self._has_odom = True

    def _grasping_cb(self, msg: Bool) -> None:
        self._is_grasping = bool(msg.data)

    def _pose_cb(self, msg: PoseStamped) -> None:
        self._latest_pose_msg = msg

    def _scan_cb(self, msg: LaserScan) -> None:
        scan_frame = msg.header.frame_id or 'base_scan'
        scan_tf = self._scan_tf_cache.get(scan_frame)
        if scan_tf is None:
            if scan_frame == self._robot_base_frame:
                scan_tf = TransformData(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
                self._scan_tf_cache[scan_frame] = scan_tf
            else:
                try:
                    tf_msg = self._tf_buffer.lookup_transform(
                        self._robot_base_frame, scan_frame, Time()
                    )
                    scan_tf = _tf_msg_to_data(tf_msg)
                    self._scan_tf_cache[scan_frame] = scan_tf
                except tf2_ros.TransformException:
                    scan_tf = _FALLBACK_SCAN_TF
                    if not self._logged_scan_tf_fallback:
                        self._logged_scan_tf_fallback = True
                        self.get_logger().warning(
                            f'TF {self._robot_base_frame} -> {scan_frame} ainda indisponível; '
                            'usando fallback URDF para leitura de /scan.'
                        )

        front_x, rear_d = extract_corridor_obstacles(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            scan_tf,
            self._fsm.config.safety_corridor_half_width_m,
        )
        self._front_obstacle_x_bf = front_x
        self._rear_obstacle_dist_bf = rear_d

        stamp_ns = _stamp_to_ns(msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp_ns == 0:
            stamp_ns = self.get_clock().now().nanoseconds
        self._last_scan_stamp_ns = stamp_ns if stamp_ns > 0 else None

    def _set_enabled_cb(
        self, request: SetBool.Request, response: SetBool.Response
    ) -> SetBool.Response:
        if request.data:
            self._sync_gripper_offset_from_tf()
            self._last_visual_stamp_ns = None
            self._fsm.start()
            self._publish_state(force=True)
            response.success = True
            response.message = 'Controlador ativado (WAITING_TARGET).'
            self.get_logger().info('set_enabled(True): controle de aproximação iniciado.')
        else:
            out = self._fsm.stop()
            if out.publish_cmd_vel:
                self._publish_twist(0.0, 0.0)
            self._publish_state(force=True)
            response.success = True
            response.message = 'Controlador desativado (IDLE).'
            self.get_logger().info('set_enabled(False): controle pausado em IDLE.')
        return response

    def _release_cb(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        del request
        if not self._vacuum_client.service_is_ready():
            response.success = False
            response.message = (
                f'Serviço de sucção {self._vacuum_switch_service} indisponível.'
            )
            return response

        self._call_vacuum_async(False)
        response.success = True
        response.message = 'Comando assíncrono para desligar vácuo enviado.'
        return response

    def _call_vacuum_async(self, enable: bool) -> None:
        if not self._vacuum_client.service_is_ready():
            self.get_logger().warning(
                f'Serviço {self._vacuum_switch_service} ainda não está pronto.'
            )
            return

        req = SetBool.Request()
        req.data = bool(enable)
        future = self._vacuum_client.call_async(req)
        future.add_done_callback(
            lambda fut, cmd=enable: self._on_vacuum_response(fut, cmd)
        )

    def _on_vacuum_response(self, future, enable: bool) -> None:
        try:
            res = future.result()
            self.get_logger().info(
                f'Vácuo({enable}) -> success={res.success}, msg="{res.message}"'
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(
                f'Falha na chamada assíncrona de vácuo({enable}): {exc}'
            )

    # ------------------------------------------------------------------
    # Utilitários TF2
    # ------------------------------------------------------------------
    def _sync_gripper_offset_from_tf(self) -> None:
        if self._gripper_tf_synced:
            return
        try:
            tf_grip = self._tf_buffer.lookup_transform(
                self._robot_base_frame, self._gripper_frame, Time()
            )
            t = tf_grip.transform.translation
            self._fsm.update_gripper_offset(t.x, t.y, t.z)
            self._gripper_tf_synced = True
            self.get_logger().info(
                f'Offset do atuador sincronizado via TF2 ({self._gripper_frame}): '
                f'x={t.x:.3f}, y={t.y:.3f}, z={t.z:.3f} m'
            )
        except tf2_ros.TransformException:
            pass

    def _is_stamp_fresh(self, stamp_ns: int, now_ns: int) -> bool:
        if stamp_ns == 0:
            if not self._logged_zero_stamp_tf:
                self._logged_zero_stamp_tf = True
                self.get_logger().info(
                    'Transformação da peça com timestamp=0 (TF estático); '
                    'tratando como amostra válida.'
                )
            return True
        age_sec = (now_ns - stamp_ns) / 1e9
        return -0.25 <= age_sec <= self._target_timeout_sec

    def _consume_visual_stamp(self, stamp_ns: int, now_ns: int) -> bool:
        if stamp_ns == 0:
            return True
        # Protege contra reset de clock da simulacao (/clock reiniciado)
        if (
            self._last_visual_stamp_ns is not None
            and now_ns < self._last_visual_stamp_ns - 500_000_000
        ):
            self._last_visual_stamp_ns = None
        if self._last_visual_stamp_ns is None or stamp_ns > self._last_visual_stamp_ns:
            self._last_visual_stamp_ns = stamp_ns
            return True
        return False

    def _transform_bf_point_to_odom(
        self, point_bf: Point3D, lookup_time: Time
    ) -> Optional[Point3D]:
        try:
            tf_odom_bf = self._tf_buffer.lookup_transform(
                self._odom_frame, self._robot_base_frame, lookup_time
            )
            return transform_point(point_bf, _tf_msg_to_data(tf_odom_bf))
        except tf2_ros.TransformException:
            try:
                tf_odom_bf = self._tf_buffer.lookup_transform(
                    self._odom_frame, self._robot_base_frame, Time()
                )
                return transform_point(point_bf, _tf_msg_to_data(tf_odom_bf))
            except tf2_ros.TransformException:
                return None

    def _resolve_from_tf(
        self, now_ns: int
    ) -> tuple[bool, bool, Optional[Point3D], Optional[Point3D]]:
        try:
            tf_bf = self._tf_buffer.lookup_transform(
                self._robot_base_frame, self._target_frame, Time()
            )
        except tf2_ros.TransformException:
            return False, False, None, None

        stamp_ns = _stamp_to_ns(
            tf_bf.header.stamp.sec, tf_bf.header.stamp.nanosec
        )
        if not self._is_stamp_fresh(stamp_ns, now_ns):
            return False, False, None, None

        is_new = self._consume_visual_stamp(stamp_ns, now_ns)

        t = tf_bf.transform.translation
        part_bf = Point3D(float(t.x), float(t.y), float(t.z))

        lookup_time = (
            Time.from_msg(tf_bf.header.stamp) if stamp_ns != 0 else Time()
        )
        part_odom = self._transform_bf_point_to_odom(part_bf, lookup_time)

        return True, is_new, part_bf, part_odom

    def _resolve_from_pose_topic(
        self, now_ns: int
    ) -> tuple[bool, bool, Optional[Point3D], Optional[Point3D]]:
        msg = self._latest_pose_msg
        if msg is None:
            return False, False, None, None

        stamp_ns = _stamp_to_ns(msg.header.stamp.sec, msg.header.stamp.nanosec)
        if not self._is_stamp_fresh(stamp_ns, now_ns):
            return False, False, None, None

        is_new = self._consume_visual_stamp(stamp_ns, now_ns)

        src_frame = msg.header.frame_id or self._robot_base_frame
        raw_pt = Point3D(
            float(msg.pose.position.x),
            float(msg.pose.position.y),
            float(msg.pose.position.z),
        )

        if src_frame == self._robot_base_frame:
            part_bf = raw_pt
        else:
            try:
                tf_bf = self._tf_buffer.lookup_transform(
                    self._robot_base_frame, src_frame, Time()
                )
                part_bf = transform_point(raw_pt, _tf_msg_to_data(tf_bf))
            except tf2_ros.TransformException:
                return False, False, None, None

        part_odom: Optional[Point3D] = None
        if src_frame == self._odom_frame:
            part_odom = raw_pt
        else:
            lookup_time = (
                Time.from_msg(msg.header.stamp) if stamp_ns != 0 else Time()
            )
            try:
                tf_odom = self._tf_buffer.lookup_transform(
                    self._odom_frame, src_frame, lookup_time
                )
                part_odom = transform_point(raw_pt, _tf_msg_to_data(tf_odom))
            except tf2_ros.TransformException:
                try:
                    tf_odom = self._tf_buffer.lookup_transform(
                        self._odom_frame, src_frame, Time()
                    )
                    part_odom = transform_point(raw_pt, _tf_msg_to_data(tf_odom))
                except tf2_ros.TransformException:
                    part_odom = None

        return True, is_new, part_bf, part_odom

    def _resolve_target_observation(
        self, now_ns: int
    ) -> tuple[bool, bool, Optional[Point3D], Optional[Point3D]]:
        if self._input_mode == 'tf':
            return self._resolve_from_tf(now_ns)
        if self._input_mode == 'pose_topic':
            return self._resolve_from_pose_topic(now_ns)

        fresh, is_new, part_bf, part_odom = self._resolve_from_tf(now_ns)
        if fresh:
            return fresh, is_new, part_bf, part_odom
        return self._resolve_from_pose_topic(now_ns)

    def _project_locked_odom_to_bf(
        self, locked_odom: Optional[Point3D]
    ) -> Optional[Point3D]:
        if locked_odom is None:
            return None
        try:
            tf_bf_odom = self._tf_buffer.lookup_transform(
                self._robot_base_frame, self._odom_frame, Time()
            )
            return transform_point(locked_odom, _tf_msg_to_data(tf_bf_odom))
        except tf2_ros.TransformException:
            return None

    def _resolve_scan_obstacles(
        self, now_ns: int
    ) -> tuple[Optional[float], Optional[float]]:
        if not self._fsm.config.enable_scan_safety or self._last_scan_stamp_ns is None:
            return None, None
        if now_ns < self._last_scan_stamp_ns - 500_000_000:
            self._last_scan_stamp_ns = None
            return None, None
        age_sec = (now_ns - self._last_scan_stamp_ns) / 1e9
        if -0.25 <= age_sec <= self._scan_timeout_sec:
            return self._front_obstacle_x_bf, self._rear_obstacle_dist_bf
        return None, None

    # ------------------------------------------------------------------
    # Malha principal de controle
    # ------------------------------------------------------------------
    def _control_loop(self) -> None:
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        if now_ns == 0:
            return

        if not self._has_odom:
            self.get_logger().info(
                f'Aguardando odometria em {self._odom_topic}...',
                throttle_duration_sec=2.0,
            )
            return

        self._sync_gripper_offset_from_tf()

        if self._auto_start and not self._auto_started:
            self._auto_started = True
            self._last_visual_stamp_ns = None
            self._fsm.start()
            self.get_logger().info('auto_start ativo: iniciando sequência de coleta.')

        if self._last_tick_ns is None:
            dt = 1.0 / max(1.0, self._control_rate_hz)
        else:
            dt = (now_ns - self._last_tick_ns) / 1e9
            dt = max(0.001, min(0.25, dt))
        self._last_tick_ns = now_ns

        prev_state = self._fsm.state
        fresh, is_new, part_bf, part_odom = self._resolve_target_observation(now_ns)
        locked_bf = self._project_locked_odom_to_bf(self._fsm.locked_target_odom)
        front_obs, rear_obs = self._resolve_scan_obstacles(now_ns)

        output = self._fsm.step(
            ControlInput(
                dt=dt,
                odom_pose=self._odom_pose,
                odom_v=self._odom_v,
                odom_omega=self._odom_omega,
                is_grasping=self._is_grasping,
                has_fresh_visual=fresh,
                visual_is_new_sample=is_new,
                part_bf_visual=part_bf,
                part_odom_visual=part_odom,
                locked_part_bf_from_tf=locked_bf,
                front_obstacle_x_bf=front_obs,
                rear_obstacle_dist_bf=rear_obs,
            )
        )

        if output.publish_cmd_vel:
            self._publish_twist(output.v, output.omega)

        if output.vacuum_command is not None:
            self._call_vacuum_async(output.vacuum_command)

        if output.state != prev_state:
            self.get_logger().info(
                f'FSM: {prev_state.value} -> {output.state.value} ({output.reason})'
            )

        self._publish_state(now_ns=now_ns)
        self._publish_debug(now, output)

    # ------------------------------------------------------------------
    # Publicações auxiliares
    # ------------------------------------------------------------------
    def _publish_twist(self, v: float, omega: float) -> None:
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(omega)
        self._cmd_vel_pub.publish(msg)

    def _publish_state(self, force: bool = False, now_ns: Optional[int] = None) -> None:
        cur_state = self._fsm.state
        if now_ns is None:
            now_ns = self.get_clock().now().nanoseconds

        changed = cur_state != self._last_published_state
        periodic_due = (now_ns - self._last_state_pub_ns) >= 200_000_000  # 5 Hz
        if force or changed or periodic_due:
            msg = String()
            msg.data = cur_state.value
            self._state_pub.publish(msg)
            self._last_published_state = cur_state
            self._last_state_pub_ns = now_ns

    def _publish_debug(self, now: Time, output: ControlOutput) -> None:
        stamp = now.to_msg()
        if output.errors is not None:
            err_msg = Vector3Stamped()
            err_msg.header.stamp = stamp
            err_msg.header.frame_id = self._robot_base_frame
            err_msg.vector.x = float(output.errors.e_x)
            err_msg.vector.y = float(output.errors.e_y)
            err_msg.vector.z = float(output.errors.alpha)
            self._error_pub.publish(err_msg)

        if not self._publish_debug_markers:
            return
        if self._marker_pub.get_subscription_count() == 0:
            return

        now_ns = now.nanoseconds
        locked_visible = output.target_odom_locked is not None
        state_changed = locked_visible != self._last_locked_visible
        clock_reset = now_ns < self._last_marker_pub_ns
        periodic_due = (now_ns - self._last_marker_pub_ns) >= 500_000_000  # 2 Hz
        if not (state_changed or clock_reset or periodic_due):
            return
        self._last_marker_pub_ns = now_ns
        self._last_locked_visible = locked_visible

        cfg = self._fsm.config
        markers = MarkerArray()

        # Marcador 0: ponto ideal de parada (standoff) na frente da ventosa
        standoff = Marker()
        standoff.header.stamp = stamp
        standoff.header.frame_id = self._robot_base_frame
        standoff.ns = 'approach_target'
        standoff.id = 0
        standoff.type = Marker.SPHERE
        standoff.action = Marker.ADD
        standoff.pose.position.x = float(cfg.gripper_offset_x + cfg.suction_standoff_x)
        standoff.pose.position.y = float(cfg.gripper_offset_y)
        standoff.pose.position.z = float(cfg.gripper_offset_z)
        standoff.pose.orientation.w = 1.0
        standoff.scale.x = 0.03
        standoff.scale.y = 0.03
        standoff.scale.z = 0.03
        standoff.color.r = 0.1
        standoff.color.g = 0.9
        standoff.color.b = 0.2
        standoff.color.a = 0.85
        markers.markers.append(standoff)

        # Marcador 1: zona de tolerância de 3 cm ao redor de vacuum_gripper_link
        zone = Marker()
        zone.header.stamp = stamp
        zone.header.frame_id = self._robot_base_frame
        zone.ns = 'vacuum_zone'
        zone.id = 1
        zone.type = Marker.CYLINDER
        zone.action = Marker.ADD
        zone.pose.position.x = float(cfg.gripper_offset_x)
        zone.pose.position.y = float(cfg.gripper_offset_y)
        zone.pose.position.z = float(cfg.gripper_offset_z)
        zone.pose.orientation.w = 1.0
        zone.scale.x = 0.06
        zone.scale.y = 0.06
        zone.scale.z = 0.01
        zone.color.r = 0.1
        zone.color.g = 0.7
        zone.color.b = 1.0
        zone.color.a = 0.35
        markers.markers.append(zone)

        # Marcador 2: pose travada em odom durante a aproximação final
        locked_marker = Marker()
        locked_marker.header.stamp = stamp
        locked_marker.header.frame_id = self._odom_frame
        locked_marker.ns = 'approach_locked'
        locked_marker.id = 2
        locked_marker.type = Marker.SPHERE
        if output.target_odom_locked is not None:
            locked_marker.action = Marker.ADD
            locked_marker.pose.position.x = float(output.target_odom_locked.x)
            locked_marker.pose.position.y = float(output.target_odom_locked.y)
            locked_marker.pose.position.z = float(output.target_odom_locked.z)
            locked_marker.pose.orientation.w = 1.0
            locked_marker.scale.x = 0.045
            locked_marker.scale.y = 0.045
            locked_marker.scale.z = 0.045
            locked_marker.color.r = 1.0
            locked_marker.color.g = 0.85
            locked_marker.color.b = 0.1
            locked_marker.color.a = 0.9
        else:
            locked_marker.action = Marker.DELETE
        markers.markers.append(locked_marker)

        self._marker_pub.publish(markers)


def main(args: Optional[list[str]] = None) -> None:
    """Ponto de entrada do nó ``approach_controller``."""
    rclpy.init(args=args)
    node = ApproachControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        out = node._fsm.stop()  # noqa: SLF001
        if out.publish_cmd_vel:
            node._publish_twist(0.0, 0.0)  # noqa: SLF001
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
