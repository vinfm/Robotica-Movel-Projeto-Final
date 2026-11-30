"""Cinemática diferencial, álgebra de quatérnios, filtros e utilitários de controle.

Módulo em Python puro (sem dependências do ROS) para garantir testabilidade unitária
direta e evitar dependências externas como ``tf_transformations``.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence


@dataclass(frozen=True)
class Point3D:
    """Ponto cartesiano 3D em metros."""

    x: float
    y: float
    z: float = 0.0


@dataclass(frozen=True)
class Pose2D:
    """Pose planar 2D (x, y em metros, yaw em radianos)."""

    x: float
    y: float
    yaw: float = 0.0


@dataclass(frozen=True)
class TransformData:
    """Transformação rígida 3D (translação + quatérnio unitário)."""

    tx: float
    ty: float
    tz: float
    qx: float
    qy: float
    qz: float
    qw: float


@dataclass(frozen=True)
class TargetErrors:
    """Erros relativos da peça em ``base_footprint`` e em relação ao atuador."""

    x_target: float
    e_x: float
    e_y: float
    alpha: float
    dist_3d_to_gripper: float
    planar_error: float


def normalize_angle(angle: float) -> float:
    """Normaliza um ângulo em radianos para o intervalo ``[-pi, pi]``."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Extrai o ângulo de guinada (yaw) a partir de um quatérnio."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm > 1e-12:
        qx /= norm
        qy /= norm
        qz /= norm
        qw /= norm
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def _cross(
    ax: float, ay: float, az: float, bx: float, by: float, bz: float
) -> tuple[float, float, float]:
    return (
        ay * bz - az * by,
        az * bx - ax * bz,
        ax * by - ay * bx,
    )


def transform_point(point: Point3D, tf: TransformData) -> Point3D:
    """Aplica ``tf`` (source -> target) a um ponto 3D usando fórmula vetorial pura."""
    norm = math.sqrt(tf.qx * tf.qx + tf.qy * tf.qy + tf.qz * tf.qz + tf.qw * tf.qw)
    if norm > 1e-12:
        qx = tf.qx / norm
        qy = tf.qy / norm
        qz = tf.qz / norm
        qw = tf.qw / norm
    else:
        qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0

    c1x, c1y, c1z = _cross(qx, qy, qz, point.x, point.y, point.z)
    c1x *= 2.0
    c1y *= 2.0
    c1z *= 2.0

    c2x, c2y, c2z = _cross(qx, qy, qz, c1x, c1y, c1z)

    rx = point.x + qw * c1x + c2x
    ry = point.y + qw * c1y + c2y
    rz = point.z + qw * c1z + c2z

    return Point3D(
        x=tf.tx + rx,
        y=tf.ty + ry,
        z=tf.tz + rz,
    )


def extract_corridor_obstacles(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    scan_tf: TransformData,
    corridor_half_width_m: float,
) -> tuple[Optional[float], Optional[float]]:
    """Projeta raios válidos do LiDAR 2D para ``base_footprint`` no corredor de segurança.

    Retorna ``(front_obstacle_x_bf, rear_obstacle_dist_bf)`` considerando apenas pontos
    com ``|y_bf| <= corridor_half_width_m``; cada valor é ``None`` se o corredor
    estiver livre naquela direção.
    """
    norm = math.sqrt(
        scan_tf.qx * scan_tf.qx
        + scan_tf.qy * scan_tf.qy
        + scan_tf.qz * scan_tf.qz
        + scan_tf.qw * scan_tf.qw
    )
    if norm > 1e-12:
        qx = scan_tf.qx / norm
        qy = scan_tf.qy / norm
        qz = scan_tf.qz / norm
        qw = scan_tf.qw / norm
    else:
        qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0

    r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
    r01 = 2.0 * (qx * qy - qw * qz)
    r10 = 2.0 * (qx * qy + qw * qz)
    r11 = 1.0 - 2.0 * (qx * qx + qz * qz)

    min_valid_r = max(0.0, float(range_min))
    half_w = max(0.0, float(corridor_half_width_m))

    front_min_x: Optional[float] = None
    rear_min_dist: Optional[float] = None

    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r <= 0.0 or r < min_valid_r:
            continue
        if range_max > 0.0 and r > range_max:
            continue

        angle = angle_min + i * angle_increment
        sx = r * math.cos(angle)
        sy = r * math.sin(angle)

        x_bf = scan_tf.tx + r00 * sx + r01 * sy
        y_bf = scan_tf.ty + r10 * sx + r11 * sy

        if abs(y_bf) <= half_w:
            if x_bf > 0.0:
                if front_min_x is None or x_bf < front_min_x:
                    front_min_x = x_bf
            elif x_bf < 0.0:
                rear_d = -x_bf
                if rear_min_dist is None or rear_d < rear_min_dist:
                    rear_min_dist = rear_d

    return front_min_x, rear_min_dist


def odom_point_to_base_footprint(point_odom: Point3D, robot_pose: Pose2D) -> Point3D:
    """Projeta um ponto do frame ``odom`` para ``base_footprint`` (z preservado)."""
    dx = point_odom.x - robot_pose.x
    dy = point_odom.y - robot_pose.y
    cos_y = math.cos(robot_pose.yaw)
    sin_y = math.sin(robot_pose.yaw)
    return Point3D(
        x=cos_y * dx + sin_y * dy,
        y=-sin_y * dx + cos_y * dy,
        z=point_odom.z,
    )


def base_footprint_point_to_odom(point_bf: Point3D, robot_pose: Pose2D) -> Point3D:
    """Projeta um ponto de ``base_footprint`` para o frame ``odom``."""
    cos_y = math.cos(robot_pose.yaw)
    sin_y = math.sin(robot_pose.yaw)
    return Point3D(
        x=robot_pose.x + cos_y * point_bf.x - sin_y * point_bf.y,
        y=robot_pose.y + sin_y * point_bf.x + cos_y * point_bf.y,
        z=point_bf.z,
    )


def twist_to_wheel_velocities(
    v: float,
    omega: float,
    wheel_separation: float = 0.286,
    wheel_radius: float = 0.035,
) -> tuple[float, float]:
    """Cinemática inversa do acionamento diferencial: retorna ``(omega_left, omega_right)``."""
    if wheel_radius <= 1e-6 or wheel_separation <= 1e-6:
        raise ValueError("wheel_radius and wheel_separation must be strictly positive")
    omega_left = (2.0 * v - omega * wheel_separation) / (2.0 * wheel_radius)
    omega_right = (2.0 * v + omega * wheel_separation) / (2.0 * wheel_radius)
    return omega_left, omega_right


def off_axis_inverse_kinematics(
    vx_tip: float, vy_tip: float, lever_arm_x: float
) -> tuple[float, float]:
    """Cinemática inversa para ponto efetuador deslocado em ``+x = lever_arm_x``.

    Mapeia a velocidade cartesiana desejada do efetuador ``(vx_tip, vy_tip)`` em
    ``(v, omega)`` da base diferencial via ``v = vx_tip`` e ``omega = vy_tip / d``.
    """
    if lever_arm_x <= 1e-6:
        raise ValueError("lever_arm_x must be strictly positive")
    return vx_tip, vy_tip / lever_arm_x


def compute_target_errors(
    part_bf: Point3D,
    gripper_bf: Point3D,
    standoff_x: float,
) -> TargetErrors:
    """Calcula os erros de alinhamento em ``base_footprint`` em torno do standoff alvo."""
    x_target = gripper_bf.x + standoff_x
    e_x = part_bf.x - x_target
    e_y = part_bf.y - gripper_bf.y
    alpha = math.atan2(e_y, max(part_bf.x, 1e-4))
    dist_3d = math.sqrt(
        (part_bf.x - gripper_bf.x) ** 2
        + (part_bf.y - gripper_bf.y) ** 2
        + (part_bf.z - gripper_bf.z) ** 2
    )
    planar_error = math.hypot(e_x, e_y)
    return TargetErrors(
        x_target=x_target,
        e_x=e_x,
        e_y=e_y,
        alpha=alpha,
        dist_3d_to_gripper=dist_3d,
        planar_error=planar_error,
    )


def clamp(val: float, lo: float, hi: float) -> float:
    """Limita ``val`` ao intervalo fechado ``[lo, hi]``."""
    if lo > hi:
        lo, hi = hi, lo
    return max(lo, min(hi, val))


def apply_min_magnitude(val: float, min_mag: float, active_condition: bool) -> float:
    """Garante magnitude mínima para vencer atrito estático quando ``active_condition`` é True."""
    if not active_condition or min_mag <= 0.0:
        return val
    if abs(val) < 1e-9:
        return 0.0
    if abs(val) < min_mag:
        return math.copysign(min_mag, val)
    return val


def scheduled_linear_limit(
    x_bf: float,
    v_near: float,
    v_far: float,
    near_dist: float,
    far_dist: float,
) -> float:
    """Escalonamento linear de teto de velocidade entre ``near_dist`` e ``far_dist``."""
    if far_dist <= near_dist:
        return v_near if x_bf <= near_dist else v_far
    if x_bf <= near_dist:
        return v_near
    if x_bf >= far_dist:
        return v_far
    ratio = (x_bf - near_dist) / (far_dist - near_dist)
    return v_near + ratio * (v_far - v_near)


def braking_velocity_limit(distance: float, max_decel: float) -> float:
    """Limite cinemático de frenagem ``sqrt(2 * a * d)`` para zerar overshoot."""
    if distance <= 0.0 or max_decel <= 0.0:
        return 0.0
    return math.sqrt(2.0 * max_decel * distance)


class SlewRateLimiter:
    """Limitador de variação por ciclo (aceleração máxima linear e angular)."""

    def __init__(self, max_linear_accel: float, max_angular_accel: float) -> None:
        self.max_linear_accel = max(0.0, float(max_linear_accel))
        self.max_angular_accel = max(0.0, float(max_angular_accel))
        self.last_v = 0.0
        self.last_omega = 0.0

    def reset(self, v: float = 0.0, omega: float = 0.0) -> None:
        """Reinicia o estado interno do limitador."""
        self.last_v = float(v)
        self.last_omega = float(omega)

    def limit(self, v_cmd: float, omega_cmd: float, dt: float) -> tuple[float, float]:
        """Limita ``(v_cmd, omega_cmd)`` respeitando ``dt`` e as acelerações máximas."""
        if dt <= 0.0:
            return self.last_v, self.last_omega

        max_dv = self.max_linear_accel * dt
        max_dw = self.max_angular_accel * dt

        dv = clamp(v_cmd - self.last_v, -max_dv, max_dv) if self.max_linear_accel > 0.0 else (v_cmd - self.last_v)
        dw = clamp(omega_cmd - self.last_omega, -max_dw, max_dw) if self.max_angular_accel > 0.0 else (omega_cmd - self.last_omega)

        self.last_v += dv
        self.last_omega += dw
        return self.last_v, self.last_omega


def _dist3d(a: Point3D, b: Point3D) -> float:
    return math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2)


class OdomTargetFilter:
    """Filtro exponencial em ``odom`` com rejeição de saltos e trava para zona de oclusão.

    Justificativa: a peça no chão é estática, enquanto a visão pode sofrer ruído
    de pixel, oclusão pela ventosa a curta distância ou troca abrupta para outro
    falso positivo. Filtrar e travar em ``odom`` elimina esse efeito nos últimos cm.
    """

    def __init__(
        self,
        alpha: float = 0.35,
        max_jump_m: float = 0.15,
        jump_confirm_frames: int = 3,
    ) -> None:
        self.alpha = clamp(float(alpha), 0.01, 1.0)
        self.max_jump_m = max(0.01, float(max_jump_m))
        self.jump_confirm_frames = max(1, int(jump_confirm_frames))

        self._filtered: Optional[Point3D] = None
        self._clean_count: int = 0
        self._locked: bool = False
        self._locked_pose: Optional[Point3D] = None
        self._candidate_pose: Optional[Point3D] = None
        self._candidate_count: int = 0

    @property
    def filtered_pose(self) -> Optional[Point3D]:
        """Retorna a estimativa filtrada atual em ``odom``."""
        return self._filtered

    @property
    def locked_pose(self) -> Optional[Point3D]:
        """Retorna a pose travada em ``odom``, se ativa."""
        return self._locked_pose

    @property
    def is_locked(self) -> bool:
        """Indica se o filtro está travado para aproximação final."""
        return self._locked

    @property
    def clean_sample_count(self) -> int:
        """Quantidade acumulada de amostras válidas consistentes."""
        return self._clean_count

    def is_ready(self, min_samples: int) -> bool:
        """Retorna True se há amostras limpas suficientes para confiar na trava."""
        return self._filtered is not None and self._clean_count >= max(1, min_samples)

    def update(self, measurement: Point3D) -> bool:
        """Atualiza o filtro com nova medição em ``odom``. Retorna True se aceita."""
        if self._locked:
            return False

        if self._filtered is None:
            self._filtered = measurement
            self._clean_count = 1
            self._candidate_pose = None
            self._candidate_count = 0
            return True

        jump = _dist3d(measurement, self._filtered)
        if jump <= self.max_jump_m:
            a = self.alpha
            self._filtered = Point3D(
                x=(1.0 - a) * self._filtered.x + a * measurement.x,
                y=(1.0 - a) * self._filtered.y + a * measurement.y,
                z=(1.0 - a) * self._filtered.z + a * measurement.z,
            )
            self._clean_count += 1
            self._candidate_pose = None
            self._candidate_count = 0
            return True

        # Rejeita saltos isolados; exige consistência antes de trocar de alvo.
        if (
            self._candidate_pose is not None
            and _dist3d(measurement, self._candidate_pose) <= self.max_jump_m
        ):
            self._candidate_count += 1
            a = self.alpha
            self._candidate_pose = Point3D(
                x=(1.0 - a) * self._candidate_pose.x + a * measurement.x,
                y=(1.0 - a) * self._candidate_pose.y + a * measurement.y,
                z=(1.0 - a) * self._candidate_pose.z + a * measurement.z,
            )
        else:
            self._candidate_pose = measurement
            self._candidate_count = 1

        if self._candidate_count >= self.jump_confirm_frames:
            self._filtered = self._candidate_pose
            self._clean_count = self._candidate_count
            self._candidate_pose = None
            self._candidate_count = 0
            return True

        return False

    def lock(self) -> Optional[Point3D]:
        """Trava a pose filtrada atual em ``odom``."""
        if self._filtered is None:
            return None
        self._locked = True
        self._locked_pose = self._filtered
        return self._locked_pose

    def unlock(self) -> None:
        """Destrava mantendo ou permitindo novas atualizações conforme o chamador."""
        self._locked = False
        self._locked_pose = None

    def reset(self) -> None:
        """Limpa todas as estimativas e travas."""
        self._filtered = None
        self._clean_count = 0
        self._locked = False
        self._locked_pose = None
        self._candidate_pose = None
        self._candidate_count = 0
