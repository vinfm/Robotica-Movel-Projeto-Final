import math
import pytest

from collector_robot_control.kinematics import (
    OdomTargetFilter,
    Point3D,
    Pose2D,
    SlewRateLimiter,
    TransformData,
    apply_min_magnitude,
    base_footprint_point_to_odom,
    braking_velocity_limit,
    clamp,
    compute_target_errors,
    extract_corridor_obstacles,
    normalize_angle,
    odom_point_to_base_footprint,
    off_axis_inverse_kinematics,
    quaternion_to_yaw,
    scheduled_linear_limit,
    transform_point,
    twist_to_wheel_velocities,
)


def _quat_from_rpy(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qx, qy, qz, qw


def test_normalize_and_quaternion_yaw():
    assert math.isclose(normalize_angle(3.0 * math.pi), math.pi, abs_tol=1e-6) or math.isclose(
        normalize_angle(3.0 * math.pi), -math.pi, abs_tol=1e-6
    )
    assert math.isclose(normalize_angle(-2.5 * math.pi), -0.5 * math.pi, abs_tol=1e-6)

    q90 = _quat_from_rpy(0.0, 0.0, math.pi / 2.0)
    assert math.isclose(quaternion_to_yaw(*q90), math.pi / 2.0, abs_tol=1e-6)

    q180 = _quat_from_rpy(0.0, 0.0, math.pi)
    assert math.isclose(abs(quaternion_to_yaw(*q180)), math.pi, abs_tol=1e-6)


def test_transform_point_rotations_and_camera_pitch_round_trip():
    # Rotação de +90 graus em Z + translação (1, 2, 0)
    qx, qy, qz, qw = _quat_from_rpy(0.0, 0.0, math.pi / 2.0)
    tf = TransformData(1.0, 2.0, 0.0, qx, qy, qz, qw)
    out = transform_point(Point3D(1.0, 0.0, 0.5), tf)
    assert math.isclose(out.x, 1.0, abs_tol=1e-6)
    assert math.isclose(out.y, 3.0, abs_tol=1e-6)
    assert math.isclose(out.z, 0.5, abs_tol=1e-6)

    # Round-trip com inclinação real da câmera (+0.50 rad em Y) no URDF
    cam_q = _quat_from_rpy(0.0, 0.50, 0.0)
    tf_bf_cam = TransformData(0.065, 0.0, 0.135, *cam_q)
    # Ponto em base_footprint (0.90, 0.10, 0.025) expresso em camera_link manualmente
    c, s = math.cos(0.50), math.sin(0.50)
    dx, dy, dz = 0.90 - 0.065, 0.10, 0.025 - 0.135
    pt_cam = Point3D(c * dx - s * dz, dy, s * dx + c * dz)
    pt_bf = transform_point(pt_cam, tf_bf_cam)
    assert math.isclose(pt_bf.x, 0.90, abs_tol=1e-6)
    assert math.isclose(pt_bf.y, 0.10, abs_tol=1e-6)
    assert math.isclose(pt_bf.z, 0.025, abs_tol=1e-6)


def test_odom_base_footprint_round_trip():
    pose = Pose2D(x=-2.0, y=0.55, yaw=0.30)
    pt_odom = Point3D(-1.10, 0.80, 0.025)
    pt_bf = odom_point_to_base_footprint(pt_odom, pose)
    back = base_footprint_point_to_odom(pt_bf, pose)
    assert math.isclose(back.x, pt_odom.x, abs_tol=1e-9)
    assert math.isclose(back.y, pt_odom.y, abs_tol=1e-9)
    assert math.isclose(back.z, pt_odom.z, abs_tol=1e-9)


def test_differential_and_off_axis_inverse_kinematics():
    # Movimento reto puro: v = 0.14 m/s, r = 0.035 m -> 4.0 rad/s em ambas
    wl, wr = twist_to_wheel_velocities(0.14, 0.0, wheel_separation=0.286, wheel_radius=0.035)
    assert math.isclose(wl, 4.0, abs_tol=1e-6)
    assert math.isclose(wr, 4.0, abs_tol=1e-6)

    # Giro puro CCW: omega = 1.0 rad/s, L = 0.286 -> +/- 0.143 / 0.035
    wl, wr = twist_to_wheel_velocities(0.0, 1.0, wheel_separation=0.286, wheel_radius=0.035)
    assert math.isclose(wl, -0.143 / 0.035, abs_tol=1e-6)
    assert math.isclose(wr, 0.143 / 0.035, abs_tol=1e-6)

    # Combinado
    wl, wr = twist_to_wheel_velocities(0.10, 0.50, wheel_separation=0.286, wheel_radius=0.035)
    assert wr > wl

    # Cinemática inversa do efetuador deslocado em d = 0.165 m
    v, omega = off_axis_inverse_kinematics(0.05, 0.033, lever_arm_x=0.165)
    assert math.isclose(v, 0.05, abs_tol=1e-6)
    assert math.isclose(omega, 0.20, abs_tol=1e-6)
    with pytest.raises(ValueError):
        off_axis_inverse_kinematics(0.05, 0.0, lever_arm_x=0.0)


def test_compute_target_errors_standoff_geometry():
    gripper = Point3D(0.165, 0.0, 0.032)
    part = Point3D(0.190, 0.0, 0.025)
    err = compute_target_errors(part, gripper, standoff_x=0.025)
    assert math.isclose(err.x_target, 0.190, abs_tol=1e-9)
    assert math.isclose(err.e_x, 0.0, abs_tol=1e-9)
    assert math.isclose(err.e_y, 0.0, abs_tol=1e-9)
    assert math.isclose(err.alpha, 0.0, abs_tol=1e-9)
    # sqrt(0.025^2 + 0.007^2) = 0.0259615 m (~2.6 cm)
    assert math.isclose(err.dist_3d_to_gripper, math.hypot(0.025, 0.007), abs_tol=1e-6)
    assert err.dist_3d_to_gripper < 0.030


def test_control_helpers_slew_and_braking():
    assert clamp(5.0, -1.0, 2.0) == 2.0
    assert apply_min_magnitude(0.005, 0.015, True) == 0.015
    assert apply_min_magnitude(-0.005, 0.015, True) == -0.015
    assert apply_min_magnitude(0.005, 0.015, False) == 0.005

    assert math.isclose(scheduled_linear_limit(0.25, 0.05, 0.14, 0.32, 0.55), 0.05)
    assert math.isclose(scheduled_linear_limit(0.70, 0.05, 0.14, 0.32, 0.55), 0.14)
    assert math.isclose(scheduled_linear_limit(0.435, 0.05, 0.14, 0.32, 0.55), 0.095, abs_tol=1e-6)

    assert math.isclose(braking_velocity_limit(0.08, 0.25), 0.20, abs_tol=1e-6)
    assert braking_velocity_limit(-0.01, 0.25) == 0.0

    limiter = SlewRateLimiter(max_linear_accel=0.25, max_angular_accel=1.0)
    v1, w1 = limiter.limit(0.20, 0.80, dt=0.04)
    assert math.isclose(v1, 0.01, abs_tol=1e-9)
    assert math.isclose(w1, 0.04, abs_tol=1e-9)
    limiter.reset(0.0, 0.0)
    assert limiter.last_v == 0.0 and limiter.last_omega == 0.0


def test_odom_target_filter_ema_outlier_rejection_and_lock():
    flt = OdomTargetFilter(alpha=0.5, max_jump_m=0.15, jump_confirm_frames=3)
    assert flt.update(Point3D(-1.10, 0.80, 0.025))
    assert flt.update(Point3D(-1.12, 0.80, 0.025))
    assert math.isclose(flt.filtered_pose.x, -1.11, abs_tol=1e-6)
    assert flt.is_ready(min_samples=2)

    # Salto isolado (falso positivo de 1 quadro) deve ser ignorado
    assert not flt.update(Point3D(-0.50, 0.80, 0.025))
    assert math.isclose(flt.filtered_pose.x, -1.11, abs_tol=1e-6)

    # 3 detecções consistentes no novo local (a primeira já iniciou o candidato) confirmam troca
    assert not flt.update(Point3D(-0.50, 0.80, 0.025))
    assert flt.update(Point3D(-0.50, 0.80, 0.025))
    assert math.isclose(flt.filtered_pose.x, -0.50, abs_tol=1e-6)

    # Trava ignora novas atualizações até unlock()
    locked = flt.lock()
    assert flt.is_locked
    assert locked == flt.filtered_pose
    assert not flt.update(Point3D(-0.45, 0.80, 0.025))
    assert math.isclose(flt.locked_pose.x, -0.50, abs_tol=1e-6)
    flt.unlock()
    assert not flt.is_locked


def test_extract_corridor_obstacles_projection_and_filtering():
    # Offset real do LiDAR no URDF: (-0.045, 0.0, 0.155) em base_footprint
    tf_urdf = TransformData(-0.045, 0.0, 0.155, 0.0, 0.0, 0.0, 1.0)
    angle_min = -math.pi
    angle_inc = math.pi / 4.0  # 8 raios: -pi, -3pi/4, -pi/2, -pi/4, 0, pi/4, pi/2, 3pi/4
    # Índices: 0=-pi (trás), 2=-pi/2 (direita), 4=0 (frente), 5=+pi/4, 6=+pi/2 (esquerda)
    ranges = [
        0.30,           # trás: x_bf = -0.045 - 0.30 = -0.345 (dist=0.345), y_bf=0
        0.05,           # < range_min (ignorado)
        0.14,           # direita: y_bf = -0.14 (dentro do corredor), x_bf = -0.045 (atrás) -> rear=0.045
        float("nan"),   # inválido (ignorado)
        0.30,           # frente: x_bf = -0.045 + 0.30 = 0.255, y_bf = 0
        0.35,           # +45 deg: y_bf = 0.35 * sin(pi/4) = 0.247 > 0.175 (fora do corredor!)
        float("inf"),   # inválido (ignorado)
        9.0,            # > range_max (ignorado)
    ]
    front_x, rear_d = extract_corridor_obstacles(
        ranges=ranges,
        angle_min=angle_min,
        angle_increment=angle_inc,
        range_min=0.12,
        range_max=8.0,
        scan_tf=tf_urdf,
        corridor_half_width_m=0.175,
    )
    assert math.isclose(front_x, 0.255, abs_tol=1e-6)
    assert math.isclose(rear_d, 0.045, abs_tol=1e-6)

    # LiDAR rotacionado +90 deg em Z: raio em -pi/2 aponta para +X de base_footprint
    q_rot90 = _quat_from_rpy(0.0, 0.0, math.pi / 2.0)
    tf_rot = TransformData(-0.045, 0.0, 0.155, *q_rot90)
    front_rot, rear_rot = extract_corridor_obstacles(
        ranges=[0.40, 2.0],
        angle_min=-math.pi / 2.0,
        angle_increment=math.pi / 2.0,
        range_min=0.12,
        range_max=8.0,
        scan_tf=tf_rot,
        corridor_half_width_m=0.175,
    )
    assert math.isclose(front_rot, 0.355, abs_tol=1e-6)
    assert rear_rot is None

    # Corredor livre retorna (None, None)
    f_clear, r_clear = extract_corridor_obstacles(
        ranges=[float("inf"), 0.50],
        angle_min=math.pi / 2.0,
        angle_increment=math.pi / 4.0,
        range_min=0.12,
        range_max=8.0,
        scan_tf=tf_urdf,
        corridor_half_width_m=0.175,
    )
    assert f_clear is None and r_clear is None
