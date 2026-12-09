"""Testes unitarios do pipeline de visao computacional (sem depender do Gazebo)."""

import math
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from collector_robot_vision.geometry_projection import (  # noqa: E402
    CameraIntrinsics,
    LidarScan2D,
    estimate_physical_size,
    is_occluded_by_lidar,
    project_pixel_to_plane,
    quaternion_to_rotation_matrix,
    rotation_matrix_to_yaw,
    transform_point_to_frame,
)
from collector_robot_vision.part_detector import (  # noqa: E402
    DetectorConfig,
    PartDetector,
)
from collector_robot_vision.rate_limiter import (  # noqa: E402
    RateGate,
    normalize_qos_reliability,
)


def _rot_x(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def _rot_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def _rot_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _urdf_camera_extrinsics():
    """Extrinsecos exatos do collector_robot.urdf.xacro (base_footprint -> camera_optical_frame)."""
    cam_origin_base = np.array([0.065, 0.0, 0.135], dtype=np.float64)
    rot_base_from_cam = _rot_y(0.50)
    rot_cam_from_opt = _rot_z(-math.pi / 2.0) @ _rot_x(-math.pi / 2.0)
    rot_base_from_opt = rot_base_from_cam @ rot_cam_from_opt
    return cam_origin_base, rot_base_from_cam, rot_base_from_opt


def _urdf_camera_intrinsics() -> CameraIntrinsics:
    """Intrinsecos exatos para 640x480 e HFOV = 1.047 rad do gazebo_plugins.xacro."""
    width = 640
    height = 480
    hfov = 1.047
    f = width / (2.0 * math.tan(hfov / 2.0))
    return CameraIntrinsics(fx=f, fy=f, cx=width / 2.0, cy=height / 2.0, width=width, height=height)


def _project_3d_to_pixel(
    point_base: np.ndarray,
    intrinsics: CameraIntrinsics,
    cam_origin_base: np.ndarray,
    rot_base_from_opt: np.ndarray,
) -> tuple:
    p_opt = rot_base_from_opt.T @ (point_base - cam_origin_base)
    assert p_opt[2] > 0.0
    u = intrinsics.cx + intrinsics.fx * (p_opt[0] / p_opt[2])
    v = intrinsics.cy + intrinsics.fy * (p_opt[1] / p_opt[2])
    return (u, v)


def _draw_projected_3d_box(
    image: np.ndarray,
    center_base: tuple,
    half_size_m: float,
    bgr_color: tuple,
    intrinsics: CameraIntrinsics,
    cam_origin_base: np.ndarray,
    rot_base_from_opt: np.ndarray,
    height_m: float = 0.05,
    yaw: float = 0.0,
) -> tuple:
    cx_m, cy_m, cz_m = center_base
    half_h = height_m / 2.0
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    corners_3d = []
    for dx in (-half_size_m, half_size_m):
        for dy in (-half_size_m, half_size_m):
            for dz in (-half_h, half_h):
                rx = cos_y * dx - sin_y * dy
                ry = sin_y * dx + cos_y * dy
                corners_3d.append(np.array([cx_m + rx, cy_m + ry, cz_m + dz]))

    pts_2d = np.array(
        [
            _project_3d_to_pixel(p, intrinsics, cam_origin_base, rot_base_from_opt)
            for p in corners_3d
        ],
        dtype=np.int32,
    )
    hull = cv2.convexHull(pts_2d)
    cv2.fillConvexPoly(image, hull, bgr_color)
    return _project_3d_to_pixel(
        np.array([cx_m, cy_m, cz_m]), intrinsics, cam_origin_base, rot_base_from_opt
    )


def _draw_projected_3d_cylinder(
    image: np.ndarray,
    center_base: tuple,
    radius_m: float,
    bgr_color: tuple,
    intrinsics: CameraIntrinsics,
    cam_origin_base: np.ndarray,
    rot_base_from_opt: np.ndarray,
    height_m: float = 0.05,
) -> tuple:
    cx_m, cy_m, cz_m = center_base
    half_h = height_m / 2.0
    samples_3d = []
    for k in range(24):
        ang = (2.0 * math.pi * k) / 24.0
        px = cx_m + radius_m * math.cos(ang)
        py = cy_m + radius_m * math.sin(ang)
        samples_3d.append(np.array([px, py, cz_m - half_h]))
        samples_3d.append(np.array([px, py, cz_m + half_h]))

    pts_2d = np.array(
        [
            _project_3d_to_pixel(p, intrinsics, cam_origin_base, rot_base_from_opt)
            for p in samples_3d
        ],
        dtype=np.int32,
    )
    hull = cv2.convexHull(pts_2d)
    cv2.fillConvexPoly(image, hull, bgr_color)
    return _project_3d_to_pixel(
        np.array([cx_m, cy_m, cz_m]), intrinsics, cam_origin_base, rot_base_from_opt
    )


def _sdf_rgb_to_bgr_uint8(r: float, g: float, b: float, shade: float = 1.0) -> tuple:
    return (
        int(round(255.0 * b * shade)),
        int(round(255.0 * g * shade)),
        int(round(255.0 * r * shade)),
    )


def test_quaternion_and_urdf_extrinsics():
    """Valida quaternion_to_rotation_matrix, alinhamento REP-103 e mudanca de frame."""
    cam_origin_base, rot_base_from_cam, rot_base_from_opt = _urdf_camera_extrinsics()

    # Matriz de rotacao de rot_base_from_opt convertida para quaternion e reconstruida
    trace = np.trace(rot_base_from_opt)
    qw = math.sqrt(max(0.0, 1.0 + trace)) / 2.0
    qx = (rot_base_from_opt[2, 1] - rot_base_from_opt[1, 2]) / (4.0 * qw)
    qy = (rot_base_from_opt[0, 2] - rot_base_from_opt[2, 0]) / (4.0 * qw)
    qz = (rot_base_from_opt[1, 0] - rot_base_from_opt[0, 1]) / (4.0 * qw)

    reconstructed = quaternion_to_rotation_matrix(qx, qy, qz, qw)
    np.testing.assert_allclose(reconstructed, rot_base_from_opt, atol=1e-9)

    # Eixo +Z_opt deve apontar para frente (+X) e para baixo (-Z) segundo pitch = +0.50 rad
    z_opt_in_base = rot_base_from_opt @ np.array([0.0, 0.0, 1.0])
    np.testing.assert_allclose(
        z_opt_in_base,
        np.array([math.cos(0.50), 0.0, -math.sin(0.50)]),
        atol=1e-9,
    )

    # Verifica transform_point_to_frame para camera_link
    p_base = np.array([0.90, 0.10, 0.025], dtype=np.float64)
    p_in_cam = transform_point_to_frame(p_base, cam_origin_base, rot_base_from_cam)
    p_roundtrip = cam_origin_base + rot_base_from_cam @ p_in_cam
    np.testing.assert_allclose(p_roundtrip, p_base, atol=1e-9)


def test_ray_plane_projection_accuracy_and_z_bias():
    """Valida precisao submilimetrica em plane_z=0.025 e comprova vies de plane_z=0.0."""
    cam_origin_base, _, rot_base_from_opt = _urdf_camera_extrinsics()
    intrinsics = _urdf_camera_intrinsics()

    test_points = [
        (0.90, 0.00, 0.025),   # part_red_1 a frente do spawn (-2.0, 0.8) -> (-1.10, 0.8)
        (0.20, 0.00, 0.025),   # peca proxima ao vacuum_gripper_link (x=0.165)
        (0.55, 0.18, 0.025),   # peca deslocada para esquerda
        (0.55, -0.18, 0.025),  # peca deslocada para direita
    ]

    for tx, ty, tz in test_points:
        u, v = _project_3d_to_pixel(
            np.array([tx, ty, tz]), intrinsics, cam_origin_base, rot_base_from_opt
        )
        proj = project_pixel_to_plane(
            u=u,
            v=v,
            intrinsics=intrinsics,
            cam_origin_base=cam_origin_base,
            rot_base_from_opt=rot_base_from_opt,
            plane_z=0.025,
        )
        assert proj is not None
        assert abs(proj.x - tx) < 1e-3
        assert abs(proj.y - ty) < 1e-3
        assert proj.z == pytest.approx(0.025)

    # Demonstra o erro sistematico (+22,7% em dx) se projetar part_red_1 em Z=0.0
    u_spawn, v_spawn = _project_3d_to_pixel(
        np.array([0.90, 0.0, 0.025]), intrinsics, cam_origin_base, rot_base_from_opt
    )
    proj_z0 = project_pixel_to_plane(
        u=u_spawn,
        v=v_spawn,
        intrinsics=intrinsics,
        cam_origin_base=cam_origin_base,
        rot_base_from_opt=rot_base_from_opt,
        plane_z=0.0,
    )
    assert proj_z0 is not None
    expected_x_z0 = 0.065 + (0.90 - 0.065) * (0.135 / 0.110)
    assert proj_z0.x == pytest.approx(expected_x_z0, abs=1e-4)
    assert (proj_z0.x - 0.90) > 0.18  # ~19 cm de erro no chao plano


def test_hsv_segmentation_parts_and_false_positive_rejection():
    """Detecta as 3 cores do SDF (inclusive sombreadas) e rejeita distratores do cenario."""
    cam_origin_base, _, rot_base_from_opt = _urdf_camera_extrinsics()
    intrinsics = _urdf_camera_intrinsics()
    config = DetectorConfig(min_confirm_frames=1)
    detector = PartDetector(config)

    # Fundo neutro cinza da casa/piso
    image = np.full((intrinsics.height, intrinsics.width, 3), (185, 185, 185), dtype=np.uint8)

    # Distratores reais do collector_robot_sim no campo de visao:
    # 1. Parede/piso da storage_zone (RGB 0.20, 0.28, 0.35 -> H=104, S=109)
    cv2.rectangle(image, (20, 60), (140, 140), _sdf_rgb_to_bgr_uint8(0.20, 0.28, 0.35), -1)
    # 2. Suporte da ventosa suction_mount_link (Gazebo/Orange ~ 1.0, 0.51, 0.05)
    cv2.rectangle(image, (280, 415), (360, 465), _sdf_rgb_to_bgr_uint8(1.0, 0.51, 0.05), -1)
    # 3. Disco do vacuum_gripper_link (Gazebo/Turquoise ~ 0.0, 0.80, 0.80)
    cv2.circle(image, (320, 400), 14, _sdf_rgb_to_bgr_uint8(0.0, 0.80, 0.80), -1)
    # 4. Texturas tipo tijolo (Gazebo/Bricks) e madeira (Gazebo/Wood)
    cv2.rectangle(image, (480, 60), (610, 150), (85, 100, 175), -1)
    cv2.rectangle(image, (490, 170), (610, 240), (70, 115, 165), -1)

    # Tres pecas reais coletaveis projetadas no plano Z = 0.025 (uma com sombra parcial 0.55)
    _draw_projected_3d_box(
        image, (0.52, 0.14, 0.025), 0.025,
        _sdf_rgb_to_bgr_uint8(0.95, 0.05, 0.05, shade=0.95),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )
    _draw_projected_3d_cylinder(
        image, (0.42, -0.10, 0.025), 0.025,
        _sdf_rgb_to_bgr_uint8(0.05, 0.85, 0.12, shade=0.55),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )
    _draw_projected_3d_box(
        image, (0.65, -0.02, 0.025), 0.025,
        _sdf_rgb_to_bgr_uint8(0.05, 0.15, 0.95, shade=0.90),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )

    result = detector.process(
        bgr_image=image,
        intrinsics=intrinsics,
        cam_origin_base=cam_origin_base,
        rot_base_from_opt=rot_base_from_opt,
        timestamp_sec=1.0,
        grasping=False,
        render_debug=True,
    )

    detected_colors = sorted(c.color for c in result.candidates)
    assert detected_colors == ['blue', 'green', 'red']
    assert result.confirmed is True
    # Verde esta em x=0.42 (mais proximo da garra em x=0.165)
    assert result.color == 'green'
    assert result.shape == 'cylinder'


def test_physical_size_filter_rejects_noise_and_huge_blobs():
    """Rejeita ruido pequeno e blobs grandes demais mesmo com cor saturada valida."""
    cam_origin_base, _, rot_base_from_opt = _urdf_camera_extrinsics()
    intrinsics = _urdf_camera_intrinsics()
    detector = PartDetector(DetectorConfig(min_confirm_frames=1))

    image = np.full((intrinsics.height, intrinsics.width, 3), (185, 185, 185), dtype=np.uint8)
    red_bgr = _sdf_rgb_to_bgr_uint8(0.95, 0.05, 0.05)

    # Ruido pequeno (4x4 px, abaixo de min_area_px)
    cv2.rectangle(image, (300, 240), (304, 244), red_bgr, -1)
    # Bloco gigante saturado (~0.36 m -> rejeitado por max_physical_size_m = 0.15 m)
    _draw_projected_3d_box(
        image, (0.60, 0.0, 0.025), 0.18, red_bgr,
        intrinsics, cam_origin_base, rot_base_from_opt,
    )

    result = detector.process(
        bgr_image=image,
        intrinsics=intrinsics,
        cam_origin_base=cam_origin_base,
        rot_base_from_opt=rot_base_from_opt,
        timestamp_sec=1.0,
    )
    assert len(result.candidates) == 0
    assert result.detected is False
    assert result.confirmed is False

    # Confirma tambem a funcao de tamanho fisico isoladamente
    est_w, est_h = estimate_physical_size(60, 60, 0.45, intrinsics)
    assert est_w == pytest.approx(60 * 0.45 / intrinsics.fx, rel=1e-6)
    assert est_h == pytest.approx(60 * 0.45 / intrinsics.fy, rel=1e-6)


def test_target_selection_closest_to_gripper_and_hysteresis():
    """Seleciona a peca mais proxima do vacuum_gripper_link e mantem histerese."""
    cam_origin_base, _, rot_base_from_opt = _urdf_camera_extrinsics()
    intrinsics = _urdf_camera_intrinsics()
    detector = PartDetector(DetectorConfig(min_confirm_frames=1, hysteresis_bonus_m=0.05))

    # Frame 1: azul ligeiramente mais perto (x=0.45) que vermelho (x=0.48)
    img1 = np.full((intrinsics.height, intrinsics.width, 3), (185, 185, 185), dtype=np.uint8)
    _draw_projected_3d_box(
        img1, (0.45, -0.05, 0.025), 0.025,
        _sdf_rgb_to_bgr_uint8(0.05, 0.15, 0.95),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )
    _draw_projected_3d_box(
        img1, (0.48, 0.05, 0.025), 0.025,
        _sdf_rgb_to_bgr_uint8(0.95, 0.05, 0.05),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )
    res1 = detector.process(img1, intrinsics, cam_origin_base, rot_base_from_opt, timestamp_sec=1.0)
    assert res1.color == 'blue'

    # Frame 2: vermelho fica 2 cm mais proximo (0.44 vs 0.46), dentro da histerese de 5 cm
    img2 = np.full((intrinsics.height, intrinsics.width, 3), (185, 185, 185), dtype=np.uint8)
    _draw_projected_3d_box(
        img2, (0.46, -0.05, 0.025), 0.025,
        _sdf_rgb_to_bgr_uint8(0.05, 0.15, 0.95),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )
    _draw_projected_3d_box(
        img2, (0.44, 0.05, 0.025), 0.025,
        _sdf_rgb_to_bgr_uint8(0.95, 0.05, 0.05),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )
    res2 = detector.process(img2, intrinsics, cam_origin_base, rot_base_from_opt, timestamp_sec=1.03)
    assert res2.color == 'blue'


def test_temporal_confirmation_ema_timeout_and_grasping_suppression():
    """Valida confirmacao em 3 frames, filtro EMA, timeout de perda e pausa no grasping."""
    cam_origin_base, _, rot_base_from_opt = _urdf_camera_extrinsics()
    intrinsics = _urdf_camera_intrinsics()
    detector = PartDetector(
        DetectorConfig(min_confirm_frames=3, ema_alpha=0.40, max_lost_sec=0.25)
    )

    def make_red_frame(x_m: float, y_m: float) -> np.ndarray:
        frame = np.full((intrinsics.height, intrinsics.width, 3), (185, 185, 185), dtype=np.uint8)
        _draw_projected_3d_box(
            frame, (x_m, y_m, 0.025), 0.025,
            _sdf_rgb_to_bgr_uint8(0.95, 0.05, 0.05),
            intrinsics, cam_origin_base, rot_base_from_opt,
        )
        return frame

    blank = np.full((intrinsics.height, intrinsics.width, 3), (185, 185, 185), dtype=np.uint8)

    r1 = detector.process(make_red_frame(0.50, 0.00), intrinsics, cam_origin_base, rot_base_from_opt, timestamp_sec=1.00)
    assert r1.detected is True
    assert r1.confirmed is False

    r2 = detector.process(make_red_frame(0.50, 0.00), intrinsics, cam_origin_base, rot_base_from_opt, timestamp_sec=1.03)
    assert r2.detected is True
    assert r2.confirmed is False

    # Terceiro frame confirma e aplica EMA ao deslocar para x=0.55
    r3 = detector.process(make_red_frame(0.55, 0.00), intrinsics, cam_origin_base, rot_base_from_opt, timestamp_sec=1.06)
    assert r3.confirmed is True
    assert r3.selected_candidate is not None
    assert 0.505 < r3.x_base < 0.545  # Suavizacao entre 0.50 e 0.55

    # Perda curta (<= 0.25 s) mantem confirmacao, mas sem candidato fresco (HOLDING)
    r_hold = detector.process(blank, intrinsics, cam_origin_base, rot_base_from_opt, timestamp_sec=1.20)
    assert r_hold.detected is True
    assert r_hold.confirmed is True
    assert r_hold.status_text == 'HOLDING'
    assert r_hold.selected_candidate is None

    # Perda prolongada (> 0.25 s) limpa rastreador
    r_lost = detector.process(blank, intrinsics, cam_origin_base, rot_base_from_opt, timestamp_sec=1.40)
    assert r_lost.detected is False
    assert r_lost.confirmed is False
    assert r_lost.status_text == 'SEARCHING'

    # Reconfirma e verifica supressao com grasping=True
    for idx in range(3):
        detector.process(
            make_red_frame(0.22, 0.00),
            intrinsics,
            cam_origin_base,
            rot_base_from_opt,
            timestamp_sec=2.0 + idx * 0.03,
        )
    r_grasp = detector.process(
        make_red_frame(0.20, 0.00),
        intrinsics,
        cam_origin_base,
        rot_base_from_opt,
        timestamp_sec=2.12,
        grasping=True,
    )
    assert r_grasp.grasping_paused is True
    assert r_grasp.detected is False
    assert r_grasp.confirmed is False


def test_part_red_1_at_spawn_not_cropped():
    """Garante que part_red_1 em (-1.10, 0.80) com robo em (-2.0, 0.80) seja detectada."""
    cam_origin_base, _, rot_base_from_opt = _urdf_camera_extrinsics()
    intrinsics = _urdf_camera_intrinsics()
    detector = PartDetector(DetectorConfig(min_confirm_frames=1))

    image = np.full((intrinsics.height, intrinsics.width, 3), (185, 185, 185), dtype=np.uint8)
    u_center, v_center = _draw_projected_3d_box(
        image, (0.90, 0.00, 0.025), 0.025,
        _sdf_rgb_to_bgr_uint8(0.95, 0.05, 0.05),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )
    assert v_center < 40.0  # Projeta na parte superior da imagem (v ~ 25.6 px)

    result = detector.process(
        bgr_image=image,
        intrinsics=intrinsics,
        cam_origin_base=cam_origin_base,
        rot_base_from_opt=rot_base_from_opt,
        timestamp_sec=1.0,
    )
    assert result.confirmed is True
    assert result.color == 'red'
    assert abs(result.x_base - 0.90) < 0.01
    assert abs(result.y_base) < 0.01
    assert abs(result.selected_candidate.u - u_center) < 3.0
    assert abs(result.selected_candidate.v - v_center) < 3.0


def test_default_high_ema_alpha_minimizes_moving_frame_lag():
    """Garante ema_alpha padrao=0.85 com atraso < 2 mm em rampa de 0.05 m/s a 15 Hz."""
    cfg = DetectorConfig()
    assert cfg.ema_alpha == pytest.approx(0.85)

    cam_origin_base, _, rot_base_from_opt = _urdf_camera_extrinsics()
    intrinsics = _urdf_camera_intrinsics()
    detector = PartDetector(cfg)

    dt = 1.0 / 15.0
    speed_mps = 0.05
    last_result = None
    last_true_x = 0.65

    for idx in range(15):
        true_x = 0.65 - idx * speed_mps * dt
        frame = np.full((intrinsics.height, intrinsics.width, 3), (185, 185, 185), dtype=np.uint8)
        _draw_projected_3d_box(
            frame, (true_x, 0.0, 0.025), 0.025,
            _sdf_rgb_to_bgr_uint8(0.95, 0.05, 0.05),
            intrinsics, cam_origin_base, rot_base_from_opt,
        )
        last_result = detector.process(
            bgr_image=frame,
            intrinsics=intrinsics,
            cam_origin_base=cam_origin_base,
            rot_base_from_opt=rot_base_from_opt,
            timestamp_sec=1.0 + idx * dt,
            render_debug=False,
        )
        last_true_x = true_x

    assert last_result is not None
    assert last_result.confirmed is True
    assert last_result.selected_candidate is not None
    assert abs(last_result.x_base - last_result.selected_candidate.x_base) < 0.002
    assert abs(last_result.x_base - last_true_x) < 0.002


def test_rate_gate_decimation_unlimited_and_clock_reset():
    """Valida decimacao exata (30->15 Hz e 30->5 Hz), modo ilimitado e reset."""
    gate_15 = RateGate(15.0, tolerance_sec=1e-3)
    accepted_15 = [k for k in range(30) if gate_15.should_run(k / 30.0)]
    assert len(accepted_15) == 15

    gate_5 = RateGate(5.0, tolerance_sec=1e-3)
    accepted_5 = [k for k in range(30) if gate_5.should_run(k / 30.0)]
    assert len(accepted_5) == 5

    gate_unlim = RateGate(0.0)
    assert sum(1 for k in range(10) if gate_unlim.should_run(k / 30.0)) == 10

    assert gate_15.should_run(10.0) is True
    assert gate_15.should_run(10.02) is False
    # Salto regressivo de clock deve reabrir o gate imediatamente
    assert gate_15.should_run(1.0) is True
    assert gate_15.should_run(1.02) is False
    gate_15.reset()
    assert gate_15.should_run(1.02) is True


def test_normalize_qos_reliability():
    """Valida normalizacao de QoS e fallback seguro para reliable."""
    assert normalize_qos_reliability('reliable') == ('reliable', True)
    assert normalize_qos_reliability('  BEST_EFFORT ') == ('best_effort', True)
    assert normalize_qos_reliability('invalido') == ('reliable', False)


def test_vision_params_yaml_contracts():
    """Garante preservacao de contratos e novos parametros no vision_params.yaml."""
    params_path = PACKAGE_ROOT / 'config' / 'vision_params.yaml'
    with params_path.open('r', encoding='utf-8') as handle:
        data = yaml.safe_load(handle)

    params = data['vision_node']['ros__parameters']
    assert params['ema_alpha'] == pytest.approx(0.85)
    assert params['part_pose_topic'] == '/detected_part/pose'
    assert params['tf_parent_frame'] == 'base_footprint'
    assert params['part_frame'] == 'part_frame'
    assert params['image_qos_reliability'] == 'reliable'
    assert params['image_qos_depth'] == 1
    assert params['process_rate_hz'] == pytest.approx(15.0)
    assert params['debug_publish_rate_hz'] == pytest.approx(5.0)
    assert params['frame_watchdog_timeout_sec'] == pytest.approx(3.0)

    assert params['hsv_red_low1'] == [0, 208, 80]
    assert params['hsv_red_high1'] == [4, 255, 255]
    assert params['hsv_red_low2'] == [176, 208, 80]
    assert params['hsv_red_high2'] == [179, 255, 255]
    assert params['hsv_green_low'] == [50, 190, 75]
    assert params['hsv_green_high'] == [74, 255, 255]
    assert params['hsv_blue_low'] == [110, 190, 75]
    assert params['hsv_blue_high'] == [126, 255, 255]
    assert params['max_physical_size_m'] == pytest.approx(0.110)

    assert params['enable_lidar_obstacle_filter'] is True
    assert params['scan_topic'] == '/scan'
    assert params['lidar_obstacle_margin_m'] == pytest.approx(0.06)
    assert params['lidar_angular_window_rad'] == pytest.approx(0.06)
    assert params['scan_timeout_sec'] == pytest.approx(1.0)
    assert params['lidar_fallback_x_base'] == pytest.approx(-0.045)
    assert params['lidar_fallback_y_base'] == pytest.approx(0.0)


def _hsv_to_bgr_uint8(h: int, s: int, v: int) -> tuple:
    pixel = np.array([[[h, s, v]]], dtype=np.uint8)
    bgr = cv2.cvtColor(pixel, cv2.COLOR_HSV2BGR)[0, 0]
    return (int(bgr[0]), int(bgr[1]), int(bgr[2]))


def _synthetic_bricks_texture() -> np.ndarray:
    """Fallback sintetico simulando Gazebo/Bricks (S entre 150 e 195)."""
    tex = np.full((480, 640, 3), (120, 120, 125), dtype=np.uint8)
    rng = np.random.default_rng(42)
    for row in range(0, 480, 40):
        offset = 0 if (row // 40) % 2 == 0 else 45
        for col in range(-45 + offset, 640, 90):
            sat = int(rng.integers(155, 192))
            val = int(rng.integers(110, 175))
            hue = int(rng.integers(0, 7))
            bgr = _hsv_to_bgr_uint8(hue, sat, val)
            x0 = max(0, col + 3)
            x1 = min(640, col + 87)
            y0 = max(0, row + 3)
            y1 = min(480, row + 37)
            if x1 > x0 and y1 > y0:
                cv2.rectangle(tex, (x0, y0), (x1, y1), bgr, -1)
    return tex


def test_no_false_positives_on_gazebo_bricks_and_dark_green_trash_can():
    """Garante 0 falsos positivos em Gazebo/Bricks e lixeiras verde-escuras preservando pecas."""
    cam_origin_base, _, rot_base_from_opt = _urdf_camera_extrinsics()
    intrinsics = _urdf_camera_intrinsics()
    detector = PartDetector(DetectorConfig(min_confirm_frames=1))

    bricks_path = Path('/usr/share/gazebo-11/media/materials/textures/bricks.png')
    bricks_raw = (
        cv2.imread(str(bricks_path)) if bricks_path.is_file() else _synthetic_bricks_texture()
    )
    assert bricks_raw is not None

    for scale in (0.25, 0.5, 1.0):
        crop_h = max(60, int(bricks_raw.shape[0] * scale))
        crop_w = max(80, int(bricks_raw.shape[1] * scale))
        resized = cv2.resize(bricks_raw[:crop_h, :crop_w], (intrinsics.width, intrinsics.height))
        for shade in (0.6, 0.85, 1.0, 1.2):
            lit = np.clip(resized.astype(np.float32) * shade, 0.0, 255.0).astype(np.uint8)
            res = detector.process(
                bgr_image=lit,
                intrinsics=intrinsics,
                cam_origin_base=cam_origin_base,
                rot_base_from_opt=rot_base_from_opt,
                timestamp_sec=1.0,
                render_debug=False,
            )
            assert len(res.candidates) == 0, (
                f'Falso positivo em bricks (scale={scale}, shade={shade}): '
                f'{[(c.color, c.area_px, c.x_base) for c in res.candidates]}'
            )

    # Lixeira verde-escura (first_2015_trash_can: H~57-60, S~195-250, V~23-49)
    trash_scene = np.full(
        (intrinsics.height, intrinsics.width, 3), (185, 185, 185), dtype=np.uint8
    )
    _draw_projected_3d_box(
        trash_scene, (0.52, 0.12, 0.025), 0.030, _hsv_to_bgr_uint8(58, 225, 45),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )
    _draw_projected_3d_box(
        trash_scene, (0.45, -0.10, 0.025), 0.030, _hsv_to_bgr_uint8(59, 245, 49),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )
    res_trash = detector.process(
        bgr_image=trash_scene,
        intrinsics=intrinsics,
        cam_origin_base=cam_origin_base,
        rot_base_from_opt=rot_base_from_opt,
        timestamp_sec=2.0,
        render_debug=False,
    )
    assert len(res_trash.candidates) == 0

    # Peca real nos limites inferiores medidos sob sombra (V=96 / 86, S=219 / 215)
    real_scene = np.full(
        (intrinsics.height, intrinsics.width, 3), (185, 185, 185), dtype=np.uint8
    )
    _draw_projected_3d_box(
        real_scene, (0.52, 0.14, 0.025), 0.025, _hsv_to_bgr_uint8(0, 219, 96),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )
    _draw_projected_3d_cylinder(
        real_scene, (0.42, -0.10, 0.025), 0.025, _hsv_to_bgr_uint8(62, 215, 86),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )
    _draw_projected_3d_box(
        real_scene, (0.65, -0.02, 0.025), 0.025, _hsv_to_bgr_uint8(116, 219, 96),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )
    res_real = detector.process(
        bgr_image=real_scene,
        intrinsics=intrinsics,
        cam_origin_base=cam_origin_base,
        rot_base_from_opt=rot_base_from_opt,
        timestamp_sec=3.0,
        render_debug=False,
    )
    assert sorted(c.color for c in res_real.candidates) == ['blue', 'green', 'red']


def test_lidar_obstacle_filter_rejects_wall_and_accepts_floor_part():
    """Valida fusao Camera+LiDAR: rejeita paredes, aceita peca a frente e preserva fallback."""
    cam_origin_base, _, rot_base_from_opt = _urdf_camera_extrinsics()
    intrinsics = _urdf_camera_intrinsics()
    detector = PartDetector(DetectorConfig(min_confirm_frames=1))

    # Scan 360 graus [0, 2*pi) com parede vertical em x_base = 0.60 m
    num_rays = 360
    angle_inc = (2.0 * math.pi) / num_rays
    ranges = np.full(num_rays, 5.0, dtype=np.float32)
    lidar_x0 = -0.045
    for idx in range(num_rays):
        theta = idx * angle_inc
        cos_t = math.cos(theta)
        if cos_t > 0.35:
            ranges[idx] = (0.60 - lidar_x0) / cos_t

    scan = LidarScan2D(
        ranges=ranges,
        angle_min=0.0,
        angle_max=2.0 * math.pi - angle_inc,
        angle_increment=angle_inc,
        range_min=0.12,
        range_max=8.0,
        origin_x_base=lidar_x0,
        origin_y_base=0.0,
        yaw_base=0.0,
    )

    image = np.full((intrinsics.height, intrinsics.width, 3), (185, 185, 185), dtype=np.uint8)
    # 1. Falso positivo projetado atras da parede (y=-0.02 testa wrap-around 0/2*pi)
    _draw_projected_3d_box(
        image, (0.64, -0.02, 0.025), 0.025, _hsv_to_bgr_uint8(0, 240, 230),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )
    # 2. Falso positivo dentro da margem de 6 cm da parede (0.58 m vs 0.60 m)
    _draw_projected_3d_box(
        image, (0.58, 0.12, 0.025), 0.025, _hsv_to_bgr_uint8(117, 240, 230),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )
    # 3. Peca real no chao a frente da parede
    _draw_projected_3d_cylinder(
        image, (0.38, -0.04, 0.025), 0.025, _hsv_to_bgr_uint8(62, 235, 210),
        intrinsics, cam_origin_base, rot_base_from_opt,
    )

    res_filtered = detector.process(
        bgr_image=image,
        intrinsics=intrinsics,
        cam_origin_base=cam_origin_base,
        rot_base_from_opt=rot_base_from_opt,
        timestamp_sec=1.0,
        render_debug=False,
        lidar_scan=scan,
    )
    assert res_filtered.confirmed is True
    assert res_filtered.lidar_rejected_count == 2
    assert [c.color for c in res_filtered.candidates] == ['green']
    assert abs(res_filtered.x_base - 0.38) < 0.01

    # Fallback sem scan deve manter todos os candidatos visuais
    res_no_scan = detector.process(
        bgr_image=image,
        intrinsics=intrinsics,
        cam_origin_base=cam_origin_base,
        rot_base_from_opt=rot_base_from_opt,
        timestamp_sec=2.0,
        render_debug=False,
        lidar_scan=None,
    )
    assert res_no_scan.lidar_rejected_count == 0
    assert sorted(c.color for c in res_no_scan.candidates) == ['blue', 'green', 'red']

    # Filtro desabilitado tambem preserva todos os candidatos
    det_disabled = PartDetector(
        DetectorConfig(min_confirm_frames=1, enable_lidar_obstacle_filter=False)
    )
    res_disabled = det_disabled.process(
        bgr_image=image,
        intrinsics=intrinsics,
        cam_origin_base=cam_origin_base,
        rot_base_from_opt=rot_base_from_opt,
        timestamp_sec=3.0,
        render_debug=False,
        lidar_scan=scan,
    )
    assert res_disabled.lidar_rejected_count == 0
    assert sorted(c.color for c in res_disabled.candidates) == ['blue', 'green', 'red']

    # Scan [-pi, +pi] com rotacao yaw_base = +pi/2 no TF
    rot_90 = _rot_z(math.pi / 2.0)
    assert rotation_matrix_to_yaw(rot_90) == pytest.approx(math.pi / 2.0, abs=1e-9)
    n_sym = 361
    inc_sym = (2.0 * math.pi) / (n_sym - 1)
    ranges_sym = np.full(n_sym, 5.0, dtype=np.float32)
    for idx in range(n_sym):
        ang = -math.pi + idx * inc_sym
        # Em frame rotacionado +pi/2, frente do robo (+X_base) fica em ang = -pi/2
        if abs((ang - (-math.pi / 2.0) + math.pi) % (2.0 * math.pi) - math.pi) <= 0.15:
            ranges_sym[idx] = 0.545  # 0.50 - (-0.045)
    scan_rot = LidarScan2D(
        ranges=ranges_sym,
        angle_min=-math.pi,
        angle_max=math.pi,
        angle_increment=inc_sym,
        range_min=0.12,
        range_max=8.0,
        origin_x_base=-0.045,
        origin_y_base=0.0,
        yaw_base=math.pi / 2.0,
    )
    assert is_occluded_by_lidar(0.52, 0.0, scan_rot, margin_m=0.06, angular_window_rad=0.06) is True
    assert is_occluded_by_lidar(0.32, 0.0, scan_rot, margin_m=0.06, angular_window_rad=0.06) is False
