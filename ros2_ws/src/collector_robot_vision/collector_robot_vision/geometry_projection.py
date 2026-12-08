"""Utilitarios geometricos para projecao 2D -> 3D em plano horizontal conhecido."""

from dataclasses import dataclass
import math
from typing import Optional, Sequence, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    """Parametros intrinsecos da camera pinhole (e distorcao opcional)."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    dist_coeffs: Optional[Tuple[float, ...]] = None

    def is_valid(self) -> bool:
        """Retorna True se os focos e dimensoes da imagem forem positivos."""
        return self.fx > 0.0 and self.fy > 0.0 and self.width > 0 and self.height > 0


@dataclass(frozen=True)
class ProjectedPoint:
    """Resultado da intersecao de um raio optico com um plano Z constante."""

    x: float
    y: float
    z: float
    depth_opt: float
    planar_distance: float


def quaternion_to_rotation_matrix(
    qx: float, qy: float, qz: float, qw: float
) -> np.ndarray:
    """Converte quaternion (x, y, z, w) em matriz de rotacao 3x3 ortonormal."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-12:
        raise ValueError('Quaternion com norma nula nao pode ser normalizado.')

    qx /= norm
    qy /= norm
    qz /= norm
    qw /= norm

    xx = qx * qx
    yy = qy * qy
    zz = qz * qz
    xy = qx * qy
    xz = qx * qz
    yz = qy * qz
    wx = qw * qx
    wy = qw * qy
    wz = qw * qz

    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float64,
    )


def pixel_to_optical_ray(
    u: float, v: float, intrinsics: CameraIntrinsics
) -> np.ndarray:
    """Converte pixel (u, v) em raio [x_n, y_n, 1.0] no frame optico REP-103."""
    if not intrinsics.is_valid():
        raise ValueError('Parametros intrinsecos da camera invalidos.')

    if intrinsics.dist_coeffs is not None and any(
        abs(c) > 1e-12 for c in intrinsics.dist_coeffs
    ):
        cam_matrix = np.array(
            [
                [intrinsics.fx, 0.0, intrinsics.cx],
                [0.0, intrinsics.fy, intrinsics.cy],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        dist_arr = np.asarray(intrinsics.dist_coeffs, dtype=np.float64)
        pts = np.array([[[float(u), float(v)]]], dtype=np.float64)
        undistorted = cv2.undistortPoints(pts, cam_matrix, dist_arr)
        x_n = float(undistorted[0, 0, 0])
        y_n = float(undistorted[0, 0, 1])
    else:
        x_n = (float(u) - intrinsics.cx) / intrinsics.fx
        y_n = (float(v) - intrinsics.cy) / intrinsics.fy

    return np.array([x_n, y_n, 1.0], dtype=np.float64)


def project_pixel_to_plane(
    u: float,
    v: float,
    intrinsics: CameraIntrinsics,
    cam_origin_base: Sequence[float],
    rot_base_from_opt: np.ndarray,
    plane_z: float = 0.025,
    min_range: float = 0.08,
    max_range: float = 2.50,
    require_in_front: bool = True,
) -> Optional[ProjectedPoint]:
    """
    Interseta o raio do pixel (u, v) com o plano horizontal z = plane_z em base_footprint.

    Como o terceiro componente do raio optico d_opt = [x_n, y_n, 1.0] vale 1.0,
    o fator de escala s da intersecao equivale diretamente a profundidade optica Z_opt.
    """
    d_opt = pixel_to_optical_ray(u, v, intrinsics)
    d_base = rot_base_from_opt @ d_opt

    # Rejeita raios horizontais ou apontados acima do horizonte
    if d_base[2] >= -1e-3:
        return None

    cam_origin = np.asarray(cam_origin_base, dtype=np.float64)
    s = (plane_z - float(cam_origin[2])) / float(d_base[2])
    if s <= 0.0:
        return None

    point_base = cam_origin + s * d_base
    if require_in_front and point_base[0] <= 0.0:
        return None

    ray_distance = float(np.linalg.norm(point_base - cam_origin))
    if ray_distance < min_range or ray_distance > max_range:
        return None

    x = float(point_base[0])
    y = float(point_base[1])
    return ProjectedPoint(
        x=x,
        y=y,
        z=float(plane_z),
        depth_opt=float(s),
        planar_distance=math.hypot(x, y),
    )


def estimate_physical_size(
    bbox_w_px: float,
    bbox_h_px: float,
    depth_opt: float,
    intrinsics: CameraIntrinsics,
) -> Tuple[float, float]:
    """Estima largura e altura aparentes (m) a partir da bounding box e profundidade Z_opt."""
    if depth_opt <= 0.0 or not intrinsics.is_valid():
        return (0.0, 0.0)
    est_w = (float(bbox_w_px) * depth_opt) / intrinsics.fx
    est_h = (float(bbox_h_px) * depth_opt) / intrinsics.fy
    return (est_w, est_h)


def transform_point_to_frame(
    point_base: Sequence[float],
    origin_base_of_frame: Sequence[float],
    rot_base_from_frame: np.ndarray,
) -> np.ndarray:
    """Expressa um ponto conhecido em base_footprint em outro frame da arvore TF."""
    p_base = np.asarray(point_base, dtype=np.float64)
    origin = np.asarray(origin_base_of_frame, dtype=np.float64)
    return rot_base_from_frame.T @ (p_base - origin)


def rotation_matrix_to_yaw(rot_matrix: np.ndarray) -> float:
    """Extrai o angulo de guinada (yaw em rad) de uma matriz de rotacao 3x3."""
    return math.atan2(float(rot_matrix[1, 0]), float(rot_matrix[0, 0]))


@dataclass(frozen=True)
class LidarScan2D:
    """Leitura 2D do LiDAR com sua pose expressa no frame base_footprint."""

    ranges: np.ndarray
    angle_min: float
    angle_max: float
    angle_increment: float
    range_min: float
    range_max: float
    origin_x_base: float = -0.045
    origin_y_base: float = 0.0
    yaw_base: float = 0.0


def min_lidar_range_in_window(
    theta_scan: float,
    scan: LidarScan2D,
    angular_window_rad: float,
) -> Optional[float]:
    """Retorna o menor alcance valido do LiDAR na janela circular theta_scan +/- janela."""
    ranges_arr = np.asarray(scan.ranges, dtype=np.float64)
    if (
        ranges_arr.size == 0
        or abs(float(scan.angle_increment)) < 1e-9
        or float(angular_window_rad) < 0.0
    ):
        return None

    angles = float(scan.angle_min) + (
        np.arange(ranges_arr.shape[0], dtype=np.float64) * float(scan.angle_increment)
    )
    diff = (angles - float(theta_scan) + math.pi) % (2.0 * math.pi) - math.pi
    valid = (
        (np.abs(diff) <= float(angular_window_rad))
        & np.isfinite(ranges_arr)
        & (ranges_arr >= float(scan.range_min))
        & (ranges_arr <= float(scan.range_max))
    )
    if not np.any(valid):
        return None
    return float(np.min(ranges_arr[valid]))


def is_occluded_by_lidar(
    x_base: float,
    y_base: float,
    scan: LidarScan2D,
    margin_m: float = 0.06,
    angular_window_rad: float = 0.06,
) -> bool:
    """Retorna True se (x_base, y_base) estiver sobre ou atras de obstaculo visto pelo LiDAR."""
    dx = float(x_base) - float(scan.origin_x_base)
    dy = float(y_base) - float(scan.origin_y_base)
    r_cand = math.hypot(dx, dy)
    theta_scan = math.atan2(dy, dx) - float(scan.yaw_base)
    r_lidar = min_lidar_range_in_window(theta_scan, scan, angular_window_rad)
    if r_lidar is None:
        return False
    return r_cand >= (r_lidar - float(margin_m))
