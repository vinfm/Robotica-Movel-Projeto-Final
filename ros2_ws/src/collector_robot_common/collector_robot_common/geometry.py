"""Funções geométricas, trigonométricas e temporais em Python puro."""

from __future__ import annotations

import math


def clamp(value: float, low: float, high: float) -> float:
    """Restringe ``value`` ao intervalo fechado ``[low, high]``."""
    if low > high:
        low, high = high, low
    return max(low, min(high, value))


def normalize_angle(angle: float) -> float:
    """Normaliza um ângulo em radianos para o intervalo ``[-pi, pi]``."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    """Converte um ângulo yaw planar em quatérnio ``(qx, qy, qz, qw)``."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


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


def transform_point_3d(
    px: float,
    py: float,
    pz: float,
    tx: float,
    ty: float,
    tz: float,
    qx: float,
    qy: float,
    qz: float,
    qw: float,
) -> tuple[float, float, float]:
    """Aplica transformação rígida 3D (rotação por quatérnio + translação) a um ponto."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-12:
        return (px + tx, py + ty, pz + tz)

    x = qx / norm
    y = qy / norm
    z = qz / norm
    w = qw / norm

    r00 = 1.0 - 2.0 * (y * y + z * z)
    r01 = 2.0 * (x * y - z * w)
    r02 = 2.0 * (x * z + y * w)

    r10 = 2.0 * (x * y + z * w)
    r11 = 1.0 - 2.0 * (x * x + z * z)
    r12 = 2.0 * (y * z - x * w)

    r20 = 2.0 * (x * z - y * w)
    r21 = 2.0 * (y * z + x * w)
    r22 = 1.0 - 2.0 * (x * x + y * y)

    out_x = r00 * px + r01 * py + r02 * pz + tx
    out_y = r10 * px + r11 * py + r12 * pz + ty
    out_z = r20 * px + r21 * py + r22 * pz + tz
    return (out_x, out_y, out_z)


def stamp_to_ns(sec: int, nanosec: int) -> int:
    """Converte timestamp ROS ``(sec, nanosec)`` para nanossegundos inteiros."""
    return int(sec) * 1_000_000_000 + int(nanosec)
