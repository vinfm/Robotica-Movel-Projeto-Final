"""Testes unitários do pacote collector_robot_common."""

from __future__ import annotations

import math

from collector_robot_common import (
    clamp,
    clean_snap_env,
    normalize_angle,
    quaternion_to_yaw,
    stamp_to_ns,
    transform_point_3d,
    yaw_to_quaternion,
)


def test_clamp_normal_and_inverted_bounds():
    assert clamp(0.5, 0.0, 1.0) == 0.5
    assert clamp(-1.0, 0.0, 1.0) == 0.0
    assert clamp(5.0, -1.0, 2.0) == 2.0
    assert clamp(5.0, 2.0, -1.0) == 2.0
    assert clamp(-5.0, 2.0, -1.0) == -1.0


def test_normalize_angle_and_yaw_quaternion_round_trip():
    assert math.isclose(abs(normalize_angle(3.0 * math.pi)), math.pi, abs_tol=1e-9)
    assert math.isclose(normalize_angle(-2.5 * math.pi), -0.5 * math.pi, abs_tol=1e-9)
    assert normalize_angle(0.0) == 0.0

    for yaw in (-math.pi, -1.2, 0.0, 0.85, math.pi / 2.0):
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        rec = quaternion_to_yaw(qx, qy, qz, qw)
        assert abs(normalize_angle(rec - yaw)) <= 1e-9
        # Non-unit scaled quaternion must produce the same yaw
        rec_scaled = quaternion_to_yaw(2.5 * qx, 2.5 * qy, 2.5 * qz, 2.5 * qw)
        assert abs(normalize_angle(rec_scaled - yaw)) <= 1e-9


def test_transform_point_3d_rotation_pitch_and_zero_quat_fallback():
    qx, qy, qz, qw = yaw_to_quaternion(math.pi / 2.0)
    mx, my, mz = transform_point_3d(1.0, 0.0, 0.5, 1.0, 2.0, 0.0, qx, qy, qz, qw)
    assert math.isclose(mx, 1.0, abs_tol=1e-9)
    assert math.isclose(my, 3.0, abs_tol=1e-9)
    assert math.isclose(mz, 0.5, abs_tol=1e-9)

    # Pitch rotation (+0.50 rad around Y) round-trip
    pitch = 0.50
    pqx, pqy, pqz, pqw = 0.0, math.sin(pitch * 0.5), 0.0, math.cos(pitch * 0.5)
    c, s = math.cos(pitch), math.sin(pitch)
    dx, dy, dz = 0.90 - 0.065, 0.10, 0.025 - 0.135
    pt_cam_x, pt_cam_y, pt_cam_z = c * dx - s * dz, dy, s * dx + c * dz
    bx, by, bz = transform_point_3d(
        pt_cam_x, pt_cam_y, pt_cam_z, 0.065, 0.0, 0.135, pqx, pqy, pqz, pqw
    )
    assert math.isclose(bx, 0.90, abs_tol=1e-9)
    assert math.isclose(by, 0.10, abs_tol=1e-9)
    assert math.isclose(bz, 0.025, abs_tol=1e-9)

    # Zero-norm quaternion fallback -> pure translation
    fx, fy, fz = transform_point_3d(1.0, 2.0, 3.0, 4.0, -1.0, 0.5, 0.0, 0.0, 0.0, 0.0)
    assert (fx, fy, fz) == (5.0, 1.0, 3.5)


def test_stamp_to_ns():
    assert stamp_to_ns(0, 0) == 0
    assert stamp_to_ns(12, 345_678_901) == 12_345_678_901


def test_clean_snap_env_filters_snap_entries_and_preserves_valid_vars():
    fake_env = {
        'PATH': '/usr/bin:/bin',
        'SNAP': '/snap/code/123',
        'SNAP_NAME': 'code',
        'GTK_PATH': '/snap/code/current/usr/lib/gtk-3.0',
        'QT_PLUGIN_PATH': '/usr/lib/x86_64-linux-gnu/qt5/plugins',
        'LD_LIBRARY_PATH': '/opt/ros/humble/lib:/snap/code/123/usr/lib:/usr/local/lib',
        'XDG_DATA_DIRS': '/snap/code/123/usr/share',
        'XDG_CONFIG_DIRS': '',
    }

    cleaned = clean_snap_env(fake_env)

    assert 'SNAP' not in cleaned
    assert 'SNAP_NAME' not in cleaned
    assert 'GTK_PATH' not in cleaned
    assert cleaned['QT_PLUGIN_PATH'] == '/usr/lib/x86_64-linux-gnu/qt5/plugins'
    assert cleaned['LD_LIBRARY_PATH'] == '/opt/ros/humble/lib:/usr/local/lib'
    assert 'XDG_DATA_DIRS' not in cleaned
    assert cleaned['XDG_CONFIG_DIRS'] == ''
    assert cleaned['PATH'] == '/usr/bin:/bin'
