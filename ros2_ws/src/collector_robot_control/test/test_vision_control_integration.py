"""Testes de integração acoplada entre PartDetector (visão) e ApproachStateMachine (controle)."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest

VISION_SRC = Path(__file__).resolve().parents[2] / "collector_robot_vision"
if VISION_SRC.is_dir() and str(VISION_SRC) not in sys.path:
    sys.path.insert(0, str(VISION_SRC))

vision_proj = pytest.importorskip("collector_robot_vision.geometry_projection")
vision_det = pytest.importorskip("collector_robot_vision.part_detector")

CameraIntrinsics = vision_proj.CameraIntrinsics
DetectorConfig = vision_det.DetectorConfig
PartDetector = vision_det.PartDetector

from collector_robot_control.approach_state_machine import (  # noqa: E402
    ApproachConfig,
    ApproachState,
    ApproachStateMachine,
    ControlInput,
)
from collector_robot_control.kinematics import (  # noqa: E402
    Point3D,
    Pose2D,
    base_footprint_point_to_odom,
    clamp,
    compute_target_errors,
    normalize_angle,
    odom_point_to_base_footprint,
    twist_to_wheel_velocities,
)


def _rot_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def _urdf_camera():
    cam_origin = np.array([0.065, 0.0, 0.135], dtype=np.float64)
    rot_bf_from_opt = _rot_y(0.50) @ np.array(
        [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]], dtype=np.float64
    )
    width, height, hfov = 640, 480, 1.047
    f = width / (2.0 * math.tan(hfov / 2.0))
    intrinsics = CameraIntrinsics(
        fx=f, fy=f, cx=width / 2.0, cy=height / 2.0, width=width, height=height
    )
    return cam_origin, rot_bf_from_opt, intrinsics


def _project_pt(
    p: tuple[float, float, float],
    cam_origin: np.ndarray,
    rot_bf_from_opt: np.ndarray,
    intrinsics: CameraIntrinsics,
):
    p_opt = rot_bf_from_opt.T @ (np.array(p, dtype=np.float64) - cam_origin)
    if p_opt[2] <= 0.01:
        return None
    u = intrinsics.cx + intrinsics.fx * (p_opt[0] / p_opt[2])
    v = intrinsics.cy + intrinsics.fy * (p_opt[1] / p_opt[2])
    return (u, v)


def _render_urdf_scene(
    part_bf: Point3D,
    cam_origin: np.ndarray,
    rot_bf_from_opt: np.ndarray,
    intrinsics: CameraIntrinsics,
    is_cylinder: bool = False,
    yaw_part: float = 0.0,
) -> np.ndarray:
    img = np.full((intrinsics.height, intrinsics.width, 3), (185, 185, 185), dtype=np.uint8)
    pts_2d = []
    cyaw, syaw = math.cos(yaw_part), math.sin(yaw_part)

    if not is_cylinder:
        for dx in (-0.025, 0.025):
            for dy in (-0.025, 0.025):
                rx = cyaw * dx - syaw * dy
                ry = syaw * dx + cyaw * dy
                for dz in (-0.025, 0.025):
                    p2 = _project_pt(
                        (part_bf.x + rx, part_bf.y + ry, part_bf.z + dz),
                        cam_origin,
                        rot_bf_from_opt,
                        intrinsics,
                    )
                    if p2 is not None:
                        pts_2d.append(p2)
    else:
        for k in range(24):
            ang = 2.0 * math.pi * k / 24.0
            for dz in (-0.025, 0.025):
                p2 = _project_pt(
                    (
                        part_bf.x + 0.025 * math.cos(ang),
                        part_bf.y + 0.025 * math.sin(ang),
                        part_bf.z + dz,
                    ),
                    cam_origin,
                    rot_bf_from_opt,
                    intrinsics,
                )
                if p2 is not None:
                    pts_2d.append(p2)

    if len(pts_2d) >= 3:
        bgr = (30, 217, 13) if is_cylinder else (13, 13, 242)
        cv2.fillConvexPoly(img, cv2.convexHull(np.array(pts_2d, dtype=np.int32)), bgr)

    # Oclusão fiel ao URDF: disco turquesa em vacuum_gripper_link + ventosa e tubo laranja
    for x0, x1, radius, bgr in (
        (0.163, 0.167, 0.014, (204, 204, 0)),
        (0.132, 0.142, 0.018, (13, 130, 255)),
        (0.095, 0.132, 0.010, (13, 130, 255)),
    ):
        gpts = []
        for xv in (x0, x1):
            for k in range(20):
                ang = 2.0 * math.pi * k / 20.0
                p2 = _project_pt(
                    (xv, radius * math.cos(ang), 0.032 + radius * math.sin(ang)),
                    cam_origin,
                    rot_bf_from_opt,
                    intrinsics,
                )
                if p2 is not None:
                    gpts.append(p2)
        if len(gpts) >= 3:
            cv2.fillConvexPoly(img, cv2.convexHull(np.array(gpts, dtype=np.int32)), bgr)

    return img


def _run_coupled_sim(
    init_pose: Pose2D,
    part_odom: Point3D,
    cam_hz: float = 30.0,
    is_cylinder: bool = False,
    part_world_yaw: float = 0.0,
    inject_dropout_at_x: float | None = None,
):
    cam_origin, rot_bf_from_opt, intrinsics = _urdf_camera()
    detector = PartDetector(DetectorConfig())
    cfg = ApproachConfig()
    fsm = ApproachStateMachine(cfg)
    fsm.start()

    pose = init_pose
    wl = wr = 0.0
    v_des = w_des = 0.0
    dt_sim = 0.005
    next_cam = next_ctrl = 0.0

    last_vis_bf: Point3D | None = None
    last_vis_odom: Point3D | None = None
    last_vis_stamp = -1.0
    last_consumed_stamp = -1.0

    vac_on = False
    is_grasping = False
    min_x_true = float("inf")
    max_odom_err = 0.0
    lock_true_x: float | None = None
    holding_seen = False
    dropout_frames_left = 0
    dropout_done = False
    states_seen = [fsm.state]

    for step in range(4500):
        t = step * dt_sim
        true_bf = odom_point_to_base_footprint(part_odom, pose)
        min_x_true = min(min_x_true, true_bf.x)

        if t + 1e-9 >= next_cam:
            next_cam += 1.0 / cam_hz
            if (
                inject_dropout_at_x is not None
                and not dropout_done
                and true_bf.x <= inject_dropout_at_x
            ):
                dropout_done = True
                dropout_frames_left = 2

            if dropout_frames_left > 0:
                dropout_frames_left -= 1
                img = np.full(
                    (intrinsics.height, intrinsics.width, 3),
                    (185, 185, 185),
                    dtype=np.uint8,
                )
            else:
                img = _render_urdf_scene(
                    true_bf,
                    cam_origin,
                    rot_bf_from_opt,
                    intrinsics,
                    is_cylinder=is_cylinder,
                    yaw_part=part_world_yaw - pose.yaw,
                )

            res = detector.process(
                img,
                intrinsics,
                cam_origin,
                rot_bf_from_opt,
                t,
                grasping=is_grasping,
                render_debug=False,
            )
            if res.status_text == "HOLDING":
                holding_seen = True
                assert res.selected_candidate is None
            # Contrato idêntico ao vision_node: não publica pose/TF durante HOLDING
            if res.confirmed and res.selected_candidate is not None:
                last_vis_bf = Point3D(res.x_base, res.y_base, res.z_base)
                last_vis_odom = base_footprint_point_to_odom(last_vis_bf, pose)
                last_vis_stamp = t

        if t + 1e-9 >= next_ctrl:
            next_ctrl += 0.04
            fresh = (last_vis_stamp >= 0.0) and ((t - last_vis_stamp) <= 0.5)
            is_new = fresh and (last_vis_stamp != last_consumed_stamp)
            if is_new:
                last_consumed_stamp = last_vis_stamp

            odom_v = 0.5 * 0.035 * (wl + wr)
            odom_w = 0.035 * (wr - wl) / 0.286
            prev_st = fsm.state
            out = fsm.step(
                ControlInput(
                    dt=0.04,
                    odom_pose=pose,
                    odom_v=odom_v,
                    odom_omega=odom_w,
                    is_grasping=is_grasping,
                    has_fresh_visual=fresh,
                    visual_is_new_sample=is_new,
                    part_bf_visual=last_vis_bf if fresh else None,
                    part_odom_visual=last_vis_odom if fresh else None,
                )
            )
            if out.state != prev_st:
                states_seen.append(out.state)
                if out.state == ApproachState.FINAL_LOCKED_APPROACH:
                    lock_true_x = true_bf.x

            if fsm.filtered_target_odom is not None:
                fp = fsm.filtered_target_odom
                max_odom_err = max(
                    max_odom_err,
                    math.hypot(fp.x - part_odom.x, fp.y - part_odom.y),
                )

            if out.vacuum_command is not None:
                vac_on = out.vacuum_command
            v_des = out.v if out.publish_cmd_vel else 0.0
            w_des = out.omega if out.publish_cmd_vel else 0.0

        wl_d, wr_d = twist_to_wheel_velocities(v_des, w_des, 0.286, 0.035)
        max_dw = (1.0 / 0.035) * dt_sim
        wl += clamp(wl_d - wl, -max_dw, max_dw)
        wr += clamp(wr_d - wr, -max_dw, max_dw)
        va = 0.5 * 0.035 * (wl + wr)
        wa = 0.035 * (wr - wl) / 0.286
        pose = Pose2D(
            x=pose.x + va * math.cos(pose.yaw) * dt_sim,
            y=pose.y + va * math.sin(pose.yaw) * dt_sim,
            yaw=normalize_angle(pose.yaw + wa * dt_sim),
        )

        tb = odom_point_to_base_footprint(part_odom, pose)
        err = compute_target_errors(
            tb, Point3D(cfg.gripper_offset_x, cfg.gripper_offset_y, cfg.gripper_offset_z), cfg.suction_standoff_x
        )
        is_grasping = vac_on and err.dist_3d_to_gripper <= 0.10
        if fsm.state in (ApproachState.SUCCEEDED, ApproachState.FAILED):
            break

    final_bf = odom_point_to_base_footprint(part_odom, pose)
    final_err = compute_target_errors(
        final_bf, Point3D(cfg.gripper_offset_x, cfg.gripper_offset_y, cfg.gripper_offset_z), cfg.suction_standoff_x
    )
    return {
        "state": fsm.state,
        "states_seen": states_seen,
        "min_x": min_x_true,
        "final_err": final_err,
        "max_odom_err": max_odom_err,
        "lock_true_x": lock_true_x,
        "holding_seen": holding_seen,
    }


@pytest.mark.parametrize("cam_hz", [30.0, 10.0])
@pytest.mark.parametrize(
    "name,init_pose,part_odom,is_cylinder,part_yaw",
    [
        ("straight_0deg", Pose2D(-2.0, 0.80, 0.0), Point3D(-1.10, 0.80, 0.025), False, 0.0),
        ("straight_45deg", Pose2D(-2.0, 0.80, 0.0), Point3D(-1.10, 0.80, 0.025), False, math.pi / 4.0),
        ("offset_yaw", Pose2D(-2.0, 0.65, -0.15), Point3D(-1.10, 0.80, 0.025), False, 0.0),
        ("cylinder_green", Pose2D(-1.55, 0.70, -0.12), Point3D(-1.10, 0.80, 0.025), True, 0.0),
        ("close_backoff", Pose2D(-1.31, 0.75, 0.0), Point3D(-1.10, 0.80, 0.025), False, 0.0),
    ],
)
def test_coupled_vision_control_scenarios(
    cam_hz, name, init_pose, part_odom, is_cylinder, part_yaw
):
    res = _run_coupled_sim(
        init_pose=init_pose,
        part_odom=part_odom,
        cam_hz=cam_hz,
        is_cylinder=is_cylinder,
        part_world_yaw=part_yaw,
    )
    assert res["state"] == ApproachState.SUCCEEDED, f"{name}@{cam_hz}Hz falhou"
    assert res["min_x"] > 0.167
    assert res["final_err"].dist_3d_to_gripper <= 0.030
    assert res["lock_true_x"] is not None and res["lock_true_x"] >= 0.255
    assert res["max_odom_err"] < 0.015
    if name == "close_backoff":
        assert ApproachState.BACKOFF in res["states_seen"]


def test_holding_dropout_does_not_corrupt_odom_filter():
    res = _run_coupled_sim(
        init_pose=Pose2D(-2.0, 0.65, -0.15),
        part_odom=Point3D(-1.10, 0.80, 0.025),
        cam_hz=15.0,
        inject_dropout_at_x=0.45,
    )
    assert res["holding_seen"] is True
    assert res["state"] == ApproachState.SUCCEEDED
    assert res["min_x"] > 0.167
    assert res["final_err"].dist_3d_to_gripper <= 0.030
    assert res["max_odom_err"] < 0.015
