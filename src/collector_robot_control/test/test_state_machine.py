import math
from typing import Callable, Optional

from collector_robot_control.approach_state_machine import (
    ApproachConfig,
    ApproachState,
    ApproachStateMachine,
    ControlInput,
)
from collector_robot_control.kinematics import (
    Point3D,
    Pose2D,
    clamp,
    compute_target_errors,
    normalize_angle,
    odom_point_to_base_footprint,
    twist_to_wheel_velocities,
)


def _simulate_diff_drive_loop(
    init_pose: Pose2D,
    part_odom: Point3D,
    config: Optional[ApproachConfig] = None,
    dt: float = 0.04,
    max_steps: int = 800,
    vision_fn: Optional[Callable[[Pose2D, Point3D], tuple[bool, Optional[Point3D]]]] = None,
    allow_grasp: bool = True,
    obstacle_fn: Optional[Callable[[Pose2D], tuple[Optional[float], Optional[float]]]] = None,
):
    """Simulador cinemático 2D com limites reais do diff_drive e do plugin de vácuo."""
    cfg = config or ApproachConfig()
    fsm = ApproachStateMachine(cfg)
    fsm.start()

    pose = init_pose
    wl_cur = 0.0
    wr_cur = 0.0
    wheel_sep = 0.286
    wheel_rad = 0.035
    max_wheel_accel_lin = 1.0  # m/s^2 no gazebo_plugins.xacro

    vacuum_on = False
    is_grasping = False
    states_seen = [fsm.state]
    min_x_bf_seen = float("inf")
    max_pose_x_seen = pose.x
    cmd_pub_after_terminal = 0
    terminal_reached = False
    last_out = None

    for _ in range(max_steps):
        true_part_bf = odom_point_to_base_footprint(part_odom, pose)
        min_x_bf_seen = min(min_x_bf_seen, true_part_bf.x)
        max_pose_x_seen = max(max_pose_x_seen, pose.x)

        if vision_fn is not None:
            vis_res = vision_fn(pose, true_part_bf)
            if len(vis_res) == 3:
                has_vis, vis_bf, is_new_sample = vis_res
            else:
                has_vis, vis_bf = vis_res
                is_new_sample = True
        else:
            bearing = abs(math.atan2(true_part_bf.y, max(true_part_bf.x, 1e-4)))
            has_vis = 0.17 <= true_part_bf.x <= 1.80 and bearing <= 0.50
            vis_bf = true_part_bf if has_vis else None
            is_new_sample = True

        front_obs, rear_obs = (
            obstacle_fn(pose) if obstacle_fn is not None else (None, None)
        )

        odom_v = 0.5 * wheel_rad * (wl_cur + wr_cur)
        odom_w = wheel_rad * (wr_cur - wl_cur) / wheel_sep

        out = fsm.step(
            ControlInput(
                dt=dt,
                odom_pose=pose,
                odom_v=odom_v,
                odom_omega=odom_w,
                is_grasping=is_grasping,
                has_fresh_visual=has_vis,
                visual_is_new_sample=is_new_sample,
                part_bf_visual=vis_bf,
                front_obstacle_x_bf=front_obs,
                rear_obstacle_dist_bf=rear_obs,
            )
        )
        last_out = out
        if out.state != states_seen[-1]:
            states_seen.append(out.state)

        if out.vacuum_command is not None:
            vacuum_on = out.vacuum_command

        if terminal_reached and out.publish_cmd_vel:
            cmd_pub_after_terminal += 1

        if out.state in (ApproachState.SUCCEEDED, ApproachState.FAILED):
            terminal_reached = True

        # Integração das velocidades das rodas respeitando max_wheel_acceleration = 1.0 m/s^2
        wl_des, wr_des = twist_to_wheel_velocities(
            out.v if out.publish_cmd_vel else 0.0,
            out.omega if out.publish_cmd_vel else 0.0,
            wheel_separation=wheel_sep,
            wheel_radius=wheel_rad,
        )
        max_dw = (max_wheel_accel_lin / wheel_rad) * dt
        wl_cur += clamp(wl_des - wl_cur, -max_dw, max_dw)
        wr_cur += clamp(wr_des - wr_cur, -max_dw, max_dw)

        v_act = 0.5 * wheel_rad * (wl_cur + wr_cur)
        w_act = wheel_rad * (wr_cur - wl_cur) / wheel_sep

        pose = Pose2D(
            x=pose.x + v_act * math.cos(pose.yaw) * dt,
            y=pose.y + v_act * math.sin(pose.yaw) * dt,
            yaw=normalize_angle(pose.yaw + w_act * dt),
        )

        # Plugin de vácuo (max_distance = 0.10 m)
        true_part_bf_next = odom_point_to_base_footprint(part_odom, pose)
        err = compute_target_errors(
            true_part_bf_next,
            Point3D(cfg.gripper_offset_x, cfg.gripper_offset_y, cfg.gripper_offset_z),
            cfg.suction_standoff_x,
        )
        is_grasping = allow_grasp and vacuum_on and err.dist_3d_to_gripper <= 0.10

        if terminal_reached and cmd_pub_after_terminal == 0 and out.state == ApproachState.SUCCEEDED:
            # Roda mais alguns ciclos para comprovar silêncio absoluto em /cmd_vel
            continue

    final_bf = odom_point_to_base_footprint(part_odom, pose)
    final_err = compute_target_errors(
        final_bf,
        Point3D(cfg.gripper_offset_x, cfg.gripper_offset_y, cfg.gripper_offset_z),
        cfg.suction_standoff_x,
    )
    return {
        "fsm": fsm,
        "pose": pose,
        "final_bf": final_bf,
        "final_err": final_err,
        "states_seen": states_seen,
        "min_x_bf_seen": min_x_bf_seen,
        "max_pose_x_seen": max_pose_x_seen,
        "cmd_pub_after_terminal": cmd_pub_after_terminal,
        "vacuum_on": vacuum_on,
        "is_grasping": is_grasping,
        "last_out": last_out,
    }


def test_scenario_1_straight_approach_and_grasp():
    res = _simulate_diff_drive_loop(
        init_pose=Pose2D(-2.0, 0.80, 0.0),
        part_odom=Point3D(-1.10, 0.80, 0.025),
    )
    assert res["fsm"].state == ApproachState.SUCCEEDED
    assert res["min_x_bf_seen"] > 0.167  # Nunca colide com a face da ventosa
    assert res["final_err"].dist_3d_to_gripper <= 0.030
    assert res["cmd_pub_after_terminal"] == 0
    assert res["vacuum_on"] is True
    assert ApproachState.FINAL_LOCKED_APPROACH in res["states_seen"]
    assert ApproachState.SETTLE in res["states_seen"]
    assert ApproachState.CATCH in res["states_seen"]


def test_scenario_2_lateral_and_yaw_offset():
    res = _simulate_diff_drive_loop(
        init_pose=Pose2D(-2.0, 0.65, -0.15),
        part_odom=Point3D(-1.10, 0.80, 0.025),
    )
    assert res["fsm"].state == ApproachState.SUCCEEDED
    assert res["min_x_bf_seen"] > 0.167
    assert res["final_err"].dist_3d_to_gripper <= 0.030
    assert ApproachState.ALIGN in res["states_seen"]
    assert ApproachState.APPROACH in res["states_seen"]
    assert ApproachState.FINAL_LOCKED_APPROACH in res["states_seen"]
    assert res["cmd_pub_after_terminal"] == 0


def test_scenario_3_close_range_lateral_misalignment_triggers_backoff():
    # Peça a apenas 21 cm à frente e 5 cm deslocada lateralmente
    res = _simulate_diff_drive_loop(
        init_pose=Pose2D(-1.31, 0.75, 0.0),
        part_odom=Point3D(-1.10, 0.80, 0.025),
        max_steps=1000,
    )
    assert ApproachState.BACKOFF in res["states_seen"]
    assert res["fsm"].state == ApproachState.SUCCEEDED
    assert res["min_x_bf_seen"] > 0.167
    assert res["final_err"].dist_3d_to_gripper <= 0.030


def test_scenario_4_occlusion_bias_and_dropout_below_lock_distance():
    def occluded_vision(_pose: Pose2D, true_bf: Point3D):
        if true_bf.x < 0.240:
            # Simula oclusão severa: centróide empurrado +6 cm à frente ou perda de visão
            if true_bf.x < 0.215:
                return False, None
            return True, Point3D(true_bf.x + 0.06, true_bf.y, true_bf.z)
        return True, true_bf

    res = _simulate_diff_drive_loop(
        init_pose=Pose2D(-2.0, 0.80, 0.0),
        part_odom=Point3D(-1.10, 0.80, 0.025),
        vision_fn=occluded_vision,
    )
    assert res["fsm"].state == ApproachState.SUCCEEDED
    assert res["min_x_bf_seen"] > 0.167
    assert abs(res["final_bf"].x - 0.183) <= 0.010
    assert res["final_err"].dist_3d_to_gripper <= 0.030


def test_scenario_5_grasp_failure_retries_then_fails_cleanly():
    cfg = ApproachConfig(
        max_retries=2,
        catch_timeout_sec=0.40,
        backoff_timeout_sec=1.5,
        backoff_distance_m=0.08,
    )
    res = _simulate_diff_drive_loop(
        init_pose=Pose2D(-1.35, 0.80, 0.0),
        part_odom=Point3D(-1.10, 0.80, 0.025),
        config=cfg,
        max_steps=1200,
        allow_grasp=False,
    )
    assert res["fsm"].state == ApproachState.FAILED
    assert res["fsm"].retry_count == 3  # max_retries = 2 -> excedido na 3ª tentativa
    assert res["vacuum_on"] is False
    assert res["cmd_pub_after_terminal"] == 0


def test_scenario_6_stop_preserves_vacuum_after_succeeded_and_stops_when_active():
    # Parte A: stop() durante APPROACH publica Twist(0, 0) e volta para IDLE
    fsm_a = ApproachStateMachine()
    fsm_a.start()
    fsm_a.step(
        ControlInput(
            dt=0.04,
            odom_pose=Pose2D(0.0, 0.0, 0.0),
            odom_v=0.0,
            odom_omega=0.0,
            is_grasping=False,
            has_fresh_visual=True,
            part_bf_visual=Point3D(0.60, 0.0, 0.025),
        )
    )
    assert fsm_a.state == ApproachState.APPROACH
    stop_out = fsm_a.stop()
    assert stop_out.state == ApproachState.IDLE
    assert stop_out.publish_cmd_vel is True
    assert stop_out.v == 0.0 and stop_out.omega == 0.0
    assert stop_out.vacuum_command is None

    # Parte B: stop() após SUCCEEDED retorna a IDLE sem desligar o vácuo nem disputar /cmd_vel
    res = _simulate_diff_drive_loop(
        init_pose=Pose2D(-1.40, 0.80, 0.0),
        part_odom=Point3D(-1.10, 0.80, 0.025),
    )
    assert res["fsm"].state == ApproachState.SUCCEEDED
    post_stop = res["fsm"].stop()
    assert post_stop.state == ApproachState.IDLE
    assert post_stop.publish_cmd_vel is False
    assert post_stop.vacuum_command is None


def test_scenario_7_idle_never_publishes_cmd_vel():
    fsm = ApproachStateMachine()
    assert fsm.state == ApproachState.IDLE
    for _ in range(10):
        out = fsm.step(
            ControlInput(
                dt=0.04,
                odom_pose=Pose2D(0.0, 0.0, 0.0),
                odom_v=0.0,
                odom_omega=0.0,
                is_grasping=False,
                has_fresh_visual=True,
                part_bf_visual=Point3D(0.50, 0.0, 0.025),
            )
        )
        assert out.state == ApproachState.IDLE
        assert out.publish_cmd_vel is False
        assert out.vacuum_command is None


def test_scenario_8_early_positive_occlusion_bias_blocked_by_filtered_gate():
    """Viés positivo precoce (< 0.258 m) que joga vis_bf.x para 0.318 não envenena nem impede trava."""
    def biased_vision(_pose: Pose2D, true_bf: Point3D):
        if true_bf.x < 0.258:
            return True, Point3D(true_bf.x + 0.06, true_bf.y, true_bf.z)
        return True, true_bf

    res = _simulate_diff_drive_loop(
        init_pose=Pose2D(-2.0, 0.80, 0.0),
        part_odom=Point3D(-1.10, 0.80, 0.025),
        vision_fn=biased_vision,
    )
    assert res["fsm"].state == ApproachState.SUCCEEDED
    assert ApproachState.FINAL_LOCKED_APPROACH in res["states_seen"]
    assert res["min_x_bf_seen"] > 0.167
    assert res["final_err"].dist_3d_to_gripper <= 0.030


def test_scenario_9_stale_tf_before_timeout_still_triggers_lock():
    """TF congelado dentro de target_timeout_sec após perda visual ainda dispara trava por filtered_bf."""
    frozen_bf: list[Optional[Point3D]] = [None]

    def stale_tf_vision(_pose: Pose2D, true_bf: Point3D):
        if true_bf.x < 0.275:
            if frozen_bf[0] is None:
                frozen_bf[0] = Point3D(0.275, true_bf.y, true_bf.z)
            return True, frozen_bf[0], False
        return True, true_bf, True

    res = _simulate_diff_drive_loop(
        init_pose=Pose2D(-2.0, 0.80, 0.0),
        part_odom=Point3D(-1.10, 0.80, 0.025),
        vision_fn=stale_tf_vision,
    )
    assert res["fsm"].state == ApproachState.SUCCEEDED
    assert ApproachState.FINAL_LOCKED_APPROACH in res["states_seen"]
    assert res["min_x_bf_seen"] > 0.167
    assert res["final_err"].dist_3d_to_gripper <= 0.030


def test_scenario_10_front_obstacle_in_approach_triggers_backoff_and_safe_exit_failed():
    # Checagem pontual: obstáculo frontal em APPROACH zera v no próprio ciclo
    fsm = ApproachStateMachine()
    fsm.start()
    out = fsm.step(
        ControlInput(
            dt=0.04,
            odom_pose=Pose2D(0.0, 0.0, 0.0),
            odom_v=0.05,
            odom_omega=0.0,
            is_grasping=False,
            has_fresh_visual=True,
            part_bf_visual=Point3D(0.50, 0.0, 0.025),
            front_obstacle_x_bf=0.24,
        )
    )
    assert out.state == ApproachState.BACKOFF
    assert out.v == 0.0
    assert out.reason == "front_obstacle_detected"

    # Malha fechada: parede em x = -1.35 bloqueando falso positivo em x = -1.10
    wall_x = -1.35
    res = _simulate_diff_drive_loop(
        init_pose=Pose2D(-2.0, 0.80, 0.0),
        part_odom=Point3D(-1.10, 0.80, 0.025),
        obstacle_fn=lambda pose: (wall_x - pose.x, None),
        max_steps=900,
    )
    assert res["fsm"].state == ApproachState.FAILED
    assert ApproachState.BACKOFF in res["states_seen"]
    # Nunca entra na margem letal frontal de 0.22 m do local_costmap do Nav2
    assert (wall_x - res["max_pose_x_seen"]) > 0.22
    # Encerra já recuado (~14 cm atrás da linha de parada em 0.25 m) para o Nav2
    assert (wall_x - res["pose"].x) >= 0.34
    assert res["cmd_pub_after_terminal"] == 0


def test_scenario_11_front_obstacle_in_final_locked_approach_never_advances():
    fsm = ApproachStateMachine()
    fsm.start()
    # Semeia 3 amostras válidas para liberar trava em odom
    for x in (0.30, 0.28, 0.27):
        out = fsm.step(
            ControlInput(
                dt=0.04,
                odom_pose=Pose2D(0.0, 0.0, 0.0),
                odom_v=0.04,
                odom_omega=0.0,
                is_grasping=False,
                has_fresh_visual=True,
                part_bf_visual=Point3D(x, 0.0, 0.025),
            )
        )
    assert out.state == ApproachState.APPROACH

    # Entra em FINAL_LOCKED_APPROACH
    out = fsm.step(
        ControlInput(
            dt=0.04,
            odom_pose=Pose2D(0.03, 0.0, 0.0),
            odom_v=0.04,
            odom_omega=0.0,
            is_grasping=False,
            has_fresh_visual=True,
            part_bf_visual=Point3D(0.24, 0.0, 0.025),
        )
    )
    assert out.state == ApproachState.FINAL_LOCKED_APPROACH
    assert out.v > 0.0

    # Obstáculo surge na frente durante FINAL_LOCKED_APPROACH: v=0 e BACKOFF imediato
    blocked = fsm.step(
        ControlInput(
            dt=0.04,
            odom_pose=Pose2D(0.04, 0.0, 0.0),
            odom_v=0.04,
            odom_omega=0.0,
            is_grasping=False,
            has_fresh_visual=False,
            front_obstacle_x_bf=0.23,
        )
    )
    assert blocked.state == ApproachState.BACKOFF
    assert blocked.v == 0.0
    assert blocked.reason == "front_obstacle_detected"


def test_scenario_12_rear_obstacle_stops_backoff_immediately():
    # Parte A: obstáculo traseiro interrompe BACKOFF normal e retorna a WAITING_TARGET
    fsm_a = ApproachStateMachine()
    fsm_a.start()
    out = fsm_a.step(
        ControlInput(
            dt=0.04,
            odom_pose=Pose2D(0.0, 0.0, 0.0),
            odom_v=0.0,
            odom_omega=0.0,
            is_grasping=False,
            has_fresh_visual=True,
            part_bf_visual=Point3D(0.21, 0.05, 0.025),
        )
    )
    assert out.state == ApproachState.BACKOFF
    out = fsm_a.step(
        ControlInput(
            dt=0.04,
            odom_pose=Pose2D(0.0, 0.0, 0.0),
            odom_v=0.0,
            odom_omega=0.0,
            is_grasping=False,
            has_fresh_visual=False,
        )
    )
    assert out.v < 0.0
    stopped = fsm_a.step(
        ControlInput(
            dt=0.04,
            odom_pose=Pose2D(-0.02, 0.0, 0.0),
            odom_v=-0.04,
            odom_omega=0.0,
            is_grasping=False,
            has_fresh_visual=False,
            rear_obstacle_dist_bf=0.22,
        )
    )
    assert stopped.state == ApproachState.WAITING_TARGET
    assert stopped.v == 0.0 and stopped.omega == 0.0
    assert stopped.reason == "backoff_stopped_rear_obstacle"

    # Parte B: obstáculo traseiro durante recuo de saída pós-obstáculo frontal vai para FAILED
    fsm_b = ApproachStateMachine(ApproachConfig(max_front_obstacle_retries=0))
    fsm_b.start()
    exit_bo = fsm_b.step(
        ControlInput(
            dt=0.04,
            odom_pose=Pose2D(0.0, 0.0, 0.0),
            odom_v=0.05,
            odom_omega=0.0,
            is_grasping=False,
            has_fresh_visual=True,
            part_bf_visual=Point3D(0.50, 0.0, 0.025),
            front_obstacle_x_bf=0.24,
        )
    )
    assert exit_bo.state == ApproachState.BACKOFF
    exit_fail = fsm_b.step(
        ControlInput(
            dt=0.04,
            odom_pose=Pose2D(-0.01, 0.0, 0.0),
            odom_v=-0.02,
            odom_omega=0.0,
            is_grasping=False,
            has_fresh_visual=False,
            rear_obstacle_dist_bf=0.23,
        )
    )
    assert exit_fail.state == ApproachState.FAILED
    assert exit_fail.v == 0.0 and exit_fail.omega == 0.0
    assert exit_fail.reason == "front_obstacle_detected_rear_blocked"

    # Parte C: ré em APPROACH (overshoot e_x < -x_tolerance) é zerada com obstáculo traseiro
    fsm_c = ApproachStateMachine()
    fsm_c.start()
    clamped = fsm_c.step(
        ControlInput(
            dt=0.04,
            odom_pose=Pose2D(0.0, 0.0, 0.0),
            odom_v=0.0,
            odom_omega=0.0,
            is_grasping=False,
            has_fresh_visual=True,
            part_bf_visual=Point3D(0.175, 0.0, 0.025),
            rear_obstacle_dist_bf=0.22,
        )
    )
    assert clamped.state == ApproachState.APPROACH
    assert clamped.v == 0.0


def test_scenario_13_scan_disabled_or_none_preserves_behavior():
    # enable_scan_safety=False ignora obstáculos muito próximos e conclui coleta
    res_disabled = _simulate_diff_drive_loop(
        init_pose=Pose2D(-2.0, 0.80, 0.0),
        part_odom=Point3D(-1.10, 0.80, 0.025),
        config=ApproachConfig(enable_scan_safety=False),
        obstacle_fn=lambda _pose: (0.20, 0.18),
    )
    assert res_disabled["fsm"].state == ApproachState.SUCCEEDED
    assert res_disabled["final_err"].dist_3d_to_gripper <= 0.030

    # Leituras None com segurança ligada preservam 100% do comportamento padrão
    res_none = _simulate_diff_drive_loop(
        init_pose=Pose2D(-2.0, 0.80, 0.0),
        part_odom=Point3D(-1.10, 0.80, 0.025),
        config=ApproachConfig(enable_scan_safety=True),
        obstacle_fn=lambda _pose: (None, None),
    )
    assert res_none["fsm"].state == ApproachState.SUCCEEDED
    assert res_none["final_err"].dist_3d_to_gripper <= 0.030
