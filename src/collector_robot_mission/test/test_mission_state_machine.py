import math

import pytest

from collector_robot_mission.mission_state_machine import (
    DEFAULT_PATROL_WAYPOINTS,
    DEFAULT_STORAGE_SLOTS,
    MissionConfig,
    MissionInput,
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


WORLD_PARTS = {
    'part_red_1': Point2D(-1.10, 0.80),
    'part_blue_1': Point2D(-1.20, 3.80),
    'part_green_1': Point2D(-6.30, 3.20),
    'part_red_2': Point2D(-6.50, -1.80),
    'part_blue_2': Point2D(3.60, 1.20),
    'part_green_2': Point2D(1.10, 3.20),
    'part_red_3': Point2D(6.20, -4.30),
}


def _fast_config() -> MissionConfig:
    return MissionConfig(
        waypoint_dwell_sec=0.3,
        detection_confirm_sec=0.1,
        blacklist_ttl_sec=5.0,
        blacklist_radius_m=0.45,
        nav_cancel_timeout_sec=1.0,
        stop_settle_sec=0.1,
        approach_start_timeout_sec=1.0,
        approach_timeout_sec=5.0,
        catch_timeout_sec=2.0,
        catch_verify_timeout_sec=0.5,
        transport_goal_timeout_sec=10.0,
        drop_confirm_sec=0.3,
        drop_recovery_settle_sec=0.2,
        release_confirm_sec=0.2,
        release_timeout_sec=1.0,
        release_settle_sec=0.2,
        retreat_speed_mps=0.20,
        retreat_min_distance_m=0.55,
        retreat_max_distance_m=1.15,
        retreat_exit_clearance_m=0.35,
        retreat_timeout_sec=5.0,
        retreat_rear_stop_dist_m=0.28,
        retreat_stop_sec=0.1,
        post_storage_cooldown_sec=0.3,
        nav_retry_delay_sec=0.2,
    )


def test_1_full_five_state_cycle_and_cmd_vel_ownership():
    cfg = _fast_config()
    fsm = MissionStateMachine(cfg)
    t = 0.0
    dt = 0.05

    states_seen = [fsm.state]
    subphases_seen = [fsm.sub_phase]

    nav_status = NavStatus.IDLE
    approach_state = 'IDLE'
    is_grasping = False
    robot_pose = Waypoint2D(-2.0, 0.8, 0.0)
    odom_pose = Waypoint2D(0.0, 0.0, 0.0)
    odom_v = 0.0
    part = None
    last_nav_goal = None

    def step():
        nonlocal t, nav_status, approach_state, is_grasping, robot_pose, odom_pose, odom_v, last_nav_goal
        t += dt
        out = fsm.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_ready=True,
                localization_ready=True,
                nav_status=nav_status,
                robot_pose_map=robot_pose,
                odom_pose=odom_pose,
                odom_v=odom_v,
                odom_omega=0.0,
                approach_state=approach_state,
                is_grasping=is_grasping,
                part_candidate=part,
            )
        )
        if out.state != states_seen[-1]:
            states_seen.append(out.state)
        if out.sub_phase != subphases_seen[-1]:
            subphases_seen.append(out.sub_phase)

        # Propriedade estrita de /cmd_vel: nunca disputa com Nav2 nem approach_controller
        if nav_status == NavStatus.ACTIVE and not out.cancel_nav_goal:
            assert out.publish_cmd_vel is False
        if out.state in (MissionState.APROXIMACAO_OBJETO, MissionState.CATCH):
            assert out.publish_cmd_vel is False

        if out.send_nav_goal is not None:
            last_nav_goal = out.send_nav_goal
            nav_status = NavStatus.ACTIVE
        if out.cancel_nav_goal:
            nav_status = NavStatus.CANCELED
        if out.publish_cmd_vel:
            odom_v = out.cmd_v
            odom_pose = Waypoint2D(
                odom_pose.x + out.cmd_v * dt,
                odom_pose.y,
                odom_pose.yaw,
            )
            robot_pose = Waypoint2D(
                robot_pose.x + math.cos(robot_pose.yaw) * out.cmd_v * dt,
                robot_pose.y + math.sin(robot_pose.yaw) * out.cmd_v * dt,
                robot_pose.yaw,
            )
        return out

    # 1. Inicia patrulha
    out = step()
    assert out.state == MissionState.PATRULHA
    assert out.sub_phase == SubPhase.PATROL_NAVIGATING
    assert last_nav_goal == cfg.patrol_waypoints[0]

    # 2. Detecta peça -> cancela Nav2 e entra em APROXIMACAO_OBJETO
    part = PartCandidate(Point2D(-1.10, 0.80), Point2D(0.75, 0.0), 'red')
    for _ in range(15):
        out = step()
        if out.state == MissionState.APROXIMACAO_OBJETO:
            break
    assert fsm.state == MissionState.APROXIMACAO_OBJETO
    assert out.approach_set_enabled is True

    # 3. Approach avança até CATCH -> SUCCEEDED com grasp confirmado
    part = None
    approach_state = 'APPROACH'
    step()
    assert fsm.state == MissionState.APROXIMACAO_OBJETO
    approach_state = 'CATCH'
    step()
    assert fsm.state == MissionState.CATCH

    is_grasping = True
    approach_state = 'SUCCEEDED'
    out = step()
    assert fsm.state == MissionState.TRANSPORTE
    assert fsm.sub_phase == SubPhase.TRANSPORT_PRE_ENTRY
    assert out.approach_set_enabled is False
    assert out.release_vacuum is False
    assert out.send_nav_goal == cfg.storage_pre_entry

    # 4. Pré-entrada concluída -> envia slot 0
    approach_state = 'IDLE'
    robot_pose = cfg.storage_pre_entry
    nav_status = NavStatus.SUCCEEDED
    out = step()
    assert fsm.state == MissionState.TRANSPORTE
    assert fsm.sub_phase == SubPhase.TRANSPORT_DEPOSIT_SLOT
    assert out.send_nav_goal == cfg.storage_slots[0]

    # 5. Chega ao slot -> ARMAZENAMENTO, libera peça e recua para fora
    robot_pose = cfg.storage_slots[0]
    nav_status = NavStatus.SUCCEEDED
    out = step()
    assert fsm.state == MissionState.ARMAZENAMENTO
    assert fsm.sub_phase == SubPhase.STORAGE_RELEASING
    assert out.release_vacuum is True

    is_grasping = False
    for _ in range(140):
        out = step()
        if fsm.state == MissionState.PATRULHA:
            break

    assert fsm.state == MissionState.PATRULHA
    assert fsm.sub_phase == SubPhase.PATROL_NAVIGATING
    assert fsm.collected_count == 1
    assert fsm.storage_slot_index == 1
    assert out.send_nav_goal is not None
    assert states_seen == [
        MissionState.PATRULHA,
        MissionState.APROXIMACAO_OBJETO,
        MissionState.CATCH,
        MissionState.TRANSPORTE,
        MissionState.ARMAZENAMENTO,
        MissionState.PATRULHA,
    ]
    assert SubPhase.STORAGE_RETREATING in subphases_seen
    # Robô recuou para além da entrada (+X = -3.75 m)
    assert robot_pose.x > -3.75


def test_2_storage_exclusion_zone_blocks_stored_parts_and_allows_world_parts():
    fsm = MissionStateMachine(_fast_config())

    # Centro, cantos internos e borda dentro da margem 0.25 m devem ser excluídos
    assert fsm.is_in_storage_exclusion_zone(Point2D(-4.35, 0.65)) is True
    assert fsm.is_in_storage_exclusion_zone(Point2D(-4.95, 0.05)) is True
    assert fsm.is_in_storage_exclusion_zone(Point2D(-3.75, 1.25)) is True
    assert fsm.is_in_storage_exclusion_zone(Point2D(-3.55, 0.65)) is True  # margem +0.20 m
    assert fsm.is_in_storage_exclusion_zone(Point2D(-3.45, 0.65)) is False  # fora da margem

    for name, pt in WORLD_PARTS.items():
        cand = PartCandidate(point_map=pt, point_bf=Point2D(0.70, 0.0))
        assert fsm.is_in_storage_exclusion_zone(pt) is False, name
        assert fsm.is_candidate_valid(cand, now_sec=1.0) is True, name

    stored_cand = PartCandidate(point_map=Point2D(-4.40, 0.65), point_bf=Point2D(0.65, 0.0))
    assert fsm.is_candidate_valid(stored_cand, now_sec=1.0) is False


def test_3_patrol_dwell_wraparound_and_aborted_goal_recovery():
    cfg = _fast_config()
    fsm = MissionStateMachine(cfg)
    t = 0.0
    dt = 0.1

    out = fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.IDLE))
    assert out.send_nav_goal == cfg.patrol_waypoints[0]

    # Percorre todos os 7 waypoints e verifica wrap-around para o índice 0
    for expected_idx in range(len(cfg.patrol_waypoints)):
        assert fsm.current_waypoint_index == expected_idx
        t += dt
        out = fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.SUCCEEDED))
        assert out.sub_phase == SubPhase.PATROL_DWELLING

        # Aguarda dwell completo (0.3 s)
        for _ in range(4):
            t += dt
            out = fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.SUCCEEDED))
            if out.send_nav_goal is not None:
                break
        next_expected = (expected_idx + 1) % len(cfg.patrol_waypoints)
        assert fsm.current_waypoint_index == next_expected
        assert out.send_nav_goal == cfg.patrol_waypoints[next_expected]

    # Se o Nav2 abortar uma meta de patrulha, avança automaticamente para a próxima
    t += dt
    out = fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.ABORTED))
    assert fsm.current_waypoint_index == 1
    assert out.send_nav_goal == cfg.patrol_waypoints[1]


def test_4_default_patrol_waypoints_view_all_seven_world_parts():
    assert len(DEFAULT_PATROL_WAYPOINTS) == 7
    part_points = list(WORLD_PARTS.values())

    for wp in DEFAULT_PATROL_WAYPOINTS:
        # Cada waypoint deve manter alguma das 7 peças no "sweet spot" da câmera inclinada
        best_bf = None
        for pt in part_points:
            dx = pt.x - wp.x
            dy = pt.y - wp.y
            c = math.cos(-wp.yaw)
            s = math.sin(-wp.yaw)
            rx = c * dx - s * dy
            ry = s * dx + c * dy
            if 0.40 <= rx <= 0.90 and abs(ry) <= 0.25:
                best_bf = (rx, ry)
                break
        assert best_bf is not None, f'Waypoint {wp.name} não enquadra nenhuma peça no FOV útil.'


def test_5_storage_slots_back_to_front_and_fallback_on_abort():
    cfg = _fast_config()
    # Garante que todas as peças depositadas em cada slot caem dentro do vão interno [-4.95, -3.75] x [0.05, 1.25]
    fsm_geo = MissionStateMachine(cfg)
    for slot in DEFAULT_STORAGE_SLOTS:
        assert slot.x < -3.75
        assert abs(normalize_angle(slot.yaw - math.pi)) <= 1e-6
        part_drop_x = slot.x + 0.183 * math.cos(slot.yaw)
        part_drop_y = slot.y + 0.183 * math.sin(slot.yaw)
        assert fsm_geo.is_in_storage_bay_inner(Point2D(part_drop_x, part_drop_y)) is True

    # Verifica ordenação de trás para frente (-X para +X) por fileiras
    xs = [s.x for s in DEFAULT_STORAGE_SLOTS]
    assert xs == sorted(xs)

    # Verifica fallback ao abortar slot de depósito
    fsm = MissionStateMachine(cfg)
    t = 0.0
    dt = 0.05
    fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.IDLE))
    for _ in range(3):
        t += dt
        fsm.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_status=NavStatus.ACTIVE,
                part_candidate=PartCandidate(Point2D(-1.10, 0.80), Point2D(0.75, 0.0)),
            )
        )
    for _ in range(10):
        t += dt
        out = fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.CANCELED, odom_v=0.0))
        if out.state == MissionState.APROXIMACAO_OBJETO:
            break
    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='APPROACH'))
    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='CATCH', is_grasping=True))
    t += dt
    out = fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='SUCCEEDED', is_grasping=True))
    assert out.state == MissionState.TRANSPORTE
    assert out.send_nav_goal == cfg.storage_pre_entry

    t += dt
    out = fsm.step(
        MissionInput(
            dt=dt,
            now_sec=t,
            nav_status=NavStatus.SUCCEEDED,
            is_grasping=True,
            robot_pose_map=cfg.storage_pre_entry,
        )
    )
    assert out.sub_phase == SubPhase.TRANSPORT_DEPOSIT_SLOT
    assert out.send_nav_goal == cfg.storage_slots[0]

    # Slot 0 aborta -> deve ir para fallback central (-4.05, 0.65, pi)
    t += dt
    out = fsm.step(
        MissionInput(
            dt=dt,
            now_sec=t,
            nav_status=NavStatus.ABORTED,
            is_grasping=True,
            robot_pose_map=cfg.storage_pre_entry,
        )
    )
    assert out.state == MissionState.TRANSPORTE
    assert out.sub_phase == SubPhase.TRANSPORT_DEPOSIT_SLOT
    assert out.send_nav_goal == cfg.storage_fallback_slot


def test_6_retreat_stops_early_on_rear_lidar_obstacle():
    cfg = _fast_config()
    fsm = MissionStateMachine(cfg)
    t = 0.0
    dt = 0.05

    # Conduz rapidamente até ARMAZENAMENTO
    fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.IDLE))
    for _ in range(3):
        t += dt
        fsm.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_status=NavStatus.ACTIVE,
                part_candidate=PartCandidate(Point2D(-1.10, 0.80), Point2D(0.75, 0.0)),
            )
        )
    for _ in range(10):
        t += dt
        out = fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.CANCELED))
        if out.state == MissionState.APROXIMACAO_OBJETO:
            break
    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='CATCH', is_grasping=True))
    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='SUCCEEDED', is_grasping=True))
    t += dt
    fsm.step(
        MissionInput(
            dt=dt,
            now_sec=t,
            nav_status=NavStatus.SUCCEEDED,
            is_grasping=True,
            robot_pose_map=cfg.storage_pre_entry,
        )
    )
    t += dt
    fsm.step(
        MissionInput(
            dt=dt,
            now_sec=t,
            nav_status=NavStatus.SUCCEEDED,
            is_grasping=True,
            robot_pose_map=cfg.storage_slots[0],
        )
    )
    assert fsm.state == MissionState.ARMAZENAMENTO

    # Libera peça e entra em recuo
    odom_pose = Waypoint2D(0.0, 0.0, 0.0)
    for _ in range(30):
        t += dt
        out = fsm.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                is_grasping=False,
                odom_pose=odom_pose,
                robot_pose_map=cfg.storage_slots[0],
                rear_obstacle_dist=2.0,
            )
        )
        if out.sub_phase == SubPhase.STORAGE_RETREATING:
            break
    assert fsm.sub_phase == SubPhase.STORAGE_RETREATING
    assert out.publish_cmd_vel is True
    assert out.cmd_v < 0.0

    # Obstáculo traseiro aparece a 0.20 m (< 0.28 m) -> para imediatamente
    t += dt
    out = fsm.step(
        MissionInput(
            dt=dt,
            now_sec=t,
            is_grasping=False,
            odom_pose=Waypoint2D(-0.05, 0.0, 0.0),
            rear_obstacle_dist=0.20,
        )
    )
    assert out.sub_phase == SubPhase.STORAGE_STOPPING
    assert out.publish_cmd_vel is True
    assert out.cmd_v == 0.0


def test_7_temporary_blacklist_after_approach_failed_expires_after_ttl():
    cfg = _fast_config()
    fsm = MissionStateMachine(cfg)
    t = 0.0
    dt = 0.05

    failed_pt = Point2D(-1.10, 0.80)
    other_pt = Point2D(-1.20, 3.80)

    fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.IDLE))
    for _ in range(3):
        t += dt
        fsm.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_status=NavStatus.ACTIVE,
                part_candidate=PartCandidate(failed_pt, Point2D(0.75, 0.0)),
            )
        )
    for _ in range(10):
        t += dt
        out = fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.CANCELED))
        if out.state == MissionState.APROXIMACAO_OBJETO:
            break

    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='APPROACH'))
    t += dt
    out = fsm.step(
        MissionInput(
            dt=dt,
            now_sec=t,
            approach_state='FAILED',
            robot_pose_map=Waypoint2D(-1.90, 0.80, 0.0),
        )
    )
    assert out.state == MissionState.PATRULHA
    assert out.approach_set_enabled is False
    assert out.release_vacuum is True

    # Peça na mesma região é ignorada durante o TTL
    assert (
        fsm.is_candidate_valid(PartCandidate(Point2D(-1.15, 0.82), Point2D(0.70, 0.0)), t + 1.0)
        is False
    )
    # Outra peça distante continua válida
    assert (
        fsm.is_candidate_valid(PartCandidate(other_pt, Point2D(0.75, 0.0)), t + 1.0)
        is True
    )
    # Após expirar o TTL (5.0 s), a região volta a ser elegível
    assert (
        fsm.is_candidate_valid(
            PartCandidate(failed_pt, Point2D(0.75, 0.0)), t + cfg.blacklist_ttl_sec + 0.5
        )
        is True
    )


def test_8_stale_terminal_approach_state_ignored_and_start_timeout_fails():
    cfg = _fast_config()
    fsm = MissionStateMachine(cfg)
    t = 0.0
    dt = 0.1

    fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.IDLE))
    for _ in range(3):
        t += dt
        fsm.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_status=NavStatus.ACTIVE,
                part_candidate=PartCandidate(Point2D(-1.10, 0.80), Point2D(0.75, 0.0)),
            )
        )
    for _ in range(6):
        t += dt
        out = fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.CANCELED))
        if out.state == MissionState.APROXIMACAO_OBJETO:
            break

    assert fsm.sub_phase == SubPhase.APPROACH_ACTIVATING

    # Estados terminais obsoletos do ciclo anterior não podem disparar CATCH nem FAILED precoce
    for stale in ('SUCCEEDED', 'FAILED', 'IDLE'):
        t += dt
        out = fsm.step(MissionInput(dt=dt, now_sec=t, approach_state=stale))
        assert out.state == MissionState.APROXIMACAO_OBJETO
        assert out.sub_phase == SubPhase.APPROACH_ACTIVATING

    # Se nunca ativar dentro de approach_start_timeout_sec (1.0 s), faz blacklist e volta a PATRULHA
    for _ in range(12):
        t += dt
        out = fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='IDLE'))
        if out.state == MissionState.PATRULHA:
            break
    assert fsm.state == MissionState.PATRULHA
    assert out.approach_set_enabled is False
    assert fsm.blacklist.is_blacklisted(Point2D(-1.10, 0.80), t, cfg.blacklist_radius_m) is True


def test_9_catch_retries_via_backoff_and_succeeds():
    cfg = _fast_config()
    fsm = MissionStateMachine(cfg)
    t = 0.0
    dt = 0.05

    fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.IDLE))
    for _ in range(3):
        t += dt
        fsm.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_status=NavStatus.ACTIVE,
                part_candidate=PartCandidate(Point2D(-1.10, 0.80), Point2D(0.75, 0.0)),
            )
        )
    for _ in range(10):
        t += dt
        out = fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.CANCELED))
        if out.state == MissionState.APROXIMACAO_OBJETO:
            break

    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='APPROACH'))
    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='CATCH', is_grasping=False))
    assert fsm.state == MissionState.CATCH

    # Controlador fino entra em BACKOFF para reaproximar -> volta para APROXIMACAO_OBJETO
    t += dt
    out = fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='BACKOFF', is_grasping=False))
    assert out.state == MissionState.APROXIMACAO_OBJETO

    # Nova tentativa entra em CATCH -> SUCCEEDED com grasp confirmado
    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='CATCH', is_grasping=False))
    assert fsm.state == MissionState.CATCH
    t += dt
    out = fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='SUCCEEDED', is_grasping=True))
    assert out.state == MissionState.TRANSPORTE


def _advance_to_transport(cfg: MissionConfig):
    fsm = MissionStateMachine(cfg)
    t = 0.0
    dt = 0.05
    fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.IDLE))
    for _ in range(3):
        t += dt
        fsm.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_status=NavStatus.ACTIVE,
                part_candidate=PartCandidate(Point2D(-1.10, 0.80), Point2D(0.75, 0.0)),
            )
        )
    for _ in range(10):
        t += dt
        out = fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.CANCELED))
        if out.state == MissionState.APROXIMACAO_OBJETO:
            break
    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='CATCH', is_grasping=True))
    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='SUCCEEDED', is_grasping=True))
    assert fsm.state == MissionState.TRANSPORTE
    return fsm, t, dt


def test_10_transport_drop_recovery_variants():
    cfg = _fast_config()

    # A) Glitch curto (< drop_confirm_sec=0.3 s) não dispara recuperação
    fsm, t, dt = _advance_to_transport(cfg)
    for _ in range(3):
        t += dt
        out = fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.ACTIVE, is_grasping=False))
        assert out.state == MissionState.TRANSPORTE
        assert out.sub_phase == SubPhase.TRANSPORT_PRE_ENTRY
    t += dt
    out = fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.ACTIVE, is_grasping=True))
    assert fsm.drop_recovery_count == 0
    assert out.sub_phase == SubPhase.TRANSPORT_PRE_ENTRY

    # B) Queda confirmada com peça fora de vista -> volta para PATRULHA sem contar depósito
    fsm_lost, t, dt = _advance_to_transport(cfg)
    for _ in range(8):
        t += dt
        out = fsm_lost.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_status=NavStatus.ACTIVE,
                is_grasping=False,
                robot_pose_map=Waypoint2D(-1.8, 1.0, 3.14),
            )
        )
        if out.sub_phase == SubPhase.TRANSPORT_DROP_RECOVERY:
            break
    assert fsm_lost.sub_phase == SubPhase.TRANSPORT_DROP_RECOVERY
    assert out.cancel_nav_goal is True
    assert out.release_vacuum is True

    for _ in range(10):
        t += dt
        out = fsm_lost.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_status=NavStatus.CANCELED,
                is_grasping=False,
                robot_pose_map=Waypoint2D(-1.8, 1.0, 3.14),
                part_candidate=None,
            )
        )
        if out.state == MissionState.PATRULHA:
            break
    assert fsm_lost.state == MissionState.PATRULHA
    assert fsm_lost.collected_count == 0
    assert fsm_lost.storage_slot_index == 0
    assert fsm_lost.drop_recovery_count == 1

    # C) Queda confirmada com peça ainda visível à frente -> recaptura direto em APROXIMACAO_OBJETO
    fsm_vis, t, dt = _advance_to_transport(cfg)
    for _ in range(8):
        t += dt
        out = fsm_vis.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_status=NavStatus.ACTIVE,
                is_grasping=False,
                robot_pose_map=Waypoint2D(-1.8, 1.0, 3.14),
            )
        )
        if out.sub_phase == SubPhase.TRANSPORT_DROP_RECOVERY:
            break
    for _ in range(10):
        t += dt
        out = fsm_vis.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_status=NavStatus.CANCELED,
                is_grasping=False,
                robot_pose_map=Waypoint2D(-1.8, 1.0, 3.14),
                part_candidate=PartCandidate(Point2D(-2.2, 1.0), Point2D(0.40, 0.0)),
            )
        )
        if out.state == MissionState.APROXIMACAO_OBJETO:
            break
    assert fsm_vis.state == MissionState.APROXIMACAO_OBJETO
    assert out.approach_set_enabled is True

    # D) Queda confirmada já dentro da baia storage_zone -> conta entrega e recua com segurança
    fsm_bay, t, dt = _advance_to_transport(cfg)
    for _ in range(8):
        t += dt
        out = fsm_bay.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_status=NavStatus.ACTIVE,
                is_grasping=False,
                robot_pose_map=cfg.storage_slots[0],
            )
        )
        if out.sub_phase == SubPhase.TRANSPORT_DROP_RECOVERY:
            break
    for _ in range(10):
        t += dt
        out = fsm_bay.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_status=NavStatus.CANCELED,
                is_grasping=False,
                robot_pose_map=cfg.storage_slots[0],
            )
        )
        if out.state == MissionState.ARMAZENAMENTO:
            break
    assert fsm_bay.state == MissionState.ARMAZENAMENTO
    assert fsm_bay.sub_phase == SubPhase.STORAGE_RETREATING
    assert fsm_bay.collected_count == 1
    assert fsm_bay.storage_slot_index == 1


def test_11_pause_resume_and_approach_timeout():
    cfg = _fast_config()
    fsm = MissionStateMachine(cfg, enabled=False)
    out = fsm.step(MissionInput(dt=0.1, now_sec=0.1))
    assert out.state == MissionState.PATRULHA
    assert out.sub_phase == SubPhase.WAIT_READY
    assert out.send_nav_goal is None
    assert out.publish_cmd_vel is False

    # Habilita missão e ativa aproximação
    fsm.set_enabled(True)
    out = fsm.step(MissionInput(dt=0.1, now_sec=0.2, nav_status=NavStatus.IDLE))
    assert out.sub_phase == SubPhase.PATROL_NAVIGATING

    # Pausa durante navegação ativa -> cancela Nav2
    pause_out = fsm.set_enabled(False, nav_status=NavStatus.ACTIVE)
    assert pause_out.cancel_nav_goal is True
    assert pause_out.sub_phase == SubPhase.WAIT_READY

    # Testa timeout total de APROXIMACAO_OBJETO
    fsm.set_enabled(True)
    t = 1.0
    dt = 0.1
    fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.IDLE))
    for _ in range(3):
        t += dt
        fsm.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_status=NavStatus.ACTIVE,
                part_candidate=PartCandidate(Point2D(-1.10, 0.80), Point2D(0.75, 0.0)),
            )
        )
    for _ in range(10):
        t += dt
        out = fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.CANCELED))
        if out.state == MissionState.APROXIMACAO_OBJETO:
            break

    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='APPROACH'))
    for _ in range(60):
        t += dt
        out = fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='APPROACH'))
        if out.state == MissionState.PATRULHA:
            break
    assert fsm.state == MissionState.PATRULHA
    assert out.reason == 'approach_timeout'


def test_12_math_and_waypoint_helpers():
    for yaw in (-math.pi, -1.2, 0.0, 0.85, math.pi / 2.0):
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        rec = quaternion_to_yaw(qx, qy, qz, qw)
        assert abs(normalize_angle(rec - yaw)) <= 1e-9

    # Ponto (1, 0, 0) em base_footprint com robô em (2, 3, +90°) deve virar (2, 4, 0) em map
    qx, qy, qz, qw = yaw_to_quaternion(math.pi / 2.0)
    mx, my, mz = transform_point_3d(1.0, 0.0, 0.025, 2.0, 3.0, 0.0, qx, qy, qz, qw)
    assert abs(mx - 2.0) <= 1e-6
    assert abs(my - 4.0) <= 1e-6
    assert abs(mz - 0.025) <= 1e-6

    wps = parse_flat_waypoints([1.0, 2.0, 0.5, -1.0, -2.0, 3.14], ['a', 'b'])
    assert len(wps) == 2
    assert wps[0] == Waypoint2D(1.0, 2.0, 0.5, 'a')
    assert wps[1].name == 'b'

    with pytest.raises(ValueError):
        parse_flat_waypoints([1.0, 2.0])
