import math
from pathlib import Path

import numpy as np
import yaml

from collector_robot_mission.exploration_planner import (
    ExplorerConfig,
    VisualCoverageExplorer,
)
from collector_robot_mission.mission_state_machine import (
    MissionConfig,
    MissionInput,
    MissionState,
    MissionStateMachine,
    NavStatus,
    PartCandidate,
    Point2D,
    SubPhase,
    Waypoint2D,
)


NAV_PKG_DIR = (
    Path(__file__).resolve().parent.parent.parent / 'collector_robot_navigation'
)


def _read_pgm_as_occ(pgm_path: Path, yaml_path: Path):
    meta = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
    res = float(meta['resolution'])
    ox, oy, _ = [float(v) for v in meta['origin']]
    occ_thresh = float(meta.get('occupied_thresh', 0.65))
    free_thresh = float(meta.get('free_thresh', 0.25))

    raw_bytes = pgm_path.read_bytes()
    pos = 0

    def next_token() -> bytes:
        nonlocal pos
        while pos < len(raw_bytes):
            ch = raw_bytes[pos : pos + 1]
            if ch in b' \t\r\n':
                pos += 1
            elif ch == b'#':
                while pos < len(raw_bytes) and raw_bytes[pos : pos + 1] != b'\n':
                    pos += 1
            else:
                break
        start = pos
        while pos < len(raw_bytes) and raw_bytes[pos : pos + 1] not in b' \t\r\n#':
            pos += 1
        return raw_bytes[start:pos]

    assert next_token() == b'P5'
    w = int(next_token())
    h = int(next_token())
    maxval = int(next_token())
    pos += 1
    img = np.frombuffer(raw_bytes[pos:], dtype=np.uint8).reshape((h, w))[::-1, :]

    occ_prob = (float(maxval) - img.astype(np.float32)) / float(maxval)
    mode = str(meta.get('mode', 'trinary')).strip().lower()
    occ = np.full((h, w), -1, dtype=np.int8)
    occ[occ_prob > occ_thresh] = 100
    occ[occ_prob < free_thresh] = 0
    if mode == 'scale' and occ_thresh > free_thresh:
        mid = (occ_prob >= free_thresh) & (occ_prob <= occ_thresh)
        scaled = np.rint(
            99.0 * (occ_prob[mid] - free_thresh) / (occ_thresh - free_thresh)
        )
        occ[mid] = np.clip(scaled, 1, 99).astype(np.int8)
    return w, h, res, ox, oy, occ


def _synthetic_two_room_map(
    w: int = 120,
    h: int = 80,
    res: float = 0.05,
    ox: float = -3.0,
    oy: float = -2.0,
    door_y_slice=slice(55, 73),
):
    grid = np.zeros((h, w), dtype=np.int8)
    # Bordas externas ocupadas
    grid[0, :] = 100
    grid[-1, :] = 100
    grid[:, 0] = 100
    grid[:, -1] = 100
    # Parede divisória central em x = 0 (gx = 60..62), com porta apenas no topo
    grid[:, 59:62] = 100
    grid[door_y_slice, 59:62] = 0
    return w, h, res, ox, oy, grid


def test_1_synthetic_station_generation_clearance_and_storage_exclusion():
    w, h, res, ox, oy, grid = _synthetic_two_room_map(w=140, h=100, ox=-6.0, oy=-1.0)
    cfg = ExplorerConfig(
        storage_center_x=-4.35,
        storage_center_y=0.65,
        storage_size_x=1.20,
        storage_size_y=1.20,
        storage_exclusion_margin_m=0.25,
        min_station_clearance_m=0.36,
        min_station_spacing_m=1.10,
    )
    explorer = VisualCoverageExplorer(cfg)
    n_stations = explorer.update_map(w, h, res, ox, oy, grid, seed_pose=Point2D(-2.5, 1.5))

    assert explorer.is_ready is True
    assert n_stations >= 6
    for st in explorer.stations:
        assert st.clearance_m >= 0.36 - 1e-9
        # Nenhuma estação dentro da storage_zone + margem
        assert not (
            abs(st.x - cfg.storage_center_x) <= 0.85
            and abs(st.y - cfg.storage_center_y) <= 0.85
        )


def test_2_late_keepout_mask_preserves_inspected_coverage_and_blocks_zone():
    w, h, res, ox, oy, grid = _synthetic_two_room_map(w=120, h=80, ox=-3.0, oy=-2.0)
    explorer = VisualCoverageExplorer(
        ExplorerConfig(storage_center_x=-99.0, storage_center_y=-99.0)
    )
    n_before = explorer.update_map(w, h, res, ox, oy, grid, seed_pose=Point2D(-1.5, 0.0))
    assert n_before >= 4

    # Marca cobertura na sala oeste antes da keepout_mask chegar
    newly = explorer.mark_camera_fov(-1.8, -0.5, 0.0)
    assert newly > 0
    inspected_before = explorer.inspected_mask.copy()

    # Keepout bloqueia região no canto sudeste (x in [1.0, 2.5], y in [-1.5, -0.3])
    ko = np.zeros((h, w), dtype=np.int8)
    ys, xs = np.mgrid[0:h, 0:w]
    wx = ox + (xs + 0.5) * res
    wy = oy + (ys + 0.5) * res
    blocked_box = (wx >= 1.0) & (wx <= 2.5) & (wy >= -1.5) & (wy <= -0.3)
    ko[blocked_box] = 100

    n_after = explorer.update_keepout_mask(w, h, res, ox, oy, ko)
    assert n_after > 0
    # Nenhuma estação gerada dentro do bloco keepout
    for st in explorer.stations:
        assert not (1.0 <= st.x <= 2.5 and -1.5 <= st.y <= -0.3)

    # Células previamente vistas fora do keepout são preservadas
    assert explorer.inspected_cells_count > 0
    expected_kept = inspected_before & explorer.inspectable_mask
    assert np.array_equal(explorer.inspected_mask, expected_kept)


def test_3_wall_occlusion_in_camera_fov_and_station_visibility():
    w, h, res, ox, oy, grid = _synthetic_two_room_map(
        w=100, h=80, ox=-2.5, oy=-2.0, door_y_slice=slice(65, 76)
    )
    explorer = VisualCoverageExplorer(
        ExplorerConfig(
            storage_center_x=-99.0,
            storage_center_y=-99.0,
            camera_min_range_m=0.18,
            camera_max_range_m=0.92,
            camera_half_fov_rad=0.44,
        )
    )
    explorer.update_map(w, h, res, ox, oy, grid, seed_pose=Point2D(-0.5, -0.5))

    # Robô olhando diretamente para a parede em x in [0.45, 0.60] a 0.35 m de distância
    explorer.mark_camera_fov(0.05, -0.5, 0.0)
    assert explorer.inspected_cells_count > 0

    # Nenhuma célula além da parede (x > 0.60) pode ter sido marcada como vista
    ys, xs = np.where(explorer.inspected_mask)
    wx = ox + (xs + 0.5) * res
    assert (wx < 0.50).all()

    # Também nenhuma estação do lado oeste pode enxergar através da parede para o lado leste
    for st in explorer.stations:
        st_x = st.x
        vis_wx = ox + (st.visible_xs + 0.5) * res
        if st_x < 0.45:
            assert (vis_wx < 0.60).all() or st.y > 1.2


def test_4_geodesic_nbv_finishes_current_room_before_crossing_door():
    # Duas salas lado a lado separadas por parede em x~0, ligadas só por porta no norte (y~1.2)
    w, h, res, ox, oy, grid = _synthetic_two_room_map(
        w=100, h=80, ox=-2.5, oy=-2.0, door_y_slice=slice(60, 74)
    )
    explorer = VisualCoverageExplorer(
        ExplorerConfig(
            storage_center_x=-99.0,
            storage_center_y=-99.0,
            min_station_gain_cells=40,
            min_station_spacing_m=0.95,
        )
    )
    explorer.update_map(w, h, res, ox, oy, grid, seed_pose=Point2D(-1.0, -1.0))

    # Robô no sul da sala oeste (-0.5, -1.2), olhando para cima; mesmo que exista estação
    # do outro lado da parede em (+1.0, -1.2) mais perto em linha reta que (-1.5, +1.0),
    # a distância geodésica atravessando a porta lá no norte deve manter o robô na sala oeste.
    target = explorer.select_next_target(Waypoint2D(-0.5, -1.2, 0.0), now_sec=1.0)
    assert target is not None
    assert target.x < 0.45  # permanece na sala oeste antes de cruzar a porta!


def test_5_skip_covered_stations_unreachable_ttl_and_coverage_reset():
    w, h, res, ox, oy, grid = _synthetic_two_room_map(w=100, h=60, ox=-2.5, oy=-1.5)
    cfg = ExplorerConfig(
        storage_center_x=-99.0,
        storage_center_y=-99.0,
        min_station_gain_cells=50,
        coverage_reset_threshold=0.90,
        unreachable_station_ttl_sec=10.0,
    )
    explorer = VisualCoverageExplorer(cfg)
    explorer.update_map(w, h, res, ox, oy, grid, seed_pose=Point2D(-1.0, 0.0))

    t1 = explorer.select_next_target(Waypoint2D(-1.0, 0.0, 0.0), now_sec=1.0)
    assert t1 is not None

    # Marca t1 como temporariamente inalcançável -> seleciona outra estação
    explorer.mark_unreachable(Point2D(t1.x, t1.y), now_sec=1.0, ttl_sec=10.0)
    t2 = explorer.select_next_target(Waypoint2D(-1.0, 0.0, 0.0), now_sec=2.0)
    assert t2 is not None
    assert math.hypot(t2.x - t1.x, t2.y - t1.y) > 0.4

    # Cobre quase toda a área inspecionável (>= 90%) -> próxima consulta reseta cobertura e incrementa sweep_round
    assert explorer.sweep_round == 1
    assert explorer.inspected_mask is not None
    assert explorer.inspectable_mask is not None
    explorer._inspected_mask[:] = explorer.inspectable_mask  # simula cobertura >= 92%
    assert explorer.coverage_ratio >= 0.99

    t3 = explorer.select_next_target(Waypoint2D(-1.0, 0.0, 0.0), now_sec=3.0)
    assert t3 is not None
    assert explorer.sweep_round == 2
    assert explorer.coverage_ratio == 0.0


def test_6_local_unseen_info_turn_direction_and_zero_when_covered():
    w, h, res, ox, oy, grid = _synthetic_two_room_map(w=100, h=80, ox=-2.5, oy=-2.0)
    explorer = VisualCoverageExplorer(
        ExplorerConfig(storage_center_x=-99.0, storage_center_y=-99.0)
    )
    explorer.update_map(w, h, res, ox, oy, grid, seed_pose=Point2D(-1.2, 0.0))

    pose = Waypoint2D(-1.2, 0.0, 0.0)
    # Varre frente e direita (-0.44 e -0.88 rad), deixando a esquerda (+Y, +pi/2) sem ver
    explorer.mark_camera_fov(pose.x, pose.y, 0.0)
    explorer.mark_camera_fov(pose.x, pose.y, -0.75)
    explorer.mark_camera_fov(pose.x, pose.y, -1.50)

    unseen, turn_sign = explorer.local_unseen_info(pose)
    assert unseen > 50
    assert turn_sign == 1.0  # mais curto girar para a esquerda (+Z)

    # Cobre os 360 graus ao redor do robô -> unseen cai para 0
    for k in range(12):
        explorer.mark_camera_fov(pose.x, pose.y, -math.pi + k * (math.pi / 6.0))
    unseen_after, _ = explorer.local_unseen_info(pose)
    assert unseen_after == 0


def test_7_real_house_map_and_keepout_cover_all_rooms_and_seven_parts():
    map_pgm = NAV_PKG_DIR / 'maps' / 'collector_house_map.pgm'
    map_yaml = NAV_PKG_DIR / 'maps' / 'collector_house_map.yaml'
    ko_pgm = NAV_PKG_DIR / 'maps' / 'keepout_mask.pgm'
    ko_yaml = NAV_PKG_DIR / 'maps' / 'keepout_mask.yaml'

    w, h, res, ox, oy, occ_map = _read_pgm_as_occ(map_pgm, map_yaml)
    kw, kh, kres, kox, koy, occ_ko = _read_pgm_as_occ(ko_pgm, ko_yaml)

    explorer = VisualCoverageExplorer(ExplorerConfig())
    explorer.update_keepout_mask(kw, kh, kres, kox, koy, occ_ko)
    n_st = explorer.update_map(w, h, res, ox, oy, occ_map, seed_pose=Point2D(-2.0, 0.8))

    assert 20 <= n_st <= 50
    assert explorer.total_inspectable_cells > 20000

    # Segurança: nenhuma estação na storage_zone, nem nas bases de cafe_table/cafe_table_0
    for st in explorer.stations:
        assert st.clearance_m >= 0.36 - 1e-9
        assert not (abs(st.x - (-4.35)) <= 0.85 and abs(st.y - 0.65) <= 0.85)
        assert not (5.8 <= st.x <= 6.9 and -3.6 <= st.y <= -1.9)

    # Todas as 7 peças do collector_house.world cobertas pelas estações sem coordenadas hardcoded
    world_parts = [
        (-1.10, 0.80),
        (-1.20, 3.80),
        (-6.30, 3.20),
        (-6.50, -1.80),
        (3.60, 1.20),
        (1.10, 3.20),
        (6.20, -4.30),
    ]
    for px, py in world_parts:
        gx = int(math.floor((px - ox) / res))
        gy = int(math.floor((py - oy) / res))
        assert explorer.inspectable_mask[gy - 1 : gy + 2, gx - 1 : gx + 2].any(), (
            f'Peça ({px}, {py}) não ficou na área inspecionável!'
        )
        nearest_d = min(math.hypot(st.x - px, st.y - py) for st in explorer.stations)
        assert nearest_d <= explorer.config.camera_max_range_m, (
            f'Peça ({px}, {py}) ficou a {nearest_d:.2f} m da estação mais próxima.'
        )

    # Simula uma rodada completa NBV (deslocamento + scan local) e confirma visão de 7/7 peças
    pose = Waypoint2D(-2.0, 0.8, 0.0)
    seen_parts = [False] * len(world_parts)
    for step in range(45):
        tgt = explorer.select_next_target(pose, now_sec=float(step))
        if tgt is None or explorer.sweep_round > 1:
            break
        dist = math.hypot(tgt.x - pose.x, tgt.y - pose.y)
        travel_yaw = math.atan2(tgt.y - pose.y, tgt.x - pose.x) if dist > 0.05 else pose.yaw
        n_sub = max(2, int(dist / 0.15))
        for k in range(n_sub + 1):
            frac = k / float(n_sub)
            explorer.mark_camera_fov(
                pose.x + frac * (tgt.x - pose.x),
                pose.y + frac * (tgt.y - pose.y),
                travel_yaw,
            )
        pose = Waypoint2D(tgt.x, tgt.y, tgt.yaw)
        unseen, turn_sign = explorer.local_unseen_info(pose)
        if unseen >= explorer.config.scan_min_local_unseen_cells:
            for k in range(12):
                explorer.mark_camera_fov(
                    pose.x, pose.y, pose.yaw + turn_sign * k * (math.pi / 6.0)
                )
        for idx, (px, py) in enumerate(world_parts):
            gx = int(math.floor((px - ox) / res))
            gy = int(math.floor((py - oy) / res))
            if explorer.inspected_mask[gy - 1 : gy + 2, gx - 1 : gx + 2].any():
                seen_parts[idx] = True

    assert all(seen_parts), f'Nem todas as 7 peças foram vistas na rodada NBV: {seen_parts}'

    # Verifica respeito à parede Wall_101 no planejador geodésico:
    # com a sala oeste central já quase coberta e apenas a sala norte-central faltando vs
    # mesma sala central, o caminho geodésico atravessando Wall_101 é > 8 m.
    cdist = explorer._coarse_bfs_from_pose(Waypoint2D(-1.20, 3.80, 0.0))  # noqa: SLF001
    gx_nc = int(math.floor((1.10 - ox) / res)) // explorer._coarse_factor  # noqa: SLF001
    gy_nc = int(math.floor((3.20 - oy) / res)) // explorer._coarse_factor  # noqa: SLF001
    csteps = cdist[gy_nc * explorer._coarse_w + gx_nc]  # noqa: SLF001
    geo_m = csteps * explorer._coarse_factor * res  # noqa: SLF001
    assert geo_m > 8.0


def test_8_fsm_nbv_scanning_interruption_early_exit_and_fallback():
    # Parte A: Navegação NBV -> PATROL_SCANNING -> interrupção imediata ao detectar peça -> ARMAZENAMENTO -> retoma NBV
    w, h, res, ox, oy, grid = _synthetic_two_room_map(w=140, h=100, ox=-6.0, oy=-1.0)
    explorer = VisualCoverageExplorer(
        ExplorerConfig(
            storage_center_x=-4.35,
            storage_center_y=0.65,
            min_station_gain_cells=40,
            scan_min_local_unseen_cells=20,
        )
    )
    explorer.update_map(w, h, res, ox, oy, grid, seed_pose=Point2D(-2.2, 0.8))

    cfg = MissionConfig(
        exploration_mode='nbv_coverage',
        detection_confirm_sec=0.10,
        stop_settle_sec=0.10,
        scan_min_local_unseen_cells=20,
        scan_angular_vel_rad_s=0.60,
        scan_min_wall_clearance_m=0.24,
        release_confirm_sec=0.10,
        release_settle_sec=0.10,
        retreat_min_distance_m=0.55,
        retreat_speed_mps=0.25,
        retreat_stop_sec=0.10,
        post_storage_cooldown_sec=0.10,
    )
    fsm = MissionStateMachine(cfg, explorer=explorer)
    assert fsm.using_nbv_exploration is True

    t = 0.0
    dt = 0.05
    robot_pose = Waypoint2D(-2.2, 0.8, 0.0)
    odom_pose = Waypoint2D(0.0, 0.0, 0.0)
    nav_status = NavStatus.IDLE

    # 1. Inicia patrulha com meta NBV
    out = fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=nav_status, robot_pose_map=robot_pose, odom_pose=odom_pose))
    assert out.state == MissionState.PATRULHA
    assert out.sub_phase == SubPhase.PATROL_NAVIGATING
    assert out.send_nav_goal is not None
    assert out.send_nav_goal.name.startswith('nbv_s')
    nav_status = NavStatus.ACTIVE

    # 2. Chega à estação NBV com entorno ainda não visto -> entra em PATROL_SCANNING
    robot_pose = out.send_nav_goal
    t += dt
    out = fsm.step(
        MissionInput(
            dt=dt,
            now_sec=t,
            nav_status=NavStatus.SUCCEEDED,
            robot_pose_map=robot_pose,
            odom_pose=odom_pose,
            min_obstacle_dist=0.80,
        )
    )
    assert out.state == MissionState.PATRULHA
    assert out.sub_phase == SubPhase.PATROL_SCANNING
    assert out.publish_cmd_vel is True
    assert out.cmd_v == 0.0
    assert abs(out.cmd_omega) == cfg.scan_angular_vel_rad_s

    # 3. Durante o giro, detecta peça -> interrompe giro imediatamente (cmd_omega=0) e vai para APROXIMACAO_OBJETO
    cand = PartCandidate(Point2D(-1.10, 0.80), Point2D(0.75, 0.0), 'red')
    for _ in range(5):
        t += dt
        out = fsm.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                nav_status=NavStatus.IDLE,
                robot_pose_map=robot_pose,
                odom_pose=odom_pose,
                part_candidate=cand,
            )
        )
        if out.sub_phase == SubPhase.STOPPING_FOR_APPROACH:
            assert out.publish_cmd_vel is True
            assert out.cmd_omega == 0.0
            break
    assert fsm.sub_phase == SubPhase.STOPPING_FOR_APPROACH

    for _ in range(6):
        t += dt
        out = fsm.step(MissionInput(dt=dt, now_sec=t, robot_pose_map=robot_pose, odom_pose=odom_pose))
        if out.state == MissionState.APROXIMACAO_OBJETO:
            break
    assert fsm.state == MissionState.APROXIMACAO_OBJETO

    # 4. Completa coleta e verifica retomada em PATRULHA com meta NBV
    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='CATCH', is_grasping=True))
    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, approach_state='SUCCEEDED', is_grasping=True))
    assert fsm.state == MissionState.TRANSPORTE
    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.SUCCEEDED, is_grasping=True, robot_pose_map=cfg.storage_pre_entry))
    t += dt
    fsm.step(MissionInput(dt=dt, now_sec=t, nav_status=NavStatus.SUCCEEDED, is_grasping=True, robot_pose_map=cfg.storage_slots[0]))
    assert fsm.state == MissionState.ARMAZENAMENTO

    for _ in range(115):
        t += dt
        out = fsm.step(
            MissionInput(
                dt=dt,
                now_sec=t,
                is_grasping=False,
                odom_pose=odom_pose,
                robot_pose_map=cfg.storage_slots[0],
            )
        )
        if out.publish_cmd_vel:
            odom_pose = Waypoint2D(odom_pose.x + out.cmd_v * dt, odom_pose.y, odom_pose.yaw)
        if fsm.state == MissionState.PATRULHA:
            break
    assert fsm.state == MissionState.PATRULHA
    assert out.send_nav_goal is not None
    assert out.send_nav_goal.name.startswith('nbv_s')

    # Parte B: Saída antecipada do scan quando o entorno fecha + skip direto quando já visto
    explorer_b = VisualCoverageExplorer(
        ExplorerConfig(storage_center_x=-99.0, storage_center_y=-99.0, min_station_gain_cells=40)
    )
    explorer_b.update_map(w, h, res, ox, oy, grid, seed_pose=Point2D(-2.2, 0.8))
    fsm_b = MissionStateMachine(cfg, explorer=explorer_b)
    t_b = 0.0
    out_b = fsm_b.step(MissionInput(dt=0.05, now_sec=t_b, robot_pose_map=Waypoint2D(-2.2, 0.8, 0.0)))
    arrived = out_b.send_nav_goal
    assert arrived is not None
    # Marca o entorno inteiro dessa estação como já visto antes de chegar -> deve pular PATROL_SCANNING
    for k in range(12):
        explorer_b.mark_camera_fov(arrived.x, arrived.y, -math.pi + k * (math.pi / 6.0))
    t_b += 0.05
    out_b = fsm_b.step(
        MissionInput(
            dt=0.05,
            now_sec=t_b,
            nav_status=NavStatus.SUCCEEDED,
            robot_pose_map=arrived,
            min_obstacle_dist=1.0,
        )
    )
    assert out_b.sub_phase == SubPhase.PATROL_NAVIGATING
    assert out_b.send_nav_goal is not None
    assert out_b.reason == 'station_covered_advancing_nbv'

    # Chega à próxima estação sem cobertura -> entra em PATROL_SCANNING, e fecha cedo ao cobrir entorno
    arrived2 = out_b.send_nav_goal
    t_b += 0.05
    out_b = fsm_b.step(
        MissionInput(
            dt=0.05,
            now_sec=t_b,
            nav_status=NavStatus.SUCCEEDED,
            robot_pose_map=arrived2,
            min_obstacle_dist=1.0,
        )
    )
    assert out_b.sub_phase == SubPhase.PATROL_SCANNING

    for k in range(12):
        explorer_b.mark_camera_fov(arrived2.x, arrived2.y, -math.pi + k * (math.pi / 6.0))
    t_b += 0.05
    out_b = fsm_b.step(
        MissionInput(
            dt=0.05,
            now_sec=t_b,
            nav_status=NavStatus.IDLE,
            robot_pose_map=arrived2,
            min_obstacle_dist=1.0,
        )
    )
    assert out_b.sub_phase == SubPhase.PATROL_NAVIGATING
    assert out_b.publish_cmd_vel is True
    assert out_b.cmd_v == 0.0
    assert out_b.cmd_omega == 0.0
    assert out_b.reason == 'scan_local_area_covered'
    assert out_b.send_nav_goal is not None

    # Se Nav2 abortar a meta NBV, marca estação como inalcançável e escolhe outra
    aborted_goal = out_b.send_nav_goal
    t_b += 0.05
    out_b = fsm_b.step(
        MissionInput(
            dt=0.05,
            now_sec=t_b,
            nav_status=NavStatus.ABORTED,
            robot_pose_map=arrived2,
        )
    )
    assert out_b.sub_phase == SubPhase.PATROL_NAVIGATING
    assert out_b.send_nav_goal is not None
    assert out_b.send_nav_goal.name != aborted_goal.name

    # Parte C: Fallback clássico quando /map não chega em map_wait_timeout_sec
    explorer_empty = VisualCoverageExplorer(ExplorerConfig())
    cfg_wait = MissionConfig(exploration_mode='nbv_coverage', map_wait_timeout_sec=0.2)
    fsm_fb = MissionStateMachine(cfg_wait, explorer=explorer_empty)
    out_fb = fsm_fb.step(MissionInput(dt=0.1, now_sec=0.1))
    assert out_fb.reason == 'waiting_exploration_map'
    fsm_fb.step(MissionInput(dt=0.15, now_sec=0.25))
    out_fb = fsm_fb.step(MissionInput(dt=0.1, now_sec=0.35))
    assert out_fb.sub_phase == SubPhase.PATROL_NAVIGATING
    assert out_fb.send_nav_goal == cfg_wait.patrol_waypoints[0]
