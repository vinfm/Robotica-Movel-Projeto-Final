"""Testes de integridade do pacote collector_robot_navigation."""

from __future__ import annotations

import ast
import math
from pathlib import Path
from typing import List, Tuple

import yaml


PKG_DIR = Path(__file__).resolve().parent.parent


def _parse_footprint(raw: str) -> List[Tuple[float, float]]:
    pts = ast.literal_eval(raw)
    assert isinstance(pts, list) and len(pts) >= 4
    return [(float(p[0]), float(p[1])) for p in pts]


def _point_in_convex_polygon(pt: Tuple[float, float], poly: List[Tuple[float, float]]) -> bool:
    px, py = pt
    sign = 0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        cross = (x2 - x1) * (py - y1) - (y2 - y1) * (px - x1)
        if abs(cross) < 1e-9:
            continue
        cur = 1 if cross > 0 else -1
        if sign == 0:
            sign = cur
        elif sign != cur:
            return False
    return True


def _inscribed_radius(poly: List[Tuple[float, float]]) -> float:
    n = len(poly)
    min_dist = float('inf')
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        edge_len = math.hypot(x2 - x1, y2 - y1)
        dist = abs(x1 * y2 - y1 * x2) / edge_len
        min_dist = min(min_dist, dist)
    return min_dist


def _read_pgm(path: Path) -> Tuple[int, int, int, bytes]:
    raw = path.read_bytes()
    pos = 0

    def next_token() -> bytes:
        nonlocal pos
        while pos < len(raw):
            ch = raw[pos : pos + 1]
            if ch in b' \t\r\n':
                pos += 1
            elif ch == b'#':
                while pos < len(raw) and raw[pos : pos + 1] != b'\n':
                    pos += 1
            else:
                break
        start = pos
        while pos < len(raw) and raw[pos : pos + 1] not in b' \t\r\n#':
            pos += 1
        return raw[start:pos]

    magic = next_token()
    assert magic == b'P5', f'Formato PGM inesperado: {magic!r}'
    width = int(next_token())
    height = int(next_token())
    maxval = int(next_token())
    # P5 tem exatamente 1 byte whitespace antes dos dados raster
    pos += 1
    pixels = raw[pos:]
    assert len(pixels) == width * height
    return width, height, maxval, pixels


def test_required_contract_files_exist() -> None:
    expected = [
        PKG_DIR / 'package.xml',
        PKG_DIR / 'CMakeLists.txt',
        PKG_DIR / 'config' / 'mapper_params_online_async.yaml',
        PKG_DIR / 'config' / 'nav2_params.yaml',
        PKG_DIR / 'launch' / 'slam.launch.py',
        PKG_DIR / 'launch' / 'navigation.launch.py',
        PKG_DIR / 'rviz' / 'slam.rviz',
        PKG_DIR / 'rviz' / 'navigation.rviz',
        PKG_DIR / 'maps' / 'collector_house_map.yaml',
        PKG_DIR / 'maps' / 'collector_house_map.pgm',
        PKG_DIR / 'maps' / 'keepout_mask.yaml',
        PKG_DIR / 'maps' / 'keepout_mask.pgm',
        PKG_DIR / 'scripts' / 'save_map.sh',
        PKG_DIR / 'scripts' / 'auto_explore_map.py',
    ]
    missing = [str(p) for p in expected if not p.is_file()]
    assert not missing, f'Arquivos ausentes no contrato: {missing}'


def test_launch_files_declare_contract_arguments() -> None:
    required_by_launch = {
        'slam.launch.py': {'use_sim_time', 'map', 'params_file', 'rviz'},
        'navigation.launch.py': {
            'use_sim_time',
            'map',
            'params_file',
            'rviz',
            'use_composition',
            'keepout_mask',
            'use_keepout_filter',
        },
    }
    for launch_name, required_args in required_by_launch.items():
        src = (PKG_DIR / 'launch' / launch_name).read_text(encoding='utf-8')
        tree = ast.parse(src)
        declared = set()
        for node in ast.walk(tree):
            if (
                isinstance(node, ast.Call)
                and isinstance(node.func, ast.Name)
                and node.func.id == 'DeclareLaunchArgument'
                and node.args
                and isinstance(node.args[0], ast.Constant)
                and isinstance(node.args[0].value, str)
            ):
                declared.add(node.args[0].value)
        assert required_args.issubset(declared), (
            f'{launch_name} precisa declarar {required_args}, declarou {declared}'
        )


def test_slam_toolbox_params_match_sim_contract() -> None:
    data = yaml.safe_load(
        (PKG_DIR / 'config' / 'mapper_params_online_async.yaml').read_text(encoding='utf-8')
    )
    p = data['slam_toolbox']['ros__parameters']
    assert p['odom_frame'] == 'odom'
    assert p['map_frame'] == 'map'
    assert p['base_frame'] == 'base_footprint'
    assert p['scan_topic'] == '/scan'
    assert p['mode'] == 'mapping'
    assert math.isclose(float(p['min_laser_range']), 0.12, rel_tol=1e-6)
    assert math.isclose(float(p['max_laser_range']), 8.0, rel_tol=1e-6)
    assert math.isclose(float(p['resolution']), 0.05, rel_tol=1e-6)
    assert p['do_loop_closing'] is True


def test_nav2_frames_amcl_footprint_and_smooth_dynamics() -> None:
    data = yaml.safe_load(
        (PKG_DIR / 'config' / 'nav2_params.yaml').read_text(encoding='utf-8')
    )

    amcl = data['amcl']['ros__parameters']
    assert amcl['global_frame_id'] == 'map'
    assert amcl['odom_frame_id'] == 'odom'
    assert amcl['base_frame_id'] == 'base_footprint'
    assert amcl['scan_topic'] == '/scan'
    assert amcl['robot_model_type'] == 'nav2_amcl::DifferentialMotionModel'
    assert math.isclose(float(amcl['laser_min_range']), 0.12, rel_tol=1e-6)
    assert math.isclose(float(amcl['laser_max_range']), 8.0, rel_tol=1e-6)
    assert amcl['set_initial_pose'] is True
    assert math.isclose(float(amcl['initial_pose']['x']), -2.0, abs_tol=1e-3)
    assert math.isclose(float(amcl['initial_pose']['y']), 0.8, abs_tol=1e-3)
    assert math.isclose(float(amcl['initial_pose']['yaw']), 0.0, abs_tol=1e-3)

    assert data['bt_navigator']['ros__parameters']['robot_base_frame'] == 'base_footprint'
    assert data['behavior_server']['ros__parameters']['robot_base_frame'] == 'base_footprint'

    for cm_key in ('local_costmap', 'global_costmap'):
        cm = data[cm_key][cm_key]['ros__parameters']
        assert cm['robot_base_frame'] == 'base_footprint'
        assert 'robot_radius' not in cm
        poly = _parse_footprint(cm['footprint'])
        padding = float(cm['footprint_padding'])

        # Verifica contencao fisica do chassi, rodas, ventosa (+0.142 m) e peca (+0.21 m)
        critical_points = [
            (-0.180, -0.120), (-0.180, 0.120),
            (0.090, -0.120), (0.090, 0.120),
            (-0.035, -0.154), (0.035, 0.154),
            (0.142, 0.018), (0.142, -0.018),
            (0.210, 0.025), (0.210, -0.025),
        ]
        for pt in critical_points:
            assert _point_in_convex_polygon(pt, poly), f'Ponto {pt} fora do footprint {cm_key}'

        inscribed = _inscribed_radius(poly) + padding
        circumscribed = max(math.hypot(x, y) for x, y in poly) + padding
        # Passa no vao mesa<->storage_zone (~0.78-0.81 m) e nas portas de 0.90 m
        assert inscribed <= 0.175, f'inscribed_radius muito grande: {inscribed:.3f}'
        assert circumscribed <= 0.26, f'circumscribed_radius muito grande: {circumscribed:.3f}'

        inf_r = float(cm['inflation_layer']['inflation_radius'])
        csf = float(cm['inflation_layer']['cost_scaling_factor'])
        assert circumscribed < inf_r < 0.40, f'inflation_radius={inf_r} fora da faixa ideal'
        assert 3.5 <= csf <= 6.5, f'cost_scaling_factor={csf} fora da faixa calibrada'

        obs_scan = cm['obstacle_layer']['scan']
        assert obs_scan['topic'] == '/scan'
        assert obs_scan['inf_is_valid'] is True

        assert 'keepout_filter' in cm.get('filters', []), f'keepout_filter ausente em {cm_key}'
        kf = cm['keepout_filter']
        assert kf['plugin'] == 'nav2_costmap_2d::KeepoutFilter'
        assert kf['enabled'] is True
        assert kf['filter_info_topic'] == '/costmap_filter_info'

    fms = data['filter_mask_server']['ros__parameters']
    assert fms['frame_id'] == 'map'
    assert fms['topic_name'] == '/keepout_filter_mask'
    cfis = data['costmap_filter_info_server']['ros__parameters']
    assert int(cfis['type']) == 0
    assert cfis['filter_info_topic'] == '/costmap_filter_info'
    assert cfis['mask_topic'] == '/keepout_filter_mask'
    assert math.isclose(float(cfis['base']), 0.0, abs_tol=1e-6)
    assert math.isclose(float(cfis['multiplier']), 1.0, abs_tol=1e-6)

    prog = data['controller_server']['ros__parameters']['progress_checker']
    assert 7.0 <= float(prog['movement_time_allowance']) <= 9.0

    rpp = data['controller_server']['ros__parameters']['FollowPath']
    assert (
        rpp['plugin']
        == 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
    )
    assert 0.0 < float(rpp['desired_linear_vel']) <= 0.22
    assert 0.0 < float(rpp['rotate_to_heading_angular_vel']) <= 0.70
    assert 0.0 < float(rpp['max_angular_accel']) <= 0.90
    assert rpp['use_rotate_to_heading'] is True
    assert rpp['allow_reversing'] is False
    assert rpp['use_velocity_scaled_lookahead_dist'] is True
    assert rpp['use_regulated_linear_velocity_scaling'] is True
    assert rpp['use_cost_regulated_linear_velocity_scaling'] is True
    assert rpp['use_collision_detection'] is True
    local_csf = float(
        data['local_costmap']['local_costmap']['ros__parameters']['inflation_layer'][
            'cost_scaling_factor'
        ]
    )
    assert math.isclose(float(rpp['inflation_cost_scaling_factor']), local_csf, abs_tol=1e-6)

    vs = data['velocity_smoother']['ros__parameters']
    assert -0.10 <= float(vs['min_velocity'][0]) < 0.0
    assert float(vs['velocity_timeout']) <= 0.30
    assert math.isclose(
        float(vs['max_velocity'][0]), float(rpp['desired_linear_vel']), abs_tol=1e-6
    )
    assert float(rpp['rotate_to_heading_angular_vel']) <= float(vs['max_velocity'][2]) <= 0.70
    assert 0.0 < float(vs['max_accel'][0]) <= 0.45
    assert math.isclose(
        float(vs['max_accel'][2]), float(rpp['max_angular_accel']), abs_tol=1e-6
    )


def test_saved_map_covers_house_doors_spawn_and_storage_zone() -> None:
    map_yaml_path = PKG_DIR / 'maps' / 'collector_house_map.yaml'
    meta = yaml.safe_load(map_yaml_path.read_text(encoding='utf-8'))

    assert meta['image'] == 'collector_house_map.pgm'
    res = float(meta['resolution'])
    assert math.isclose(res, 0.05, rel_tol=1e-6)
    ox, oy, _ = [float(v) for v in meta['origin']]

    pgm_path = PKG_DIR / 'maps' / meta['image']
    width, height, maxval, pixels = _read_pgm(pgm_path)
    assert maxval == 255

    # Dimensoes da collector_house (~15.15 m x 10.70 m)
    assert width * res >= 14.5
    assert height * res >= 10.0

    def pixel_at(wx: float, wy: float) -> int:
        px = int(math.floor((wx - ox) / res))
        py_bottom = int(math.floor((wy - oy) / res))
        py = height - 1 - py_bottom
        assert 0 <= px < width and 0 <= py < height, f'({wx}, {wy}) fora do mapa'
        return pixels[py * width + px]

    # Pontos que precisam estar livres no mapa gerado
    free_points = [
        (-2.00, 0.80),   # spawn padrao
        (-3.50, 1.70),   # vao perna da mesa <-> parede norte da storage_zone (~0.78-0.81 m)
        (-4.35, 0.65),   # centro da storage_zone
        (-4.38, 0.65),   # slot_deep_center
        (-4.38, 0.85),   # slot_deep_left
        (-4.38, 0.45),   # slot_deep_right
        (-4.16, 0.65),   # slot_mid_center
        (-4.16, 0.85),   # slot_mid_left
        (-4.16, 0.45),   # slot_mid_right
        (-3.94, 0.65),   # slot_front_center
        (-3.94, 0.85),   # slot_front_left
        (-3.94, 0.45),   # slot_front_right
        (-3.60, 0.65),   # entrada +X da storage_zone (1.20 m)
        (-6.309, 0.925), # porta sudoeste Wall_98 (0.90 m)
        (-5.15, 3.316),  # abertura noroeste Wall_99
        (2.300, 0.403),  # porta central->nordeste Wall_91 (0.90 m)
        (2.300, 4.632),  # porta norte-central Wall_104 (0.90 m)
        (6.219, -0.175), # porta sudeste Wall_106 (0.90 m)
        (-6.20, -2.50),  # sala sudoeste
        (-6.00, 3.80),   # sala noroeste
        (1.00, 3.00),    # sala norte-central
        (5.60, -3.50),   # sala sudeste
    ]
    for wx, wy in free_points:
        val = pixel_at(wx, wy)
        assert val >= 250, f'Ponto livre ({wx}, {wy}) teve pixel={val} no mapa'


def test_keepout_mask_blocks_cafe_table_bases_and_keeps_west_corridor_free() -> None:
    map_meta = yaml.safe_load(
        (PKG_DIR / 'maps' / 'collector_house_map.yaml').read_text(encoding='utf-8')
    )
    mask_meta = yaml.safe_load(
        (PKG_DIR / 'maps' / 'keepout_mask.yaml').read_text(encoding='utf-8')
    )

    assert mask_meta['image'] == 'keepout_mask.pgm'
    assert mask_meta['mode'] == 'scale'
    assert 0.0 < float(mask_meta['free_thresh']) <= 0.05
    assert 0.95 <= float(mask_meta['occupied_thresh']) < 1.0
    res = float(mask_meta['resolution'])
    assert math.isclose(res, float(map_meta['resolution']), rel_tol=1e-6)
    assert [float(v) for v in mask_meta['origin']] == [float(v) for v in map_meta['origin']]
    ox, oy, _ = [float(v) for v in map_meta['origin']]

    mw, mh, _, _ = _read_pgm(PKG_DIR / 'maps' / map_meta['image'])
    width, height, maxval, pixels = _read_pgm(PKG_DIR / 'maps' / mask_meta['image'])
    assert (width, height) == (mw, mh) == (299, 210)
    assert maxval == 255

    def pixel_at(wx: float, wy: float) -> int:
        px = int(math.floor((wx - ox) / res))
        py_bottom = int(math.floor((wy - oy) / res))
        py = height - 1 - py_bottom
        assert 0 <= px < width and 0 <= py < height, f'({wx}, {wy}) fora da mascara'
        return pixels[py * width + px]

    blocked_points = [
        (6.36, -3.19),  # coluna/base de cafe_table
        (6.36, -2.28),  # coluna/base de cafe_table_0
        (6.36, -1.94),  # margem norte simetrica da base de cafe_table_0
        (6.12, -3.40),  # canto SW da base solida 0.56 x 0.56 m
        (6.36, -2.75),  # vao intransponivel de 35 cm entre as duas bases
    ]
    for wx, wy in blocked_points:
        assert pixel_at(wx, wy) == 0, f'Ponto ({wx}, {wy}) deveria estar bloqueado na keepout_mask'

    # Halo pre-inflado (KeepoutFilter roda apos InflationLayer no Nav2)
    halo_points = [
        (5.85, -2.75),  # halo oeste (impede NavfnPlanner de raspar x=6.00)
        (6.36, -1.75),  # halo norte (afasta a curva ao entrar pela porta SE)
        (6.36, -3.65),  # halo sul
        (6.85, -2.75),  # halo leste
    ]
    for wx, wy in halo_points:
        val = pixel_at(wx, wy)
        assert 0 < val < 254, (
            f'Ponto ({wx}, {wy}) deveria estar no halo pre-inflado da keepout_mask, teve pixel={val}'
        )

    free_points = [
        (5.55, -2.75),  # corredor oeste livre (1.06 m)
        (5.55, -3.50),  # corredor oeste livre ao sul das mesas
        (5.55, -4.30),  # waypoint sala_sudeste
        (6.20, -4.30),  # peca part_red_3
        (-2.00, 0.80),  # spawn padrao
    ]
    for wx, wy in free_points:
        assert pixel_at(wx, wy) >= 254, f'Ponto ({wx}, {wy}) deveria estar livre na keepout_mask'
