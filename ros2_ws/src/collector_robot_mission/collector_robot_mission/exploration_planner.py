"""Planejador de exploração autônoma por cobertura visual (Next-Best-View).

Implementado em Python puro (apenas biblioteca padrão e NumPy, sem depender de
``rclpy`` ou ``cv2``) para operar diretamente sobre ``/map`` e
``/keepout_filter_mask``, rastreando a área inspecionada pelo FOV real da câmera
e selecionando estações por ganho visual ponderado pela distância geodésica.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Optional, Sequence

import numpy as np

from .mission_state_machine import Point2D, Waypoint2D, normalize_angle


@dataclass
class ExplorerConfig:
    """Parâmetros geométricos e de cobertura do explorador NBV."""

    storage_center_x: float = -4.35
    storage_center_y: float = 0.65
    storage_size_x: float = 1.20
    storage_size_y: float = 1.20
    storage_exclusion_margin_m: float = 0.25

    min_station_clearance_m: float = 0.36
    min_inspectable_clearance_m: float = 0.10
    station_tile_m: float = 0.75
    min_station_spacing_m: float = 1.10

    camera_min_range_m: float = 0.18
    camera_max_range_m: float = 0.92
    inspectable_max_range_m: float = 0.95
    camera_half_fov_rad: float = 0.44

    min_station_gain_cells: int = 120
    scan_min_local_unseen_cells: int = 45
    coverage_reset_threshold: float = 0.92
    unreachable_station_ttl_sec: float = 60.0

    coarse_factor: int = 4
    geodesic_distance_bias_m: float = 1.0
    geodesic_distance_weight_exp: float = 1.5


@dataclass(frozen=True)
class ExplorationStation:
    """Estação navegável candidata com células inspecionáveis visíveis em 360°."""

    station_id: int
    gx: int
    gy: int
    x: float
    y: float
    clearance_m: float
    visible_ys: np.ndarray
    visible_xs: np.ndarray


def _bfs_dist_int32(
    seeds_mask: np.ndarray,
    valid_mask: Optional[np.ndarray] = None,
    max_steps: Optional[int] = None,
    eight_conn: bool = True,
) -> np.ndarray:
    """Calcula distância discreta exata O(V) em matriz ``int32`` inicializada em ``-1``."""
    h, w = seeds_mask.shape
    dist = np.full((h, w), -1, dtype=np.int32)
    frontier = seeds_mask.copy()
    if valid_mask is not None:
        frontier &= valid_mask
    if not frontier.any():
        return dist

    dist[frontier] = 0
    step = 0
    while frontier.any():
        if max_steps is not None and step >= max_steps:
            break
        nbr = np.zeros_like(frontier)
        nbr[1:, :] |= frontier[:-1, :]
        nbr[:-1, :] |= frontier[1:, :]
        nbr[:, 1:] |= frontier[:, :-1]
        nbr[:, :-1] |= frontier[:, 1:]
        if eight_conn:
            nbr[1:, 1:] |= frontier[:-1, :-1]
            nbr[1:, :-1] |= frontier[:-1, 1:]
            nbr[:-1, 1:] |= frontier[1:, :-1]
            nbr[:-1, :-1] |= frontier[1:, 1:]
        if valid_mask is not None:
            nbr &= valid_mask
        nxt = nbr & (dist == -1)
        if not nxt.any():
            break
        step += 1
        dist[nxt] = step
        frontier = nxt
    return dist


def _coarse_geodesic_bfs(
    coarse_flat: list[bool],
    cw: int,
    ch: int,
    start_cx: int,
    start_cy: int,
) -> list[int]:
    """BFS 4-conexo em grade grossa ``list[int]`` inicializada em ``-1``."""
    total = cw * ch
    cdist = [-1] * total
    if not (0 <= start_cx < cw and 0 <= start_cy < ch):
        return cdist
    start_idx = start_cy * cw + start_cx
    if not coarse_flat[start_idx]:
        return cdist

    cdist[start_idx] = 0
    q = deque([start_idx])
    while q:
        idx = q.popleft()
        nd = cdist[idx] + 1
        y, x = divmod(idx, cw)
        if y > 0:
            ni = idx - cw
            if cdist[ni] == -1 and coarse_flat[ni]:
                cdist[ni] = nd
                q.append(ni)
        if y + 1 < ch:
            ni = idx + cw
            if cdist[ni] == -1 and coarse_flat[ni]:
                cdist[ni] = nd
                q.append(ni)
        if x > 0:
            ni = idx - 1
            if cdist[ni] == -1 and coarse_flat[ni]:
                cdist[ni] = nd
                q.append(ni)
        if x + 1 < cw:
            ni = idx + 1
            if cdist[ni] == -1 and coarse_flat[ni]:
                cdist[ni] = nd
                q.append(ni)
    return cdist


class VisualCoverageExplorer:
    """Planejador NBV com rastreamento contínuo do cone visual da câmera."""

    def __init__(self, config: Optional[ExplorerConfig] = None) -> None:
        self.config = config or ExplorerConfig()

        self._width: int = 0
        self._height: int = 0
        self._resolution: float = 0.05
        self._origin_x: float = 0.0
        self._origin_y: float = 0.0
        self._map_geom: Optional[tuple[int, int, float, float, float]] = None

        self._map_grid: Optional[np.ndarray] = None
        self._keepout_raw: Optional[
            tuple[int, int, float, float, float, np.ndarray]
        ] = None
        self._seed_pose: Optional[Point2D] = None

        self._free_mask: Optional[np.ndarray] = None
        self._nav_mask: Optional[np.ndarray] = None
        self._inspectable_mask: Optional[np.ndarray] = None
        self._inspected_mask: Optional[np.ndarray] = None
        self._total_inspectable: int = 0

        self._coarse_factor: int = 1
        self._coarse_w: int = 0
        self._coarse_h: int = 0
        self._coarse_flat: list[bool] = []
        self._coarse_pass_coords: Optional[np.ndarray] = None

        self._stations: tuple[ExplorationStation, ...] = ()
        self._unreachable: dict[int, float] = {}
        self._sweep_round: int = 1
        self._current_target: Optional[Waypoint2D] = None

        self._radii_fov: Optional[np.ndarray] = None
        self._fov_angles_rel: Optional[np.ndarray] = None
        self._local_angles_360: Optional[np.ndarray] = None

    @property
    def is_ready(self) -> bool:
        """Indica se o mapa já foi processado e há estações de exploração."""
        return (
            self._map_grid is not None
            and self._inspectable_mask is not None
            and len(self._stations) > 0
        )

    @property
    def has_seed_pose(self) -> bool:
        """Indica se uma pose inicial de alcançabilidade já foi definida."""
        return self._seed_pose is not None

    @property
    def stations(self) -> tuple[ExplorationStation, ...]:
        """Estações candidatas geradas automaticamente sobre o mapa."""
        return self._stations

    @property
    def total_inspectable_cells(self) -> int:
        """Total de células do piso elegíveis para inspeção visual."""
        return self._total_inspectable

    @property
    def inspected_cells_count(self) -> int:
        """Número de células já inspecionadas pela câmera na rodada atual."""
        if self._inspected_mask is None:
            return 0
        return int(self._inspected_mask.sum())

    @property
    def coverage_ratio(self) -> float:
        """Fração ``[0.0, 1.0]`` da área inspecionável já observada pela câmera."""
        if self._total_inspectable <= 0 or self._inspected_mask is None:
            return 0.0
        return float(self._inspected_mask.sum()) / float(self._total_inspectable)

    @property
    def sweep_round(self) -> int:
        """Contador da rodada atual de cobertura completa."""
        return self._sweep_round

    @property
    def current_target(self) -> Optional[Waypoint2D]:
        """Última estação selecionada pelo planejador NBV."""
        return self._current_target

    @property
    def nav_mask(self) -> Optional[np.ndarray]:
        """Máscara booleana ``(H, W)`` das células navegáveis para estações."""
        return self._nav_mask

    @property
    def inspectable_mask(self) -> Optional[np.ndarray]:
        """Máscara booleana ``(H, W)`` das células inspecionáveis pela câmera."""
        return self._inspectable_mask

    @property
    def inspected_mask(self) -> Optional[np.ndarray]:
        """Máscara booleana ``(H, W)`` das células já vistas na rodada atual."""
        return self._inspected_mask

    @property
    def free_mask(self) -> Optional[np.ndarray]:
        """Máscara booleana ``(H, W)`` de células livres (mapa + keepout)."""
        return self._free_mask

    # ------------------------------------------------------------------
    # Ingestão de OccupancyGrid (/map e /keepout_filter_mask)
    # ------------------------------------------------------------------
    def update_map(
        self,
        width: int,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
        data: Sequence[int] | np.ndarray,
        seed_pose: Optional[Point2D | Waypoint2D] = None,
    ) -> int:
        """Carrega ou atualiza o grid de ocupação principal (``/map``)."""
        w = int(width)
        h = int(height)
        res = float(resolution)
        ox = float(origin_x)
        oy = float(origin_y)
        if w <= 0 or h <= 0 or res <= 0.0:
            raise ValueError('Dimensões e resolução do mapa devem ser positivas.')

        grid = np.asarray(data, dtype=np.int16).reshape((h, w))
        geom = (w, h, round(res, 9), round(ox, 9), round(oy, 9))
        same_geom = self._map_geom == geom
        prev_inspected = (
            self._inspected_mask.copy()
            if (same_geom and self._inspected_mask is not None)
            else None
        )

        self._width = w
        self._height = h
        self._resolution = res
        self._origin_x = ox
        self._origin_y = oy
        self._map_geom = geom
        self._map_grid = grid

        if seed_pose is not None:
            self._seed_pose = Point2D(float(seed_pose.x), float(seed_pose.y))

        self._rebuild(prev_inspected=prev_inspected)
        return len(self._stations)

    def update_keepout_mask(
        self,
        width: int,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
        data: Sequence[int] | np.ndarray,
    ) -> int:
        """Atualiza a máscara do ``KeepoutFilter`` preservando células já inspecionadas."""
        w = int(width)
        h = int(height)
        res = float(resolution)
        ox = float(origin_x)
        oy = float(origin_y)
        if w <= 0 or h <= 0 or res <= 0.0:
            raise ValueError('Dimensões e resolução da máscara devem ser positivas.')

        arr = np.asarray(data, dtype=np.int16).reshape((h, w))
        self._keepout_raw = (w, h, res, ox, oy, arr)

        if self._map_grid is None:
            return 0

        prev_inspected = (
            self._inspected_mask.copy() if self._inspected_mask is not None else None
        )
        self._rebuild(prev_inspected=prev_inspected)
        return len(self._stations)

    def set_seed_pose(self, pose: Point2D | Waypoint2D) -> int:
        """Define a pose semente para filtrar o componente conexo alcançável."""
        self._seed_pose = Point2D(float(pose.x), float(pose.y))
        if self._map_grid is None:
            return 0
        prev_inspected = (
            self._inspected_mask.copy() if self._inspected_mask is not None else None
        )
        self._rebuild(prev_inspected=prev_inspected)
        return len(self._stations)

    # ------------------------------------------------------------------
    # Pré-processamento geométrico e geração de estações
    # ------------------------------------------------------------------
    def _align_keepout(self) -> np.ndarray:
        h, w = self._height, self._width
        if self._keepout_raw is None:
            return np.zeros((h, w), dtype=np.int16)

        kw, kh, kres, kox, koy, karr = self._keepout_raw
        if (
            kw == w
            and kh == h
            and abs(kres - self._resolution) <= 1e-6
            and abs(kox - self._origin_x) <= 1e-5
            and abs(koy - self._origin_y) <= 1e-5
        ):
            return karr

        ys, xs = np.mgrid[0:h, 0:w]
        wx = self._origin_x + (xs + 0.5) * self._resolution
        wy = self._origin_y + (ys + 0.5) * self._resolution
        kx = np.floor((wx - kox) / kres).astype(np.int32)
        ky = np.floor((wy - koy) / kres).astype(np.int32)
        valid = (kx >= 0) & (kx < kw) & (ky >= 0) & (ky < kh)
        out = np.zeros((h, w), dtype=np.int16)
        out[valid] = karr[ky[valid], kx[valid]]
        return out

    def _world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        gx = int(math.floor((x - self._origin_x) / self._resolution))
        gy = int(math.floor((y - self._origin_y) / self._resolution))
        return gx, gy

    def _grid_to_world(self, gx: int, gy: int) -> tuple[float, float]:
        wx = self._origin_x + (float(gx) + 0.5) * self._resolution
        wy = self._origin_y + (float(gy) + 0.5) * self._resolution
        return wx, wy

    def _reachable_from_seed_or_largest(
        self, pass_cand: np.ndarray, in_storage: np.ndarray
    ) -> np.ndarray:
        h, w = pass_cand.shape
        if not pass_cand.any():
            return np.zeros((h, w), dtype=bool)

        if self._seed_pose is not None:
            sx, sy = self._world_to_grid(self._seed_pose.x, self._seed_pose.y)
            sx = max(0, min(w - 1, sx))
            sy = max(0, min(h - 1, sy))
            if not pass_cand[sy, sx]:
                pts = np.argwhere(pass_cand)
                d2 = (pts[:, 0] - sy) ** 2 + (pts[:, 1] - sx) ** 2
                nearest = pts[int(np.argmin(d2))]
                sy, sx = int(nearest[0]), int(nearest[1])
            seed = np.zeros((h, w), dtype=bool)
            seed[sy, sx] = True
            return _bfs_dist_int32(seed, valid_mask=pass_cand, eight_conn=False) >= 0

        # Sem pose semente (ex.: testes sintéticos): seleciona maior componente conexo
        prefer = pass_cand & (~in_storage)
        cand = prefer if prefer.any() else pass_cand
        unvisited = cand.copy()
        best_comp = np.zeros((h, w), dtype=bool)
        best_count = 0
        while unvisited.any():
            py, px = np.argwhere(unvisited)[0]
            seed = np.zeros((h, w), dtype=bool)
            seed[int(py), int(px)] = True
            comp = _bfs_dist_int32(seed, valid_mask=pass_cand, eight_conn=False) >= 0
            cnt = int(comp.sum())
            if cnt > best_count:
                best_count = cnt
                best_comp = comp
            unvisited &= ~comp
        return best_comp

    def _raycast_visible(
        self,
        origin_x: float,
        origin_y: float,
        angles: np.ndarray,
        r_min: float,
        r_max: float,
        target_mask: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        assert self._free_mask is not None
        assert self._radii_fov is not None
        radii = self._radii_fov
        if radii.size == 0:
            return np.empty(0, dtype=np.int32), np.empty(0, dtype=np.int32)

        h, w = self._height, self._width
        res = self._resolution
        ox, oy = self._origin_x, self._origin_y

        cos_a = np.cos(angles)[:, None] * radii[None, :]
        sin_a = np.sin(angles)[:, None] * radii[None, :]
        rx = np.floor((origin_x + cos_a - ox) / res).astype(np.int32)
        ry = np.floor((origin_y + sin_a - oy) / res).astype(np.int32)

        inb = (rx >= 0) & (rx < w) & (ry >= 0) & (ry < h)
        rxc = np.clip(rx, 0, w - 1)
        ryc = np.clip(ry, 0, h - 1)

        blocked = (~inb) | (~self._free_mask[ryc, rxc])
        blocked_cum = np.maximum.accumulate(blocked, axis=1)
        r_ok = ((radii >= r_min - 1e-9) & (radii <= r_max + 1e-9))[None, :]
        vis = (~blocked_cum) & r_ok & target_mask[ryc, rxc]
        return ryc[vis], rxc[vis]

    def _rebuild(self, prev_inspected: Optional[np.ndarray] = None) -> None:
        assert self._map_grid is not None
        cfg = self.config
        h, w = self._height, self._width
        res = self._resolution
        ox, oy = self._origin_x, self._origin_y

        keepout = self._align_keepout()
        # Em mode: scale, apenas células letais (== 100) representam obstáculos físicos;
        # valores intermediários (1..99) são halo de inflação para o KeepoutFilter do Nav2.
        free = (self._map_grid == 0) & (keepout < 100)
        self._free_mask = free

        obs_mask = ~free
        if obs_mask.any():
            dist_obs = _bfs_dist_int32(obs_mask, eight_conn=True)
        else:
            dist_obs = np.full((h, w), max(h, w) + 100, dtype=np.int32)
        dist_obs_m = dist_obs.astype(np.float64) * res

        ys, xs = np.mgrid[0:h, 0:w]
        wx = ox + (xs + 0.5) * res
        wy = oy + (ys + 0.5) * res
        half_sx = 0.5 * cfg.storage_size_x + cfg.storage_exclusion_margin_m
        half_sy = 0.5 * cfg.storage_size_y + cfg.storage_exclusion_margin_m
        in_storage = (
            (np.abs(wx - cfg.storage_center_x) <= half_sx)
            & (np.abs(wy - cfg.storage_center_y) <= half_sy)
        )

        pass_clearance = min(cfg.min_station_clearance_m, 0.24)
        pass_cand = free & (dist_obs_m >= pass_clearance)
        pass_reach = self._reachable_from_seed_or_largest(pass_cand, in_storage)

        nav_mask = pass_reach & (dist_obs_m >= cfg.min_station_clearance_m) & (~in_storage)
        self._nav_mask = nav_mask

        max_insp_steps = max(1, int(math.ceil(cfg.inspectable_max_range_m / res)))
        d_nav = _bfs_dist_int32(
            nav_mask,
            valid_mask=free,
            max_steps=max_insp_steps,
            eight_conn=True,
        )
        inspectable = (
            free
            & (dist_obs_m >= cfg.min_inspectable_clearance_m)
            & (~in_storage)
            & (d_nav >= 0)
            & (d_nav.astype(np.float64) * res <= cfg.inspectable_max_range_m + 1e-9)
        )
        self._inspectable_mask = inspectable
        self._total_inspectable = int(inspectable.sum())

        if prev_inspected is not None and prev_inspected.shape == inspectable.shape:
            self._inspected_mask = prev_inspected & inspectable
        else:
            self._inspected_mask = np.zeros((h, w), dtype=bool)

        # Grade grossa 4x para distância geodésica rápida (< 2 ms)
        cf = cfg.coarse_factor if min(h, w) >= cfg.coarse_factor * 4 else 1
        ch = (h + cf - 1) // cf
        cw = (w + cf - 1) // cf
        pad_h = ch * cf - h
        pad_w = cw * cf - w
        padded = np.pad(pass_reach, ((0, pad_h), (0, pad_w)), constant_values=False)
        coarse_pass = padded.reshape(ch, cf, cw, cf).any(axis=(1, 3))
        self._coarse_factor = cf
        self._coarse_h = ch
        self._coarse_w = cw
        self._coarse_flat = coarse_pass.ravel().tolist()
        self._coarse_pass_coords = np.argwhere(coarse_pass)

        # Pré-computa malhas angulares e radiais de raycasting
        radial_step = max(0.25 * res, 0.4 * res)
        r_max = max(cfg.camera_max_range_m, cfg.camera_min_range_m + res)
        radii = np.arange(radial_step, r_max + 1e-9, radial_step, dtype=np.float64)
        if radii.size == 0 or radii[-1] < r_max - 1e-6:
            radii = np.append(radii, r_max)
        self._radii_fov = radii

        n_rays_360 = max(360, int(math.ceil(2.0 * math.pi * r_max / (0.25 * res))))
        self._local_angles_360 = np.linspace(0.0, 2.0 * math.pi, n_rays_360, endpoint=False)

        n_rays_fov = max(
            31,
            int(math.ceil(2.0 * cfg.camera_half_fov_rad * r_max / (0.20 * res))) + 2,
        )
        self._fov_angles_rel = np.linspace(
            -cfg.camera_half_fov_rad, cfg.camera_half_fov_rad, n_rays_fov
        )

        # Geração automática de estações candidatas: melhor folga por bloco + NMS guloso
        tile_px = max(1, int(round(cfg.station_tile_m / res)))
        cands: list[tuple[int, int, int]] = []
        for ty in range(0, h, tile_px):
            for tx in range(0, w, tile_px):
                sub_nav = nav_mask[ty : ty + tile_px, tx : tx + tile_px]
                if not sub_nav.any():
                    continue
                sub_d = np.where(
                    sub_nav, dist_obs[ty : ty + tile_px, tx : tx + tile_px], -1
                )
                flat_idx = int(np.argmax(sub_d))
                ly, lx = divmod(flat_idx, sub_d.shape[1])
                gy, gx = ty + ly, tx + lx
                cands.append((int(dist_obs[gy, gx]), gy, gx))

        cands.sort(key=lambda item: (item[0], -item[1], -item[2]), reverse=True)
        min_spacing2_px = (cfg.min_station_spacing_m / res) ** 2
        chosen: list[tuple[int, int, int]] = []
        for clr, gy, gx in cands:
            if all((gy - cy) ** 2 + (gx - cx) ** 2 >= min_spacing2_px for _, cy, cx in chosen):
                chosen.append((clr, gy, gx))

        stations: list[ExplorationStation] = []
        for idx, (clr, gy, gx) in enumerate(chosen):
            sx_w, sy_w = self._grid_to_world(gx, gy)
            vy, vx = self._raycast_visible(
                sx_w,
                sy_w,
                self._local_angles_360,
                cfg.camera_min_range_m,
                cfg.camera_max_range_m,
                inspectable,
            )
            flat_vis = np.unique(vy * w + vx)
            vis_ys = (flat_vis // w).astype(np.int32)
            vis_xs = (flat_vis % w).astype(np.int32)
            stations.append(
                ExplorationStation(
                    station_id=idx,
                    gx=gx,
                    gy=gy,
                    x=sx_w,
                    y=sy_w,
                    clearance_m=float(clr) * res,
                    visible_ys=vis_ys,
                    visible_xs=vis_xs,
                )
            )
        self._stations = tuple(stations)
        self._unreachable.clear()
        self._current_target = None

    # ------------------------------------------------------------------
    # Rastreamento contínuo de cobertura visual e seleção NBV
    # ------------------------------------------------------------------
    def mark_camera_fov(
        self, robot_x: float, robot_y: float, robot_yaw: float
    ) -> int:
        """Marca células inspecionáveis no cone da câmera respeitando paredes."""
        if (
            not self.is_ready
            or self._inspected_mask is None
            or self._inspectable_mask is None
            or self._fov_angles_rel is None
        ):
            return 0

        angles = robot_yaw + self._fov_angles_rel
        vy, vx = self._raycast_visible(
            float(robot_x),
            float(robot_y),
            angles,
            self.config.camera_min_range_m,
            self.config.camera_max_range_m,
            self._inspectable_mask,
        )
        if vy.size == 0:
            return 0
        before = int(self._inspected_mask.sum())
        self._inspected_mask[vy, vx] = True
        return int(self._inspected_mask.sum()) - before

    def reset_coverage(self, increment_round: bool = True) -> None:
        """Reinicia o mapa de cobertura visual para iniciar nova varredura."""
        if self._inspected_mask is not None:
            self._inspected_mask.fill(False)
        self._unreachable.clear()
        self._current_target = None
        if increment_round:
            self._sweep_round += 1

    def _prune_unreachable(self, now_sec: float) -> None:
        self._unreachable = {
            sid: exp for sid, exp in self._unreachable.items() if exp > now_sec
        }

    def mark_unreachable(
        self,
        point: Point2D | Waypoint2D,
        now_sec: float,
        ttl_sec: Optional[float] = None,
    ) -> None:
        """Coloca estações próximas a ``point`` em quarentena temporária."""
        if not self._stations:
            return
        ttl = (
            self.config.unreachable_station_ttl_sec
            if ttl_sec is None
            else max(0.0, float(ttl_sec))
        )
        radius = max(0.55, 0.55 * self.config.min_station_spacing_m)
        expires = float(now_sec) + ttl
        for st in self._stations:
            if math.hypot(st.x - point.x, st.y - point.y) <= radius:
                prev = self._unreachable.get(st.station_id, -1.0)
                self._unreachable[st.station_id] = max(prev, expires)

    def _coarse_bfs_from_pose(self, robot_pose: Waypoint2D) -> list[int]:
        gx, gy = self._world_to_grid(robot_pose.x, robot_pose.y)
        cf = self._coarse_factor
        cx = max(0, min(self._coarse_w - 1, gx // cf))
        cy = max(0, min(self._coarse_h - 1, gy // cf))

        if not self._coarse_flat[cy * self._coarse_w + cx]:
            if self._coarse_pass_coords is not None and self._coarse_pass_coords.size > 0:
                d2 = (self._coarse_pass_coords[:, 0] - cy) ** 2 + (
                    self._coarse_pass_coords[:, 1] - cx
                ) ** 2
                nearest = self._coarse_pass_coords[int(np.argmin(d2))]
                cy, cx = int(nearest[0]), int(nearest[1])
            else:
                return [-1] * (self._coarse_w * self._coarse_h)

        return _coarse_geodesic_bfs(
            self._coarse_flat, self._coarse_w, self._coarse_h, cx, cy
        )

    def _evaluate_best_station(
        self,
        robot_pose: Waypoint2D,
        cdist: list[int],
        allow_below_min_gain: bool = False,
    ) -> Optional[ExplorationStation]:
        assert self._inspected_mask is not None
        cfg = self.config
        cf = self._coarse_factor
        cw = self._coarse_w
        coarse_res = float(cf) * self._resolution

        best_station: Optional[ExplorationStation] = None
        best_score = -1.0

        for st in self._stations:
            if st.station_id in self._unreachable:
                continue
            gain = int((~self._inspected_mask[st.visible_ys, st.visible_xs]).sum())
            if not allow_below_min_gain and gain < cfg.min_station_gain_cells:
                continue
            if allow_below_min_gain and gain <= 0:
                continue

            scx = st.gx // cf
            scy = st.gy // cf
            csteps = cdist[scy * cw + scx]
            euclid = math.hypot(st.x - robot_pose.x, st.y - robot_pose.y)
            if csteps > 0:
                geo_dist_m = max(euclid, float(csteps) * coarse_res)
            elif csteps == 0:
                geo_dist_m = euclid
            else:
                geo_dist_m = 3.0 * euclid + 5.0

            denom = (geo_dist_m + cfg.geodesic_distance_bias_m) ** cfg.geodesic_distance_weight_exp
            score = float(gain) / max(1e-6, denom)
            if score > best_score:
                best_score = score
                best_station = st

        return best_station

    def _compute_station_target_yaw(
        self, station: ExplorationStation, robot_pose: Waypoint2D
    ) -> float:
        assert self._inspected_mask is not None
        unseen = ~self._inspected_mask[station.visible_ys, station.visible_xs]
        if unseen.any():
            ux = self._origin_x + (station.visible_xs[unseen] + 0.5) * self._resolution
            uy = self._origin_y + (station.visible_ys[unseen] + 0.5) * self._resolution
            dx_mean = float(np.mean(ux - station.x))
            dy_mean = float(np.mean(uy - station.y))
            if math.hypot(dx_mean, dy_mean) > 1e-4:
                unseen_yaw = math.atan2(dy_mean, dx_mean)
            else:
                unseen_yaw = math.atan2(station.y - robot_pose.y, station.x - robot_pose.x)
        else:
            unseen_yaw = math.atan2(station.y - robot_pose.y, station.x - robot_pose.x)

        dist_euclid = math.hypot(station.x - robot_pose.x, station.y - robot_pose.y)
        if dist_euclid > 0.6:
            travel_yaw = math.atan2(station.y - robot_pose.y, station.x - robot_pose.x)
            if abs(normalize_angle(unseen_yaw - travel_yaw)) > 0.5 * math.pi:
                return normalize_angle(travel_yaw)
        return normalize_angle(unseen_yaw)

    def select_next_target(
        self, robot_pose: Waypoint2D, now_sec: float
    ) -> Optional[Waypoint2D]:
        """Seleciona a próxima melhor estação NBV por ganho visual e distância geodésica."""
        if not self.is_ready:
            return None

        self._prune_unreachable(now_sec)
        if self.coverage_ratio >= self.config.coverage_reset_threshold:
            self.reset_coverage(increment_round=True)

        cdist = self._coarse_bfs_from_pose(robot_pose)
        best = self._evaluate_best_station(robot_pose, cdist, allow_below_min_gain=False)

        if best is None:
            # Tenta nova rodada se todas as estações já foram cobertas ou quarentenadas
            self.reset_coverage(increment_round=True)
            best = self._evaluate_best_station(robot_pose, cdist, allow_below_min_gain=False)
            if best is None:
                best = self._evaluate_best_station(
                    robot_pose, cdist, allow_below_min_gain=True
                )

        if best is None:
            return None

        yaw = self._compute_station_target_yaw(best, robot_pose)
        target = Waypoint2D(
            x=best.x,
            y=best.y,
            yaw=yaw,
            name=f'nbv_s{best.station_id}',
        )
        self._current_target = target
        return target

    def local_unseen_info(self, robot_pose: Waypoint2D) -> tuple[int, float]:
        """Retorna ``(células_não_vistas_ao_redor, sentido_de_giro)``."""
        if (
            not self.is_ready
            or self._inspectable_mask is None
            or self._inspected_mask is None
            or self._local_angles_360 is None
        ):
            return (0, 1.0)

        unseen_mask = self._inspectable_mask & (~self._inspected_mask)
        vy, vx = self._raycast_visible(
            robot_pose.x,
            robot_pose.y,
            self._local_angles_360,
            self.config.camera_min_range_m,
            self.config.camera_max_range_m,
            unseen_mask,
        )
        if vy.size == 0:
            return (0, 1.0)

        w = self._width
        uflat = np.unique(vy * w + vx)
        unseen_count = int(uflat.size)
        if unseen_count == 0:
            return (0, 1.0)

        uy = (uflat // w).astype(np.float64)
        ux = (uflat % w).astype(np.float64)
        wx = self._origin_x + (ux + 0.5) * self._resolution
        wy = self._origin_y + (uy + 0.5) * self._resolution
        rel_angles = np.arctan2(wy - robot_pose.y, wx - robot_pose.x) - robot_pose.yaw
        rel_angles = np.arctan2(np.sin(rel_angles), np.cos(rel_angles))

        n_sectors = 12
        sector_width = (2.0 * math.pi) / float(n_sectors)
        sector_idx = np.floor((rel_angles + math.pi) / sector_width).astype(np.int32)
        sector_idx = np.clip(sector_idx, 0, n_sectors - 1)
        counts = np.bincount(sector_idx, minlength=n_sectors)

        best_center = 0.0
        best_score = -1.0
        for idx in range(n_sectors):
            cnt = int(counts[idx])
            if cnt == 0:
                continue
            center = -math.pi + (float(idx) + 0.5) * sector_width
            score = float(cnt) / (abs(center) + 0.35)
            if score > best_score:
                best_score = score
                best_center = center

        turn_sign = 1.0 if best_center >= 0.0 else -1.0
        return (unseen_count, turn_sign)

    # ------------------------------------------------------------------
    # Exportação leve para visualização no RViz2
    # ------------------------------------------------------------------
    def get_coarse_covered_points(self, cell_size_m: float = 0.25) -> list[tuple[float, float]]:
        """Retorna centros em grade grossa das áreas já varridas pela câmera."""
        if self._inspected_mask is None or not self._inspected_mask.any():
            return []
        block = max(1, int(round(cell_size_m / self._resolution)))
        pts: list[tuple[float, float]] = []
        for by in range(0, self._height, block):
            for bx in range(0, self._width, block):
                sub = self._inspected_mask[by : by + block, bx : bx + block]
                if sub.any():
                    cy = by + 0.5 * float(sub.shape[0])
                    cx = bx + 0.5 * float(sub.shape[1])
                    pts.append((
                        self._origin_x + cx * self._resolution,
                        self._origin_y + cy * self._resolution,
                    ))
        return pts

    def get_station_status(self) -> list[tuple[float, float, bool, int]]:
        """Retorna ``(x, y, coberta, gain_restante)`` para cada estação NBV."""
        if not self.is_ready or self._inspected_mask is None:
            return []
        result: list[tuple[float, float, bool, int]] = []
        thresh = self.config.min_station_gain_cells
        for st in self._stations:
            gain = int((~self._inspected_mask[st.visible_ys, st.visible_xs]).sum())
            result.append((st.x, st.y, gain < thresh, gain))
        return result
