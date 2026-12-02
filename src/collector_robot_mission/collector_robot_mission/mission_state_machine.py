"""Máquina de estados finitos global para orquestração da missão do robô coletor.

Implementada em Python puro (sem dependências do ROS) para permitir testes
unitários determinísticos de todos os estados da especificação:
PATRULHA -> APROXIMACAO_OBJETO -> CATCH -> TRANSPORTE -> ARMAZENAMENTO.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Any, Optional, Sequence


class MissionState(Enum):
    """Estados globais publicados em ``/mission/state`` conforme especificação."""

    PATRULHA = 'PATRULHA'
    APROXIMACAO_OBJETO = 'APROXIMACAO_OBJETO'
    CATCH = 'CATCH'
    TRANSPORTE = 'TRANSPORTE'
    ARMAZENAMENTO = 'ARMAZENAMENTO'


class SubPhase(Enum):
    """Sub-fases internas para hand-off limpo entre Nav2, controle fino e recuo."""

    WAIT_READY = 'WAIT_READY'
    PATROL_NAVIGATING = 'PATROL_NAVIGATING'
    PATROL_DWELLING = 'PATROL_DWELLING'
    PATROL_SCANNING = 'PATROL_SCANNING'
    STOPPING_FOR_APPROACH = 'STOPPING_FOR_APPROACH'
    APPROACH_ACTIVATING = 'APPROACH_ACTIVATING'
    APPROACH_TRACKING = 'APPROACH_TRACKING'
    CATCH_ACTIVE = 'CATCH_ACTIVE'
    TRANSPORT_PRE_ENTRY = 'TRANSPORT_PRE_ENTRY'
    TRANSPORT_DEPOSIT_SLOT = 'TRANSPORT_DEPOSIT_SLOT'
    TRANSPORT_DROP_RECOVERY = 'TRANSPORT_DROP_RECOVERY'
    STORAGE_RELEASING = 'STORAGE_RELEASING'
    STORAGE_SETTLE = 'STORAGE_SETTLE'
    STORAGE_RETREATING = 'STORAGE_RETREATING'
    STORAGE_STOPPING = 'STORAGE_STOPPING'


class NavStatus(Enum):
    """Estado da Action ``/navigate_to_pose`` do Nav2."""

    IDLE = 'IDLE'
    ACTIVE = 'ACTIVE'
    CANCELING = 'CANCELING'
    SUCCEEDED = 'SUCCEEDED'
    ABORTED = 'ABORTED'
    CANCELED = 'CANCELED'


ACTIVE_APPROACH_STATES = frozenset({
    'WAITING_TARGET',
    'ALIGN',
    'APPROACH',
    'FINAL_LOCKED_APPROACH',
    'BACKOFF',
    'SETTLE',
    'CATCH',
})

APPROACH_ONLY_STATES = frozenset({
    'WAITING_TARGET',
    'ALIGN',
    'APPROACH',
    'FINAL_LOCKED_APPROACH',
    'BACKOFF',
    'SETTLE',
})


@dataclass(frozen=True)
class Point2D:
    """Ponto planar em metros."""

    x: float
    y: float


@dataclass(frozen=True)
class Waypoint2D:
    """Pose 2D em ``map`` (ou ``odom``) com identificador legível."""

    x: float
    y: float
    yaw: float
    name: str = ''


@dataclass(frozen=True)
class BlacklistEntry:
    """Entrada da blacklist temporária de regiões com falha de coleta."""

    point: Point2D
    expires_at_sec: float
    reason: str = ''


@dataclass(frozen=True)
class PartCandidate:
    """Observação atual de peça pela visão já projetada em ``map`` e ``base_footprint``."""

    point_map: Point2D
    point_bf: Optional[Point2D] = None
    color: str = ''


def clamp(value: float, low: float, high: float) -> float:
    """Restringe ``value`` ao intervalo ``[low, high]``."""
    return max(low, min(high, value))


def normalize_angle(angle: float) -> float:
    """Normaliza um ângulo em radianos para o intervalo ``[-pi, pi]``."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    """Converte um ângulo yaw planar em quatérnio ``(qx, qy, qz, qw)``."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def quaternion_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Extrai o ângulo yaw (rotação em Z) de um quatérnio."""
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


def parse_flat_waypoints(
    flat_values: Sequence[float],
    names: Optional[Sequence[str]] = None,
    prefix: str = 'wp',
) -> tuple[Waypoint2D, ...]:
    """Converte vetor plano ``[x0, y0, yaw0, ...]`` em tupla de ``Waypoint2D``."""
    count = len(flat_values)
    if count == 0 or count % 3 != 0:
        raise ValueError(
            f'Lista plana de waypoints deve ser não-vazia e múltipla de 3 (recebeu {count}).'
        )
    waypoints: list[Waypoint2D] = []
    num_wp = count // 3
    for i in range(num_wp):
        idx = 3 * i
        wp_name = (
            str(names[i])
            if names is not None and i < len(names) and str(names[i]).strip()
            else f'{prefix}_{i}'
        )
        waypoints.append(
            Waypoint2D(
                x=float(flat_values[idx]),
                y=float(flat_values[idx + 1]),
                yaw=normalize_angle(float(flat_values[idx + 2])),
                name=wp_name,
            )
        )
    return tuple(waypoints)


# Waypoints calibrados aos cômodos das 7 peças de collector_house.world e ao FOV da câmera (0.50 rad)
DEFAULT_PATROL_WAYPOINTS: tuple[Waypoint2D, ...] = (
    Waypoint2D(-1.90, 0.80, 0.0, 'sala_central_sul'),
    Waypoint2D(-1.95, 3.80, 0.0, 'sala_central_norte'),
    Waypoint2D(-5.55, 3.20, math.pi, 'sala_noroeste'),
    Waypoint2D(-6.50, -1.05, -math.pi / 2.0, 'sala_sudoeste'),
    Waypoint2D(3.00, 1.20, 0.0, 'sala_nordeste'),
    Waypoint2D(1.10, 3.95, -math.pi / 2.0, 'sala_norte_central'),
    Waypoint2D(5.55, -4.30, 0.0, 'sala_sudeste'),
)

# Pré-entrada alinhada em +X (olhando em -X para dentro da baia (-4.35, 0.65))
DEFAULT_STORAGE_PRE_ENTRY = Waypoint2D(-3.15, 0.65, math.pi, 'storage_pre_entry')

# Slots ordenados de trás para frente (-X -> +X) para não atropelar peças já depositadas
DEFAULT_STORAGE_SLOTS: tuple[Waypoint2D, ...] = (
    Waypoint2D(-4.38, 0.65, math.pi, 'slot_deep_center'),
    Waypoint2D(-4.38, 0.85, math.pi, 'slot_deep_left'),
    Waypoint2D(-4.38, 0.45, math.pi, 'slot_deep_right'),
    Waypoint2D(-4.16, 0.65, math.pi, 'slot_mid_center'),
    Waypoint2D(-4.16, 0.85, math.pi, 'slot_mid_left'),
    Waypoint2D(-4.16, 0.45, math.pi, 'slot_mid_right'),
    Waypoint2D(-3.94, 0.65, math.pi, 'slot_front_center'),
    Waypoint2D(-3.94, 0.85, math.pi, 'slot_front_left'),
    Waypoint2D(-3.94, 0.45, math.pi, 'slot_front_right'),
)

DEFAULT_STORAGE_FALLBACK_SLOT = Waypoint2D(-4.05, 0.65, math.pi, 'slot_fallback_center')


class TemporaryBlacklist:
    """Mantém regiões temporariamente ignoradas após falha de aproximação/captura."""

    def __init__(self) -> None:
        self._entries: list[BlacklistEntry] = []

    def prune(self, now_sec: float) -> None:
        """Remove entradas expiradas no instante ``now_sec``."""
        self._entries = [e for e in self._entries if e.expires_at_sec > now_sec]

    def add(
        self,
        point: Point2D,
        now_sec: float,
        ttl_sec: float,
        reason: str = '',
        merge_radius_m: float = 0.25,
    ) -> None:
        """Adiciona ou renova região na blacklist temporária."""
        self.prune(now_sec)
        expires_at = float(now_sec) + max(0.0, float(ttl_sec))
        for idx, entry in enumerate(self._entries):
            if math.hypot(entry.point.x - point.x, entry.point.y - point.y) <= merge_radius_m:
                self._entries[idx] = BlacklistEntry(
                    point=point,
                    expires_at_sec=expires_at,
                    reason=reason or entry.reason,
                )
                return
        self._entries.append(
            BlacklistEntry(point=point, expires_at_sec=expires_at, reason=reason)
        )

    def is_blacklisted(self, point: Point2D, now_sec: float, radius_m: float) -> bool:
        """Retorna ``True`` se ``point`` estiver dentro do raio de alguma entrada ativa."""
        self.prune(now_sec)
        for entry in self._entries:
            if math.hypot(entry.point.x - point.x, entry.point.y - point.y) <= radius_m:
                return True
        return False

    def active_entries(self, now_sec: float) -> tuple[BlacklistEntry, ...]:
        """Retorna todas as entradas válidas em ``now_sec``."""
        self.prune(now_sec)
        return tuple(self._entries)

    def clear(self) -> None:
        """Limpa todas as entradas."""
        self._entries.clear()


@dataclass
class MissionConfig:
    """Parâmetros operacionais, geométricos e de segurança da FSM global."""

    patrol_waypoints: tuple[Waypoint2D, ...] = DEFAULT_PATROL_WAYPOINTS
    storage_pre_entry: Waypoint2D = DEFAULT_STORAGE_PRE_ENTRY
    storage_slots: tuple[Waypoint2D, ...] = DEFAULT_STORAGE_SLOTS
    storage_fallback_slot: Waypoint2D = DEFAULT_STORAGE_FALLBACK_SLOT

    # Geometria da storage_zone ((-4.35, 0.65), vão 1.20 x 1.20 m, abertura em +X)
    storage_center_x: float = -4.35
    storage_center_y: float = 0.65
    storage_size_x: float = 1.20
    storage_size_y: float = 1.20
    storage_exclusion_margin_m: float = 0.25

    # Patrulha e gatilho de detecção visual
    waypoint_dwell_sec: float = 1.0
    detection_confirm_sec: float = 0.15
    max_trigger_distance_m: float = 1.80
    min_trigger_x_bf_m: float = 0.08
    patrol_goal_timeout_sec: float = 90.0
    nav_retry_delay_sec: float = 1.0

    # Exploração autônoma por cobertura visual (NBV)
    exploration_mode: str = 'nbv_coverage'
    map_wait_timeout_sec: float = 3.0
    min_station_clearance_m: float = 0.36
    min_station_spacing_m: float = 1.10
    camera_min_range_m: float = 0.18
    camera_max_range_m: float = 0.92
    camera_half_fov_rad: float = 0.44
    min_station_gain_cells: int = 120
    scan_min_local_unseen_cells: int = 45
    coverage_reset_threshold: float = 0.92
    scan_angular_vel_rad_s: float = 0.55
    scan_max_angle_rad: float = 6.283185
    scan_min_wall_clearance_m: float = 0.24
    unreachable_station_ttl_sec: float = 60.0

    # Blacklist temporária em caso de FAILED
    blacklist_ttl_sec: float = 45.0
    blacklist_radius_m: float = 0.45

    # Hand-off Nav2 <-> controle fino e supervisão do CATCH
    nav_cancel_timeout_sec: float = 2.5
    stop_settle_sec: float = 0.25
    stop_v_thresh: float = 0.02
    stop_w_thresh: float = 0.05
    approach_start_timeout_sec: float = 5.0
    approach_timeout_sec: float = 45.0
    catch_timeout_sec: float = 10.0
    catch_verify_timeout_sec: float = 1.5

    # Transporte e recuperação de queda
    transport_goal_timeout_sec: float = 90.0
    max_transport_retries: int = 2
    pre_entry_skip_radius_m: float = 0.55
    drop_confirm_sec: float = 0.40
    drop_recovery_settle_sec: float = 0.40

    # Liberação na storage_zone e recuo seguro na saída
    release_confirm_sec: float = 0.25
    release_timeout_sec: float = 3.0
    release_settle_sec: float = 0.35
    retreat_speed_mps: float = 0.12
    retreat_min_distance_m: float = 0.55
    retreat_max_distance_m: float = 1.15
    retreat_exit_clearance_m: float = 0.35
    retreat_timeout_sec: float = 12.0
    retreat_rear_stop_dist_m: float = 0.28
    retreat_stop_sec: float = 0.20
    post_storage_cooldown_sec: float = 0.50


@dataclass
class MissionInput:
    """Sinais amostrados em um ciclo da máquina de estados global."""

    dt: float
    now_sec: float
    nav_ready: bool = True
    localization_ready: bool = True
    nav_status: NavStatus = NavStatus.IDLE
    robot_pose_map: Optional[Waypoint2D] = None
    odom_pose: Optional[Waypoint2D] = None
    odom_v: float = 0.0
    odom_omega: float = 0.0
    approach_state: str = 'IDLE'
    is_grasping: bool = False
    part_candidate: Optional[PartCandidate] = None
    rear_obstacle_dist: Optional[float] = None
    min_obstacle_dist: Optional[float] = None


@dataclass
class MissionOutput:
    """Comandos emitidos em um ciclo da máquina de estados global."""

    state: MissionState
    sub_phase: SubPhase
    publish_cmd_vel: bool = False
    cmd_v: float = 0.0
    cmd_omega: float = 0.0
    send_nav_goal: Optional[Waypoint2D] = None
    cancel_nav_goal: bool = False
    approach_set_enabled: Optional[bool] = None
    release_vacuum: bool = False
    reason: str = ''


class MissionStateMachine:
    """Orquestra patrulha, detecção, aproximação fina, sucção, transporte e depósito."""

    def __init__(
        self,
        config: Optional[MissionConfig] = None,
        enabled: bool = True,
        explorer: Optional[Any] = None,
    ) -> None:
        self.config = config or MissionConfig()
        if not self.config.patrol_waypoints:
            raise ValueError('patrol_waypoints deve conter ao menos 1 waypoint.')
        if not self.config.storage_slots:
            raise ValueError('storage_slots deve conter ao menos 1 slot.')

        self._enabled: bool = bool(enabled)
        self._explorer: Optional[Any] = explorer
        self._state: MissionState = MissionState.PATRULHA
        self._sub_phase: SubPhase = SubPhase.WAIT_READY
        self._blacklist = TemporaryBlacklist()

        self._current_wp_idx: int = 0
        self._storage_slot_idx: int = 0
        self._collected_count: int = 0
        self._drop_recovery_count: int = 0

        self._state_elapsed: float = 0.0
        self._sub_elapsed: float = 0.0
        self._detection_elapsed: float = 0.0
        self._quiet_elapsed: float = 0.0
        self._drop_elapsed: float = 0.0
        self._catch_verify_elapsed: float = 0.0
        self._release_quiet_elapsed: float = 0.0
        self._cooldown_until_sec: float = -1.0
        self._map_wait_elapsed: float = 0.0

        self._patrol_goal_dispatched: bool = False
        self._active_patrol_goal: Optional[Waypoint2D] = None
        self._nav_retry_wait_remaining: float = 0.0
        self._consecutive_nav_failures: int = 0

        self._scan_turn_sign: float = 1.0
        self._scan_accumulated_rad: float = 0.0
        self._scan_last_yaw: Optional[float] = None

        self._active_target_map: Optional[Point2D] = None
        self._approach_started: bool = False
        self._transport_retries: int = 0
        self._using_fallback_slot: bool = False
        self._release_retried: bool = False
        self._retreat_start_odom: Optional[Waypoint2D] = None
        self._retreat_start_map: Optional[Waypoint2D] = None
        self._retreat_target_dist_m: float = self.config.retreat_min_distance_m

    @property
    def state(self) -> MissionState:
        """Estado global atual (contrato ``/mission/state``)."""
        return self._state

    @property
    def sub_phase(self) -> SubPhase:
        """Sub-fase interna atual."""
        return self._sub_phase

    @property
    def enabled(self) -> bool:
        """Indica se a missão autônoma está habilitada."""
        return self._enabled

    @property
    def current_waypoint_index(self) -> int:
        """Índice do waypoint atual na lista de patrulha."""
        return self._current_wp_idx

    @property
    def current_waypoint(self) -> Waypoint2D:
        """Waypoint de patrulha atualmente selecionado."""
        return self.config.patrol_waypoints[self._current_wp_idx]

    @property
    def storage_slot_index(self) -> int:
        """Índice do próximo slot de depósito."""
        return self._storage_slot_idx

    @property
    def current_storage_slot(self) -> Waypoint2D:
        """Slot atual de depósito dentro da ``storage_zone``."""
        return self.config.storage_slots[self._storage_slot_idx]

    @property
    def collected_count(self) -> int:
        """Quantidade de peças depositadas com sucesso na ``storage_zone``."""
        return self._collected_count

    @property
    def drop_recovery_count(self) -> int:
        """Quantidade de eventos de queda detectados durante ``TRANSPORTE``."""
        return self._drop_recovery_count

    @property
    def blacklist(self) -> TemporaryBlacklist:
        """Instância da blacklist temporária."""
        return self._blacklist

    @property
    def active_target_map(self) -> Optional[Point2D]:
        """Última posição conhecida em ``map`` da peça atualmente perseguida."""
        return self._active_target_map

    @property
    def explorer(self) -> Optional[Any]:
        """Instância opcional do explorador por cobertura visual NBV."""
        return self._explorer

    @property
    def using_nbv_exploration(self) -> bool:
        """Indica se a patrulha está operando com o explorador NBV pronto."""
        return (
            self._explorer is not None
            and self.config.exploration_mode == 'nbv_coverage'
            and bool(self._explorer.is_ready)
        )

    @property
    def active_patrol_goal(self) -> Waypoint2D:
        """Alvo atual de patrulha (estação NBV ou waypoint clássico)."""
        return self._active_patrol_goal or self.current_waypoint

    def set_enabled(
        self,
        enabled: bool,
        nav_status: NavStatus = NavStatus.IDLE,
    ) -> MissionOutput:
        """Habilita ou pausa a missão com hand-off seguro dos atuadores."""
        target = bool(enabled)
        if target == self._enabled:
            return MissionOutput(
                state=self._state,
                sub_phase=self._sub_phase,
                reason='enabled_unchanged',
            )

        self._enabled = target
        if target:
            self._transition(MissionState.PATRULHA, SubPhase.WAIT_READY)
            return MissionOutput(
                state=self._state,
                sub_phase=self._sub_phase,
                reason='mission_enabled',
            )

        was_publishing = self._sub_phase in (
            SubPhase.PATROL_SCANNING,
            SubPhase.STOPPING_FOR_APPROACH,
            SubPhase.STORAGE_RELEASING,
            SubPhase.STORAGE_SETTLE,
            SubPhase.STORAGE_RETREATING,
            SubPhase.STORAGE_STOPPING,
        )
        was_approaching = self._state in (
            MissionState.APROXIMACAO_OBJETO,
            MissionState.CATCH,
        )
        need_cancel = nav_status in (NavStatus.ACTIVE, NavStatus.CANCELING)

        self._detection_elapsed = 0.0
        self._drop_elapsed = 0.0
        self._map_wait_elapsed = 0.0
        self._active_target_map = None
        self._approach_started = False
        self._transition(MissionState.PATRULHA, SubPhase.WAIT_READY)

        return MissionOutput(
            state=self._state,
            sub_phase=self._sub_phase,
            publish_cmd_vel=was_publishing and not need_cancel,
            cmd_v=0.0,
            cmd_omega=0.0,
            cancel_nav_goal=need_cancel,
            approach_set_enabled=False if was_approaching else None,
            reason='mission_disabled',
        )

    def is_in_storage_exclusion_zone(self, point: Point2D) -> bool:
        """Retorna ``True`` se ``point`` estiver dentro da baia ou de sua margem."""
        cfg = self.config
        half_x = 0.5 * cfg.storage_size_x + cfg.storage_exclusion_margin_m
        half_y = 0.5 * cfg.storage_size_y + cfg.storage_exclusion_margin_m
        return (
            abs(point.x - cfg.storage_center_x) <= half_x
            and abs(point.y - cfg.storage_center_y) <= half_y
        )

    def is_in_storage_bay_inner(self, point: Point2D) -> bool:
        """Retorna ``True`` se ``point`` estiver dentro do vão físico 1.20 x 1.20 m."""
        cfg = self.config
        return (
            abs(point.x - cfg.storage_center_x) <= 0.5 * cfg.storage_size_x
            and abs(point.y - cfg.storage_center_y) <= 0.5 * cfg.storage_size_y
        )

    def is_candidate_valid(
        self,
        candidate: Optional[PartCandidate],
        now_sec: float,
    ) -> bool:
        """Valida uma detecção contra limites finitos, zona de exclusão e blacklist."""
        if candidate is None:
            return False
        pm = candidate.point_map
        if not (math.isfinite(pm.x) and math.isfinite(pm.y)):
            return False
        if candidate.point_bf is not None:
            pbf = candidate.point_bf
            if not (math.isfinite(pbf.x) and math.isfinite(pbf.y)):
                return False
            if pbf.x < self.config.min_trigger_x_bf_m:
                return False
            if math.hypot(pbf.x, pbf.y) > self.config.max_trigger_distance_m:
                return False
        if self.is_in_storage_exclusion_zone(pm):
            return False
        if self._blacklist.is_blacklisted(pm, now_sec, self.config.blacklist_radius_m):
            return False
        return True

    def _transition(self, new_state: MissionState, new_sub: SubPhase) -> None:
        if new_state != self._state:
            self._state = new_state
            self._state_elapsed = 0.0
        if new_state != MissionState.PATRULHA or new_sub == SubPhase.WAIT_READY:
            self._consecutive_nav_failures = 0
            self._nav_retry_wait_remaining = 0.0
        self._sub_phase = new_sub
        self._sub_elapsed = 0.0
        self._quiet_elapsed = 0.0
        self._catch_verify_elapsed = 0.0
        self._release_quiet_elapsed = 0.0
        self._release_retried = False
        if new_sub != SubPhase.PATROL_NAVIGATING:
            self._patrol_goal_dispatched = False

    def _select_patrol_goal(self, inp: MissionInput) -> Waypoint2D:
        if self.using_nbv_exploration:
            assert self._explorer is not None
            pose = inp.robot_pose_map or self._active_patrol_goal or self.current_waypoint
            target = self._explorer.select_next_target(pose, inp.now_sec)
            if target is not None:
                self._active_patrol_goal = target
                return target
        wp = self.current_waypoint
        self._active_patrol_goal = wp
        return wp

    def _dispatch_patrol_goal(self, inp: MissionInput) -> Waypoint2D:
        self._patrol_goal_dispatched = True
        return self._select_patrol_goal(inp)

    @staticmethod
    def _current_yaw_for_scan(inp: MissionInput) -> Optional[float]:
        if inp.odom_pose is not None:
            return inp.odom_pose.yaw
        if inp.robot_pose_map is not None:
            return inp.robot_pose_map.yaw
        return None

    def _start_patrol_scanning(
        self, inp: MissionInput, turn_sign: float
    ) -> MissionOutput:
        self._scan_turn_sign = 1.0 if turn_sign >= 0.0 else -1.0
        self._scan_accumulated_rad = 0.0
        self._scan_last_yaw = self._current_yaw_for_scan(inp)
        self._transition(MissionState.PATRULHA, SubPhase.PATROL_SCANNING)
        omega = self._scan_turn_sign * abs(self.config.scan_angular_vel_rad_s)
        return MissionOutput(
            state=self._state,
            sub_phase=self._sub_phase,
            publish_cmd_vel=True,
            cmd_v=0.0,
            cmd_omega=omega,
            reason='station_reached_scanning_local_fov',
        )

    def _advance_waypoint(self) -> None:
        self._current_wp_idx = (self._current_wp_idx + 1) % len(self.config.patrol_waypoints)

    def _advance_storage_slot(self) -> None:
        self._storage_slot_idx = (self._storage_slot_idx + 1) % len(self.config.storage_slots)

    def _blacklist_active_target(self, inp: MissionInput, reason: str) -> None:
        target = self._active_target_map
        if target is None and inp.robot_pose_map is not None:
            rp = inp.robot_pose_map
            target = Point2D(
                x=rp.x + 0.35 * math.cos(rp.yaw),
                y=rp.y + 0.35 * math.sin(rp.yaw),
            )
        if target is not None:
            self._blacklist.add(
                point=target,
                now_sec=inp.now_sec,
                ttl_sec=self.config.blacklist_ttl_sec,
                reason=reason,
            )

    def _handle_approach_failure(self, inp: MissionInput, reason: str) -> MissionOutput:
        self._blacklist_active_target(inp, reason)
        self._active_target_map = None
        self._approach_started = False
        self._detection_elapsed = 0.0
        if not self.using_nbv_exploration and inp.robot_pose_map is not None:
            wp = self.current_waypoint
            if math.hypot(inp.robot_pose_map.x - wp.x, inp.robot_pose_map.y - wp.y) <= 1.0:
                self._advance_waypoint()

        self._transition(MissionState.PATRULHA, SubPhase.PATROL_NAVIGATING)
        goal = self._dispatch_patrol_goal(inp)
        return MissionOutput(
            state=self._state,
            sub_phase=self._sub_phase,
            send_nav_goal=goal,
            approach_set_enabled=False,
            release_vacuum=True,
            reason=reason,
        )

    def _prepare_retreat(self, inp: MissionInput) -> None:
        cfg = self.config
        self._retreat_start_odom = inp.odom_pose
        self._retreat_start_map = inp.robot_pose_map
        exit_x = cfg.storage_center_x + 0.5 * cfg.storage_size_x + cfg.retreat_exit_clearance_m
        if inp.robot_pose_map is not None:
            raw_dist = exit_x - inp.robot_pose_map.x
            self._retreat_target_dist_m = clamp(
                raw_dist,
                cfg.retreat_min_distance_m,
                cfg.retreat_max_distance_m,
            )
        else:
            self._retreat_target_dist_m = cfg.retreat_min_distance_m

    def _distance_backed(self, inp: MissionInput) -> float:
        if inp.odom_pose is not None and self._retreat_start_odom is not None:
            return math.hypot(
                inp.odom_pose.x - self._retreat_start_odom.x,
                inp.odom_pose.y - self._retreat_start_odom.y,
            )
        if inp.robot_pose_map is not None and self._retreat_start_map is not None:
            return math.hypot(
                inp.robot_pose_map.x - self._retreat_start_map.x,
                inp.robot_pose_map.y - self._retreat_start_map.y,
            )
        return abs(self.config.retreat_speed_mps) * self._sub_elapsed

    def step(self, inp: MissionInput) -> MissionOutput:
        """Executa um ciclo síncrono da máquina de estados global."""
        cfg = self.config
        dt = max(0.0, float(inp.dt))
        self._blacklist.prune(inp.now_sec)
        self._state_elapsed += dt
        self._sub_elapsed += dt

        if not self._enabled:
            self._transition(MissionState.PATRULHA, SubPhase.WAIT_READY)
            return MissionOutput(
                state=self._state,
                sub_phase=self._sub_phase,
                reason='mission_disabled',
            )

        # ==================================================================
        # 1. PATRULHA
        # ==================================================================
        if self._state == MissionState.PATRULHA:
            if self._sub_phase == SubPhase.WAIT_READY:
                if not inp.nav_ready or not inp.localization_ready:
                    self._map_wait_elapsed = 0.0
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        reason='waiting_nav_and_localization',
                    )
                if (
                    self._explorer is not None
                    and cfg.exploration_mode == 'nbv_coverage'
                    and not self._explorer.is_ready
                    and self._map_wait_elapsed < cfg.map_wait_timeout_sec
                ):
                    self._map_wait_elapsed += dt
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        reason='waiting_exploration_map',
                    )
                self._map_wait_elapsed = 0.0
                self._transition(MissionState.PATRULHA, SubPhase.PATROL_NAVIGATING)
                goal = self._dispatch_patrol_goal(inp)
                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    send_nav_goal=goal,
                    reason=(
                        'patrol_started_nbv'
                        if self.using_nbv_exploration
                        else 'patrol_started'
                    ),
                )

            if self._sub_phase in (
                SubPhase.PATROL_NAVIGATING,
                SubPhase.PATROL_DWELLING,
                SubPhase.PATROL_SCANNING,
            ):
                if inp.now_sec >= self._cooldown_until_sec and self.is_candidate_valid(
                    inp.part_candidate, inp.now_sec
                ):
                    assert inp.part_candidate is not None
                    self._detection_elapsed += dt
                    if self._detection_elapsed >= cfg.detection_confirm_sec:
                        self._active_target_map = inp.part_candidate.point_map
                        self._detection_elapsed = 0.0
                        was_scanning = self._sub_phase == SubPhase.PATROL_SCANNING
                        need_cancel = (not was_scanning) and inp.nav_status in (
                            NavStatus.ACTIVE,
                            NavStatus.CANCELING,
                        )
                        self._transition(
                            MissionState.PATRULHA, SubPhase.STOPPING_FOR_APPROACH
                        )
                        return MissionOutput(
                            state=self._state,
                            sub_phase=self._sub_phase,
                            publish_cmd_vel=was_scanning,
                            cmd_v=0.0,
                            cmd_omega=0.0,
                            cancel_nav_goal=need_cancel,
                            reason=(
                                'part_detected_stopping_scan'
                                if was_scanning
                                else 'part_detected_stopping_nav2'
                            ),
                        )
                else:
                    self._detection_elapsed = 0.0

            if self._sub_phase == SubPhase.PATROL_NAVIGATING:
                if self._nav_retry_wait_remaining > 0.0:
                    self._nav_retry_wait_remaining = max(
                        0.0, self._nav_retry_wait_remaining - dt
                    )
                    if self._nav_retry_wait_remaining > 0.0:
                        return MissionOutput(
                            state=self._state,
                            sub_phase=self._sub_phase,
                            reason='waiting_nav_retry_delay',
                        )
                    self._sub_elapsed = 0.0
                    goal = self._dispatch_patrol_goal(inp)
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        send_nav_goal=goal,
                        reason='sending_patrol_waypoint_after_delay',
                    )

                if not self._patrol_goal_dispatched:
                    self._sub_elapsed = 0.0
                    goal = self._dispatch_patrol_goal(inp)
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        send_nav_goal=goal,
                        reason='sending_patrol_waypoint',
                    )

                if inp.nav_status == NavStatus.SUCCEEDED:
                    self._consecutive_nav_failures = 0
                    if self.using_nbv_exploration:
                        assert self._explorer is not None
                        if inp.robot_pose_map is not None:
                            unseen, turn_sign = self._explorer.local_unseen_info(
                                inp.robot_pose_map
                            )
                            clear_ok = (
                                inp.min_obstacle_dist is None
                                or inp.min_obstacle_dist >= cfg.scan_min_wall_clearance_m
                            )
                            if (
                                unseen >= cfg.scan_min_local_unseen_cells
                                and clear_ok
                            ):
                                return self._start_patrol_scanning(inp, turn_sign)

                        self._sub_elapsed = 0.0
                        goal = self._dispatch_patrol_goal(inp)
                        return MissionOutput(
                            state=self._state,
                            sub_phase=self._sub_phase,
                            send_nav_goal=goal,
                            reason='station_covered_advancing_nbv',
                        )

                    self._transition(MissionState.PATRULHA, SubPhase.PATROL_DWELLING)
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        reason='waypoint_reached_dwelling',
                    )

                if (
                    inp.nav_status in (NavStatus.ABORTED, NavStatus.CANCELED)
                    or self._sub_elapsed >= cfg.patrol_goal_timeout_sec
                ):
                    need_cancel = inp.nav_status == NavStatus.ACTIVE
                    self._consecutive_nav_failures += 1
                    if self.using_nbv_exploration:
                        assert self._explorer is not None
                        active_goal = self._active_patrol_goal
                        if active_goal is not None:
                            self._explorer.mark_unreachable(
                                Point2D(active_goal.x, active_goal.y),
                                inp.now_sec,
                                cfg.unreachable_station_ttl_sec,
                            )
                    else:
                        self._advance_waypoint()
                    self._sub_elapsed = 0.0
                    if self._consecutive_nav_failures >= 2:
                        self._patrol_goal_dispatched = False
                        self._nav_retry_wait_remaining = cfg.nav_retry_delay_sec
                        return MissionOutput(
                            state=self._state,
                            sub_phase=self._sub_phase,
                            cancel_nav_goal=need_cancel,
                            reason='patrol_goal_failed_backing_off',
                        )
                    goal = self._dispatch_patrol_goal(inp)
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        cancel_nav_goal=need_cancel,
                        send_nav_goal=goal,
                        reason='patrol_goal_aborted_advancing',
                    )

                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    reason='patrolling',
                )

            if self._sub_phase == SubPhase.PATROL_DWELLING:
                if self._sub_elapsed >= cfg.waypoint_dwell_sec:
                    self._advance_waypoint()
                    self._transition(MissionState.PATRULHA, SubPhase.PATROL_NAVIGATING)
                    goal = self._dispatch_patrol_goal(inp)
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        send_nav_goal=goal,
                        reason='dwell_complete_next_waypoint',
                    )
                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    reason='dwelling_scanning_room',
                )

            if self._sub_phase == SubPhase.PATROL_SCANNING:
                omega = self._scan_turn_sign * abs(cfg.scan_angular_vel_rad_s)
                cur_yaw = self._current_yaw_for_scan(inp)
                if cur_yaw is not None and self._scan_last_yaw is not None:
                    self._scan_accumulated_rad += abs(
                        normalize_angle(cur_yaw - self._scan_last_yaw)
                    )
                else:
                    self._scan_accumulated_rad += abs(omega) * dt
                self._scan_last_yaw = cur_yaw

                stop_reason = ''
                max_scan_time = (
                    cfg.scan_max_angle_rad
                    / max(0.1, abs(cfg.scan_angular_vel_rad_s))
                ) + 2.0
                if (
                    inp.min_obstacle_dist is not None
                    and inp.min_obstacle_dist < cfg.scan_min_wall_clearance_m
                ):
                    stop_reason = 'scan_wall_clearance_guard'
                elif self._scan_accumulated_rad >= cfg.scan_max_angle_rad:
                    stop_reason = 'scan_full_rotation_complete'
                elif self._sub_elapsed >= max_scan_time:
                    stop_reason = 'scan_timeout_complete'
                elif self.using_nbv_exploration and inp.robot_pose_map is not None:
                    assert self._explorer is not None
                    unseen, _ = self._explorer.local_unseen_info(inp.robot_pose_map)
                    if unseen < cfg.scan_min_local_unseen_cells:
                        stop_reason = 'scan_local_area_covered'

                if stop_reason:
                    self._transition(MissionState.PATRULHA, SubPhase.PATROL_NAVIGATING)
                    goal = self._dispatch_patrol_goal(inp)
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        publish_cmd_vel=True,
                        cmd_v=0.0,
                        cmd_omega=0.0,
                        send_nav_goal=goal,
                        reason=stop_reason,
                    )

                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    publish_cmd_vel=True,
                    cmd_v=0.0,
                    cmd_omega=omega,
                    reason='scanning_room_fov',
                )

            if self._sub_phase == SubPhase.STOPPING_FOR_APPROACH:
                if (
                    inp.nav_status in (NavStatus.ACTIVE, NavStatus.CANCELING)
                    and self._sub_elapsed < cfg.nav_cancel_timeout_sec
                ):
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        publish_cmd_vel=False,
                        reason='waiting_nav2_cancel',
                    )

                if (
                    abs(inp.odom_v) <= cfg.stop_v_thresh
                    and abs(inp.odom_omega) <= cfg.stop_w_thresh
                ):
                    self._quiet_elapsed += dt
                else:
                    self._quiet_elapsed = 0.0

                if (
                    self._quiet_elapsed >= cfg.stop_settle_sec
                    or self._sub_elapsed >= cfg.nav_cancel_timeout_sec
                ):
                    self._approach_started = False
                    self._transition(
                        MissionState.APROXIMACAO_OBJETO,
                        SubPhase.APPROACH_ACTIVATING,
                    )
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        publish_cmd_vel=False,
                        approach_set_enabled=True,
                        reason='handoff_to_approach_controller',
                    )

                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    publish_cmd_vel=True,
                    cmd_v=0.0,
                    cmd_omega=0.0,
                    reason='settling_before_approach',
                )

        # ==================================================================
        # 2. APROXIMACAO_OBJETO
        # ==================================================================
        if self._state == MissionState.APROXIMACAO_OBJETO:
            if self.is_candidate_valid(inp.part_candidate, inp.now_sec):
                assert inp.part_candidate is not None
                self._active_target_map = inp.part_candidate.point_map

            if self._sub_phase == SubPhase.APPROACH_ACTIVATING:
                if inp.approach_state in ACTIVE_APPROACH_STATES:
                    self._approach_started = True
                    if inp.approach_state == 'CATCH':
                        self._transition(MissionState.CATCH, SubPhase.CATCH_ACTIVE)
                        return MissionOutput(
                            state=self._state,
                            sub_phase=self._sub_phase,
                            reason='approach_entered_catch',
                        )
                    self._transition(
                        MissionState.APROXIMACAO_OBJETO, SubPhase.APPROACH_TRACKING
                    )
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        reason='approach_controller_active',
                    )

                if self._sub_elapsed >= cfg.approach_start_timeout_sec:
                    return self._handle_approach_failure(inp, 'approach_start_timeout')

                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    reason='waiting_approach_activation',
                )

            if self._sub_phase == SubPhase.APPROACH_TRACKING:
                if inp.approach_state in ('CATCH', 'SUCCEEDED'):
                    self._transition(MissionState.CATCH, SubPhase.CATCH_ACTIVE)
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        reason='approach_entered_catch',
                    )

                if inp.approach_state == 'FAILED':
                    return self._handle_approach_failure(inp, 'approach_failed')
                if inp.approach_state == 'IDLE':
                    return self._handle_approach_failure(
                        inp, 'approach_disabled_externally'
                    )
                if self._state_elapsed >= cfg.approach_timeout_sec:
                    return self._handle_approach_failure(inp, 'approach_timeout')

                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    reason=f'approaching:{inp.approach_state}',
                )

        # ==================================================================
        # 3. CATCH
        # ==================================================================
        if self._state == MissionState.CATCH:
            if inp.approach_state == 'SUCCEEDED':
                if inp.is_grasping:
                    self._transport_retries = 0
                    self._using_fallback_slot = False
                    self._drop_elapsed = 0.0
                    self._active_target_map = None
                    self._approach_started = False
                    self._transition(
                        MissionState.TRANSPORTE, SubPhase.TRANSPORT_PRE_ENTRY
                    )
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        send_nav_goal=cfg.storage_pre_entry,
                        approach_set_enabled=False,
                        reason='catch_confirmed_starting_transport',
                    )

                self._catch_verify_elapsed += dt
                if self._catch_verify_elapsed >= cfg.catch_verify_timeout_sec:
                    return self._handle_approach_failure(
                        inp, 'catch_succeeded_without_grasp'
                    )
                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    reason='verifying_vacuum_grasp',
                )

            if inp.approach_state in APPROACH_ONLY_STATES:
                self._transition(
                    MissionState.APROXIMACAO_OBJETO, SubPhase.APPROACH_TRACKING
                )
                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    reason=f'approach_retrying:{inp.approach_state}',
                )

            if inp.approach_state == 'FAILED':
                return self._handle_approach_failure(inp, 'catch_failed')
            if inp.approach_state == 'IDLE':
                return self._handle_approach_failure(inp, 'catch_disabled_externally')
            if self._sub_elapsed >= cfg.catch_timeout_sec:
                return self._handle_approach_failure(inp, 'catch_timeout')

            return MissionOutput(
                state=self._state,
                sub_phase=self._sub_phase,
                reason='catching_part',
            )

        # ==================================================================
        # 4. TRANSPORTE
        # ==================================================================
        if self._state == MissionState.TRANSPORTE:
            if self._sub_phase in (
                SubPhase.TRANSPORT_PRE_ENTRY,
                SubPhase.TRANSPORT_DEPOSIT_SLOT,
            ):
                if not inp.is_grasping:
                    self._drop_elapsed += dt
                else:
                    self._drop_elapsed = 0.0

                if self._drop_elapsed >= cfg.drop_confirm_sec:
                    self._drop_recovery_count += 1
                    self._drop_elapsed = 0.0
                    need_cancel = inp.nav_status in (
                        NavStatus.ACTIVE,
                        NavStatus.CANCELING,
                    )
                    self._transition(
                        MissionState.TRANSPORTE, SubPhase.TRANSPORT_DROP_RECOVERY
                    )
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        cancel_nav_goal=need_cancel,
                        release_vacuum=True,
                        reason='part_dropped_during_transport',
                    )

            if self._sub_phase == SubPhase.TRANSPORT_PRE_ENTRY:
                if inp.nav_status == NavStatus.SUCCEEDED:
                    self._using_fallback_slot = False
                    self._transition(
                        MissionState.TRANSPORTE, SubPhase.TRANSPORT_DEPOSIT_SLOT
                    )
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        send_nav_goal=self.current_storage_slot,
                        reason='pre_entry_reached_entering_slot',
                    )

                if (
                    inp.nav_status in (NavStatus.ABORTED, NavStatus.CANCELED)
                    or self._sub_elapsed >= cfg.transport_goal_timeout_sec
                ):
                    need_cancel = inp.nav_status == NavStatus.ACTIVE
                    if inp.robot_pose_map is not None:
                        dist_pre = math.hypot(
                            inp.robot_pose_map.x - cfg.storage_pre_entry.x,
                            inp.robot_pose_map.y - cfg.storage_pre_entry.y,
                        )
                        if dist_pre <= cfg.pre_entry_skip_radius_m:
                            self._using_fallback_slot = False
                            self._transition(
                                MissionState.TRANSPORTE, SubPhase.TRANSPORT_DEPOSIT_SLOT
                            )
                            return MissionOutput(
                                state=self._state,
                                sub_phase=self._sub_phase,
                                cancel_nav_goal=need_cancel,
                                send_nav_goal=self.current_storage_slot,
                                reason='near_pre_entry_proceeding_to_slot',
                            )

                    if self._transport_retries < cfg.max_transport_retries:
                        self._transport_retries += 1
                        self._sub_elapsed = 0.0
                        return MissionOutput(
                            state=self._state,
                            sub_phase=self._sub_phase,
                            cancel_nav_goal=need_cancel,
                            send_nav_goal=cfg.storage_pre_entry,
                            reason='retrying_storage_pre_entry',
                        )

                    if not self._using_fallback_slot:
                        self._using_fallback_slot = True
                        self._transition(
                            MissionState.TRANSPORTE, SubPhase.TRANSPORT_DEPOSIT_SLOT
                        )
                        return MissionOutput(
                            state=self._state,
                            sub_phase=self._sub_phase,
                            cancel_nav_goal=need_cancel,
                            send_nav_goal=cfg.storage_fallback_slot,
                            reason='pre_entry_failed_trying_fallback_slot',
                        )

                    self._transition(MissionState.PATRULHA, SubPhase.PATROL_NAVIGATING)
                    goal = self._dispatch_patrol_goal(inp)
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        cancel_nav_goal=need_cancel,
                        send_nav_goal=goal,
                        release_vacuum=True,
                        reason='transport_pre_entry_aborted',
                    )

                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    reason='transporting_to_pre_entry',
                )

            if self._sub_phase == SubPhase.TRANSPORT_DEPOSIT_SLOT:
                if inp.nav_status == NavStatus.SUCCEEDED:
                    self._transition(
                        MissionState.ARMAZENAMENTO, SubPhase.STORAGE_RELEASING
                    )
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        publish_cmd_vel=True,
                        cmd_v=0.0,
                        cmd_omega=0.0,
                        release_vacuum=True,
                        reason='arrived_at_storage_slot',
                    )

                if (
                    inp.nav_status in (NavStatus.ABORTED, NavStatus.CANCELED)
                    or self._sub_elapsed >= cfg.transport_goal_timeout_sec
                ):
                    need_cancel = inp.nav_status == NavStatus.ACTIVE
                    if not self._using_fallback_slot:
                        self._using_fallback_slot = True
                        self._sub_elapsed = 0.0
                        return MissionOutput(
                            state=self._state,
                            sub_phase=self._sub_phase,
                            cancel_nav_goal=need_cancel,
                            send_nav_goal=cfg.storage_fallback_slot,
                            reason='slot_aborted_trying_fallback_slot',
                        )

                    if (
                        inp.robot_pose_map is not None
                        and self.is_in_storage_bay_inner(
                            Point2D(inp.robot_pose_map.x, inp.robot_pose_map.y)
                        )
                    ):
                        self._transition(
                            MissionState.ARMAZENAMENTO, SubPhase.STORAGE_RELEASING
                        )
                        return MissionOutput(
                            state=self._state,
                            sub_phase=self._sub_phase,
                            cancel_nav_goal=need_cancel,
                            publish_cmd_vel=True,
                            cmd_v=0.0,
                            cmd_omega=0.0,
                            release_vacuum=True,
                            reason='aborted_inside_storage_bay_releasing',
                        )

                    if self._transport_retries < cfg.max_transport_retries:
                        self._transport_retries += 1
                        self._using_fallback_slot = False
                        self._transition(
                            MissionState.TRANSPORTE, SubPhase.TRANSPORT_PRE_ENTRY
                        )
                        return MissionOutput(
                            state=self._state,
                            sub_phase=self._sub_phase,
                            cancel_nav_goal=need_cancel,
                            send_nav_goal=cfg.storage_pre_entry,
                            reason='slot_aborted_retrying_pre_entry',
                        )

                    self._transition(MissionState.PATRULHA, SubPhase.PATROL_NAVIGATING)
                    goal = self._dispatch_patrol_goal(inp)
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        cancel_nav_goal=need_cancel,
                        send_nav_goal=goal,
                        release_vacuum=True,
                        reason='transport_slot_aborted',
                    )

                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    reason='transporting_to_storage_slot',
                )

            if self._sub_phase == SubPhase.TRANSPORT_DROP_RECOVERY:
                if (
                    inp.nav_status in (NavStatus.ACTIVE, NavStatus.CANCELING)
                    and self._sub_elapsed < cfg.nav_cancel_timeout_sec
                ):
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        publish_cmd_vel=False,
                        reason='drop_recovery_waiting_nav_cancel',
                    )

                self._quiet_elapsed += dt
                if self._quiet_elapsed < cfg.drop_recovery_settle_sec:
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        publish_cmd_vel=True,
                        cmd_v=0.0,
                        cmd_omega=0.0,
                        reason='drop_recovery_settling',
                    )

                if (
                    inp.robot_pose_map is not None
                    and self.is_in_storage_bay_inner(
                        Point2D(inp.robot_pose_map.x, inp.robot_pose_map.y)
                    )
                ):
                    self._collected_count += 1
                    self._advance_storage_slot()
                    self._prepare_retreat(inp)
                    self._transition(
                        MissionState.ARMAZENAMENTO, SubPhase.STORAGE_RETREATING
                    )
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        publish_cmd_vel=True,
                        cmd_v=-abs(cfg.retreat_speed_mps),
                        cmd_omega=0.0,
                        reason='dropped_inside_storage_bay_retreating',
                    )

                if self.is_candidate_valid(inp.part_candidate, inp.now_sec):
                    assert inp.part_candidate is not None
                    self._active_target_map = inp.part_candidate.point_map
                    self._approach_started = False
                    self._transition(
                        MissionState.APROXIMACAO_OBJETO,
                        SubPhase.APPROACH_ACTIVATING,
                    )
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        publish_cmd_vel=False,
                        approach_set_enabled=True,
                        reason='drop_recovery_reapproaching',
                    )

                self._transition(MissionState.PATRULHA, SubPhase.PATROL_NAVIGATING)
                goal = self._dispatch_patrol_goal(inp)
                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    publish_cmd_vel=False,
                    send_nav_goal=goal,
                    reason='drop_recovery_resume_patrol',
                )

        # ==================================================================
        # 5. ARMAZENAMENTO
        # ==================================================================
        if self._state == MissionState.ARMAZENAMENTO:
            if self._sub_phase == SubPhase.STORAGE_RELEASING:
                retry_release = False
                if (
                    inp.is_grasping
                    and not self._release_retried
                    and self._sub_elapsed >= 0.5 * cfg.release_timeout_sec
                ):
                    self._release_retried = True
                    retry_release = True

                if not inp.is_grasping:
                    self._release_quiet_elapsed += dt
                else:
                    self._release_quiet_elapsed = 0.0

                if (
                    self._release_quiet_elapsed >= cfg.release_confirm_sec
                    or self._sub_elapsed >= cfg.release_timeout_sec
                ):
                    self._collected_count += 1
                    self._advance_storage_slot()
                    self._transition(MissionState.ARMAZENAMENTO, SubPhase.STORAGE_SETTLE)
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        publish_cmd_vel=True,
                        cmd_v=0.0,
                        cmd_omega=0.0,
                        reason='part_released_settling',
                    )

                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    publish_cmd_vel=True,
                    cmd_v=0.0,
                    cmd_omega=0.0,
                    release_vacuum=retry_release,
                    reason='waiting_vacuum_release',
                )

            if self._sub_phase == SubPhase.STORAGE_SETTLE:
                if self._sub_elapsed >= cfg.release_settle_sec:
                    self._prepare_retreat(inp)
                    self._transition(
                        MissionState.ARMAZENAMENTO, SubPhase.STORAGE_RETREATING
                    )
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        publish_cmd_vel=True,
                        cmd_v=-abs(cfg.retreat_speed_mps),
                        cmd_omega=0.0,
                        reason='starting_safe_retreat',
                    )
                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    publish_cmd_vel=True,
                    cmd_v=0.0,
                    cmd_omega=0.0,
                    reason='settling_after_release',
                )

            if self._sub_phase == SubPhase.STORAGE_RETREATING:
                dist_backed = self._distance_backed(inp)
                stop_reason = ''
                if dist_backed >= self._retreat_target_dist_m:
                    stop_reason = 'retreat_distance_reached'
                elif (
                    inp.rear_obstacle_dist is not None
                    and inp.rear_obstacle_dist < cfg.retreat_rear_stop_dist_m
                ):
                    stop_reason = 'retreat_rear_obstacle_guard'
                elif self._sub_elapsed >= cfg.retreat_timeout_sec:
                    stop_reason = 'retreat_timeout'

                if stop_reason:
                    self._transition(MissionState.ARMAZENAMENTO, SubPhase.STORAGE_STOPPING)
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        publish_cmd_vel=True,
                        cmd_v=0.0,
                        cmd_omega=0.0,
                        reason=stop_reason,
                    )

                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    publish_cmd_vel=True,
                    cmd_v=-abs(cfg.retreat_speed_mps),
                    cmd_omega=0.0,
                    reason='retreating_from_storage_zone',
                )

            if self._sub_phase == SubPhase.STORAGE_STOPPING:
                if (
                    abs(inp.odom_v) <= cfg.stop_v_thresh
                    and abs(inp.odom_omega) <= cfg.stop_w_thresh
                ):
                    self._quiet_elapsed += dt
                else:
                    self._quiet_elapsed = 0.0

                if (
                    self._quiet_elapsed >= cfg.retreat_stop_sec
                    and self._sub_elapsed >= cfg.retreat_stop_sec
                ) or self._sub_elapsed >= 1.5:
                    self._cooldown_until_sec = inp.now_sec + cfg.post_storage_cooldown_sec
                    self._detection_elapsed = 0.0
                    self._transition(MissionState.PATRULHA, SubPhase.PATROL_NAVIGATING)
                    goal = self._dispatch_patrol_goal(inp)
                    return MissionOutput(
                        state=self._state,
                        sub_phase=self._sub_phase,
                        publish_cmd_vel=False,
                        send_nav_goal=goal,
                        reason='storage_complete_resuming_patrol',
                    )

                return MissionOutput(
                    state=self._state,
                    sub_phase=self._sub_phase,
                    publish_cmd_vel=True,
                    cmd_v=0.0,
                    cmd_omega=0.0,
                    reason='stopping_after_retreat',
                )

        # Fallback defensivo caso ocorra combinação imprevista
        self._transition(MissionState.PATRULHA, SubPhase.WAIT_READY)
        return MissionOutput(
            state=self._state,
            sub_phase=self._sub_phase,
            reason='fallback_reset',
        )
