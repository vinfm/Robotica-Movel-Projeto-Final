"""Máquina de estados finitos para posicionamento fino e acoplamento por sucção.

Implementada em Python puro (sem dependências do ROS) para permitir simulação
em malha fechada e testes unitários determinísticos de todos os cenários críticos
(alinhamento, aproximação, trava odométrica anti-oclusão, recuo seguro e captura).
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional

from .kinematics import (
    OdomTargetFilter,
    Point3D,
    Pose2D,
    SlewRateLimiter,
    TargetErrors,
    apply_min_magnitude,
    base_footprint_point_to_odom,
    braking_velocity_limit,
    clamp,
    compute_target_errors,
    odom_point_to_base_footprint,
    scheduled_linear_limit,
)


class ApproachState(Enum):
    """Estados operacionais do controlador fino de aproximação e sucção."""

    IDLE = "IDLE"
    WAITING_TARGET = "WAITING_TARGET"
    ALIGN = "ALIGN"
    APPROACH = "APPROACH"
    FINAL_LOCKED_APPROACH = "FINAL_LOCKED_APPROACH"
    BACKOFF = "BACKOFF"
    SETTLE = "SETTLE"
    CATCH = "CATCH"
    SUCCEEDED = "SUCCEEDED"
    FAILED = "FAILED"


@dataclass
class ApproachConfig:
    """Parâmetros geométricos, cinemáticos e de controle calibrados para o robô."""

    # Geometria do atuador em base_footprint (conforme vacuum_gripper.xacro)
    gripper_offset_x: float = 0.165
    gripper_offset_y: float = 0.0
    gripper_offset_z: float = 0.032
    suction_standoff_x: float = 0.018  # x_target = 0.183 m (folga de 1.6 cm sem colisão)
    min_safe_x: float = 0.172          # limite mínimo antes do contato físico (0.167 m)

    # Tolerâncias finais de posicionamento (garantem dist_3d <= 3 cm da especificação)
    x_tolerance: float = 0.006
    y_tolerance: float = 0.010
    yaw_tolerance: float = 0.08

    # Histerese de transição ALIGN <-> APPROACH
    align_enter_rad: float = 0.14      # ~8.0 graus
    align_exit_rad: float = 0.05       # ~2.9 graus

    # Ganhos proporcionais e saturações
    kp_linear: float = 0.55
    kp_angular: float = 1.60
    max_linear_vel_far: float = 0.14
    max_linear_vel_near: float = 0.05
    max_linear_vel_final: float = 0.04
    min_linear_vel: float = 0.015
    max_reverse_vel: float = 0.04
    near_distance_x: float = 0.32
    far_distance_x: float = 0.55

    max_angular_vel: float = 0.55
    max_angular_vel_final: float = 0.35
    min_angular_vel: float = 0.06

    # Limitadores de aceleração (suavização no diff_drive)
    max_linear_accel: float = 0.25
    max_angular_accel: float = 1.20

    # Filtro e trava em odom para compensar auto-oclusão pela ventosa
    enable_odom_lock: bool = True
    lock_distance_x: float = 0.260
    lock_dropout_distance_x: float = 0.32
    min_clean_samples: int = 3
    ema_alpha: float = 0.35
    max_jump_m: float = 0.15
    jump_confirm_frames: int = 3

    # Recuo seguro em desalinhamento próximo ou falha de captura
    close_backoff_x: float = 0.24
    close_lateral_backoff_y: float = 0.030
    backoff_distance_m: float = 0.14
    backoff_speed: float = 0.06
    backoff_timeout_sec: float = 3.5

    # Estabilização e acionamento do vácuo
    settle_duration_sec: float = 0.30
    settle_max_sec: float = 1.50
    settle_v_thresh: float = 0.008
    settle_w_thresh: float = 0.015
    catch_timeout_sec: float = 1.80
    grasp_confirm_sec: float = 0.25

    # Timeouts e tentativas
    wait_target_timeout_sec: float = 6.0
    target_loss_grace_sec: float = 1.0
    final_lock_timeout_sec: float = 8.0
    max_retries: int = 3

    # Escudo reativo contra colisão via LiDAR 2D (/scan)
    enable_scan_safety: bool = True
    safety_corridor_half_width_m: float = 0.175
    front_obstacle_stop_x_bf: float = 0.25
    rear_obstacle_stop_dist_bf: float = 0.24
    max_front_obstacle_retries: int = 1


@dataclass
class ControlInput:
    """Entradas amostradas em um ciclo de controle."""

    dt: float
    odom_pose: Pose2D
    odom_v: float
    odom_omega: float
    is_grasping: bool
    has_fresh_visual: bool
    visual_is_new_sample: bool = True
    part_bf_visual: Optional[Point3D] = None
    part_odom_visual: Optional[Point3D] = None
    locked_part_bf_from_tf: Optional[Point3D] = None
    front_obstacle_x_bf: Optional[float] = None
    rear_obstacle_dist_bf: Optional[float] = None


@dataclass
class ControlOutput:
    """Saídas produzidas por um ciclo da máquina de estados."""

    state: ApproachState
    publish_cmd_vel: bool
    v: float
    omega: float
    vacuum_command: Optional[bool] = None
    errors: Optional[TargetErrors] = None
    target_odom_locked: Optional[Point3D] = None
    reason: str = ""


class ApproachStateMachine:
    """Controlador em malha fechada para alinhamento, aproximação fina e sucção."""

    def __init__(self, config: Optional[ApproachConfig] = None) -> None:
        self.config = config or ApproachConfig()
        self._state: ApproachState = ApproachState.IDLE
        self._filter = OdomTargetFilter(
            alpha=self.config.ema_alpha,
            max_jump_m=self.config.max_jump_m,
            jump_confirm_frames=self.config.jump_confirm_frames,
        )
        self._slew = SlewRateLimiter(
            max_linear_accel=self.config.max_linear_accel,
            max_angular_accel=self.config.max_angular_accel,
        )

        self._state_elapsed: float = 0.0
        self._time_without_visual: float = 0.0
        self._settle_quiet_elapsed: float = 0.0
        self._grasp_confirm_elapsed: float = 0.0
        self._retry_count: int = 0
        self._front_obstacle_count: int = 0
        self._backoff_fail_on_complete: bool = False
        self._backoff_fail_reason: str = ""
        self._backoff_start_pose: Optional[Pose2D] = None
        self._last_visual_bf: Optional[Point3D] = None
        self._emit_terminal_stop: bool = False
        self._last_reason: str = "initialized"

    @property
    def state(self) -> ApproachState:
        """Estado corrente da máquina de estados."""
        return self._state

    @property
    def retry_count(self) -> int:
        """Número de tentativas de recuo/reaproximação executadas na missão atual."""
        return self._retry_count

    @property
    def locked_target_odom(self) -> Optional[Point3D]:
        """Pose da peça travada em ``odom``, caso a trava esteja ativa."""
        return self._filter.locked_pose

    @property
    def filtered_target_odom(self) -> Optional[Point3D]:
        """Pose filtrada da peça em ``odom``."""
        return self._filter.filtered_pose

    def update_gripper_offset(self, x: float, y: float, z: float) -> None:
        """Atualiza o deslocamento do efetuador obtido dinamicamente via TF2."""
        self.config.gripper_offset_x = float(x)
        self.config.gripper_offset_y = float(y)
        self.config.gripper_offset_z = float(z)

    def start(self) -> None:
        """Inicia ou reinicia uma sequência de aproximação e coleta."""
        self._filter = OdomTargetFilter(
            alpha=self.config.ema_alpha,
            max_jump_m=self.config.max_jump_m,
            jump_confirm_frames=self.config.jump_confirm_frames,
        )
        self._slew = SlewRateLimiter(
            max_linear_accel=self.config.max_linear_accel,
            max_angular_accel=self.config.max_angular_accel,
        )
        self._retry_count = 0
        self._front_obstacle_count = 0
        self._backoff_fail_on_complete = False
        self._backoff_fail_reason = ""
        self._last_visual_bf = None
        self._time_without_visual = 0.0
        self._emit_terminal_stop = False
        self._transition_to(ApproachState.WAITING_TARGET, "started")

    def stop(self) -> ControlOutput:
        """Desabilita o controlador sem desligar o vácuo (preserva peça acoplada)."""
        was_active = self._state not in (
            ApproachState.IDLE,
            ApproachState.SUCCEEDED,
            ApproachState.FAILED,
        )
        self._slew.reset(0.0, 0.0)
        self._filter.unlock()
        self._backoff_fail_on_complete = False
        self._backoff_fail_reason = ""
        self._emit_terminal_stop = False
        self._transition_to(ApproachState.IDLE, "stopped_by_caller")
        return ControlOutput(
            state=self._state,
            publish_cmd_vel=was_active,
            v=0.0,
            omega=0.0,
            vacuum_command=None,
            errors=None,
            target_odom_locked=None,
            reason=self._last_reason,
        )

    def _gripper_bf(self) -> Point3D:
        return Point3D(
            x=self.config.gripper_offset_x,
            y=self.config.gripper_offset_y,
            z=self.config.gripper_offset_z,
        )

    def _transition_to(self, new_state: ApproachState, reason: str) -> None:
        self._state = new_state
        self._state_elapsed = 0.0
        self._settle_quiet_elapsed = 0.0
        self._grasp_confirm_elapsed = 0.0
        self._last_reason = reason
        if new_state in (ApproachState.SUCCEEDED, ApproachState.FAILED):
            self._emit_terminal_stop = True
            self._slew.reset(0.0, 0.0)
        elif new_state in (ApproachState.SETTLE, ApproachState.CATCH):
            self._slew.reset(0.0, 0.0)

    def _enter_backoff(
        self, odom_pose: Pose2D, reason: str, vacuum_off: bool = False
    ) -> ControlOutput:
        self._retry_count += 1
        if self._retry_count > self.config.max_retries:
            self._filter.unlock()
            self._transition_to(ApproachState.FAILED, f"max_retries_exceeded:{reason}")
            self._emit_terminal_stop = False
            return ControlOutput(
                state=self._state,
                publish_cmd_vel=True,
                v=0.0,
                omega=0.0,
                vacuum_command=False if vacuum_off else None,
                reason=self._last_reason,
            )

        self._filter.reset()
        self._last_visual_bf = None
        self._backoff_fail_on_complete = False
        self._backoff_fail_reason = ""
        self._backoff_start_pose = odom_pose
        self._transition_to(ApproachState.BACKOFF, reason)
        self._emit_terminal_stop = False
        return ControlOutput(
            state=self._state,
            publish_cmd_vel=True,
            v=0.0,
            omega=0.0,
            vacuum_command=False if vacuum_off else None,
            reason=reason,
        )

    def _front_blocked(self, inp: ControlInput) -> bool:
        cfg = self.config
        return (
            cfg.enable_scan_safety
            and inp.front_obstacle_x_bf is not None
            and inp.front_obstacle_x_bf <= cfg.front_obstacle_stop_x_bf
        )

    def _rear_blocked(self, inp: ControlInput) -> bool:
        cfg = self.config
        return (
            cfg.enable_scan_safety
            and inp.rear_obstacle_dist_bf is not None
            and inp.rear_obstacle_dist_bf <= cfg.rear_obstacle_stop_dist_bf
        )

    def _enter_front_obstacle_backoff(
        self, inp: ControlInput, errors: TargetErrors
    ) -> ControlOutput:
        cfg = self.config
        self._slew.reset(0.0, 0.0)
        self._front_obstacle_count += 1
        exhausted = (self._front_obstacle_count > cfg.max_front_obstacle_retries) or (
            self._retry_count + 1 > cfg.max_retries
        )

        if exhausted and self._rear_blocked(inp):
            self._filter.unlock()
            self._backoff_fail_on_complete = False
            self._backoff_fail_reason = ""
            self._transition_to(ApproachState.FAILED, "front_obstacle_rear_blocked")
            self._emit_terminal_stop = False
            return ControlOutput(
                state=self._state,
                publish_cmd_vel=True,
                v=0.0,
                omega=0.0,
                errors=errors,
                reason="front_obstacle_rear_blocked",
            )

        if not exhausted:
            self._retry_count += 1
        self._backoff_fail_on_complete = exhausted
        self._backoff_fail_reason = "front_obstacle_detected" if exhausted else ""

        self._filter.reset()
        self._last_visual_bf = None
        self._backoff_start_pose = inp.odom_pose
        self._transition_to(ApproachState.BACKOFF, "front_obstacle_detected")
        self._emit_terminal_stop = False
        return ControlOutput(
            state=self._state,
            publish_cmd_vel=True,
            v=0.0,
            omega=0.0,
            errors=errors,
            reason="front_obstacle_detected",
        )

    def _guard_and_emit_approach_cmd(
        self,
        inp: ControlInput,
        part_bf: Point3D,
        errors: TargetErrors,
        dt: float,
        is_final: bool,
        locked_odom: Optional[Point3D],
        reason: str,
    ) -> ControlOutput:
        v_cmd, w_cmd = self._compute_approach_twist(
            part_bf, errors, dt, is_final=is_final
        )
        if self._front_blocked(inp) and v_cmd > 0.0:
            return self._enter_front_obstacle_backoff(inp, errors)
        if v_cmd < 0.0 and self._rear_blocked(inp):
            v_cmd = 0.0
            self._slew.last_v = 0.0
        return ControlOutput(
            state=self._state,
            publish_cmd_vel=True,
            v=v_cmd,
            omega=w_cmd,
            errors=errors,
            target_odom_locked=locked_odom,
            reason=reason,
        )

    @staticmethod
    def _is_visual_sane(part_bf: Optional[Point3D]) -> bool:
        if part_bf is None:
            return False
        if not (
            math.isfinite(part_bf.x)
            and math.isfinite(part_bf.y)
            and math.isfinite(part_bf.z)
        ):
            return False
        return 0.10 <= part_bf.x <= 2.50 and abs(part_bf.y) <= 1.50

    def _goal_reached(self, errors: TargetErrors) -> bool:
        cfg = self.config
        return (
            abs(errors.e_x) <= cfg.x_tolerance
            and abs(errors.e_y) <= cfg.y_tolerance
            and abs(errors.alpha) <= cfg.yaw_tolerance
        )

    def _compute_approach_twist(
        self, part_bf: Point3D, errors: TargetErrors, dt: float, is_final: bool
    ) -> tuple[float, float]:
        cfg = self.config
        v_max = (
            cfg.max_linear_vel_final
            if is_final
            else scheduled_linear_limit(
                part_bf.x,
                cfg.max_linear_vel_near,
                cfg.max_linear_vel_far,
                cfg.near_distance_x,
                cfg.far_distance_x,
            )
        )
        w_max = cfg.max_angular_vel_final if is_final else cfg.max_angular_vel

        if errors.e_x >= 0.0:
            heading_factor = max(0.0, math.cos(errors.alpha))
            v_raw = cfg.kp_linear * errors.e_x * heading_factor
            v_brake = braking_velocity_limit(errors.e_x, cfg.max_linear_accel)
            v_cap = min(v_max, v_brake)
            v_raw = clamp(v_raw, 0.0, v_cap)
            v_raw = apply_min_magnitude(
                v_raw,
                min(cfg.min_linear_vel, v_cap),
                errors.e_x > cfg.x_tolerance and v_cap > 1e-6,
            )
        else:
            v_raw = clamp(cfg.kp_linear * errors.e_x, -cfg.max_reverse_vel, 0.0)
            v_raw = apply_min_magnitude(
                v_raw,
                min(cfg.min_linear_vel, cfg.max_reverse_vel),
                errors.e_x < -cfg.x_tolerance,
            )

        omega_raw = clamp(cfg.kp_angular * errors.alpha, -w_max, w_max)
        omega_raw = apply_min_magnitude(
            omega_raw,
            cfg.min_angular_vel,
            abs(errors.e_y) > cfg.y_tolerance or abs(errors.alpha) > cfg.yaw_tolerance,
        )
        return self._slew.limit(v_raw, omega_raw, dt)

    def step(self, inp: ControlInput) -> ControlOutput:
        """Executa um passo síncrono da máquina de estados."""
        cfg = self.config
        dt = max(0.0, float(inp.dt))

        # Estados terminais / inativo nunca disputam /cmd_vel após a parada inicial.
        if self._state == ApproachState.IDLE:
            return ControlOutput(
                state=self._state,
                publish_cmd_vel=False,
                v=0.0,
                omega=0.0,
                reason=self._last_reason,
            )

        if self._state in (ApproachState.SUCCEEDED, ApproachState.FAILED):
            pub = self._emit_terminal_stop
            self._emit_terminal_stop = False
            return ControlOutput(
                state=self._state,
                publish_cmd_vel=pub,
                v=0.0,
                omega=0.0,
                target_odom_locked=self._filter.locked_pose,
                reason=self._last_reason,
            )

        self._state_elapsed += dt

        # ------------------------------------------------------------------
        # Estados sem feedback visual ativo: BACKOFF, SETTLE, CATCH
        # ------------------------------------------------------------------
        if self._state == ApproachState.BACKOFF:
            assert self._backoff_start_pose is not None
            dist_backed = math.hypot(
                inp.odom_pose.x - self._backoff_start_pose.x,
                inp.odom_pose.y - self._backoff_start_pose.y,
            )
            rear_blocked = self._rear_blocked(inp)
            if (
                rear_blocked
                or dist_backed >= cfg.backoff_distance_m
                or self._state_elapsed >= cfg.backoff_timeout_sec
            ):
                self._slew.reset(0.0, 0.0)
                fail_on_complete = self._backoff_fail_on_complete
                fail_reason = self._backoff_fail_reason
                self._backoff_fail_on_complete = False
                self._backoff_fail_reason = ""
                if fail_on_complete:
                    end_reason = (
                        f"{fail_reason}_rear_blocked" if rear_blocked else fail_reason
                    )
                    self._transition_to(ApproachState.FAILED, end_reason)
                    self._emit_terminal_stop = False
                    return ControlOutput(
                        state=self._state,
                        publish_cmd_vel=True,
                        v=0.0,
                        omega=0.0,
                        reason=end_reason,
                    )

                end_reason = (
                    "backoff_stopped_rear_obstacle"
                    if rear_blocked
                    else "backoff_complete"
                )
                self._transition_to(ApproachState.WAITING_TARGET, end_reason)
                return ControlOutput(
                    state=self._state,
                    publish_cmd_vel=True,
                    v=0.0,
                    omega=0.0,
                    reason=end_reason,
                )

            v_cmd, w_cmd = self._slew.limit(-cfg.backoff_speed, 0.0, dt)
            return ControlOutput(
                state=self._state,
                publish_cmd_vel=True,
                v=v_cmd,
                omega=w_cmd,
                reason="backing_off",
            )

        if self._state == ApproachState.SETTLE:
            if (
                abs(inp.odom_v) <= cfg.settle_v_thresh
                and abs(inp.odom_omega) <= cfg.settle_w_thresh
            ):
                self._settle_quiet_elapsed += dt
            else:
                self._settle_quiet_elapsed = 0.0

            if (
                self._settle_quiet_elapsed >= cfg.settle_duration_sec
                or self._state_elapsed >= cfg.settle_max_sec
            ):
                self._transition_to(ApproachState.CATCH, "settled_activating_vacuum")
                return ControlOutput(
                    state=self._state,
                    publish_cmd_vel=True,
                    v=0.0,
                    omega=0.0,
                    vacuum_command=True,
                    target_odom_locked=self._filter.locked_pose,
                    reason="settled_activating_vacuum",
                )

            return ControlOutput(
                state=self._state,
                publish_cmd_vel=True,
                v=0.0,
                omega=0.0,
                target_odom_locked=self._filter.locked_pose,
                reason="settling",
            )

        if self._state == ApproachState.CATCH:
            if inp.is_grasping:
                self._grasp_confirm_elapsed += dt
            else:
                self._grasp_confirm_elapsed = 0.0

            if self._grasp_confirm_elapsed >= cfg.grasp_confirm_sec:
                self._transition_to(ApproachState.SUCCEEDED, "grasp_confirmed")
                self._emit_terminal_stop = False
                return ControlOutput(
                    state=self._state,
                    publish_cmd_vel=True,
                    v=0.0,
                    omega=0.0,
                    target_odom_locked=self._filter.locked_pose,
                    reason="grasp_confirmed",
                )

            if self._state_elapsed >= cfg.catch_timeout_sec:
                return self._enter_backoff(
                    inp.odom_pose,
                    reason="catch_timeout_retry",
                    vacuum_off=True,
                )

            return ControlOutput(
                state=self._state,
                publish_cmd_vel=True,
                v=0.0,
                omega=0.0,
                target_odom_locked=self._filter.locked_pose,
                reason="waiting_grasp_confirmation",
            )

        # ------------------------------------------------------------------
        # FINAL_LOCKED_APPROACH: usa exclusivamente a pose travada em odom
        # ------------------------------------------------------------------
        if self._state == ApproachState.FINAL_LOCKED_APPROACH:
            locked_odom = self._filter.locked_pose
            if locked_odom is None:
                self._transition_to(ApproachState.FAILED, "missing_locked_pose")
                self._emit_terminal_stop = False
                return ControlOutput(
                    state=self._state,
                    publish_cmd_vel=True,
                    v=0.0,
                    omega=0.0,
                    reason="missing_locked_pose",
                )

            if self._state_elapsed >= cfg.final_lock_timeout_sec:
                self._filter.unlock()
                self._transition_to(ApproachState.FAILED, "final_lock_timeout")
                self._emit_terminal_stop = False
                return ControlOutput(
                    state=self._state,
                    publish_cmd_vel=True,
                    v=0.0,
                    omega=0.0,
                    target_odom_locked=locked_odom,
                    reason="final_lock_timeout",
                )

            part_bf = (
                inp.locked_part_bf_from_tf
                if inp.locked_part_bf_from_tf is not None
                else odom_point_to_base_footprint(locked_odom, inp.odom_pose)
            )
            errors = compute_target_errors(part_bf, self._gripper_bf(), cfg.suction_standoff_x)

            # Proteção de segurança contra colisão ou desalinhamento próximo
            if part_bf.x < cfg.close_backoff_x and abs(errors.e_y) > cfg.close_lateral_backoff_y:
                return self._enter_backoff(inp.odom_pose, "close_lateral_misalignment_locked")

            if part_bf.x < cfg.min_safe_x:
                if abs(errors.e_y) <= cfg.y_tolerance:
                    self._transition_to(ApproachState.SETTLE, "min_safe_x_aligned")
                    return ControlOutput(
                        state=self._state,
                        publish_cmd_vel=True,
                        v=0.0,
                        omega=0.0,
                        errors=errors,
                        target_odom_locked=locked_odom,
                        reason="min_safe_x_aligned",
                    )
                return self._enter_backoff(inp.odom_pose, "min_safe_x_misaligned")

            if self._goal_reached(errors):
                self._transition_to(ApproachState.SETTLE, "goal_reached_locked")
                return ControlOutput(
                    state=self._state,
                    publish_cmd_vel=True,
                    v=0.0,
                    omega=0.0,
                    errors=errors,
                    target_odom_locked=locked_odom,
                    reason="goal_reached_locked",
                )

            return self._guard_and_emit_approach_cmd(
                inp=inp,
                part_bf=part_bf,
                errors=errors,
                dt=dt,
                is_final=True,
                locked_odom=locked_odom,
                reason="final_locked_approaching",
            )

        # ------------------------------------------------------------------
        # Estados com percepção visual ativa: WAITING_TARGET, ALIGN, APPROACH
        # ------------------------------------------------------------------
        visual_valid = inp.has_fresh_visual and self._is_visual_sane(inp.part_bf_visual)

        pre_filtered_bf = (
            odom_point_to_base_footprint(self._filter.filtered_pose, inp.odom_pose)
            if self._filter.filtered_pose is not None
            else None
        )

        if visual_valid:
            assert inp.part_bf_visual is not None
            self._time_without_visual = 0.0
            self._last_visual_bf = inp.part_bf_visual

            # Só alimenta o filtro odométrico fora da zona de oclusão pela ventosa
            if (
                inp.visual_is_new_sample
                and inp.part_bf_visual.x >= cfg.lock_distance_x
                and (pre_filtered_bf is None or pre_filtered_bf.x >= cfg.lock_distance_x)
            ):
                part_odom = (
                    inp.part_odom_visual
                    if inp.part_odom_visual is not None
                    else base_footprint_point_to_odom(inp.part_bf_visual, inp.odom_pose)
                )
                self._filter.update(part_odom)
        else:
            self._time_without_visual += dt

        if self._state == ApproachState.WAITING_TARGET:
            if not visual_valid:
                if self._state_elapsed >= cfg.wait_target_timeout_sec:
                    self._transition_to(ApproachState.FAILED, "target_wait_timeout")
                    self._emit_terminal_stop = False
                    return ControlOutput(
                        state=self._state,
                        publish_cmd_vel=True,
                        v=0.0,
                        omega=0.0,
                        reason="target_wait_timeout",
                    )
                return ControlOutput(
                    state=self._state,
                    publish_cmd_vel=True,
                    v=0.0,
                    omega=0.0,
                    reason="waiting_for_target",
                )

            assert inp.part_bf_visual is not None
            active_bf = (
                odom_point_to_base_footprint(self._filter.filtered_pose, inp.odom_pose)
                if self._filter.filtered_pose is not None
                else inp.part_bf_visual
            )
            errors = compute_target_errors(active_bf, self._gripper_bf(), cfg.suction_standoff_x)

            if active_bf.x < cfg.close_backoff_x and abs(errors.e_y) > cfg.close_lateral_backoff_y:
                return self._enter_backoff(inp.odom_pose, "close_lateral_misalignment_init")

            if active_bf.x < cfg.min_safe_x:
                if abs(errors.e_y) <= cfg.y_tolerance:
                    self._transition_to(ApproachState.SETTLE, "already_at_gripper")
                    return ControlOutput(
                        state=self._state,
                        publish_cmd_vel=True,
                        v=0.0,
                        omega=0.0,
                        errors=errors,
                        reason="already_at_gripper",
                    )
                return self._enter_backoff(inp.odom_pose, "too_close_misaligned_init")

            if self._goal_reached(errors):
                self._transition_to(ApproachState.SETTLE, "already_in_tolerance")
                return ControlOutput(
                    state=self._state,
                    publish_cmd_vel=True,
                    v=0.0,
                    omega=0.0,
                    errors=errors,
                    reason="already_in_tolerance",
                )

            if abs(errors.alpha) > cfg.align_enter_rad:
                self._transition_to(ApproachState.ALIGN, "target_acquired_aligning")
            else:
                self._transition_to(ApproachState.APPROACH, "target_acquired_approaching")

        # Checagem de disparo da trava em odom (em ALIGN ou APPROACH)
        filtered_bf = (
            odom_point_to_base_footprint(self._filter.filtered_pose, inp.odom_pose)
            if self._filter.filtered_pose is not None
            else None
        )
        lock_by_distance = self._state == ApproachState.APPROACH and (
            (filtered_bf is not None and filtered_bf.x < cfg.lock_distance_x)
            or (
                visual_valid
                and self._last_visual_bf is not None
                and self._last_visual_bf.x < cfg.lock_distance_x
            )
        )
        lock_by_dropout = not visual_valid and (
            (filtered_bf is not None and filtered_bf.x < cfg.lock_dropout_distance_x)
            or (
                self._last_visual_bf is not None
                and self._last_visual_bf.x < cfg.lock_dropout_distance_x
            )
        )
        if (
            cfg.enable_odom_lock
            and self._filter.is_ready(cfg.min_clean_samples)
            and (lock_by_distance or lock_by_dropout)
        ):
            locked_odom = self._filter.lock()
            assert locked_odom is not None
            self._transition_to(ApproachState.FINAL_LOCKED_APPROACH, "odom_pose_locked")
            part_bf = (
                inp.locked_part_bf_from_tf
                if inp.locked_part_bf_from_tf is not None
                else odom_point_to_base_footprint(locked_odom, inp.odom_pose)
            )
            errors = compute_target_errors(part_bf, self._gripper_bf(), cfg.suction_standoff_x)

            if part_bf.x < cfg.close_backoff_x and abs(errors.e_y) > cfg.close_lateral_backoff_y:
                return self._enter_backoff(inp.odom_pose, "close_lateral_on_lock")
            if self._goal_reached(errors):
                self._transition_to(ApproachState.SETTLE, "goal_reached_on_lock")
                return ControlOutput(
                    state=self._state,
                    publish_cmd_vel=True,
                    v=0.0,
                    omega=0.0,
                    errors=errors,
                    target_odom_locked=locked_odom,
                    reason="goal_reached_on_lock",
                )

            return self._guard_and_emit_approach_cmd(
                inp=inp,
                part_bf=part_bf,
                errors=errors,
                dt=dt,
                is_final=True,
                locked_odom=locked_odom,
                reason="odom_pose_locked",
            )

        # Tratamento de perda temporária de visão em ALIGN / APPROACH
        if not visual_valid:
            if self._time_without_visual > cfg.target_loss_grace_sec:
                self._transition_to(ApproachState.FAILED, "target_lost")
                self._emit_terminal_stop = False
                return ControlOutput(
                    state=self._state,
                    publish_cmd_vel=True,
                    v=0.0,
                    omega=0.0,
                    reason="target_lost",
                )

            if self._filter.filtered_pose is None:
                v_cmd, w_cmd = self._slew.limit(0.0, 0.0, dt)
                return ControlOutput(
                    state=self._state,
                    publish_cmd_vel=True,
                    v=v_cmd,
                    omega=w_cmd,
                    reason="visual_grace_hold",
                )

        # Pose ativa para controle em ALIGN / APPROACH
        if self._filter.filtered_pose is not None:
            active_bf = odom_point_to_base_footprint(self._filter.filtered_pose, inp.odom_pose)
        else:
            assert inp.part_bf_visual is not None
            active_bf = inp.part_bf_visual

        errors = compute_target_errors(active_bf, self._gripper_bf(), cfg.suction_standoff_x)

        # Salvaguardas de proximidade antes de comandar movimento
        if active_bf.x < cfg.close_backoff_x and abs(errors.e_y) > cfg.close_lateral_backoff_y:
            return self._enter_backoff(inp.odom_pose, "close_lateral_misalignment")

        if active_bf.x < cfg.min_safe_x:
            if abs(errors.e_y) <= cfg.y_tolerance:
                self._transition_to(ApproachState.SETTLE, "min_safe_x_aligned")
                return ControlOutput(
                    state=self._state,
                    publish_cmd_vel=True,
                    v=0.0,
                    omega=0.0,
                    errors=errors,
                    reason="min_safe_x_aligned",
                )
            return self._enter_backoff(inp.odom_pose, "min_safe_x_misaligned")

        if self._goal_reached(errors):
            self._transition_to(ApproachState.SETTLE, "goal_reached")
            return ControlOutput(
                state=self._state,
                publish_cmd_vel=True,
                v=0.0,
                omega=0.0,
                errors=errors,
                reason="goal_reached",
            )

        if self._state == ApproachState.ALIGN:
            if abs(errors.alpha) <= cfg.align_exit_rad:
                self._transition_to(ApproachState.APPROACH, "aligned_approaching")
            else:
                omega_raw = clamp(
                    cfg.kp_angular * errors.alpha,
                    -cfg.max_angular_vel,
                    cfg.max_angular_vel,
                )
                omega_raw = apply_min_magnitude(
                    omega_raw,
                    cfg.min_angular_vel,
                    abs(errors.alpha) > cfg.yaw_tolerance,
                )
                v_cmd, w_cmd = self._slew.limit(0.0, omega_raw, dt)
                return ControlOutput(
                    state=self._state,
                    publish_cmd_vel=True,
                    v=v_cmd,
                    omega=w_cmd,
                    errors=errors,
                    reason="aligning",
                )

        # Estado APPROACH
        if abs(errors.alpha) > cfg.align_enter_rad:
            self._transition_to(ApproachState.ALIGN, "realigning_heading")
            omega_raw = clamp(
                cfg.kp_angular * errors.alpha,
                -cfg.max_angular_vel,
                cfg.max_angular_vel,
            )
            omega_raw = apply_min_magnitude(
                omega_raw,
                cfg.min_angular_vel,
                abs(errors.alpha) > cfg.yaw_tolerance,
            )
            v_cmd, w_cmd = self._slew.limit(0.0, omega_raw, dt)
            return ControlOutput(
                state=self._state,
                publish_cmd_vel=True,
                v=v_cmd,
                omega=w_cmd,
                errors=errors,
                reason="realigning_heading",
            )

        return self._guard_and_emit_approach_cmd(
            inp=inp,
            part_bf=active_bf,
            errors=errors,
            dt=dt,
            is_final=False,
            locked_odom=None,
            reason="approaching",
        )
