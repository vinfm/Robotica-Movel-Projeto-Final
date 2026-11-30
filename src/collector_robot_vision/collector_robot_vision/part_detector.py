"""Pipeline de segmentacao HSV, filtragem geometrica, rastreamento e debug visual."""

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .geometry_projection import (
    CameraIntrinsics,
    LidarScan2D,
    estimate_physical_size,
    is_occluded_by_lidar,
    project_pixel_to_plane,
)


@dataclass(frozen=True)
class ColorHsvSpec:
    """Definicao de faixas HSV e metadados visuais de uma classe de peca."""

    name: str
    shape: str
    draw_bgr: Tuple[int, int, int]
    ranges: Tuple[Tuple[Tuple[int, int, int], Tuple[int, int, int]], ...]


def default_color_specs() -> Dict[str, ColorHsvSpec]:
    """Retorna os limiares HSV calibrados para as pecas do collector_robot_sim."""
    return {
        'red': ColorHsvSpec(
            name='red',
            shape='cube',
            draw_bgr=(40, 40, 245),
            ranges=(
                ((0, 208, 80), (4, 255, 255)),
                ((176, 208, 80), (179, 255, 255)),
            ),
        ),
        'green': ColorHsvSpec(
            name='green',
            shape='cylinder',
            draw_bgr=(40, 220, 60),
            ranges=(((50, 190, 75), (74, 255, 255)),),
        ),
        'blue': ColorHsvSpec(
            name='blue',
            shape='cube',
            draw_bgr=(245, 110, 40),
            ranges=(((110, 190, 75), (126, 255, 255)),),
        ),
    }


@dataclass
class DetectorConfig:
    """Hiperparametros de segmentacao, projecao 3D e estabilizacao temporal."""

    enabled_colors: Tuple[str, ...] = ('red', 'green', 'blue')
    color_specs: Dict[str, ColorHsvSpec] = field(default_factory=default_color_specs)

    blur_kernel_size: int = 3
    morph_open_kernel: int = 5
    morph_close_kernel: int = 5

    min_area_px: float = 80.0
    max_area_px: float = 120000.0
    min_solidity: float = 0.65
    min_aspect_ratio: float = 0.35
    max_aspect_ratio: float = 2.80

    target_plane_z: float = 0.025
    min_range_m: float = 0.08
    max_range_m: float = 2.50
    min_physical_size_m: float = 0.015
    max_physical_size_m: float = 0.110
    min_max_physical_dim_m: float = 0.020

    enable_lidar_obstacle_filter: bool = True
    lidar_obstacle_margin_m: float = 0.06
    lidar_angular_window_rad: float = 0.06

    gripper_x_base: float = 0.165
    gripper_y_base: float = 0.0

    roi_top_ratio: float = 0.0
    roi_bottom_ratio: float = 1.0
    roi_left_ratio: float = 0.0
    roi_right_ratio: float = 1.0

    min_confirm_frames: int = 3
    # Alpha alto reduz atraso de fase no frame movel base_footprint quando
    # acoplado ao filtro EMA em odom do controlador de aproximacao.
    ema_alpha: float = 0.85
    hysteresis_bonus_m: float = 0.05
    max_track_jump_m: float = 0.20
    max_lost_sec: float = 0.25
    ignore_when_grasping: bool = True


@dataclass(frozen=True)
class PartCandidate:
    """Candidato validado no frame atual antes da selecao e suavizacao temporal."""

    color: str
    shape: str
    u: float
    v: float
    area_px: float
    solidity: float
    bbox: Tuple[int, int, int, int]
    x_base: float
    y_base: float
    z_base: float
    depth_opt: float
    dist_to_gripper: float
    est_width_m: float
    est_height_m: float
    contour: np.ndarray


@dataclass
class DetectionResult:
    """Saida consolidada de um frame processado pelo PartDetector."""

    detected: bool
    confirmed: bool
    grasping_paused: bool
    status_text: str
    color: str
    shape: str
    x_base: float
    y_base: float
    z_base: float
    dist_to_gripper: float
    candidates: List[PartCandidate]
    selected_candidate: Optional[PartCandidate]
    combined_mask: np.ndarray
    debug_image: Optional[np.ndarray]
    lidar_rejected_count: int = 0


class PartDetector:
    """Detector de pecas coloridas com projecao planar e rastreador EMA."""

    def __init__(self, config: Optional[DetectorConfig] = None) -> None:
        self.config = config or DetectorConfig()
        self._candidate_streak: int = 0
        self._confirmed: bool = False
        self._last_seen_sec: Optional[float] = None
        self._tracked_color: Optional[str] = None
        self._tracked_shape: Optional[str] = None
        self._filtered_x: Optional[float] = None
        self._filtered_y: Optional[float] = None
        self._filtered_z: float = self.config.target_plane_z
        self._last_candidate: Optional[PartCandidate] = None

    def reset_tracker(self) -> None:
        """Limpa o estado do rastreador temporal e do filtro EMA."""
        self._candidate_streak = 0
        self._confirmed = False
        self._last_seen_sec = None
        self._tracked_color = None
        self._tracked_shape = None
        self._filtered_x = None
        self._filtered_y = None
        self._filtered_z = self.config.target_plane_z
        self._last_candidate = None

    def _compute_roi_bounds(self, width: int, height: int) -> Tuple[int, int, int, int]:
        x0 = max(0, min(width - 1, int(round(self.config.roi_left_ratio * width))))
        x1 = max(x0 + 1, min(width, int(round(self.config.roi_right_ratio * width))))
        y0 = max(0, min(height - 1, int(round(self.config.roi_top_ratio * height))))
        y1 = max(y0 + 1, min(height, int(round(self.config.roi_bottom_ratio * height))))
        return (x0, y0, x1, y1)

    @staticmethod
    def _odd_kernel_size(size: int) -> int:
        if size <= 1:
            return 1
        return size if size % 2 == 1 else size + 1

    def _build_color_mask(self, hsv_roi: np.ndarray, spec: ColorHsvSpec) -> np.ndarray:
        mask = np.zeros(hsv_roi.shape[:2], dtype=np.uint8)
        for lower, upper in spec.ranges:
            lower_arr = np.asarray(lower, dtype=np.uint8)
            upper_arr = np.asarray(upper, dtype=np.uint8)
            mask = cv2.bitwise_or(mask, cv2.inRange(hsv_roi, lower_arr, upper_arr))

        if self.config.morph_open_kernel > 1:
            k_open = cv2.getStructuringElement(
                cv2.MORPH_ELLIPSE,
                (self.config.morph_open_kernel, self.config.morph_open_kernel),
            )
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k_open)

        if self.config.morph_close_kernel > 1:
            k_close = cv2.getStructuringElement(
                cv2.MORPH_ELLIPSE,
                (self.config.morph_close_kernel, self.config.morph_close_kernel),
            )
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k_close)

        return mask

    def _extract_candidates_for_color(
        self,
        mask_roi: np.ndarray,
        spec: ColorHsvSpec,
        roi_offset: Tuple[int, int],
        intrinsics: CameraIntrinsics,
        cam_origin_base: Sequence[float],
        rot_base_from_opt: np.ndarray,
        lidar_scan: Optional[LidarScan2D] = None,
    ) -> Tuple[List[PartCandidate], int]:
        contours, _ = cv2.findContours(
            mask_roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        roi_x0, roi_y0 = roi_offset
        candidates: List[PartCandidate] = []
        rejected_by_lidar = 0

        for contour in contours:
            area_px = float(cv2.contourArea(contour))
            if area_px < self.config.min_area_px or area_px > self.config.max_area_px:
                continue

            hull = cv2.convexHull(contour)
            hull_area = float(cv2.contourArea(hull))
            if hull_area <= 1e-6:
                continue
            solidity = area_px / hull_area
            if solidity < self.config.min_solidity:
                continue

            x_box, y_box, w_box, h_box = cv2.boundingRect(contour)
            if h_box <= 0 or w_box <= 0:
                continue
            aspect_ratio = float(w_box) / float(h_box)
            if (
                aspect_ratio < self.config.min_aspect_ratio
                or aspect_ratio > self.config.max_aspect_ratio
            ):
                continue

            moments = cv2.moments(contour)
            if moments['m00'] <= 1e-6:
                continue
            u = (moments['m10'] / moments['m00']) + roi_x0
            v = (moments['m01'] / moments['m00']) + roi_y0

            projected = project_pixel_to_plane(
                u=u,
                v=v,
                intrinsics=intrinsics,
                cam_origin_base=cam_origin_base,
                rot_base_from_opt=rot_base_from_opt,
                plane_z=self.config.target_plane_z,
                min_range=self.config.min_range_m,
                max_range=self.config.max_range_m,
            )
            if projected is None:
                continue

            est_w_m, est_h_m = estimate_physical_size(
                w_box, h_box, projected.depth_opt, intrinsics
            )
            min_dim = min(est_w_m, est_h_m)
            max_dim = max(est_w_m, est_h_m)
            if (
                min_dim < self.config.min_physical_size_m
                or max_dim < self.config.min_max_physical_dim_m
                or max_dim > self.config.max_physical_size_m
            ):
                continue

            if (
                self.config.enable_lidar_obstacle_filter
                and lidar_scan is not None
                and is_occluded_by_lidar(
                    x_base=projected.x,
                    y_base=projected.y,
                    scan=lidar_scan,
                    margin_m=self.config.lidar_obstacle_margin_m,
                    angular_window_rad=self.config.lidar_angular_window_rad,
                )
            ):
                rejected_by_lidar += 1
                continue

            dist_to_gripper = math.hypot(
                projected.x - self.config.gripper_x_base,
                projected.y - self.config.gripper_y_base,
            )
            full_contour = contour.copy()
            full_contour[:, 0, 0] += roi_x0
            full_contour[:, 0, 1] += roi_y0

            candidates.append(
                PartCandidate(
                    color=spec.name,
                    shape=spec.shape,
                    u=float(u),
                    v=float(v),
                    area_px=area_px,
                    solidity=solidity,
                    bbox=(x_box + roi_x0, y_box + roi_y0, w_box, h_box),
                    x_base=projected.x,
                    y_base=projected.y,
                    z_base=projected.z,
                    depth_opt=projected.depth_opt,
                    dist_to_gripper=dist_to_gripper,
                    est_width_m=est_w_m,
                    est_height_m=est_h_m,
                    contour=full_contour,
                )
            )

        return (candidates, rejected_by_lidar)

    def _select_target(self, candidates: List[PartCandidate]) -> Optional[PartCandidate]:
        if not candidates:
            return None

        def score(candidate: PartCandidate) -> Tuple[float, float, str]:
            effective_dist = candidate.dist_to_gripper
            if (
                self._tracked_color == candidate.color
                and self._filtered_x is not None
                and self._filtered_y is not None
            ):
                jump = math.hypot(
                    candidate.x_base - self._filtered_x,
                    candidate.y_base - self._filtered_y,
                )
                if jump <= self.config.max_track_jump_m:
                    effective_dist -= self.config.hysteresis_bonus_m
            return (effective_dist, candidate.dist_to_gripper, candidate.color)

        return min(candidates, key=score)

    def _update_tracker(
        self, selected: Optional[PartCandidate], timestamp_sec: float
    ) -> Tuple[bool, bool, str]:
        if self._last_seen_sec is not None and timestamp_sec < self._last_seen_sec:
            self.reset_tracker()

        if selected is not None:
            same_track = (
                self._tracked_color == selected.color
                and self._filtered_x is not None
                and self._filtered_y is not None
                and math.hypot(
                    selected.x_base - self._filtered_x,
                    selected.y_base - self._filtered_y,
                )
                <= self.config.max_track_jump_m
            )

            if same_track:
                alpha = max(0.01, min(1.0, float(self.config.ema_alpha)))
                self._candidate_streak += 1
                self._filtered_x = alpha * selected.x_base + (1.0 - alpha) * self._filtered_x
                self._filtered_y = alpha * selected.y_base + (1.0 - alpha) * self._filtered_y
            else:
                self._candidate_streak = 1
                self._confirmed = False
                self._filtered_x = selected.x_base
                self._filtered_y = selected.y_base

            self._tracked_color = selected.color
            self._tracked_shape = selected.shape
            self._filtered_z = selected.z_base
            self._last_seen_sec = timestamp_sec
            self._last_candidate = selected

            if self._candidate_streak >= self.config.min_confirm_frames:
                self._confirmed = True

            status = 'CONFIRMED' if self._confirmed else (
                f'TRACKING {self._candidate_streak}/{self.config.min_confirm_frames}'
            )
            return (True, self._confirmed, status)

        if (
            self._confirmed
            and self._last_seen_sec is not None
            and (timestamp_sec - self._last_seen_sec) <= self.config.max_lost_sec
        ):
            return (True, True, 'HOLDING')

        self.reset_tracker()
        return (False, False, 'SEARCHING')

    def _render_debug_image(
        self,
        bgr_image: np.ndarray,
        roi_bounds: Tuple[int, int, int, int],
        candidates: List[PartCandidate],
        selected: Optional[PartCandidate],
        confirmed: bool,
        status_text: str,
    ) -> np.ndarray:
        canvas = bgr_image.copy()
        height, width = canvas.shape[:2]
        x0, y0, x1, y1 = roi_bounds
        if x0 > 0 or y0 > 0 or x1 < width or y1 < height:
            cv2.rectangle(canvas, (x0, y0), (x1 - 1, y1 - 1), (180, 180, 180), 1)

        for candidate in candidates:
            spec = self.config.color_specs[candidate.color]
            is_selected = candidate is selected
            thickness = 2 if is_selected else 1
            cv2.drawContours(canvas, [candidate.contour], -1, spec.draw_bgr, thickness)

            bx, by, bw, bh = candidate.bbox
            cv2.rectangle(canvas, (bx, by), (bx + bw, by + bh), spec.draw_bgr, thickness)

            cu, cv_px = int(round(candidate.u)), int(round(candidate.v))
            cross_color = (0, 255, 255) if is_selected else spec.draw_bgr
            cv2.drawMarker(
                canvas,
                (cu, cv_px),
                cross_color,
                markerType=cv2.MARKER_CROSS,
                markerSize=12 if is_selected else 8,
                thickness=2 if is_selected else 1,
            )

            label = f'{candidate.color} ({candidate.x_base:.2f}, {candidate.y_base:.2f})m'
            label_y = by - 6 if by > 18 else by + bh + 14
            cv2.putText(
                canvas,
                label,
                (max(2, bx), min(height - 4, label_y)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.42,
                cross_color,
                1,
                cv2.LINE_AA,
            )

        overlay = canvas.copy()
        cv2.rectangle(overlay, (0, 0), (width, 46), (20, 20, 20), -1)
        cv2.addWeighted(overlay, 0.65, canvas, 0.35, 0.0, canvas)
        banner_color = (0, 220, 90) if confirmed else (0, 200, 255)
        if status_text in ('SEARCHING', 'GRASPING_PAUSED'):
            banner_color = (180, 180, 180) if status_text == 'SEARCHING' else (0, 165, 255)

        cv2.putText(
            canvas,
            f'STATUS: {status_text} | CANDIDATES: {len(candidates)}',
            (8, 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            banner_color,
            1,
            cv2.LINE_AA,
        )

        if self._filtered_x is not None and self._filtered_y is not None:
            dist_gripper = math.hypot(
                self._filtered_x - self.config.gripper_x_base,
                self._filtered_y - self.config.gripper_y_base,
            )
            detail = (
                f'ALVO: {self._tracked_color} ({self._tracked_shape}) | '
                f'base=({self._filtered_x:.3f}, {self._filtered_y:.3f})m | '
                f'd_vac={dist_gripper:.3f}m'
            )
        else:
            detail = 'ALVO: nenhum'

        cv2.putText(
            canvas,
            detail,
            (8, 38),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (235, 235, 235),
            1,
            cv2.LINE_AA,
        )
        return canvas

    def process(
        self,
        bgr_image: np.ndarray,
        intrinsics: CameraIntrinsics,
        cam_origin_base: Sequence[float],
        rot_base_from_opt: np.ndarray,
        timestamp_sec: float,
        grasping: bool = False,
        render_debug: bool = True,
        lidar_scan: Optional[LidarScan2D] = None,
    ) -> DetectionResult:
        """Executa o pipeline completo de visao computacional sobre um frame BGR."""
        height, width = bgr_image.shape[:2]
        roi_bounds = self._compute_roi_bounds(width, height)
        x0, y0, x1, y1 = roi_bounds
        combined_mask = np.zeros((height, width), dtype=np.uint8)

        if grasping and self.config.ignore_when_grasping:
            self.reset_tracker()
            debug_img = (
                self._render_debug_image(
                    bgr_image, roi_bounds, [], None, False, 'GRASPING_PAUSED'
                )
                if render_debug
                else None
            )
            return DetectionResult(
                detected=False,
                confirmed=False,
                grasping_paused=True,
                status_text='GRASPING_PAUSED',
                color='',
                shape='',
                x_base=0.0,
                y_base=0.0,
                z_base=self.config.target_plane_z,
                dist_to_gripper=0.0,
                candidates=[],
                selected_candidate=None,
                combined_mask=combined_mask,
                debug_image=debug_img,
                lidar_rejected_count=0,
            )

        roi_bgr = bgr_image[y0:y1, x0:x1]
        blur_k = self._odd_kernel_size(self.config.blur_kernel_size)
        if blur_k > 1:
            roi_bgr = cv2.GaussianBlur(roi_bgr, (blur_k, blur_k), 0)
        hsv_roi = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)

        candidates: List[PartCandidate] = []
        roi_combined_mask = np.zeros(hsv_roi.shape[:2], dtype=np.uint8)
        total_lidar_rejected = 0

        for color_name in self.config.enabled_colors:
            spec = self.config.color_specs.get(color_name)
            if spec is None:
                continue
            color_mask = self._build_color_mask(hsv_roi, spec)
            roi_combined_mask = cv2.bitwise_or(roi_combined_mask, color_mask)
            color_candidates, rejected_count = self._extract_candidates_for_color(
                mask_roi=color_mask,
                spec=spec,
                roi_offset=(x0, y0),
                intrinsics=intrinsics,
                cam_origin_base=cam_origin_base,
                rot_base_from_opt=rot_base_from_opt,
                lidar_scan=lidar_scan,
            )
            candidates.extend(color_candidates)
            total_lidar_rejected += rejected_count

        combined_mask[y0:y1, x0:x1] = roi_combined_mask
        selected = self._select_target(candidates)
        detected, confirmed, status_text = self._update_tracker(selected, timestamp_sec)

        out_x = float(self._filtered_x) if self._filtered_x is not None else 0.0
        out_y = float(self._filtered_y) if self._filtered_y is not None else 0.0
        out_z = float(self._filtered_z)
        out_dist = (
            math.hypot(out_x - self.config.gripper_x_base, out_y - self.config.gripper_y_base)
            if detected
            else 0.0
        )

        debug_img = (
            self._render_debug_image(
                bgr_image, roi_bounds, candidates, selected, confirmed, status_text
            )
            if render_debug
            else None
        )

        return DetectionResult(
            detected=detected,
            confirmed=confirmed,
            grasping_paused=False,
            status_text=status_text,
            color=self._tracked_color or '',
            shape=self._tracked_shape or '',
            x_base=out_x,
            y_base=out_y,
            z_base=out_z,
            dist_to_gripper=out_dist,
            candidates=candidates,
            selected_candidate=selected,
            combined_mask=combined_mask,
            debug_image=debug_img,
            lidar_rejected_count=total_lidar_rejected,
        )
