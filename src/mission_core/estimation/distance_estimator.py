"""Estimador de distância 3D superfície do balão -> envelope das hélices + incerteza (F3 — R04/R05).

Características:
- Usa EXCLUSIVAMENTE observações da câmera (BalloonDetection) e pose estimada (Pose3D).
- Calcula a distância mínima exata entre uma esfera (superfície do balão) e a caixa
  orientada (OBB) do envelope externo do Mini 4 Pro com hélices (298 x 373 x 101 mm).
- Propaga incerteza analítica (sigma_d) combinando quantização de pixels, tolerância de
  diâmetro físico do balão e incerteza de postura indoor.
- Mantém rastreador de alvos persistentes por associação espacial para impedir contagem
  duplicada após neutralização virtual (R04).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from statistics import median

from src.adapters.common.balloon_config import BalloonMissionConfig, PropellerEnvelope
from src.adapters.common.types import Pose3D
from src.mission_core.estimation.state_estimator import wrap_angle_deg
from src.mission_core.perception.balloon_detector import BalloonDetection


def envelope_to_balloon_surface_distance_m(
    drone_x: float,
    drone_y: float,
    drone_z: float,
    drone_yaw_deg: float,
    balloon_x: float,
    balloon_y: float,
    balloon_z: float,
    balloon_radius_m: float,
    envelope: PropellerEnvelope,
) -> float:
    """Distância mínima assinada (m) entre a superfície do balão e o envelope externo das hélices.

    Retorna:
      > 0 : folga física (faixa válida R04 é 0 < d <= 0,05 m)
      <= 0 : colisão / penetração no volume ocupado pelas hélices.
    """
    dx = balloon_x - drone_x
    dy = balloon_y - drone_y
    dz = balloon_z - drone_z

    yaw_rad = math.radians(drone_yaw_deg)
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    # Converte vetor relativo para referencial BODY (FLU) da aeronave
    bx = dx * c + dy * s
    by = -dx * s + dy * c
    bz = dz

    qx = max(-envelope.half_length_x_m, min(envelope.half_length_x_m, bx))
    qy = max(-envelope.half_width_y_m, min(envelope.half_width_y_m, by))
    qz = max(-envelope.below_ref_z_m, min(envelope.above_ref_z_m, bz))

    dist_to_center = math.sqrt((bx - qx) ** 2 + (by - qy) ** 2 + (bz - qz) ** 2)
    return dist_to_center - balloon_radius_m


@dataclass(frozen=True)
class EstimatedBalloonObservation:
    """Observação 3D estimada de um balão a partir de um quadro da câmera."""

    color: str
    is_target: bool
    center_world_enu: tuple[float, float, float]
    center_body_flu: tuple[float, float, float]
    range_camera_m: float
    surface_distance_m: float
    uncertainty_m: float
    bearing_yaw_err_deg: float
    elevation_err_m: float
    confidence: float
    partially_occluded: bool
    apparent_diameter_px: float


@dataclass
class TrackedBalloon:
    """Alvo persistente no mapa local (permite rastreio relativo e evita contagem duplicada)."""

    track_id: str
    color: str
    is_target: bool
    x_m: float
    y_m: float
    z_m: float
    last_seen_s: float
    last_surface_distance_m: float
    last_uncertainty_m: float
    confidence: float
    neutralized: bool = False
    neutralized_at_s: float | None = None
    continuous_hold_s: float = 0.0
    hold_resets: int = 0
    observations_count: int = 1
    estimated_diameter_m: float | None = None
    diameter_calibrated_logged: bool = False
    _parallax_samples: list[tuple[float, float, float, float, float, float, float]] = field(
        default_factory=list, repr=False
    )


class BalloonDistanceEstimator:
    """Reconstrói posição 3D e distância ao envelope das hélices usando visão monocular."""

    def __init__(
        self,
        config: BalloonMissionConfig,
        auto_diameter_enabled: bool = False,
    ) -> None:
        self.config = config
        self.auto_diameter_enabled = auto_diameter_enabled
        self.tracks: dict[str, TrackedBalloon] = {}
        self._next_track_num: int = 1

    def _focal_lengths_px(self, img_w: int, img_h: int) -> tuple[float, float]:
        fx = (0.5 * img_w) / math.tan(math.radians(0.5 * self.config.camera.hfov_deg))
        fy = (0.5 * img_h) / math.tan(math.radians(0.5 * self.config.camera.vfov_deg))
        return fx, fy

    def _update_parallax_diameter(
        self,
        track: TrackedBalloon,
        det: BalloonDetection,
        pose: Pose3D,
        yaw0_deg: float,
    ) -> float | None:
        """Estima o diâmetro real da bexiga via paralaxe ativa (avanço VPS + crescimento angular).

        Para esfera de raio R: D = R * sqrt(1 + (2f / d_px)^2) = R * inv_sin_theta.
        Logo, para dois instantes com deslocamento projetado Δs ao longo da linha de visada:
            D_real = 2 * R = 2 * Δs / (inv_sin_theta_1 - inv_sin_theta_2).
        """
        if not self.auto_diameter_enabled or track.neutralized or not track.is_target:
            return track.estimated_diameter_m
        # Usa apenas amostras limpas sem recorte vertical/horizontal para calibrar escala
        if det.partially_occluded:
            return track.estimated_diameter_m
        if det.bbox_y_min <= 2 or det.bbox_y_max >= (det.image_height - 3):
            return track.estimated_diameter_m
        if det.bbox_x_min <= 2 or det.bbox_x_max >= (det.image_width - 3):
            return track.estimated_diameter_m
        if det.apparent_diameter_px < 26.0 or det.apparent_diameter_px > (0.85 * det.image_height):
            return track.estimated_diameter_m

        fx, fy = self._focal_lengths_px(det.image_width, det.image_height)
        u_off = (0.5 * det.image_width - det.cx_px) / fx
        v_off = (0.5 * det.image_height - det.cy_px) / fy
        if abs(u_off) > 0.28 or abs(v_off) > 0.25:
            return track.estimated_diameter_m

        norm_ray = math.sqrt(1.0 + u_off * u_off + v_off * v_off)
        ray_bx = 1.0 / norm_ray
        ray_by = u_off / norm_ray
        ray_bz = v_off / norm_ray

        rel_yaw_rad = math.radians(wrap_angle_deg(pose.yaw_deg - yaw0_deg))
        c = math.cos(rel_yaw_rad)
        s = math.sin(rel_yaw_rad)
        ux = ray_bx * c - ray_by * s
        uy = ray_bx * s + ray_by * c
        uz = ray_bz

        ratio = (2.0 * fx) / det.apparent_diameter_px
        inv_sin_theta = math.sqrt(1.0 + ratio * ratio)

        samples = track._parallax_samples
        # Registra apenas se a aeronave se moveu >= 0,04 m desde a última amostra
        if not samples or math.hypot(pose.x_m - samples[-1][0], pose.y_m - samples[-1][1]) >= 0.04:
            samples.append((pose.x_m, pose.y_m, pose.z_m, ux, uy, uz, inv_sin_theta))
            if len(samples) > 36:
                del samples[0]

        if len(samples) < 6:
            return track.estimated_diameter_m

        estimates: list[float] = []
        n = len(samples)
        for i in range(n - 1):
            x1, y1, z1, ux1, uy1, uz1, k1 = samples[i]
            for j in range(i + 1, n):
                x2, y2, z2, _, _, _, k2 = samples[j]
                delta_k = k1 - k2
                if delta_k < 1.1:
                    continue
                ds = (x2 - x1) * ux1 + (y2 - y1) * uy1 + (z2 - z1) * uz1
                if ds < 0.22:
                    continue
                d_est = (2.0 * ds) / delta_k
                if 0.12 <= d_est <= 0.42:
                    estimates.append(d_est)

        if len(estimates) >= 6:
            med_d = float(median(estimates))
            if track.estimated_diameter_m is None:
                track.estimated_diameter_m = med_d
            else:
                track.estimated_diameter_m = 0.7 * track.estimated_diameter_m + 0.3 * med_d
        return track.estimated_diameter_m

    def estimate_observation(
        self,
        det: BalloonDetection,
        pose: Pose3D,
        yaw0_deg: float,
        diameter_override_m: float | None = None,
    ) -> EstimatedBalloonObservation | None:
        """Converte uma detecção 2D em observação 3D + distância ao envelope + incerteza."""
        if det.apparent_diameter_px < 5.0:
            return None

        fx, fy = self._focal_lengths_px(det.image_width, det.image_height)
        d_nom = diameter_override_m if diameter_override_m is not None else self.config.nominal_balloon_diameter_m
        r_nom = 0.5 * d_nom

        # Modelo pinhole com correção de projeção de esfera:
        # Para uma esfera de raio R a distância D, o raio angular aparente é arcsin(R / D),
        # logo d_px / (2 f) = tan(arcsin(R / D)) = R / sqrt(D^2 - R^2) => D = R * sqrt(1 + (2f/d_px)^2)
        ratio = (2.0 * fx) / det.apparent_diameter_px
        depth_cam_m = r_nom * math.sqrt(1.0 + ratio * ratio)

        # Direção do centro do balão na câmera (óptica: +X frente, +Y esquerda, +Z cima)
        u_off = (0.5 * det.image_width - det.cx_px) / fx   # > 0 significa esquerda (+Y BODY)
        v_off = (0.5 * det.image_height - det.cy_px) / fy  # > 0 significa cima (+Z BODY)

        # Normaliza eixo óptico -> coordenadas no referencial da câmera
        cam_x = depth_cam_m / math.sqrt(1.0 + u_off * u_off + v_off * v_off)
        cam_y = cam_x * u_off
        cam_z = cam_x * v_off

        ox, oy, oz = self.config.camera.mount_offset_body_m
        bx = ox + cam_x
        by = oy + cam_y
        bz = oz + cam_z

        # BODY (FLU) -> LOCAL_ENU_TAKEOFF usando orientação relativa (yaw - yaw0)
        rel_yaw_deg = wrap_angle_deg(pose.yaw_deg - yaw0_deg)
        rel_yaw_rad = math.radians(rel_yaw_deg)
        c = math.cos(rel_yaw_rad)
        s = math.sin(rel_yaw_rad)

        wx = pose.x_m + bx * c - by * s
        wy = pose.y_m + bx * s + by * c
        wz = pose.z_m + bz

        # Distância mínima superfície do balão -> envelope externo das hélices (R04)
        surf_dist = envelope_to_balloon_surface_distance_m(
            drone_x=pose.x_m,
            drone_y=pose.y_m,
            drone_z=pose.z_m,
            drone_yaw_deg=rel_yaw_deg,
            balloon_x=wx,
            balloon_y=wy,
            balloon_z=wz,
            balloon_radius_m=r_nom,
            envelope=self.config.envelope,
        )

        # Propagação analítica da incerteza (R04 / R05)
        acc = self.config.acceptance
        rel_diam_unc = self.config.balloon_diameter_std_m / d_nom
        rel_px_unc = acc.pixel_seg_uncertainty_px / max(6.0, det.apparent_diameter_px)
        occl_factor = 1.65 if det.partially_occluded else 1.0
        sigma_range = depth_cam_m * math.sqrt(rel_diam_unc ** 2 + rel_px_unc ** 2) * occl_factor
        sigma_total = math.sqrt(sigma_range ** 2 + acc.pose_uncertainty_m ** 2)

        bearing_err_deg = math.degrees(math.atan2(by, max(0.05, bx)))

        return EstimatedBalloonObservation(
            color=det.color,
            is_target=det.is_target,
            center_world_enu=(wx, wy, wz),
            center_body_flu=(bx, by, bz),
            range_camera_m=depth_cam_m,
            surface_distance_m=surf_dist,
            uncertainty_m=sigma_total,
            bearing_yaw_err_deg=bearing_err_deg,
            elevation_err_m=bz,
            confidence=det.confidence,
            partially_occluded=det.partially_occluded,
            apparent_diameter_px=det.apparent_diameter_px,
        )

    def update_tracks(
        self,
        detections: list[BalloonDetection],
        pose: Pose3D,
        yaw0_deg: float,
        timestamp_s: float,
    ) -> list[tuple[TrackedBalloon, EstimatedBalloonObservation]]:
        """Associa observações 3D aos trilhos persistentes (evitando contagem duplicada)."""
        matched: list[tuple[TrackedBalloon, EstimatedBalloonObservation]] = []
        assoc_r = self.config.search.dedup_association_radius_m
        rel_yaw_deg = wrap_angle_deg(pose.yaw_deg - yaw0_deg)

        for det in detections:
            obs = self.estimate_observation(det, pose, yaw0_deg)
            if obs is None:
                continue

            wx, wy, wz = obs.center_world_enu
            best_track: TrackedBalloon | None = None
            best_dist = float("inf")
            for tr in self.tracks.values():
                if tr.color != obs.color:
                    continue
                d3 = math.sqrt((tr.x_m - wx) ** 2 + (tr.y_m - wy) ** 2 + (tr.z_m - wz) ** 2)
                # Raio de associação mais generoso para balões já neutralizados (evita dupla contagem com deriva VPS)
                radius = max(assoc_r, 0.85) if tr.neutralized else assoc_r
                if d3 < radius and d3 < best_dist:
                    best_dist = d3
                    best_track = tr

            if best_track is None:
                # Não cria novo trilho a partir de detecção recortada na borda da imagem
                if obs.partially_occluded:
                    continue
                prefix = "T" if obs.is_target else "NT"
                tid = f"{prefix}{self._next_track_num}_{obs.color.upper()}"
                self._next_track_num += 1
                tr = TrackedBalloon(
                    track_id=tid,
                    color=obs.color,
                    is_target=obs.is_target,
                    x_m=wx,
                    y_m=wy,
                    z_m=wz,
                    last_seen_s=timestamp_s,
                    last_surface_distance_m=obs.surface_distance_m,
                    last_uncertainty_m=obs.uncertainty_m,
                    confidence=obs.confidence,
                )
                self.tracks[tid] = tr
                matched.append((tr, obs))
            else:
                # Se já neutralizado, não arrasta sua posição âncora com observações ruidosas
                if best_track.neutralized:
                    best_track.last_seen_s = timestamp_s
                    matched.append((best_track, obs))
                    continue

                # Atualiza estimação automática de diâmetro por paralaxe ativa (se habilitada)
                est_d = self._update_parallax_diameter(best_track, det, pose, yaw0_deg)
                if est_d is not None:
                    re_obs = self.estimate_observation(
                        det, pose, yaw0_deg, diameter_override_m=est_d
                    )
                    if re_obs is not None:
                        obs = re_obs
                        wx, wy, wz = obs.center_world_enu

                # Filtro exponencial responsivo para acompanhar balão em movimento lento (R04)
                alpha = 0.55 if not obs.partially_occluded else 0.20
                best_track.x_m += alpha * (wx - best_track.x_m)
                best_track.y_m += alpha * (wy - best_track.y_m)
                best_track.z_m += alpha * (wz - best_track.z_m)
                best_track.last_seen_s = timestamp_s
                best_track.confidence = 0.6 * obs.confidence + 0.4 * best_track.confidence
                best_track.observations_count += 1
                # Recalcula distância suavizada com base na posição filtrada e diâmetro calibrado
                r_used = 0.5 * (best_track.estimated_diameter_m or self.config.nominal_balloon_diameter_m)
                best_track.last_surface_distance_m = envelope_to_balloon_surface_distance_m(
                    drone_x=pose.x_m,
                    drone_y=pose.y_m,
                    drone_z=pose.z_m,
                    drone_yaw_deg=rel_yaw_deg,
                    balloon_x=best_track.x_m,
                    balloon_y=best_track.y_m,
                    balloon_z=best_track.z_m,
                    balloon_radius_m=r_used,
                    envelope=self.config.envelope,
                )
                best_track.last_uncertainty_m = obs.uncertainty_m
                matched.append((best_track, obs))

        return matched

    def get_active_targets(self, now_s: float | None = None, max_age_s: float = 0.8) -> list[TrackedBalloon]:
        out: list[TrackedBalloon] = []
        for t in self.tracks.values():
            if not t.is_target or t.neutralized:
                continue
            if now_s is not None and (now_s - t.last_seen_s) > max_age_s:
                continue
            out.append(t)
        return out

    def discard_track(self, track_id: str) -> None:
        tr = self.tracks.get(track_id)
        if tr is not None and not tr.neutralized:
            self.tracks.pop(track_id, None)

    def get_neutralized_targets(self) -> list[TrackedBalloon]:
        return [t for t in self.tracks.values() if t.is_target and t.neutralized]

    def get_non_targets(self) -> list[TrackedBalloon]:
        return [t for t in self.tracks.values() if not t.is_target]
