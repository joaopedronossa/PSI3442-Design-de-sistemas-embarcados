"""Simulador 3D de sala de aula com balões, obstáculos e câmera sintética do DJI Mini 4 Pro.

Atende explicitamente às Seções 5 e 7 e aos requisitos R02, R04, R05, R06 e R09:
- Reutiliza a física e os sensores ruidosos de `Mini4ProSimulator`.
- Renderiza quadros RGB reais (projeção pinhole 3D, iluminação, ruído e oclusão por
  obstáculos) que são a ÚNICA entrada visual do detector `BalloonDetector`.
- Mantém a verdade de referência (distância real ao envelope das hélices, colisões e
  medição independente simulada) estritamente isolada do algoritmo de missão (R05).
"""

from __future__ import annotations

import json
import math
import random
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from src.adapters.common.balloon_config import CameraModelParams, PropellerEnvelope
from src.adapters.common.types import SimGroundTruth
from src.mission_core.estimation.distance_estimator import (
    envelope_to_balloon_surface_distance_m,
)
from src.simulator.mini4pro_physics import (
    BatteryDropInjection,
    GustInjection,
    LinkLossInjection,
    Mini4ProSimulator,
    ScenarioConfig,
)

# Paleta RGB física representativa de bexigas de látex em sala de aula
_BALLOON_RGB: dict[str, tuple[float, float, float]] = {
    "red": (225.0, 32.0, 32.0),
    "yellow": (238.0, 215.0, 28.0),
    "green": (34.0, 195.0, 58.0),
    "blue": (32.0, 88.0, 232.0),
}


@dataclass(frozen=True)
class DetectionBlackoutInjection:
    start_s: float
    duration_s: float


@dataclass(frozen=True)
class SimBalloonSpec:
    id: str
    color: str
    x_m: float
    y_m: float
    z_m: float
    radius_m: float = 0.12
    sway_amp_xy_m: float = 0.0
    sway_freq_hz: float = 0.0


@dataclass(frozen=True)
class SimObstacleSpec:
    id: str
    kind: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float


@dataclass(frozen=True)
class BalloonScenarioConfig:
    name: str
    description: str
    seed: int
    sim_time_scale: float
    initial_battery_pct: float
    room_bounds_m: dict[str, float]
    ambient_scale: float
    camera_noise_std: float
    balloons: tuple[SimBalloonSpec, ...]
    obstacles: tuple[SimObstacleSpec, ...]
    gusts: tuple[GustInjection, ...] = field(default_factory=tuple)
    link_losses: tuple[LinkLossInjection, ...] = field(default_factory=tuple)
    battery_drops: tuple[BatteryDropInjection, ...] = field(default_factory=tuple)
    detection_blackouts: tuple[DetectionBlackoutInjection, ...] = field(default_factory=tuple)
    expected: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class BalloonWorldGroundTruth:
    """Verdade de referência exclusiva do simulador (usada somente na avaliação pós-voo)."""

    timestamp_s: float
    drone_gt: SimGroundTruth
    nearest_target_id: str | None
    nearest_target_dist_m: float | None
    independent_ref_dist_m: float | None
    nearest_non_target_id: str | None
    nearest_non_target_dist_m: float | None
    nearest_obstacle_id: str | None
    nearest_obstacle_dist_m: float | None
    collision: bool
    collision_reason: str | None
    non_target_intrusion: bool
    balloon_positions: dict[str, tuple[float, float, float]]


def load_balloon_scenario_config(path: str | Path) -> BalloonScenarioConfig:
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    lighting = raw.get("lighting", {})
    faults = raw.get("faults", {})

    balloons = tuple(
        SimBalloonSpec(
            id=str(b["id"]),
            color=str(b["color"]).lower(),
            x_m=float(b["x_m"]),
            y_m=float(b["y_m"]),
            z_m=float(b["z_m"]),
            radius_m=float(b.get("radius_m", 0.12)),
            sway_amp_xy_m=float(b.get("sway_amp_xy_m", 0.0)),
            sway_freq_hz=float(b.get("sway_freq_hz", 0.0)),
        )
        for b in raw.get("balloons", [])
    )
    obstacles = tuple(
        SimObstacleSpec(
            id=str(o["id"]),
            kind=str(o.get("kind", "obstacle")),
            x_min=float(o["x_min"]),
            x_max=float(o["x_max"]),
            y_min=float(o["y_min"]),
            y_max=float(o["y_max"]),
            z_min=float(o["z_min"]),
            z_max=float(o["z_max"]),
        )
        for o in raw.get("obstacles", [])
    )
    gusts = tuple(
        GustInjection(
            start_s=float(g["start_s"]),
            end_s=float(g["end_s"]),
            dvx_mps=float(g.get("dvx_mps", 0.0)),
            dvy_mps=float(g.get("dvy_mps", 0.0)),
            dvz_mps=float(g.get("dvz_mps", 0.0)),
        )
        for g in faults.get("gusts", [])
    )
    link_losses = tuple(
        LinkLossInjection(start_s=float(x["start_s"]), duration_s=float(x["duration_s"]))
        for x in faults.get("link_losses", [])
    )
    battery_drops = tuple(
        BatteryDropInjection(at_s=float(x["at_s"]), target_pct=float(x["target_pct"]))
        for x in faults.get("battery_drops", [])
    )
    blackouts = tuple(
        DetectionBlackoutInjection(start_s=float(x["start_s"]), duration_s=float(x["duration_s"]))
        for x in faults.get("detection_blackouts", [])
    )

    return BalloonScenarioConfig(
        name=str(raw["name"]),
        description=str(raw.get("description", "")),
        seed=int(raw.get("seed", 42)),
        sim_time_scale=float(raw.get("sim_time_scale", 50.0)),
        initial_battery_pct=float(raw.get("initial_battery_pct", 92.0)),
        room_bounds_m={k: float(v) for k, v in raw["room_bounds_m"].items()},
        ambient_scale=float(lighting.get("ambient_scale", 1.0)),
        camera_noise_std=float(lighting.get("noise_std", 3.0)),
        balloons=balloons,
        obstacles=obstacles,
        gusts=gusts,
        link_losses=link_losses,
        battery_drops=battery_drops,
        detection_blackouts=blackouts,
        expected=dict(raw.get("expected", {})),
    )


def _aabb_to_drone_distance_m(
    drone_x: float,
    drone_y: float,
    drone_z: float,
    envelope: PropellerEnvelope,
    obs: SimObstacleSpec,
) -> float:
    """Distância conservadora entre o envelope horizontal/vertical do drone e uma caixa AABB."""
    r_xy = math.hypot(envelope.half_length_x_m, envelope.half_width_y_m)
    # Distância do centro do drone à caixa do obstáculo
    qx = max(obs.x_min, min(obs.x_max, drone_x))
    qy = max(obs.y_min, min(obs.y_max, drone_y))
    qz = max(obs.z_min, min(obs.z_max, drone_z))
    d_xy = math.hypot(drone_x - qx, drone_y - qy) - r_xy
    if drone_z > obs.z_max:
        d_z = (drone_z - envelope.below_ref_z_m) - obs.z_max
    elif drone_z < obs.z_min:
        d_z = obs.z_min - (drone_z + envelope.above_ref_z_m)
    else:
        d_z = 0.0

    if d_xy > 0.0 and d_z > 0.0:
        return math.hypot(d_xy, d_z)
    return max(d_xy, d_z)


class BalloonClassroomSimulator:
    """Simula sala 3D + balões + obstáculos + câmera sintética sobre o Mini4ProSimulator."""

    def __init__(
        self,
        scenario: BalloonScenarioConfig,
        camera: CameraModelParams,
        envelope: PropellerEnvelope,
        target_colors: tuple[str, ...],
        non_target_clearance_m: float = 0.35,
        independent_unc_m: float = 0.004,
    ) -> None:
        self.scenario = scenario
        self.camera = camera
        self.envelope = envelope
        self.target_colors = set(c.lower() for c in target_colors)
        self.non_target_clearance_m = non_target_clearance_m
        self.independent_unc_m = independent_unc_m

        base_scenario = ScenarioConfig(
            name=scenario.name,
            description=scenario.description,
            seed=scenario.seed,
            sim_time_scale=scenario.sim_time_scale,
            initial_battery_pct=scenario.initial_battery_pct,
            gusts=scenario.gusts,
            link_losses=scenario.link_losses,
            battery_drops=scenario.battery_drops,
        )
        self.physics = Mini4ProSimulator(base_scenario)
        self._cam_rng = np.random.default_rng(scenario.seed + 7919)
        self._eval_rng = random.Random(scenario.seed + 104729)
        self.neutralized_balloon_ids: set[str] = set()

        # Pré-computa malhas de pixels para renderização vetorizada rápida
        w = camera.width_px
        h = camera.height_px
        self._grid_x, self._grid_y = np.meshgrid(
            np.arange(w, dtype=np.float32),
            np.arange(h, dtype=np.float32),
        )
        self._fx = (0.5 * w) / math.tan(math.radians(0.5 * camera.hfov_deg))
        self._fy = (0.5 * h) / math.tan(math.radians(0.5 * camera.vfov_deg))

        # Fundo neutro de sala (parede clara superior + piso cinza suave)
        bg = np.empty((h, w, 3), dtype=np.float32)
        split = int(h * 0.62)
        bg[:split, :, :] = np.array([188.0, 192.0, 196.0], dtype=np.float32)
        bg[split:, :, :] = np.array([150.0, 146.0, 140.0], dtype=np.float32)
        self._base_bg = bg * scenario.ambient_scale

    def balloon_position_at(self, spec: SimBalloonSpec, t_s: float) -> tuple[float, float, float]:
        if spec.sway_amp_xy_m <= 0.0 or spec.sway_freq_hz <= 0.0:
            return (spec.x_m, spec.y_m, spec.z_m)
        w = 2.0 * math.pi * spec.sway_freq_hz
        # Fase determinística por ID
        phase = (sum(ord(ch) for ch in spec.id) % 17) * 0.37
        dx = spec.sway_amp_xy_m * math.sin(w * t_s + phase)
        dy = 0.7 * spec.sway_amp_xy_m * math.cos(0.85 * w * t_s + phase)
        return (spec.x_m + dx, spec.y_m + dy, spec.z_m)

    def _is_blackout(self, t_s: float) -> bool:
        for blk in self.scenario.detection_blackouts:
            if blk.start_s <= t_s < (blk.start_s + blk.duration_s):
                return True
        return False

    def _world_to_camera(
        self,
        wx: float,
        wy: float,
        wz: float,
        gt: SimGroundTruth,
    ) -> tuple[float, float, float]:
        """Transforma ponto ENU -> referencial óptico da câmera (+X frente, +Y esq, +Z cima)."""
        dx = wx - gt.x_m
        dy = wy - gt.y_m
        dz = wz - gt.z_m
        yaw_rad = math.radians(gt.yaw_deg)
        c = math.cos(yaw_rad)
        s = math.sin(yaw_rad)
        bx = dx * c + dy * s
        by = -dx * s + dy * c
        bz = dz
        ox, oy, oz = self.camera.mount_offset_body_m
        return (bx - ox, by - oy, bz - oz)

    def render_camera_rgb(self) -> np.ndarray:
        """Renderiza quadro RGB (H, W, 3) uint8 visto pela câmera do Mini 4 Pro."""
        h = self.camera.height_px
        w = self.camera.width_px
        t_s = self.physics.time_s

        if self._is_blackout(t_s):
            # Simula oclusão total / ofuscamento temporário no quadro da câmera
            frame = np.full((h, w, 3), 24.0 * self.scenario.ambient_scale, dtype=np.float32)
            noise = self._cam_rng.normal(0.0, self.scenario.camera_noise_std, size=frame.shape)
            return np.clip(frame + noise, 0.0, 255.0).astype(np.uint8)

        gt = self.physics.get_ground_truth()
        frame = self._base_bg.copy()

        # Constrói lista de primitivas ordenadas do mais distante para o mais próximo (painter's)
        drawables: list[tuple[float, str, Any]] = []

        for spec in self.scenario.balloons:
            bx, by, bz = self.balloon_position_at(spec, t_s)
            cx, cy, cz = self._world_to_camera(bx, by, bz, gt)
            if cx > 0.03:
                depth = math.sqrt(cx * cx + cy * cy + cz * cz)
                drawables.append((depth, "balloon", (spec, cx, cy, cz, depth)))

        for obs in self.scenario.obstacles:
            # Projeta os 8 vértices do obstáculo AABB para o plano da imagem
            corners = [
                (x, y, z)
                for x in (obs.x_min, obs.x_max)
                for y in (obs.y_min, obs.y_max)
                for z in (obs.z_min, obs.z_max)
            ]
            cam_pts = [self._world_to_camera(x, y, z, gt) for x, y, z in corners]
            front_pts = [p for p in cam_pts if p[0] > 0.08]
            if len(front_pts) >= 2:
                min_x = min(p[0] for p in front_pts)
                drawables.append((min_x, "obstacle", front_pts))

        drawables.sort(key=lambda item: item[0], reverse=True)

        cx0 = 0.5 * w
        cy0 = 0.5 * h
        amb = self.scenario.ambient_scale

        for _, kind, payload in drawables:
            if kind == "balloon":
                spec, cam_x, cam_y, cam_z, depth = payload
                if depth <= spec.radius_m * 1.02:
                    continue
                u_c = cx0 - (cam_y / cam_x) * self._fx
                v_c = cy0 - (cam_z / cam_x) * self._fy
                # Raio aparente exato da esfera em pixels: f * R / sqrt(D^2 - R^2)
                r_px = self._fx * spec.radius_m / math.sqrt(max(1e-4, depth * depth - spec.radius_m ** 2))
                if r_px < 2.0:
                    continue

                x0 = max(0, int(math.floor(u_c - r_px - 1)))
                x1 = min(w - 1, int(math.ceil(u_c + r_px + 1)))
                y0 = max(0, int(math.floor(v_c - r_px - 1)))
                y1 = min(h - 1, int(math.ceil(v_c + r_px + 1)))
                if x0 > x1 or y0 > y1:
                    continue

                gx = self._grid_x[y0 : y1 + 1, x0 : x1 + 1] - u_c
                gy = self._grid_y[y0 : y1 + 1, x0 : x1 + 1] - v_c
                r2 = gx * gx + gy * gy
                mask = r2 <= (r_px * r_px)
                if not np.any(mask):
                    continue

                # Sombreamento esférico realista (Lambertiano leve) preservando matiz HSV
                norm_z = np.sqrt(np.clip(1.0 - r2 / max(1.0, r_px * r_px), 0.0, 1.0))
                shade = (0.68 + 0.32 * norm_z) * amb
                base_col = np.array(_BALLOON_RGB.get(spec.color, (200.0, 200.0, 200.0)), dtype=np.float32)

                roi = frame[y0 : y1 + 1, x0 : x1 + 1]
                for ch in range(3):
                    roi[:, :, ch] = np.where(mask, base_col[ch] * shade, roi[:, :, ch])

            elif kind == "obstacle":
                front_pts = payload
                us = [cx0 - (p[1] / p[0]) * self._fx for p in front_pts]
                vs = [cy0 - (p[2] / p[0]) * self._fy for p in front_pts]
                x0 = max(0, int(math.floor(min(us))))
                x1 = min(w - 1, int(math.ceil(max(us))))
                y0 = max(0, int(math.floor(min(vs))))
                y1 = min(h - 1, int(math.ceil(max(vs))))
                if x0 <= x1 and y0 <= y1:
                    # Obstáculo neutro (cinza-madeira dessaturado, sem confundir com cores de balão)
                    frame[y0 : y1 + 1, x0 : x1 + 1, 0] = 96.0 * amb
                    frame[y0 : y1 + 1, x0 : x1 + 1, 1] = 92.0 * amb
                    frame[y0 : y1 + 1, x0 : x1 + 1, 2] = 88.0 * amb

        if self.scenario.camera_noise_std > 0.0:
            noise = self._cam_rng.normal(0.0, self.scenario.camera_noise_std, size=frame.shape)
            frame += noise

        return np.clip(frame, 0.0, 255.0).astype(np.uint8)

    def evaluate_ground_truth(self) -> BalloonWorldGroundTruth:
        """Avalia distâncias verdadeiras, colisões e medição independente (NUNCA usada no controle)."""
        gt = self.physics.get_ground_truth()
        t_s = gt.timestamp_s

        nearest_t_id: str | None = None
        nearest_t_dist: float | None = None
        nearest_nt_id: str | None = None
        nearest_nt_dist: float | None = None
        balloon_positions: dict[str, tuple[float, float, float]] = {}

        collision = False
        collision_reason: str | None = None

        for spec in self.scenario.balloons:
            bx, by, bz = self.balloon_position_at(spec, t_s)
            balloon_positions[spec.id] = (bx, by, bz)
            d = envelope_to_balloon_surface_distance_m(
                drone_x=gt.x_m,
                drone_y=gt.y_m,
                drone_z=gt.z_m,
                drone_yaw_deg=gt.yaw_deg,
                balloon_x=bx,
                balloon_y=by,
                balloon_z=bz,
                balloon_radius_m=spec.radius_m,
                envelope=self.envelope,
            )
            if d <= 0.0:
                collision = True
                collision_reason = f"BALLOON_COLLISION_{spec.id}"
            if spec.color in self.target_colors:
                if nearest_t_dist is None or d < nearest_t_dist:
                    nearest_t_dist = d
                    nearest_t_id = spec.id
            else:
                if nearest_nt_dist is None or d < nearest_nt_dist:
                    nearest_nt_dist = d
                    nearest_nt_id = spec.id

        nearest_obs_id: str | None = None
        nearest_obs_dist: float | None = None
        for obs in self.scenario.obstacles:
            d_obs = _aabb_to_drone_distance_m(gt.x_m, gt.y_m, gt.z_m, self.envelope, obs)
            if nearest_obs_dist is None or d_obs < nearest_obs_dist:
                nearest_obs_dist = d_obs
                nearest_obs_id = obs.id
            if d_obs <= 0.0:
                collision = True
                collision_reason = f"OBSTACLE_COLLISION_{obs.id}"

        # Verifica paredes e teto da sala
        rb = self.scenario.room_bounds_m
        r_xy = math.hypot(self.envelope.half_length_x_m, self.envelope.half_width_y_m)
        if (
            (gt.x_m - r_xy) <= rb["x_min"]
            or (gt.x_m + r_xy) >= rb["x_max"]
            or (gt.y_m - r_xy) <= rb["y_min"]
            or (gt.y_m + r_xy) >= rb["y_max"]
            or (gt.z_m + self.envelope.above_ref_z_m) >= rb["z_max"]
        ):
            collision = True
            collision_reason = "ROOM_BOUNDARY_COLLISION"

        non_target_intrusion = (
            nearest_nt_dist is not None and nearest_nt_dist < self.non_target_clearance_m
        )
        indep_ref = (
            max(0.0, nearest_t_dist + self._eval_rng.gauss(0.0, self.independent_unc_m))
            if nearest_t_dist is not None
            else None
        )

        return BalloonWorldGroundTruth(
            timestamp_s=t_s,
            drone_gt=gt,
            nearest_target_id=nearest_t_id,
            nearest_target_dist_m=nearest_t_dist,
            independent_ref_dist_m=indep_ref,
            nearest_non_target_id=nearest_nt_id,
            nearest_non_target_dist_m=nearest_nt_dist,
            nearest_obstacle_id=nearest_obs_id,
            nearest_obstacle_dist_m=nearest_obs_dist,
            collision=collision,
            collision_reason=collision_reason,
            non_target_intrusion=non_target_intrusion,
            balloon_positions=balloon_positions,
        )
