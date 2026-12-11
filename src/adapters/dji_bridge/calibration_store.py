"""Persistência de calibração de hardware (RC-N2/eixos/IP) e sala de aula (HSV/balões).

Permite salvar uma única vez no teste de bancada:
- `config/dji_hardware_calibration.json`: último IP do celular Android e `AxisMapping` validado.
- `config/projeto2_baloes/classroom_calibration.json`: perfis HSV calibrados na iluminação
  real da sala e diâmetro nominal aferido, carregados automaticamente no voo real.
"""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass, replace
from datetime import datetime
from pathlib import Path
from typing import Any

from src.adapters.common.balloon_config import BalloonMissionConfig, ColorHsvProfile
from src.adapters.dji_bridge.protocol import AxisMapping, DEFAULT_BRIDGE_PORT

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_HW_CAL_PATH = REPO_ROOT / "config" / "dji_hardware_calibration.json"
DEFAULT_CLASSROOM_CAL_PATH = REPO_ROOT / "config" / "projeto2_baloes" / "classroom_calibration.json"


@dataclass(frozen=True)
class DjiHardwareCalibration:
    host: str = "192.168.1.100"
    port: int = DEFAULT_BRIDGE_PORT
    axis_mapping: AxisMapping = AxisMapping()
    updated_at: str = ""


def save_hardware_calibration(
    cal: DjiHardwareCalibration,
    path: Path = DEFAULT_HW_CAL_PATH,
) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "host": cal.host,
        "port": int(cal.port),
        "axis_mapping": cal.axis_mapping.to_dict(),
        "updated_at": cal.updated_at or datetime.now().isoformat(timespec="seconds"),
    }
    path.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
    return path


def load_hardware_calibration(path: Path = DEFAULT_HW_CAL_PATH) -> DjiHardwareCalibration | None:
    if not path.exists():
        return None
    raw = json.loads(path.read_text(encoding="utf-8"))
    am = raw.get("axis_mapping", {})
    return DjiHardwareCalibration(
        host=str(raw.get("host", "192.168.1.100")),
        port=int(raw.get("port", DEFAULT_BRIDGE_PORT)),
        axis_mapping=AxisMapping(
            forward_sign=float(am.get("forward_sign", 1.0)),
            lateral_sign=float(am.get("lateral_sign", -1.0)),
            vertical_sign=float(am.get("vertical_sign", 1.0)),
            yaw_sign=float(am.get("yaw_sign", -1.0)),
            swap_pitch_roll=bool(am.get("swap_pitch_roll", False)),
        ),
        updated_at=str(raw.get("updated_at", "")),
    )


def save_classroom_calibration(
    color_profiles: dict[str, ColorHsvProfile],
    nominal_balloon_diameter_m: float | None = None,
    path: Path = DEFAULT_CLASSROOM_CAL_PATH,
) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    existing: dict[str, Any] = {}
    if path.exists():
        existing = json.loads(path.read_text(encoding="utf-8"))

    prof_dict: dict[str, Any] = dict(existing.get("color_hsv_profiles", {}))
    for name, prof in color_profiles.items():
        prof_dict[name.lower()] = {
            "h_ranges_deg": [list(r) for r in prof.h_ranges_deg],
            "s_min": round(float(prof.s_min), 3),
            "v_min": round(float(prof.v_min), 3),
        }

    payload: dict[str, Any] = {
        "updated_at": datetime.now().isoformat(timespec="seconds"),
        "color_hsv_profiles": prof_dict,
    }
    if nominal_balloon_diameter_m is not None:
        payload["nominal_balloon_diameter_m"] = round(float(nominal_balloon_diameter_m), 4)
    elif "nominal_balloon_diameter_m" in existing:
        payload["nominal_balloon_diameter_m"] = existing["nominal_balloon_diameter_m"]

    path.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
    return path


def apply_classroom_overrides(
    config: BalloonMissionConfig,
    calibration_path: Path = DEFAULT_CLASSROOM_CAL_PATH,
    target_colors_override: tuple[str, ...] | None = None,
    balloon_diameter_override_m: float | None = None,
) -> BalloonMissionConfig:
    """Aplica calibração salva da sala e overrides rápidos de CLI sobre o BalloonMissionConfig."""
    profiles = dict(config.color_profiles)
    diameter = config.nominal_balloon_diameter_m

    if calibration_path.exists():
        raw = json.loads(calibration_path.read_text(encoding="utf-8"))
        for cname, pdata in raw.get("color_hsv_profiles", {}).items():
            ranges = tuple((float(r[0]), float(r[1])) for r in pdata["h_ranges_deg"])
            profiles[str(cname).lower()] = ColorHsvProfile(
                name=str(cname).lower(),
                h_ranges_deg=ranges,
                s_min=float(pdata["s_min"]),
                v_min=float(pdata["v_min"]),
            )
        if "nominal_balloon_diameter_m" in raw:
            diameter = float(raw["nominal_balloon_diameter_m"])

    if balloon_diameter_override_m is not None:
        diameter = float(balloon_diameter_override_m)

    target_colors = config.target_colors
    non_target_colors = config.non_target_colors
    if target_colors_override:
        target_colors = tuple(c.lower() for c in target_colors_override)
        all_known = set(profiles.keys()) | set(config.target_colors) | set(config.non_target_colors)
        non_target_colors = tuple(sorted(all_known - set(target_colors)))

    return replace(
        config,
        color_profiles=profiles,
        nominal_balloon_diameter_m=diameter,
        target_colors=target_colors,
        non_target_colors=non_target_colors,
    )
