"""Assistente de pré-voo rápido e auto-calibração HSV de sala de aula (sem ligar motores).

Uso na hora da apresentação (leva ~20 segundos):
  1. Somente checklist automático (rede, RC-N2, bateria, câmera, salva IP):
     python -m src.projects.projeto2_baloes.quick_preflight --host 192.168.43.1
  2. Checklist + auto-calibração HSV das bexigas reais na luz da sala:
     python -m src.projects.projeto2_baloes.quick_preflight --host 192.168.43.1 --calibrate-colors red yellow
"""

from __future__ import annotations

import argparse
import math
import time
from pathlib import Path

import numpy as np

from src.adapters.common.balloon_config import ColorHsvProfile, load_balloon_mission_config
from src.adapters.dji_bridge.calibration_store import (
    DEFAULT_CLASSROOM_CAL_PATH,
    DEFAULT_HW_CAL_PATH,
    DjiHardwareCalibration,
    load_hardware_calibration,
    save_classroom_calibration,
    save_hardware_calibration,
)
from src.adapters.dji_bridge.dji_adapter import DjiBridgeAdapter, DjiBridgeConfig
from src.adapters.dji_bridge.protocol import AxisMapping, DEFAULT_BRIDGE_PORT
from src.mission_core.perception.balloon_detector import (
    BalloonDetector,
    _rgb_to_hsv_arrays,
    decode_jpeg_to_rgb,
)

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_P2_CONFIG = REPO_ROOT / "config" / "projeto2_baloes" / "mission_config.json"


def calibrate_hsv_from_center_patch(
    rgb: np.ndarray,
    color_name: str,
    patch_fraction: float = 0.22,
) -> ColorHsvProfile:
    """Extrai perfil HSV robusto a partir da região central da imagem (bexiga na frente da câmera)."""
    h, w, _ = rgb.shape
    dh = max(8, int(h * patch_fraction * 0.5))
    dw = max(8, int(w * patch_fraction * 0.5))
    cy, cx = h // 2, w // 2
    patch = rgb[cy - dh : cy + dh, cx - dw : cx + dw, :]

    h_deg, sat, val = _rgb_to_hsv_arrays(patch)
    # Filtra pixels saturados (ignora reflexos brancos ou sombras muito escuras)
    valid = (sat >= 0.20) & (val >= 0.12)
    if int(np.count_nonzero(valid)) < 20:
        valid = np.ones_like(sat, dtype=np.bool_)

    h_vals = h_deg[valid]
    s_vals = sat[valid]
    v_vals = val[valid]

    # Média circular em graus [0..360) para lidar corretamente com vermelho perto de 0°/360°
    rad = np.deg2rad(h_vals)
    mean_ang = math.degrees(math.atan2(float(np.mean(np.sin(rad))), float(np.mean(np.cos(rad))))) % 360.0
    # Desvio circular em relação à média
    diff = ((h_vals - mean_ang + 180.0) % 360.0) - 180.0
    spread = max(14.0, min(32.0, float(np.percentile(np.abs(diff), 90)) + 8.0))

    lo = (mean_ang - spread) % 360.0
    hi = (mean_ang + spread) % 360.0
    if lo <= hi:
        h_ranges: tuple[tuple[float, float], ...] = ((round(lo, 1), round(hi, 1)),)
    else:
        # Wrap-around em 0°/360° (ex.: vermelho [345..360] U [0..15])
        h_ranges = ((0.0, round(hi, 1)), (round(lo, 1), 360.0))

    s_min = max(0.22, min(0.55, float(np.percentile(s_vals, 15)) - 0.12))
    v_min = max(0.12, min(0.45, float(np.percentile(v_vals, 15)) - 0.12))

    return ColorHsvProfile(
        name=color_name.lower(),
        h_ranges_deg=h_ranges,
        s_min=round(s_min, 3),
        v_min=round(v_min, 3),
    )


def main(argv: list[str] | None = None) -> int:
    saved_hw = load_hardware_calibration(DEFAULT_HW_CAL_PATH)

    parser = argparse.ArgumentParser(
        description="Pré-voo automático (RC-N2/bateria/câmera) e auto-calibração HSV na sala de aula."
    )
    parser.add_argument(
        "--host",
        default=saved_hw.host if saved_hw else None,
        help="IP do celular Android (se omitido, usa o último salvo em config/dji_hardware_calibration.json)",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=saved_hw.port if saved_hw else DEFAULT_BRIDGE_PORT,
    )
    parser.add_argument("--token", default="")
    parser.add_argument(
        "--calibrate-colors",
        nargs="+",
        default=None,
        help="Cores de bexiga para auto-calibrar na câmera real (ex.: --calibrate-colors red yellow)",
    )
    parser.add_argument(
        "--balloon-diameter",
        type=float,
        default=None,
        help="Salva diâmetro medido da bexiga (em metros, ex.: 0.24) na calibração da sala",
    )
    args = parser.parse_args(argv)

    if not args.host:
        print("Informe --host <IP_DO_CELULAR> na primeira execução.")
        return 2

    axis_mapping = saved_hw.axis_mapping if saved_hw else AxisMapping()
    adapter = DjiBridgeAdapter(
        DjiBridgeConfig(
            host=args.host,
            port=args.port,
            auth_token=args.token,
            axis_mapping=axis_mapping,
        )
    )

    print(f"\n[1/4] Conectando ao app Android em ws://{args.host}:{args.port} ...")
    adapter.connect()
    try:
        time.sleep(0.25)
        st = adapter.server_status
        telem = adapter.get_telemetry()
        print(f"  MSDK registrado : {'OK' if st.get('sdk_registered') else 'PENDENTE'}")
        print(f"  Controle RC-N2  : {'CONECTADO' if st.get('rc_connected') else 'DESCONECTADO'}")
        print(f"  Mini 4 Pro      : {'CONECTADO' if st.get('product_connected') else 'DESCONECTADO'}")
        print(f"  Link telemetria : {'OK' if telem.link_ok else 'FALHA'} | Modo={telem.flight_mode}")
        print(f"  Bateria         : {telem.battery_pct:.0f}% (mínimo para decolar: 35%)")
        print(
            f"  Sensores        : ultra={telem.ultrasonic_height_m} m | "
            f"baro={telem.baro_relative_altitude_m:.2f} m | yaw={telem.yaw_deg:+.1f}°"
        )

        # Salva o IP atual preservando os eixos já validados em bancada
        hw_path = save_hardware_calibration(
            DjiHardwareCalibration(host=args.host, port=args.port, axis_mapping=axis_mapping),
            DEFAULT_HW_CAL_PATH,
        )
        print(f"\n[2/4] IP salvo automaticamente em {hw_path} (eixos preservados: {axis_mapping.to_dict()}).")

        # Verifica stream de câmera do Mini 4 Pro (ICameraStreamManager)
        print("\n[3/4] Testando stream de vídeo da câmera do Mini 4 Pro...")
        adapter.set_camera_stream(enabled=True, target_fps=10, jpeg_quality=75)
        pkt = None
        for _ in range(30):
            pkt = adapter.get_latest_camera_frame()
            if pkt is not None and pkt.payload:
                break
            adapter.step(0.10)

        if pkt is None or not pkt.payload:
            print("  AVISO: Nenhum quadro JPEG recebido da câmera em 3 s (verifique se o drone está ligado).")
            if args.calibrate_colors:
                return 1
        else:
            rgb_check = decode_jpeg_to_rgb(pkt.payload)
            print(f"  Câmera OK: quadro {rgb_check.shape[1]}x{rgb_check.shape[0]} recebido ({len(pkt.payload)} bytes JPEG).")

        # Auto-calibração HSV opcional para a iluminação exata da sala
        if args.calibrate_colors:
            print("\n[4/4] Auto-calibração HSV na iluminação real da sala:")
            calibrated: dict[str, ColorHsvProfile] = {}
            for cname in args.calibrate_colors:
                input(
                    f"\n  Segure a bexiga '{cname.upper()}' centralizada a ~40 cm da câmera do drone "
                    "e pressione ENTER..."
                )
                time.sleep(0.25)
                frame_pkt = adapter.get_latest_camera_frame()
                if frame_pkt is None or not frame_pkt.payload:
                    print(f"  ERRO: sem quadro da câmera para '{cname}'.")
                    continue
                rgb = decode_jpeg_to_rgb(frame_pkt.payload)
                prof = calibrate_hsv_from_center_patch(rgb, cname)
                calibrated[prof.name] = prof
                # Validação imediata na imagem capturada
                det_test = BalloonDetector({prof.name: prof}, (prof.name,)).detect(rgb)
                if det_test:
                    d0 = det_test[0]
                    print(
                        f"  OK [{prof.name}]: H={prof.h_ranges_deg}, S>={prof.s_min}, V>={prof.v_min} "
                        f"| detecção imediata: area={d0.area_px}px, diam={d0.apparent_diameter_px:.1f}px, conf={d0.confidence:.2f}"
                    )
                else:
                    print(f"  AVISO [{prof.name}]: perfil salvo (H={prof.h_ranges_deg}), mas área pequena no quadro.")

            cal_path = save_classroom_calibration(
                color_profiles=calibrated,
                nominal_balloon_diameter_m=args.balloon_diameter,
                path=DEFAULT_CLASSROOM_CAL_PATH,
            )
            print(f"\nCalibração da sala salva em {cal_path} (será carregada automaticamente no Projeto 2).")
        elif args.balloon_diameter is not None:
            cfg = load_balloon_mission_config(DEFAULT_P2_CONFIG)
            cal_path = save_classroom_calibration(
                color_profiles=cfg.color_profiles,
                nominal_balloon_diameter_m=args.balloon_diameter,
                path=DEFAULT_CLASSROOM_CAL_PATH,
            )
            print(f"\n[4/4] Diâmetro nominal ({args.balloon_diameter:.3f} m) salvo em {cal_path}.")
        else:
            print("\n[4/4] Pré-voo concluído! (Use --calibrate-colors red yellow se quiser calibrar o HSV da sala.)")

        ready = bool(st.get("sdk_registered") and st.get("rc_connected") and st.get("product_connected") and telem.battery_pct >= 35.0)
        print(f"\n>>> PRONTO PARA VOAR: {'SIM' if ready else 'VERIFICAR ITENS ACIMA'}")
        return 0 if ready else 1
    finally:
        try:
            adapter.set_camera_stream(enabled=False)
        except Exception:
            pass
        adapter.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
