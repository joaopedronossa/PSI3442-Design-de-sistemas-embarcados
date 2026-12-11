"""Ferramenta de verificação de bancada e aferição de eixos (+X/+Y/+Z/+Yaw) no Mini 4 Pro.

Atende diretamente à mitigação de risco da Seção 6 da entrega intermediária:
  "Teste obrigatório de bancada com ganhos reduzidos (0,10 m/s) validando
   mapeamento +X/+Y/+Z/+Yaw antes de liberar o quadrado."

Modos de uso:
  1. Somente leitura de telemetria (sem motores / sem voo):
     python -m src.adapters.dji_bridge.bench_axis_check --host 192.168.1.100 --monitor-only
  2. Teste de micro-pulsos em voo assistido (requer --allow-flight e piloto com RC-N2 na mão):
     python -m src.adapters.dji_bridge.bench_axis_check --host 192.168.1.100 --allow-flight
"""

from __future__ import annotations

import argparse
import sys

from src.adapters.common.types import VelocityCommand
from src.adapters.dji_bridge.calibration_store import (
    DEFAULT_HW_CAL_PATH,
    DjiHardwareCalibration,
    load_hardware_calibration,
    save_hardware_calibration,
)
from src.adapters.dji_bridge.dji_adapter import DjiBridgeAdapter, DjiBridgeConfig
from src.adapters.dji_bridge.protocol import AxisMapping, DEFAULT_BRIDGE_PORT


def _run_pulse(
    adapter: DjiBridgeAdapter,
    label: str,
    cmd: VelocityCommand,
    duration_s: float,
    dt_s: float = 0.05,
) -> None:
    print(f"\n>>> Pulso [{label}] por {duration_s:.1f} s: {cmd.to_dict()}")
    steps = max(1, int(round(duration_s / dt_s)))
    for _ in range(steps):
        adapter.send_velocity(cmd)
        adapter.step(dt_s)
    # Hover de estabilização entre pulsos
    for _ in range(int(round(1.5 / dt_s))):
        adapter.stop_hover()
        adapter.step(dt_s)
    telem = adapter.get_telemetry()
    print(
        f"    Após [{label}]: ultra={telem.ultrasonic_height_m} m, "
        f"baro={telem.baro_relative_altitude_m:.2f} m, "
        f"v_body=({telem.vx_body_mps:+.2f}, {telem.vy_body_mps:+.2f}, {telem.vz_up_mps:+.2f}) m/s, "
        f"yaw={telem.yaw_deg:+.1f} deg, bat={telem.battery_pct:.0f}%"
    )


def main(argv: list[str] | None = None) -> int:
    saved = load_hardware_calibration(DEFAULT_HW_CAL_PATH)
    parser = argparse.ArgumentParser(
        description="Validação de bancada (telemetria e convenção de eixos) com RC-N2 + Android MSDK v5."
    )
    parser.add_argument(
        "--host",
        default=saved.host if saved else None,
        help="IP do celular Android na rede Wi-Fi local",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=saved.port if saved else DEFAULT_BRIDGE_PORT,
        help="Porta WebSocket (padrão 8765)",
    )
    parser.add_argument("--token", default="", help="Token opcional de autenticação")
    parser.add_argument("--monitor-only", action="store_true", help="Apenas exibe telemetria ao vivo (sem voo)")
    parser.add_argument("--allow-flight", action="store_true", help="Autoriza decolagem e micro-pulsos a 0,10 m/s")
    parser.add_argument("--speed", type=float, default=0.10, help="Velocidade de teste em m/s (máx. 0,15)")
    parser.add_argument(
        "--swap-pitch-roll",
        action="store_true",
        default=saved.axis_mapping.swap_pitch_roll if saved else False,
        help="Inverte pitch/roll no mapeamento Android",
    )
    parser.add_argument(
        "--forward-sign",
        type=float,
        default=saved.axis_mapping.forward_sign if saved else 1.0,
        choices=[-1.0, 1.0],
    )
    parser.add_argument(
        "--lateral-sign",
        type=float,
        default=saved.axis_mapping.lateral_sign if saved else -1.0,
        choices=[-1.0, 1.0],
    )
    parser.add_argument(
        "--yaw-sign",
        type=float,
        default=saved.axis_mapping.yaw_sign if saved else -1.0,
        choices=[-1.0, 1.0],
    )
    parser.add_argument(
        "--save-axes",
        action="store_true",
        help="Salva IP e mapeamento de eixos em config/dji_hardware_calibration.json para uso automático em P1 e P2",
    )
    args = parser.parse_args(argv)

    if not args.host:
        print("Informe --host <IP_DO_CELULAR>.", file=sys.stderr)
        return 2

    axis_mapping = AxisMapping(
        forward_sign=args.forward_sign,
        lateral_sign=args.lateral_sign,
        vertical_sign=1.0,
        yaw_sign=args.yaw_sign,
        swap_pitch_roll=args.swap_pitch_roll,
    )
    if args.save_axes:
        cal_path = save_hardware_calibration(
            DjiHardwareCalibration(host=args.host, port=args.port, axis_mapping=axis_mapping),
            DEFAULT_HW_CAL_PATH,
        )
        print(f"Calibração de hardware salva em {cal_path}: {axis_mapping.to_dict()}")

    test_speed = min(max(0.05, args.speed), 0.15)
    cfg = DjiBridgeConfig(
        host=args.host,
        port=args.port,
        auth_token=args.token,
        axis_mapping=axis_mapping,
    )
    adapter = DjiBridgeAdapter(cfg)

    print(f"Conectando ao app Android em ws://{args.host}:{args.port} ...")
    adapter.connect()
    print(f"Conectado! Status inicial do servidor Android: {adapter.server_status}")

    try:
        if args.monitor_only or not args.allow_flight:
            print("Modo somente leitura (use --allow-flight para testar pulsos em voo). Ctrl+C para sair.")
            while True:
                t = adapter.get_telemetry()
                print(
                    f"t={t.timestamp_s:6.1f}s | link={t.link_ok} fly={t.is_flying} mot={t.motors_on} "
                    f"| ultra={str(t.ultrasonic_height_m):>4s}m baro={t.baro_relative_altitude_m:5.2f}m "
                    f"| v_body=({t.vx_body_mps:+.2f},{t.vy_body_mps:+.2f},{t.vz_up_mps:+.2f}) "
                    f"| yaw={t.yaw_deg:+6.1f}deg | bat={t.battery_pct:4.0f}% | mode={t.flight_mode}"
                )
                adapter.step(0.25)

        print("\nATENÇÃO: Piloto humano deve estar com o DJI RC-N2 em mãos no modo Normal (N).")
        confirm = input("Digite 'CONFIRMO' para iniciar decolagem e pulsos de 0,10 m/s: ").strip()
        if confirm != "CONFIRMO":
            print("Teste cancelado pelo operador.")
            return 0

        adapter.takeoff()
        print("Decolagem enviada. Aguardando 4,0 s para estabilizar em hover...")
        for _ in range(80):
            adapter.stop_hover()
            adapter.step(0.05)

        _run_pulse(adapter, "+X FRENTE", VelocityCommand(vx_body_mps=test_speed), duration_s=1.0)
        _run_pulse(adapter, "-X TRÁS", VelocityCommand(vx_body_mps=-test_speed), duration_s=1.0)
        _run_pulse(adapter, "+Y ESQUERDA", VelocityCommand(vy_body_mps=test_speed), duration_s=1.0)
        _run_pulse(adapter, "-Y DIREITA", VelocityCommand(vy_body_mps=-test_speed), duration_s=1.0)
        _run_pulse(adapter, "+Z SUBIR", VelocityCommand(vz_up_mps=test_speed), duration_s=0.8)
        _run_pulse(adapter, "-Z DESCER", VelocityCommand(vz_up_mps=-test_speed), duration_s=0.8)
        _run_pulse(adapter, "+YAW CCW (ESQ)", VelocityCommand(yaw_rate_degps=10.0), duration_s=0.8)
        _run_pulse(adapter, "-YAW CW (DIR)", VelocityCommand(yaw_rate_degps=-10.0), duration_s=0.8)

        print("\nEnviando pouso suave...")
        adapter.land()
        for _ in range(120):
            t = adapter.get_telemetry()
            if not t.is_flying and not t.motors_on:
                print("Pouso confirmado pelos sensores.")
                break
            adapter.step(0.05)
        return 0
    except KeyboardInterrupt:
        print("\nInterrupção do operador: acionando emergency_stop (hover/pouso local)...")
        adapter.emergency_stop("BENCH_KEYBOARD_INTERRUPT")
        return 130
    finally:
        adapter.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
