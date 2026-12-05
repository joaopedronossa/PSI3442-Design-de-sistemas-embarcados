"""Interface abstrata para controle e telemetria de drone (Simulador ou DJI MSDK)."""

from __future__ import annotations

from abc import ABC, abstractmethod

from .types import SimGroundTruth, TelemetryFrame, VelocityCommand


class DroneAdapter(ABC):
    """Contrato único entre o núcleo de missão e a camada de atuação/telemetria."""

    @property
    @abstractmethod
    def environment_name(self) -> str:
        """Identifica explicitamente o ambiente ('simulation' ou 'real_flight')."""

    @property
    @abstractmethod
    def time_scale(self) -> float:
        """Escala de tempo utilizada (1.0 em tempo real; >= 1.0 em simulação acelerada)."""

    @abstractmethod
    def now_s(self) -> float:
        """Retorna o instante atual no relógio da missão (segundos)."""

    @abstractmethod
    def connect(self) -> None:
        """Estabelece conexão com o adaptador/aeronave e habilita telemetria."""

    @abstractmethod
    def disconnect(self) -> None:
        """Encerra conexão de forma segura."""

    @abstractmethod
    def takeoff(self) -> None:
        """Inicia procedimento de decolagem vertical controlada."""

    @abstractmethod
    def land(self) -> None:
        """Aciona procedimento de toque final e desligamento dos motores."""

    @abstractmethod
    def send_velocity(self, cmd: VelocityCommand) -> None:
        """Envia comando de velocidade em referencial BODY (Virtual Stick)."""

    @abstractmethod
    def stop_hover(self) -> None:
        """Zera velocidades comandadas para manter voo pairado imediato."""

    @abstractmethod
    def get_telemetry(self) -> TelemetryFrame:
        """Obtém a observação mais recente dos sensores/telemetria."""

    @abstractmethod
    def step(self, dt_s: float) -> None:
        """Avança um ciclo de controle (em simulação avança a física; em real aguarda dt)."""

    def get_ground_truth_for_eval(self) -> SimGroundTruth | None:
        """Disponível apenas no simulador para auditoria pós-voo (nunca usado pelo controle)."""
        return None
