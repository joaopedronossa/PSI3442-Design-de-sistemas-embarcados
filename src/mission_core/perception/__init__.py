"""Módulo de percepção visual (F2) para detecção e classificação de balões (Projeto 2)."""

from .balloon_detector import BalloonDetection, BalloonDetector, decode_jpeg_to_rgb

__all__ = ["BalloonDetection", "BalloonDetector", "decode_jpeg_to_rgb"]
