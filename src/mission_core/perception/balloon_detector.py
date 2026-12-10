"""Detector e classificador de balões em imagens RGB/JPEG (F2 — R02).

Opera exclusivamente sobre imagens da câmera (seja o stream JPEG vindo do
ICameraStreamManager no DJI Mini 4 Pro real ou a câmera sintética 3D no simulador),
sem jamais acessar verdade de referência (R05).

Pipeline de percepção:
1. Compensação adaptativa de iluminação (normalização suave de brilho para ambientes escuros).
2. Conversão vetorizada RGB -> HSV (NumPy puro, sem dependência de OpenCV).
3. Segmentação por perfis de cor configurados (R01), discriminando cores-alvo vs. não alvo.
4. Extração de componentes conexos em grade subamostrada + refinamento em resolução total.
5. Estimativa de circularidade e oclusão parcial (por razão de aspecto / borda da imagem),
   corrigindo o diâmetro aparente estimado quando o balão está parcialmente ocluído.
"""

from __future__ import annotations

import io
import math
from collections import deque
from dataclasses import dataclass

import numpy as np
from PIL import Image

from src.adapters.common.balloon_config import ColorHsvProfile


@dataclass(frozen=True)
class BalloonDetection:
    """Detecção visual de um balão no quadro óptico da câmera."""

    color: str
    is_target: bool
    cx_px: float
    cy_px: float
    bbox_x_min: int
    bbox_y_min: int
    bbox_x_max: int
    bbox_y_max: int
    width_px: float
    height_px: float
    apparent_diameter_px: float
    area_px: int
    fill_ratio: float
    confidence: float
    partially_occluded: bool
    image_width: int
    image_height: int


def decode_jpeg_to_rgb(jpeg_bytes: bytes) -> np.ndarray:
    """Decodifica quadro JPEG (ex.: CameraFramePacket do Android MSDK v5) para RGB uint8."""
    with Image.open(io.BytesIO(jpeg_bytes)) as img:
        return np.asarray(img.convert("RGB"), dtype=np.uint8)


def _rgb_to_hsv_arrays(rgb: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Converte imagem RGB uint8 (H, W, 3) para (H_deg [0..360], S [0..1], V [0..1])."""
    arr = rgb.astype(np.float32) * (1.0 / 255.0)
    r = arr[:, :, 0]
    g = arr[:, :, 1]
    b = arr[:, :, 2]

    cmax = np.maximum(np.maximum(r, g), b)
    cmin = np.minimum(np.minimum(r, g), b)
    delta = cmax - cmin

    h = np.zeros_like(cmax)
    nz = delta > 1e-5
    r_max = nz & (cmax == r)
    g_max = nz & (cmax == g) & (~r_max)
    b_max = nz & (~r_max) & (~g_max)

    h[r_max] = (60.0 * ((g[r_max] - b[r_max]) / delta[r_max])) % 360.0
    h[g_max] = 60.0 * ((b[g_max] - r[g_max]) / delta[g_max]) + 120.0
    h[b_max] = 60.0 * ((r[b_max] - g[b_max]) / delta[b_max]) + 240.0

    s = np.zeros_like(cmax)
    v_nz = cmax > 1e-5
    s[v_nz] = delta[v_nz] / cmax[v_nz]
    return h, s, cmax


def _find_connected_boxes(mask: np.ndarray, min_pixels: int) -> list[tuple[int, int, int, int, int]]:
    """Extrai caixas delimitadoras (x0, y0, x1, y1, area) de componentes conexos em grade adaptativa."""
    h_full, w_full = mask.shape
    step = max(2, min(h_full, w_full) // 36)
    ds = mask[::step, ::step]
    dh, dw = ds.shape
    ys, xs = np.nonzero(ds)
    if xs.size == 0:
        return []

    visited = np.zeros((dh, dw), dtype=np.bool_)
    boxes: list[tuple[int, int, int, int, int]] = []
    min_ds_pixels = max(2, min_pixels // (step * step))

    for idx in range(xs.size):
        sy = int(ys[idx])
        sx = int(xs[idx])
        if visited[sy, sx]:
            continue
        visited[sy, sx] = True
        queue: deque[tuple[int, int]] = deque([(sy, sx)])
        min_x = max_x = sx
        min_y = max_y = sy
        count = 0

        while queue:
            cy, cx = queue.popleft()
            count += 1
            if cx < min_x:
                min_x = cx
            if cx > max_x:
                max_x = cx
            if cy < min_y:
                min_y = cy
            if cy > max_y:
                max_y = cy

            for ny, nx in ((cy - 1, cx), (cy + 1, cx), (cy, cx - 1), (cy, cx + 1)):
                if 0 <= ny < dh and 0 <= nx < dw and ds[ny, nx] and not visited[ny, nx]:
                    visited[ny, nx] = True
                    queue.append((ny, nx))

        if count >= min_ds_pixels:
            x0 = max(0, min_x * step - step)
            y0 = max(0, min_y * step - step)
            x1 = min(w_full - 1, max_x * step + step)
            y1 = min(h_full - 1, max_y * step + step)
            sub = mask[y0 : y1 + 1, x0 : x1 + 1]
            full_area = int(np.count_nonzero(sub))
            if full_area >= min_pixels:
                boxes.append((x0, y0, x1, y1, full_area))

    return boxes


class BalloonDetector:
    """Detecta e classifica balões (alvo vs. não alvo) em imagens RGB/JPEG."""

    def __init__(
        self,
        color_profiles: dict[str, ColorHsvProfile],
        target_colors: tuple[str, ...],
        min_area_px: int = 36,
    ) -> None:
        self.color_profiles = color_profiles
        self.target_colors = set(c.lower() for c in target_colors)
        self.min_area_px = min_area_px

    def detect_from_jpeg(self, jpeg_bytes: bytes) -> list[BalloonDetection]:
        if not jpeg_bytes:
            return []
        rgb = decode_jpeg_to_rgb(jpeg_bytes)
        return self.detect(rgb)

    def detect(self, rgb_image: np.ndarray) -> list[BalloonDetection]:
        """Executa segmentação HSV + análise geométrica de oclusão na imagem RGB (H, W, 3)."""
        if rgb_image.ndim != 3 or rgb_image.shape[2] != 3:
            raise ValueError("Imagem deve ter formato (H, W, 3) em RGB.")

        img_h, img_w, _ = rgb_image.shape
        h_deg, sat, val = _rgb_to_hsv_arrays(rgb_image)

        # Compensação adaptativa de baixa iluminação (R02):
        # Se a cena estiver escura (média V < 0,32), relaxa levemente o piso de V
        mean_v = float(np.mean(val))
        v_scale = 0.65 if mean_v < 0.28 else (0.82 if mean_v < 0.38 else 1.0)

        detections: list[BalloonDetection] = []
        for color_name, prof in self.color_profiles.items():
            h_mask = np.zeros((img_h, img_w), dtype=np.bool_)
            for lo, hi in prof.h_ranges_deg:
                h_mask |= (h_deg >= lo) & (h_deg <= hi)

            mask = h_mask & (sat >= prof.s_min) & (val >= prof.v_min * v_scale)
            if int(np.count_nonzero(mask)) < self.min_area_px:
                continue

            boxes = _find_connected_boxes(mask, min_pixels=self.min_area_px)
            for x0, y0, x1, y1, area in boxes:
                sub = mask[y0 : y1 + 1, x0 : x1 + 1]
                ys_sub, xs_sub = np.nonzero(sub)
                if xs_sub.size < self.min_area_px:
                    continue

                # Refina bbox exata dentro da ROI
                rx0 = x0 + int(xs_sub.min())
                rx1 = x0 + int(xs_sub.max())
                ry0 = y0 + int(ys_sub.min())
                ry1 = y0 + int(ys_sub.max())
                bw = float(rx1 - rx0 + 1)
                bh = float(ry1 - ry0 + 1)
                if bw < 6.0 or bh < 6.0:
                    continue

                cx = x0 + float(np.mean(xs_sub))
                cy = y0 + float(np.mean(ys_sub))
                bbox_area = max(1.0, bw * bh)
                fill_ratio = float(area) / bbox_area

                # Rejeita ruído muito esparso que não parece superfície de balão
                if fill_ratio < 0.35:
                    continue

                aspect = min(bw, bh) / max(bw, bh)
                clipped_horiz = (rx0 <= 1) or (rx1 >= (img_w - 2))
                clipped_vert = (ry0 <= 1) or (ry1 >= (img_h - 2))
                partially_occluded = (aspect < 0.78 and not clipped_vert) or clipped_horiz

                # Estimativa robusta do diâmetro aparente:
                # 1. Balão preenchendo largura E altura -> proximidade crítica (saturação):
                #    superestima levemente o diâmetro para acionar recuo anticolisão imediato.
                # 2. Apenas recorte vertical (normal em 16:9 abaixo de ~12 cm): o diâmetro
                #    horizontal `bw` no equador do balão permanece intacto e exato!
                # 3. Oclusão parcial lateral: usa o eixo não ocluído max(bw, bh).
                # 4. Balão inteiramente visível: média entre diâmetro de bbox e diâmetro equivalente.
                eq_diam = 2.0 * math.sqrt(float(area) / math.pi)
                if clipped_horiz and clipped_vert and bw >= 0.85 * img_w:
                    apparent_diam = max(bw, img_w * 1.12)
                elif clipped_vert and not clipped_horiz:
                    apparent_diam = bw
                elif partially_occluded:
                    apparent_diam = max(bw, bh)
                else:
                    apparent_diam = 0.5 * (0.5 * (bw + bh) + eq_diam)

                # Confiança combina circularidade ideal de disco (~pi/4 = 0.785), área e saturação
                circle_score = max(0.0, 1.0 - abs(fill_ratio - 0.785) * 1.6)
                size_score = min(1.0, math.sqrt(float(area)) / 24.0)
                occl_penalty = 0.85 if partially_occluded else 1.0
                confidence = max(0.15, min(0.99, (0.55 * circle_score + 0.45 * size_score) * occl_penalty))

                detections.append(
                    BalloonDetection(
                        color=color_name,
                        is_target=(color_name in self.target_colors),
                        cx_px=cx,
                        cy_px=cy,
                        bbox_x_min=rx0,
                        bbox_y_min=ry0,
                        bbox_x_max=rx1,
                        bbox_y_max=ry1,
                        width_px=bw,
                        height_px=bh,
                        apparent_diameter_px=apparent_diam,
                        area_px=area,
                        fill_ratio=fill_ratio,
                        confidence=confidence,
                        partially_occluded=partially_occluded,
                        image_width=img_w,
                        image_height=img_h,
                    )
                )

        # Ordena por área aparente decrescente (mais próximo/nítido primeiro)
        detections.sort(key=lambda d: d.area_px, reverse=True)
        return detections
