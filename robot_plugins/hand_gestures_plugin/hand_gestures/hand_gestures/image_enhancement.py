"""Low-contrast image enhancement for hand detection.

Targets two failure cases of the hand detector:
    - backlit scenes (strong light behind the hand, hand underexposed)
    - low-light scenes (whole frame dark, dark skin close to black)

Only the lightness channel (LAB) is modified so skin hue is preserved.
"""

from __future__ import annotations

import cv2
import numpy as np
from numpy.typing import NDArray


class LowContrastEnhancer:
    """Adaptive gamma (shadow lift) + CLAHE (local contrast) on the L channel.

    Args:
        clahe_clip_limit: CLAHE contrast limit. Higher = stronger local contrast
            but more noise amplification.
        clahe_tile_size: CLAHE grid size (tiles per side).
        min_gamma: Lower bound of the adaptive gamma. Lower = stronger
            brightening of dark frames. Must be in (0, 1].
        denoise: If true, apply a bilateral filter before enhancing, to avoid
            amplifying sensor noise in low light (slower).
    """

    def __init__(
        self,
        clahe_clip_limit: float = 2.5,
        clahe_tile_size: int = 8,
        min_gamma: float = 0.4,
        denoise: bool = False,
    ) -> None:
        tile = max(1, int(clahe_tile_size))
        self.clahe = cv2.createCLAHE(
            clipLimit=float(clahe_clip_limit), tileGridSize=(tile, tile)
        )
        self.min_gamma = float(np.clip(min_gamma, 0.05, 1.0))
        self.denoise = denoise
        self._ramp = np.linspace(0.0, 1.0, 256)

    def _gamma_lut(self, l_channel: NDArray) -> NDArray:
        # Map the frame mean brightness towards mid-grey (128).
        # Bright/normal frames (mean >= 128) get gamma = 1 (unchanged).
        mean = float(np.clip(l_channel.mean(), 1.0, 254.0))
        gamma = np.log(128.0 / 255.0) / np.log(mean / 255.0)
        gamma = float(np.clip(gamma, self.min_gamma, 1.0))
        return (self._ramp**gamma * 255.0).astype(np.uint8)

    def enhance(self, img_rgb: NDArray) -> NDArray:
        """Return an enhanced copy of an RGB uint8 image."""
        if self.denoise:
            img_rgb = cv2.bilateralFilter(img_rgb, d=5, sigmaColor=50, sigmaSpace=50)

        lab = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2LAB)
        l_channel, a_channel, b_channel = cv2.split(lab)

        l_channel = cv2.LUT(l_channel, self._gamma_lut(l_channel))
        l_channel = self.clahe.apply(l_channel)

        lab = cv2.merge((l_channel, a_channel, b_channel))
        return cv2.cvtColor(lab, cv2.COLOR_LAB2RGB)
