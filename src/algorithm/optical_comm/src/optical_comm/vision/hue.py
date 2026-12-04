"""Background-subtracted hue keying; brightness only gates valid light pixels.

Hue settings use degrees, saturation is in [0, 1], and value/change use
uint8 channel units. Centers and rejection gaps require camera calibration.
"""
import math
import numpy as np

from .color_brightness import Observation

HUE_CENTERS = {"BLUE": 240., "BLUE_CYAN": 200., "CYAN_GREEN": 160., "GREEN": 120.}


class HueClassifier:
    def __init__(self, background_frames=8, min_pixels=8, minimum_change=15,
                 minimum_value=40, minimum_saturation=.35, dominance=.7,
                 centers=None, max_deviation=15, ambiguity_margin=5):
        if type(background_frames) is not int or type(min_pixels) is not int:
            raise ValueError("image sample counts must be integers")
        if background_frames < 1 or min_pixels < 1:
            raise ValueError("invalid image sampling configuration")
        values = (minimum_change, minimum_value, minimum_saturation, dominance,
                  max_deviation, ambiguity_margin)
        if any(not math.isfinite(v) for v in values):
            raise ValueError("non-finite hue setting")
        if not 0 <= minimum_change <= 255 or not 0 <= minimum_value <= 255:
            raise ValueError("invalid light validity thresholds")
        if not 0 <= minimum_saturation <= 1 or not 0 < dominance <= 1:
            raise ValueError("invalid color thresholds")
        if not 0 < max_deviation < 180 or not 0 <= ambiguity_margin < 180:
            raise ValueError("invalid hue tolerance")
        self.centers = dict(HUE_CENTERS if centers is None else centers)
        if not self.centers or any(not isinstance(s, str) or not s or s in ("OFF", "UNKNOWN")
                                  for s in self.centers):
            raise ValueError("invalid hue symbol names")
        if any(not math.isfinite(h) or not 0 <= h < 360 for h in self.centers.values()):
            raise ValueError("hue centers must be finite degrees in [0, 360)")
        if len(set(self.centers.values())) != len(self.centers):
            raise ValueError("hue centers must be distinct")
        self.background_frames = background_frames
        self.min_pixels = min_pixels
        self.minimum_change = minimum_change
        self.minimum_value = minimum_value
        self.minimum_saturation = minimum_saturation
        self.dominance = dominance
        self.max_deviation = max_deviation
        self.ambiguity_margin = ambiguity_margin
        self.reset_background()

    @property
    def ready(self):
        return self._count >= self.background_frames

    def reset_background(self):
        self._background = None
        self._count = 0

    def classify(self, bgr):
        array = np.asarray(bgr)
        if array.ndim != 3 or array.shape[2] != 3 or not array.shape[0] or not array.shape[1] or array.dtype != np.uint8:
            raise ValueError("expected nonempty uint8 BGR image")
        value = array.astype(np.float32)
        if self._background is not None and self._background.shape != value.shape:
            self.reset_background()
        if not self.ready:
            self._count += 1
            if self._background is None:
                self._background = value.copy()
            else:
                self._background += (value - self._background) / self._count
            return Observation("OFF", 1) if self.ready else Observation("UNKNOWN", 0)

        maximum = value.max(axis=2)
        delta = maximum - value.min(axis=2)
        saturation = delta / np.maximum(maximum, 1)
        changed = np.abs(value - self._background).max(axis=2)
        candidate = ((changed >= self.minimum_change) & (maximum >= self.minimum_value)
                     & (saturation >= self.minimum_saturation) & (delta > 0))
        if not candidate.any():
            return Observation("OFF", 1)

        # Compute hue only on candidate pixels, independent of channel magnitude.
        pixels = value[candidate]
        b, g, r = pixels[:, 0], pixels[:, 1], pixels[:, 2]
        span = delta[candidate]
        dominant_channel = pixels.argmax(axis=1)
        hue = np.where(dominant_channel == 2, (g - b) / span,
                       np.where(dominant_channel == 1, (b - r) / span + 2,
                                (r - g) / span + 4)) * 60 % 360
        symbols = tuple(self.centers)
        centers = np.array(tuple(self.centers.values()))
        distance = np.abs((hue[:, None] - centers + 180) % 360 - 180)
        nearest = distance.argmin(axis=1)
        ordered = np.sort(distance, axis=1)
        accepted = ordered[:, 0] <= self.max_deviation
        if len(symbols) > 1:
            accepted &= (ordered[:, 1] - ordered[:, 0]) > self.ambiguity_margin
        counts = np.bincount(nearest[accepted], minlength=len(symbols))
        total = int(counts.sum())
        blue = int(counts[symbols.index("BLUE")]) if "BLUE" in symbols else 0
        green = int(counts[symbols.index("GREEN")]) if "GREEN" in symbols else 0
        if total < self.min_pixels:
            return Observation("OFF", 1, 0, blue, green)
        winner = int(counts.argmax())
        fraction = float(counts[winner]) / total
        if fraction < self.dominance:
            return Observation("UNKNOWN", 0, 0, blue, green)
        feature = float(np.median(maximum[candidate][accepted & (nearest == winner)]))
        return Observation(symbols[winner], fraction, feature, blue, green)
