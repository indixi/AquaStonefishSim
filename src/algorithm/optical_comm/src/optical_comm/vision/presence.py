"""Stateless pure-blue/green presence decisions from accepted hue counts."""
import math
from collections.abc import Mapping
from numbers import Integral, Real


class ColorPresence:
    """Require absolute support and comparable proportions for dual presence.

    Fractions use all accepted hue pixels, including intermediate colors.
    Ambiguous evidence returns an empty tuple, never a guessed second lamp.
    """

    def __init__(self, min_pixels=4, dual_min_fraction=.30, single_min_fraction=.70):
        if type(min_pixels) is not int or min_pixels < 1:
            raise ValueError("min_pixels must be a positive integer")
        for value in (dual_min_fraction, single_min_fraction):
            if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
                raise ValueError("presence fractions must be finite numbers")
        if not 0 < dual_min_fraction <= .5:
            raise ValueError("dual_min_fraction must be in (0, 0.5]")
        if not .5 < single_min_fraction <= 1:
            raise ValueError("single_min_fraction must be in (0.5, 1]")
        self.min_pixels = min_pixels
        self.dual_min_fraction = dual_min_fraction
        self.single_min_fraction = single_min_fraction

    def classify(self, counts):
        """Return (), ('BLUE',), ('GREEN',), or ('BLUE', 'GREEN')."""
        if not isinstance(counts, Mapping):
            raise ValueError("pixel counts must be a mapping")
        if any(isinstance(value, bool) or not isinstance(value, Integral) or value < 0
               for value in counts.values()):
            raise ValueError("pixel counts must be nonnegative integers")
        total = sum(int(value) for value in counts.values())
        if total == 0:
            return ()
        colors = ("BLUE", "GREEN")
        supported = tuple(color for color in colors
                          if counts.get(color, 0) >= self.min_pixels)
        if len(supported) == 2 and all(
                counts[color] / total >= self.dual_min_fraction for color in colors):
            return colors
        return tuple(color for color in supported
                     if counts[color] / total >= self.single_min_fraction)
