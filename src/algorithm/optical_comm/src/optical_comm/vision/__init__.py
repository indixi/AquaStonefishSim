from .color_brightness import ColorBrightnessClassifier, Observation
from .hue import HUE_CENTERS, HueClassifier


def make_classifier(mode="brightness", codec=None, vision=None, hue_vision=None):
    """Keep legacy brightness parameters separate from the optional hue profile."""
    if mode == "brightness":
        return ColorBrightnessClassifier(**(vision or {}))
    if mode == "hue":
        settings = dict(hue_vision or {})
        centers = settings.pop("centers", HUE_CENTERS)
        if codec is not None:
            if not codec.data_symbols <= centers.keys():
                raise ValueError("hue centers must cover the selected codec")
            centers = {symbol: center for symbol, center in centers.items() if symbol in codec.data_symbols}
        return HueClassifier(centers=centers, **settings)
    raise ValueError("unknown vision mode: " + str(mode))
