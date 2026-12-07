"""Synthetic image checks only; not a rendering or underwater calibration test."""
import colorsys
from pathlib import Path
import unittest

import numpy as np
import yaml

from optical_comm.codecs import make_codec
from optical_comm.drivers.stonefish_led import validate_profile
from optical_comm.physical.link import Receiver, Timing, Transmitter
from optical_comm.protocol.frame import Frame, FrameCodec, Kind
import optical_comm.vision as vision_api


def image(hue=None, value=255, saturation=1):
    sample = np.zeros((16, 16, 3), dtype=np.uint8)
    if hue is not None:
        rgb = colorsys.hsv_to_rgb(hue / 360., saturation, value / 255.)
        sample[3:7, 3:7] = tuple(round(c * 255) for c in rgb[::-1])
    return sample


class HueTest(unittest.TestCase):
    def detector(self, **kwargs):
        self.assertTrue(hasattr(vision_api, "HueClassifier"), "hue classifier must be exported")
        detector = vision_api.HueClassifier(background_frames=1, min_pixels=8, **kwargs)
        detector.classify(image())
        return detector

    def test_literal_hue_alphabets_and_padding(self):
        for name, bits, symbols in (
            ("hue_1bit", "01", ("BLUE", "GREEN")),
            ("hue_2bit", "00011110", ("BLUE", "BLUE_CYAN", "CYAN_GREEN", "GREEN")),
        ):
            with self.subTest(codec=name):
                codec = make_codec(name)
                self.assertEqual(codec.encode(bits), symbols)
                self.assertEqual(codec.sync_symbol, "BLUE")
                self.assertEqual(codec.decode(codec.encode("10101"), valid_bits=5), "10101")
                with self.assertRaises(ValueError):
                    codec.decode(("OFF",))

    def test_symbol_depends_on_hue_across_valid_brightness(self):
        detector = self.detector()
        for hue, expected in ((240, "BLUE"), (200, "BLUE_CYAN"), (160, "CYAN_GREEN"), (120, "GREEN")):
            for value in (60, 125, 250):
                with self.subTest(hue=hue, value=value):
                    self.assertEqual(detector.classify(image(hue, value)).symbol, expected)

    def test_off_unknown_colors_and_validity_masks(self):
        detector = self.detector()
        for sample in (image(), image(0), image(60), image(240, value=20), image(240, saturation=.1)):
            self.assertEqual(detector.classify(sample).symbol, "OFF")
        unchanged = image(240)
        detector.reset_background()
        detector.classify(unchanged)
        self.assertEqual(detector.classify(unchanged).symbol, "OFF")

    def test_hue_gaps_and_competing_symbols_do_not_guess(self):
        detector = self.detector(max_deviation=30, ambiguity_margin=6)
        # 220 degrees is exactly between BLUE and BLUE_CYAN, despite overlapping ranges.
        self.assertEqual(detector.classify(image(220)).symbol, "OFF")
        self.assertEqual(detector.classify(image(218)).symbol, "OFF")
        sample = image(240)
        sample[9:13, 9:13] = (0, 255, 0)
        self.assertEqual(detector.classify(sample).symbol, "UNKNOWN")

    def test_circular_hue_distance_and_minimum_pixel_count(self):
        detector = self.detector(centers={"RED": 359}, max_deviation=5)
        self.assertEqual(detector.classify(image(1)).symbol, "RED")
        sample = image(1)
        sample[4:7, 3:7] = 0  # Four accepted pixels are too few.
        self.assertEqual(detector.classify(sample).symbol, "OFF")

    def test_invalid_configuration_and_images_fail_early(self):
        for setting in ({"max_deviation": -1}, {"ambiguity_margin": -1}, {"centers": {}},
                        {"centers": {"BLUE": float("nan")}}, {"dominance": 0},
                        {"minimum_value": 256}, {"minimum_change": float("inf")}):
            with self.subTest(setting=setting), self.assertRaises(ValueError):
                self.detector(**setting)
        with self.assertRaises(ValueError):
            self.detector().classify(np.zeros((2, 2), dtype=np.uint8))

    def test_profile_selects_hue_without_legacy_brightness_arguments(self):
        self.assertTrue(hasattr(vision_api, "make_classifier"), "classifier selection must be available")
        config_dir = Path(__file__).resolve().parents[1] / "config"
        profile = yaml.safe_load((config_dir / "hue.yaml").read_text(encoding="utf-8"))
        legacy = yaml.safe_load((config_dir / "vision.yaml").read_text(encoding="utf-8"))["vision"]
        for name in ("hue_1bit", "hue_2bit"):
            codec = make_codec(name)
            detector = vision_api.make_classifier(profile["vision_mode"], codec,
                vision=legacy, hue_vision=profile["hue_vision"])
            states = validate_profile(codec, profile["symbols"])
            side=max(16,int(np.ceil(np.sqrt(detector.min_pixels))))
            for _ in range(detector.background_frames):
                detector.classify(np.zeros((side,side,3),dtype=np.uint8))
            for symbol, (rgb, power) in states.items():
                sample = np.zeros((side,side,3),dtype=np.uint8)
                sample[:] = tuple(round(c * power * 255) for c in rgb[::-1])
                self.assertEqual(detector.classify(sample).symbol, symbol)
        legacy_detector = vision_api.make_classifier(vision=legacy)
        self.assertEqual(legacy_detector.high_thresholds, {"BLUE": 107, "GREEN": 80})
        with self.assertRaises(ValueError):
            vision_api.make_classifier("typo")

    def test_both_modes_recover_complete_frames_from_30hz_images(self):
        hues = {"OFF": None, "BLUE": 240, "BLUE_CYAN": 200, "CYAN_GREEN": 160, "GREEN": 120}
        for name in ("hue_1bit", "hue_2bit"):
            with self.subTest(codec=name):
                codec, frames, timing = make_codec(name), FrameCodec(), Timing()
                transmitter, receiver = Transmitter(codec, frames, timing), Receiver(codec, frames, timing)
                detector = self.detector()
                target = Frame(Kind.REPLY, 2, "000111100001101")
                transmitter.start(target, 0.)
                recovered = []
                for tick in range(int((transmitter.duration(target) + 1) * 30)):
                    now = tick / 30.
                    symbol, _ = transmitter.step(now)
                    observation = detector.classify(image(hues[symbol], value=(60, 125, 250)[tick % 3]))
                    frame = receiver.observe(now + 1234., observation.symbol, observation.confidence)
                    if frame is not None:
                        recovered.append(frame)
                self.assertEqual(recovered, [target])


if __name__ == "__main__":
    unittest.main()
