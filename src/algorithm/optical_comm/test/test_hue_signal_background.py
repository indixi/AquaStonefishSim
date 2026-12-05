"""Opt-in background learning for a fixed dark scene with steady beacons."""
import unittest

import numpy as np

from optical_comm.vision.hue import HueClassifier


def frame(blue=False, green=False):
    result = np.zeros((8, 8, 3), dtype=np.uint8)
    if blue:
        result[1:3, 1:3] = (200, 0, 0)
    if green:
        result[5:7, 5:7] = (0, 200, 0)
    return result


class HueSignalBackgroundTest(unittest.TestCase):
    def detector(self, **kwargs):
        try:
            return HueClassifier(background_frames=2, min_pixels=4,
                                 exclude_signal_colors_from_background=True, **kwargs)
        except TypeError as error:
            self.fail("opt-in signal exclusion is required: {}".format(error))

    def test_steady_beacons_during_learning_do_not_hide_later_symbols(self):
        detector = self.detector()
        self.assertEqual(detector.classify(frame(True, True)).symbol, "UNKNOWN")
        self.assertEqual(detector.classify(frame(True, True)).symbol, "OFF")
        for sample, expected in ((frame(), "OFF"), (frame(True), "BLUE"),
                                 (frame(green=True), "GREEN"), (frame(True, True), "UNKNOWN")):
            with self.subTest(expected=expected):
                self.assertEqual(detector.classify(sample).symbol, expected)
        self.assertEqual(detector.pixel_counts["BLUE"], 4)
        self.assertEqual(detector.pixel_counts["GREEN"], 4)

    def test_default_keeps_learning_steady_lights_as_background(self):
        detector = HueClassifier(background_frames=2, min_pixels=4)
        detector.classify(frame(True, True))
        detector.classify(frame(True, True))
        self.assertEqual(detector.classify(frame(True, True)).symbol, "OFF")

    def test_below_value_gate_pixels_are_still_learned(self):
        detector = self.detector()
        dim = frame(True)
        dim[1:3, 1:3] = (30, 0, 0)
        detector.classify(dim)
        detector.classify(dim)
        dim[1:3, 1:3] = (40, 0, 0)
        self.assertEqual(detector.classify(dim).symbol, "OFF")

    def test_below_saturation_gate_pixels_are_still_learned(self):
        detector = self.detector(minimum_change=25)
        sample = frame(green=True)
        sample[5:7, 5:7] = (150, 200, 150)
        detector.classify(sample)
        detector.classify(sample)
        sample[5:7, 5:7] = (130, 200, 130)
        self.assertEqual(detector.classify(sample).symbol, "OFF")

    def test_signal_exclusion_setting_requires_boolean(self):
        for value in (0, 1, "true", None):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    HueClassifier(exclude_signal_colors_from_background=value)


if __name__ == "__main__":
    unittest.main()
