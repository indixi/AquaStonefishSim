"""Pure presence decisions from accepted hue pixel counts."""
import unittest

try:
    from optical_comm.vision.presence import ColorPresence
except ModuleNotFoundError:
    ColorPresence = None


class ColorPresenceTest(unittest.TestCase):
    def detector(self, **settings):
        self.assertIsNotNone(ColorPresence, "pure color presence detector is required")
        return ColorPresence(**settings)

    def test_comparable_colors_need_absolute_and_relative_support(self):
        detector = self.detector()
        for counts in ({"BLUE": 4, "GREEN": 4}, {"BLUE": 30, "GREEN": 70},
                       {"GREEN": 30, "BLUE": 70}, {"BLUE": 6, "GREEN": 4}):
            with self.subTest(counts=counts):
                self.assertEqual(detector.classify(counts), ("BLUE", "GREEN"))

    def test_small_other_color_does_not_create_dual_presence(self):
        detector = self.detector()
        for counts, expected in (
            ({"BLUE": 1, "GREEN": 100}, ("GREEN",)),
            ({"BLUE": 100, "GREEN": 1}, ("BLUE",)),
            ({"BLUE": 29, "GREEN": 71}, ("GREEN",)),
            ({"BLUE": 71, "GREEN": 29}, ("BLUE",)),
            ({"BLUE": 3, "GREEN": 7}, ("GREEN",)),
            ({"BLUE": 4}, ("BLUE",)),
            ({"GREEN": 4}, ("GREEN",)),
        ):
            with self.subTest(counts=counts):
                self.assertEqual(detector.classify(counts), expected)

    def test_insufficient_and_uncertain_evidence_returns_no_colors(self):
        detector = self.detector()
        for counts in ({}, {"BLUE": 0, "GREEN": 0}, {"BLUE": 3},
                       {"BLUE": 3, "GREEN": 3}, {"BLUE": 4, "GREEN": 3},
                       {"BLUE": 3, "GREEN": 4}):
            with self.subTest(counts=counts):
                self.assertEqual(detector.classify(counts), ())

    def test_intermediate_hues_count_in_denominator(self):
        detector = self.detector()
        self.assertEqual(detector.classify({"BLUE": 4, "GREEN": 4, "BLUE_CYAN": 100}), ())
        self.assertEqual(detector.classify({"BLUE": 7, "CYAN_GREEN": 3}), ("BLUE",))
        self.assertEqual(detector.classify({"BLUE_CYAN": 100}), ())

    def test_custom_thresholds_apply_and_decisions_are_stateless(self):
        detector = self.detector(min_pixels=5, dual_min_fraction=.4, single_min_fraction=.8)
        counts = {"GREEN": 40, "BLUE": 60}
        self.assertEqual(detector.classify(counts), ("BLUE", "GREEN"))
        self.assertEqual(counts, {"GREEN": 40, "BLUE": 60})
        self.assertEqual(detector.classify({"GREEN": 30, "BLUE": 70}), ())
        self.assertEqual(detector.classify({"GREEN": 20, "BLUE": 80}), ("BLUE",))
        self.assertEqual(detector.classify({"BLUE": 4}), ())
        self.assertEqual(detector.classify({}), ())

    def test_invalid_settings_are_rejected(self):
        for setting, invalid_values in (
            ("min_pixels", (0, -1, 1.5, 4., True, None)),
            ("dual_min_fraction", (0, -.1, .51, float("nan"), float("inf"), True, "0.3", None)),
            ("single_min_fraction", (.5, 0, -1, 1.01, float("nan"), float("inf"), True, "0.7", None)),
        ):
            for value in invalid_values:
                with self.subTest(setting=setting, value=value):
                    with self.assertRaises(ValueError):
                        self.detector(**{setting: value})

    def test_invalid_pixel_counts_are_rejected(self):
        detector = self.detector()
        for counts in (None, [], {"BLUE": -1}, {"GREEN": 4.5}, {"BLUE": True},
                       {"BLUE": float("nan")}, {"BLUE_CYAN": "4"}):
            with self.subTest(counts=counts):
                with self.assertRaises(ValueError):
                    detector.classify(counts)


if __name__ == "__main__":
    unittest.main()
