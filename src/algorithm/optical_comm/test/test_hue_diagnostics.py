import unittest
import numpy as np
from optical_comm.vision.hue import HueClassifier


class HueDiagnosticsTest(unittest.TestCase):
    def detector(self):
        n=HueClassifier(background_frames=1,min_pixels=4,centers={'BLUE':240.,'GREEN':120.})
        n.classify(np.zeros((12,12,3),dtype=np.uint8))
        return n

    def test_rejected_hue_pixels_are_off_not_unknown_regions(self):
        n=self.detector();image=np.zeros((12,12,3),dtype=np.uint8);image[2:6,2:6]=(200,200,0)
        self.assertEqual(n.classify(image).symbol,'OFF')
        self.assertEqual(n.diagnostics['reason'],'insufficient_color_pixels')
        self.assertEqual(n.diagnostics['rejected_hue_pixels'],16)
        self.assertEqual(n.diagnostics['accepted_pixels'],0)

    def test_mixed_colors_explain_unknown_without_changing_off_semantics(self):
        n=self.detector();image=np.zeros((12,12,3),dtype=np.uint8)
        image[1:5,1:5]=(200,0,0);image[7:11,7:11]=(0,200,0)
        self.assertEqual(n.classify(image).symbol,'UNKNOWN')
        self.assertEqual(n.diagnostics['reason'],'mixed_colors')
        self.assertEqual(n.diagnostics['dominant_fraction'],.5)
        self.assertEqual(n.diagnostics['dominance_threshold'],.7)
        self.assertEqual(n.diagnostics['accepted_pixels'],32)
        n.classify(np.zeros_like(image))
        self.assertEqual(n.diagnostics['reason'],'no_changed_valid_pixels')
        self.assertEqual(n.diagnostics['accepted_pixels'],0)
