import unittest
import ast
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
from optical_comm.vision.hue import HueClassifier

class DebugImageTest(unittest.TestCase):
    def test_ros_debug_publishes_current_mask_or_blank_tx_with_camera_header(self):
        path=Path(__file__).resolve().parents[1]/"src/optical_comm/ros_bridge.py"
        tree=ast.parse(path.read_text(encoding="utf-8"))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef));env={}
        exec(compile(ast.Module(body=[cls],type_ignores=[]),"<adapter>","exec"),env)
        node=env["OpticalCommNode"].__new__(env["OpticalCommNode"])
        outputs=[];labels=[];raw=np.zeros((100,100,3),dtype=np.uint8);mask=raw.copy();mask[50,50]=(255,0,0)
        node.vision_mode="hue";node._last_debug=-1
        node.vision=NS(debug_image=mask,pixel_counts={"BLUE":1},min_pixels=4)
        node.debug_images=NS(get_num_connections=lambda:1,publish=outputs.append)
        node.cv=NS(cv2_to_imgmsg=lambda pixels,encoding:NS(pixels=pixels,encoding=encoding))
        fakecv=NS(FONT_HERSHEY_SIMPLEX=0,LINE_AA=0,putText=lambda canvas,text,*args:labels.append(text))
        message=NS(header=object())
        with patch.dict("sys.modules",{"cv2":fakecv}):
            node._publish_debug(message,raw,1.,"BLUE",NS())
            node._publish_debug(message,raw,1.1,"BLUE",NS())
            node._publish_debug(message,raw,2.,"TX (RX paused)")
        self.assertEqual(len(outputs),2)
        self.assertIs(outputs[0].header,message.header)
        self.assertEqual(outputs[0].pixels.shape[1:],mask.shape[1:])
        self.assertGreater(outputs[0].pixels.shape[0],mask.shape[0])
        self.assertTrue(np.array_equal(outputs[0].pixels[-mask.shape[0]:],mask))
        self.assertFalse(outputs[1].pixels.any())
        self.assertIn("TX (RX paused)",labels)

    def test_mask_shows_small_light_even_when_below_threshold(self):
        detector=HueClassifier(background_frames=1,min_pixels=8,centers={"BLUE":240.,"GREEN":120.})
        blank=np.zeros((20,20,3),dtype=np.uint8)
        detector.classify(blank)
        sample=blank.copy();sample[5:7,5:7]=(80,0,0)
        self.assertEqual(detector.classify(sample).symbol,"OFF")
        self.assertEqual(detector.pixel_counts,{"BLUE":4,"GREEN":0})
        self.assertEqual(int(np.count_nonzero(detector.debug_image[:,:,0])),4)
        self.assertEqual(int(detector.debug_image[5,5,0]),255)
        self.assertTrue(np.array_equal(sample[5,5],(80,0,0)))
        detector.min_pixels=4
        self.assertEqual(detector.classify(sample).symbol,"BLUE")
        detector.classify(blank)
        self.assertFalse(detector.debug_image.any())
        self.assertEqual(sum(detector.pixel_counts.values()),0)

    def test_rejected_color_is_gray_and_background_reset_clears_mask(self):
        detector=HueClassifier(background_frames=1,centers={"BLUE":240.,"GREEN":120.})
        blank=np.zeros((20,20,3),dtype=np.uint8);detector.classify(blank)
        sample=blank.copy();sample[5:8,5:8]=(0,0,255)
        detector.classify(sample)
        self.assertTrue(np.array_equal(detector.debug_image[5,5],(60,60,60)))
        detector.reset_background()
        self.assertIsNone(detector.debug_image)

if __name__=="__main__":unittest.main()
