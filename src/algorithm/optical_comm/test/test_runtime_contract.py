import unittest
from optical_comm.codecs import BlueGreen2BitCodec
from optical_comm.drivers.stonefish_led import validate_profile
from optical_comm.physical.link import Timing
from optical_comm.protocol.frame import FrameCodec
from optical_comm.protocol.state_machine import ProtocolConfig
from optical_comm.runtime_config import derive_protocol_config, frame_durations


class RuntimeContractTest(unittest.TestCase):
    def test_invalid_physical_symbols_never_reach_led_driver(self):
        codec=BlueGreen2BitCodec()
        with self.assertRaises(ValueError):validate_profile(codec,{})
        profile={symbol:{"rgb":[0,0,1],"brightness":.5} for symbol in codec.data_symbols}
        profile["BLUE_LOW"]["brightness"]=0
        with self.assertRaises(ValueError):validate_profile(codec,profile)

    def test_noninteger_or_nonfinite_counts_are_rejected(self):
        from optical_comm.vision.color_brightness import ColorBrightnessClassifier
        for invalid in (float("nan"),1.5,True):
            with self.assertRaises(ValueError):ProtocolConfig(max_retries=invalid)
            with self.assertRaises(ValueError):Timing(guard_symbols=invalid)
            with self.assertRaises(ValueError):Timing(preamble_pairs=invalid)
            with self.assertRaises(ValueError):ColorBrightnessClassifier(background_frames=invalid)

    def test_default_timing_matches_design_durations(self):
        ack,longest=frame_durations(BlueGreen2BitCodec(),FrameCodec(),Timing())
        self.assertAlmostEqual(ack,2.4)        # 1+4 guard/preamble + 6 data + 1 guard, 0.2 s each
        self.assertAlmostEqual(longest,4.0)    # REPLY with 15 bits -> 27 bits -> 14 symbols

    def test_zero_timeouts_are_derived_and_short_ones_rejected(self):
        args=(BlueGreen2BitCodec(),FrameCodec(),Timing(),.6)
        derived=derive_protocol_config(*args,{"ack_timeout":0,"read_timeout":0,"app_timeout":2})
        self.assertAlmostEqual(derived.ack_timeout,.6+2.4+1)
        self.assertAlmostEqual(derived.read_timeout,.6+2+4+1)
        with self.assertRaises(ValueError):
            derive_protocol_config(*args,{"ack_timeout":1})
        with self.assertRaises(TypeError):
            derive_protocol_config(*args,{"session_timeout":300})  # removed setting


if __name__=="__main__":unittest.main()
