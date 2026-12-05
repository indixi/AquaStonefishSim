import unittest
from optical_comm.protocol.frame import Frame,FrameCodec,Kind,crc8
from optical_comm.runtime_config import derive_protocol_config
from optical_comm.protocol.state_machine import Protocol,ProtocolConfig
from optical_comm.codecs import make_codec
from optical_comm.physical.link import Timing,Transmitter,Receiver

class WholeFrameTest(unittest.TestCase):
    def test_crc8_reference_and_application_time_in_ack_deadline(self):
        self.assertEqual(crc8(''.join(format(b,'08b') for b in b'123456789')),0xf4)
        cfg=derive_protocol_config(make_codec('hue_1bit'),FrameCodec(8,8),Timing(),.6,
                                   {'app_timeout':30},ack_after_accept=True)
        self.assertAlmostEqual(cfg.ack_timeout,36.8)
    def test_whole_task_and_max_payload_roundtrip(self):
        codec=FrameCodec(length_bits=8,crc_bits=8)
        for size in (24,255):
            frame=Frame(Kind.WRITE,2,'01'*(size//2)+'0'*(size%2))
            encoded=codec.encode(frame)
            self.assertEqual(len(encoded),20+size)
            self.assertEqual(codec.decode(encoded),frame)
            bad=encoded[:-1]+str(1-int(encoded[-1]))
            with self.assertRaises(ValueError):codec.decode(bad)
        with self.assertRaises(ValueError):codec.encode(Frame(Kind.WRITE,2,'0'*256))
    def test_ack_only_after_application_acceptance(self):
        node=Protocol('follower',2,max_payload_bits=255,ack_after_accept=True)
        frame=Frame(Kind.WRITE,2,'0'*24);node.receive(frame,0)
        self.assertEqual(node.drain_tx(),[])
        event=node.drain_events()[0]
        self.assertEqual(event.bits,frame.bits)
        node.accept_write(event.request_id,.1)
        self.assertEqual(node.drain_tx(),[Frame(Kind.ACK,2)])
        with self.assertRaises(ValueError):node.accept_write(event.request_id,.2)
    def test_unaccepted_task_expires_without_ack(self):
        node=Protocol('follower',2,max_payload_bits=255,ack_after_accept=True,
                      config=ProtocolConfig(app_timeout=2))
        node.receive(Frame(Kind.WRITE,2,'0'*24),0);event=node.drain_events()[0]
        node.tick(3)
        self.assertEqual(node.drain_tx(),[])
        with self.assertRaises(ValueError):node.accept_write(event.request_id,3)
    def test_complete_task_is_one_continuous_waveform(self):
        frames=FrameCodec(length_bits=8,crc_bits=8);codec=make_codec('hue_1bit');timing=Timing()
        tx=Transmitter(codec,frames,timing);rx=Receiver(codec,frames,timing)
        frame=Frame(Kind.WRITE,2,'01'*12);tx.start(frame,0);received=[]
        for i in range(1100):
            symbol,_=tx.step(i*.01)
            found=rx.observe(i*.01,symbol)
            if found:received.append(found)
        self.assertEqual(received,[frame]);self.assertAlmostEqual(tx.duration(frame),10.)

if __name__=='__main__':unittest.main()
