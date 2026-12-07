import unittest
import ast
from pathlib import Path
from types import SimpleNamespace as NS
from optical_comm.codecs.base import Hue1BitCodec
from optical_comm.protocol import frame as wire
from optical_comm.physical.link import Receiver, Transmitter, Timing


class CompactResultTest(unittest.TestCase):
    def test_read_context_is_cleared_on_retry_and_other_operations(self):
        from optical_comm.protocol.state_machine import Protocol,ProtocolConfig
        tree=ast.parse((Path(__file__).resolve().parents[1]/'src/optical_comm/ros_bridge.py').read_text(encoding='utf-8'))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef))
        method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='_sync_ack_context')
        env={};exec(compile(ast.Module(body=[method],type_ignores=[]),'<context>','exec'),env)
        result=self.result_codec()
        node=NS(protocol=Protocol('leader',1,config=ProtocolConfig(read_timeout=3.),max_payload_bits=255),
                rx=Receiver(Hue1BitCodec(),wire.FrameCodec(8,8),Timing(period=.3)),
                result_frames=result,ack_without_preamble=True)
        sync=lambda:env['_sync_ack_context'](node)
        node.protocol.submit('READ',2,'','read-1',0.)
        frame=node.protocol.pop_tx();sync()
        self.assertEqual(node.rx.phase,'SEARCHING_SYNC')
        node.protocol.tx_done(frame,1.);sync()
        self.assertEqual(node.rx.phase,'WAIT_RESULT_EDGE')
        node.rx._result_delivered=True
        node.protocol.tick(5.);sync()
        self.assertEqual(node.rx.phase,'SEARCHING_SYNC')
        node.protocol.tx_done(node.protocol.pop_tx(),6.);sync()
        self.assertFalse(node.rx._result_delivered)
        node.protocol.receive(result.decode('0',2),7.);sync()
        self.assertEqual(node.rx.phase,'SEARCHING_SYNC')
        event=[e for e in node.protocol.drain_events() if e.kind=='READ_COMPLETED'][0]
        self.assertEqual((event.request_id,event.peer_id,event.bits),('read-1',2,'0'))
        node.protocol.submit('WRITE',3,'1','task',8.)
        node.protocol.tx_done(node.protocol.pop_tx(),9.);sync()
        self.assertEqual(node.rx.phase,'WAIT_ACK_EDGE')

    def test_reply_timeout_uses_compact_maximum_and_ack_is_unchanged(self):
        from optical_comm.runtime_config import derive_protocol_config
        result=self.result_codec();timing=Timing(period=.3);codec=Hue1BitCodec();frames=wire.FrameCodec(8,8)
        old=derive_protocol_config(codec,frames,timing,.9,{},True,True)
        new=derive_protocol_config(codec,frames,timing,.9,{},True,True,result)
        self.assertEqual(old.ack_timeout,new.ack_timeout)
        self.assertAlmostEqual(new.read_timeout,.9+2.+(result.max_bits+2)*.3+1.)
        self.assertLess(new.read_timeout,old.read_timeout)

    def result_codec(self):
        self.assertTrue(hasattr(wire, 'ResultCodec'), 'compact result wire codec is missing')
        return wire.ResultCodec(region_count=10, max_results=10)

    def test_no_header_or_checksum_and_length_from_result(self):
        result = self.result_codec()
        self.assertEqual(result.encode(wire.Frame(wire.Kind.REPLY, 2, '0')), '0')
        bits = '1' + '0010' + '0010' + '0100'
        self.assertEqual(result.expected_bits('1'), None)
        self.assertEqual(result.expected_bits(bits[:5]), 13)
        self.assertEqual(result.decode(bits, 3), wire.Frame(wire.Kind.REPLY, 3, bits))
        for bad in ('10000', '11111', '100011111'):
            with self.assertRaises(ValueError):result.decode(bad, 2)

    def test_camera_phase_sweep_and_only_expected_reply(self):
        result = self.result_codec(); timing = Timing(period=.3)
        codec = Hue1BitCodec(); frames = wire.FrameCodec(8, 8)
        for bits in ('0', '100010100', '1001000100100'):
            for phase in (0., .011, .024):
                rx = Receiver(codec, frames, timing)
                rx.set_result_context(3, result)
                tx = Transmitter(codec, frames, timing, result_frames=result)
                target = wire.Frame(wire.Kind.REPLY, 3, bits)
                self.assertAlmostEqual(tx.duration(target), (len(bits)+2)*.3)
                # Actual transmitter scheduling, 100 Hz; independent 30 Hz camera.
                tx.start(target, 1.); found=[]; next_camera=phase
                symbol='OFF'
                for tick in range(int((2.+tx.duration(target))*100)):
                    now=tick/100.
                    if now>=1.:symbol,_=tx.step(now)
                    if now>=next_camera:
                        rx.set_result_context(3, result)  # repeated gate update must preserve body
                        decoded=rx.observe(now,symbol)
                        if decoded:found.append(decoded)
                        next_camera+=1/30.
                self.assertEqual(found,[target])
                self.assertEqual(rx.sync_candidates_seen,0)
                rx.set_result_context(None, result)
                self.assertEqual(rx.phase,'SEARCHING_SYNC')
        tx=Transmitter(codec,frames,timing,result_frames=result)
        old=Transmitter(codec,frames,timing)
        for f in (wire.Frame(wire.Kind.WRITE,2,'100'),wire.Frame(wire.Kind.READ,2),wire.Frame(wire.Kind.ACK,2)):
            self.assertEqual(tx.duration(f),old.duration(f))


if __name__=='__main__':unittest.main()
