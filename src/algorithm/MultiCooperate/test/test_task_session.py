import unittest
from test_allocation import fixture
from multi_cooperate.task_encoding.catalog import build_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from multi_cooperate.communication.session import TaskEndpoint,LeaderSession,query_frame

class SessionTests(unittest.TestCase):
    def setUp(self):
        scene,mission=fixture();self.codec=TaskCodec(build_catalog(scene,mission),scene)
        row=mission["rounds"][0]
        self.decisions={n:dict(round_id=1,visits=v,rendezvous_id=1) for n,v in row["assignments"].items()}
        self.calls=[]
        self.nodes={n:TaskEndpoint(self.codec.for_robot(n),lambda d,n=n:self.calls.append((n,d))) for n in self.decisions}
    def leader(self):
        return LeaderSession(self.codec,self.decisions,"leader",self.nodes["leader"])
    def run_session(self,l,duplicate=True):
        for step in range(200):
            requests=l.drain_requests()
            if not requests:break
            self.assertEqual(len(requests),1);r=requests[0]
            name=next(n for n,i in self.codec.catalog["addresses"].items() if i==r["peer_id"])
            endpoint=self.nodes[name]
            if r["operation"]=="WRITE":
                endpoint.receive_frame(r["bits"])
                if duplicate:endpoint.receive_frame(r["bits"])
                l.on_event("WRITE_CONFIRMED",r["request_id"],r["peer_id"])
            else:
                bits=endpoint.reply_frame()
                self.assertEqual(endpoint.reply_frame(),bits) # READ retry returns exact snapshot
                l.on_event("READ_COMPLETED",r["request_id"],r["peer_id"],bits)
        return l
    def test_duplicate_stale_conflict_and_no_double_execution(self):
        e=self.nodes["follower_1"];d=self.decisions["follower_1"];bits=e.codec.encode_task(d)
        self.assertTrue(e.receive(bits));self.assertFalse(e.receive(bits));self.assertEqual(len(self.calls),1)
        with self.assertRaises(ValueError):e.receive(e.codec.encode_task(dict(d,visits=self.decisions["leader"]["visits"])))
        self.assertEqual(len(self.calls),1)
        self.assertTrue(e.report["failed"])
        e=TaskEndpoint(self.codec.for_robot("follower_1"),lambda d:None)
        e.receive(e.codec.encode_task(dict(d,round_id=2)))
        with self.assertRaises(ValueError):e.receive(bits)
        self.assertEqual(e.report["round_id"],2)
        with self.assertRaises(ValueError):e.receive(e.codec.encode_task(dict(d,round_id=3)))
    def test_sequential_fragment_business_confirmation_and_local_leader(self):
        l=self.leader();l.start()
        self.assertEqual([n for n,d in self.calls],["leader"])
        self.run_session(l)
        self.assertEqual(l.state,"complete",l.error);self.assertEqual(len(self.calls),3)
        self.assertTrue(all(r["planned"] and not r["completed"] for r in l.reports.values()))
    def test_wrong_peer_ignored_ack_alone_not_complete(self):
        l=self.leader();l.start();w=l.drain_requests()[0]
        l.on_event("WRITE_CONFIRMED",w["request_id"],3)
        self.assertEqual(l.drain_requests(),[])
        l.on_event("WRITE_CONFIRMED",w["request_id"],2)
        self.assertEqual(l.state,"writing");self.assertNotIn("follower_1",l.reports)
    def test_failure_and_business_error(self):
        for kind in ("FAILED","REJECTED"):
            l=self.leader();l.start();w=l.drain_requests()[0]
            l.on_event(kind,w["request_id"],w["peer_id"],detail="lost")
            self.assertEqual(l.state,"failed")
            self.assertEqual(l.failed_request,w)
        e=self.nodes["follower_1"]
        e.dispatch=lambda d:(_ for _ in ()).throw(ValueError("no route"))
        l=self.leader();l.start()
        for _ in range(100):
            requests=l.drain_requests()
            if not requests:break
            r=requests[0]
            if r["operation"]=="WRITE":
                try:e.receive_frame(r["bits"])
                except ValueError:pass
                l.on_event("WRITE_CONFIRMED",r["request_id"],2)
            else:l.on_event("READ_COMPLETED",r["request_id"],2,e.reply_frame())
        self.assertEqual(l.state,"failed");self.assertNotIn("follower_2",[n for n,d in self.calls])
    def test_explicit_completion_reports_regions_only_after_arrival(self):
        e=self.nodes["leader"];e.accept_local(self.decisions["leader"])
        with self.assertRaises(ValueError):e.update_execution(2,True,[1])
        e.update_execution(1,False,[1]);self.assertFalse(e.report["found"])
        e.update_execution(1,True,[1])
        self.assertEqual(e.codec.decode_report(e.report_bits())["found_regions"],[1])
    def test_report_cursor_idempotence_and_invalid_access(self):
        e=self.nodes["leader"];e.accept_local(self.decisions["leader"])
        with self.assertRaises(ValueError):e.receive_frame(query_frame(1,1))
        e.receive_frame(query_frame(1,0));header=e.reply_frame()
        e.receive_frame(query_frame(1,0));self.assertEqual(e.reply_frame(),header)
        with self.assertRaises(ValueError):e.receive_frame(query_frame(2,0))
    def test_fragmented_stop_after_task_uses_a_new_transfer(self):
        from multi_cooperate.task_encoding.fragments import pack
        stopped=[];e=TaskEndpoint(self.codec,lambda d:None,lambda failed:stopped.append(failed))
        for frame in pack(self.codec.encode_task(self.decisions["leader"]),1):e.receive_frame(frame)
        frames=self.codec.encode_stop_frames(1,True)
        for frame in frames:e.receive_frame(frame)
        for frame in frames:e.receive_frame(frame)
        self.assertEqual(stopped,[True]);self.assertTrue(e.stopped)

    def test_follower_cannot_allocate(self):
        with self.assertRaises(ValueError):LeaderSession(self.codec,self.decisions,"follower_1",self.nodes["follower_1"])

if __name__=="__main__":unittest.main()
