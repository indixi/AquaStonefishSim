import unittest
from multi_cooperate.scenario_helpers.signals import ScenarioSignals


class SignalsTest(unittest.TestCase):
    def feed(self,node,colors,start,count=4):
        for i in range(count):node.observe(colors,start+i*.04)

    def test_start_requires_armed_and_complete_off_green_off(self):
        n=ScenarioSignals(2)
        n.update(1,'armed',True,0)
        self.feed(n,(),0,6);self.feed(n,('GREEN',),.24,10)
        self.assertEqual(n.drain_events(),[])
        self.feed(n,(),.64,4)
        self.assertEqual(n.drain_events(),['START'])
        self.assertEqual(n.command(.8)['color'],'GREEN')
        self.assertEqual(n.command(4)['mode'],'off')
        self.feed(n,(),4,6);self.feed(n,('GREEN',),4.3,10);self.feed(n,(),4.8)
        self.assertEqual(n.drain_events(),[])

    def test_leader_observes_both_quickly_but_not_one_or_stale(self):
        n=ScenarioSignals(1);n.update(1,'armed',True,0);n.begin_start(0)
        self.feed(n,('GREEN','BLUE'),.2)
        self.assertEqual(n.drain_events(),[])  # own broadcast is not evidence
        self.feed(n,('GREEN',),1.)
        self.assertEqual(n.drain_events(),[])
        self.feed(n,('GREEN','BLUE'),1.2)
        self.assertEqual(n.drain_events(),['START_CONFIRMED'])
        self.assertLess(1.32,3.)

    def test_arrival_beacon_stops_on_sync_and_requires_local_docking(self):
        n=ScenarioSignals(3);n.update(1,'exploring',False,0)
        self.assertEqual(n.command(0)['mode'],'off')
        n.update(1,'docked',True,1)
        self.assertEqual(n.command(1)['color'],'BLUE')
        self.feed(n,('BLUE',),1.1)
        self.assertEqual(n.drain_events(),[])  # a steady peer lamp is not sync
        self.feed(n,(),1.3);self.feed(n,('BLUE',),1.5)
        self.assertEqual(n.drain_events(),['SYNC_SEEN'])
        self.assertEqual(n.command(1.7)['mode'],'listen')
        n.update(2,'armed',True,2)
        self.assertEqual(n.command(2)['mode'],'listen')

    def test_return_requires_both_recent_colors_after_local_arrival(self):
        n=ScenarioSignals(1);n.update(1,'exploring',False,0)
        self.feed(n,('BLUE','GREEN'),.1)
        self.assertFalse(n.rendezvous_ready)
        n.update(1,'docked',True,1)
        self.feed(n,('GREEN',),1.1)
        self.feed(n,('BLUE',),2.)
        self.assertFalse(n.rendezvous_ready)
        self.feed(n,('BLUE','GREEN'),2.3)
        self.assertTrue(n.rendezvous_ready)
        n.update(2,'armed',True,3)
        self.assertFalse(n.rendezvous_ready)

    def test_missing_response_times_out_without_resending_start(self):
        n=ScenarioSignals(1);n.update(1,'armed',True,0);n.begin_start(0)
        n.tick(5)
        self.assertEqual(n.drain_events(),['START_TIMEOUT'])
        self.assertEqual(n.command(5)['mode'],'off')


if __name__=='__main__':unittest.main()
