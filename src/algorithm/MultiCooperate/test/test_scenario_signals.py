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
        self.assertEqual(n.command(7)['mode'],'off')
        self.feed(n,(),4,6);self.feed(n,('GREEN',),4.3,10);self.feed(n,(),4.8)
        self.assertEqual(n.drain_events(),[])

    def test_leader_observes_both_quickly_but_not_one_or_stale(self):
        n=ScenarioSignals(1);n.update(1,'armed',True,0);n.begin_start(0)
        self.feed(n,('GREEN','BLUE'),.2)
        self.assertEqual(n.drain_events(),[])  # own broadcast is not evidence
        n.start_sent('1:pulse',.95)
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
        n.start_sent('1:pulse',.95)
        n.tick(7)
        self.assertEqual(n.drain_events(),['START_TIMEOUT'])
        self.assertEqual(n.command(7)['mode'],'off')

    def test_response_window_starts_after_local_transmission_not_request(self):
        n=ScenarioSignals(1);n.update(1,'armed',True,0);n.begin_start(0)
        n.tick(3.)  # queue/turnaround delays must not spend the response window
        self.assertEqual(n.drain_events(),[])
        self.assertTrue(n.start_sent('1:pulse',3.1))
        self.assertFalse(n.start_sent('1:pulse',4.))  # duplicate cannot extend deadline
        self.feed(n,('GREEN','BLUE'),4.8)
        self.assertEqual(n.drain_events(),['START_CONFIRMED'])

    def test_missing_transmission_and_stale_round_event_do_not_open_window(self):
        n=ScenarioSignals(1);n.update(2,'armed',True,0);n.begin_start(0)
        self.assertFalse(n.start_sent('1:pulse',1.))
        self.feed(n,('GREEN','BLUE'),1.2)
        self.assertEqual(n.drain_events(),[])
        n.tick(5.1)
        self.assertEqual(n.drain_events(),['START_TX_TIMEOUT'])

    def test_fresh_start_sequence_survives_docking_flag_jitter_while_armed(self):
        n=ScenarioSignals(2);n.update(1,'armed',True,0)
        self.feed(n,(),0,6)
        self.feed(n,('GREEN',),.24,4)
        n.update(1,'armed',False,.39)  # same task and fresh images, odometry flag fluctuates
        self.feed(n,('GREEN',),.4,6)
        n.update(1,'armed',True,.63)
        self.feed(n,(),.64,4)
        self.assertEqual(n.drain_events(),['START'])

    def test_longer_response_window_keeps_identity_lamps_available(self):
        leader=ScenarioSignals(1);leader.update(1,'armed',True,0);leader.begin_start(0)
        leader.start_sent('1:pulse',1.)
        follower=ScenarioSignals(2);follower.update(1,'armed',True,0)
        self.feed(follower,(),0,6);self.feed(follower,('GREEN',),.24,10);self.feed(follower,(),.64,4)
        follower.update(1,'exploring',False,1.)
        leader.tick(4.)
        self.assertEqual(leader.drain_events(),[])
        self.assertEqual(follower.command(5.5)['mode'],'beacon')
        self.feed(leader,('BLUE','GREEN'),5.5)
        self.assertEqual(leader.drain_events(),['START_CONFIRMED'])

    def test_constant_green_gap_and_phase_change_cannot_bypass_start_sequence(self):
        n=ScenarioSignals(2);n.update(1,'armed',True,0)
        self.feed(n,('GREEN',),0,150)
        self.assertEqual(n.drain_events(),[])
        self.assertFalse(n.green_qualified)
        for reset in ('gap','phase'):
            n=ScenarioSignals(2);n.update(1,'armed',True,0)
            self.feed(n,(),0,6);self.feed(n,('GREEN',),.24,10)
            if reset=='phase':n.update(1,'waiting_task',True,.63);n.update(1,'armed',True,.64)
            self.feed(n,(),1. if reset=='gap' else .65,4)
            self.assertEqual(n.drain_events(),[])

    def test_overlong_green_then_off_never_becomes_a_late_start(self):
        n=ScenarioSignals(2);n.update(1,'armed',True,0)
        self.feed(n,(),0,6)
        self.feed(n,('GREEN',),.24,1200)
        self.feed(n,(),48.3,4)
        self.assertEqual(n.drain_events(),[])
        # Continuous samples: reject the long pulse itself, not just the gap.
        n=ScenarioSignals(2);n.update(1,'armed',True,0)
        self.feed(n,(),0,6);self.feed(n,('GREEN',),.24,60);self.feed(n,(),2.64,4)
        self.assertEqual(n.drain_events(),[])

    def test_armed_wait_expiry_rejects_later_fresh_color_pulse(self):
        n=ScenarioSignals(2);n.update(1,'armed',True,0)
        n.tick(121.)
        self.assertEqual(n.drain_events(),['START_LISTEN_TIMEOUT'])
        self.feed(n,(),122.,6);self.feed(n,('GREEN',),122.24,20);self.feed(n,(),123.04,4)
        self.assertEqual(n.drain_events(),[])


if __name__=='__main__':unittest.main()
