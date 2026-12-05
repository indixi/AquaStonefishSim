import unittest
from optical_comm.auxiliary import AuxiliaryLights


class AuxiliaryLightsTest(unittest.TestCase):
    def test_lease_and_repeat_do_not_restart_pulse(self):
        n=AuxiliaryLights();c=dict(mode='pulse',key='r1',off_seconds=.3,green_seconds=.45,tail_seconds=.2)
        n.accept(c,0);self.assertEqual(n.symbol(.2),'OFF')
        n.accept(c,.4);self.assertEqual(n.symbol(.4),'GREEN')
        self.assertEqual(n.symbol(.8),'OFF')
        self.assertFalse(n.pulse_active(1.))
        n.accept(c,1.1);self.assertFalse(n.pulse_active(1.1))

    def test_beacon_expires_and_off_cancels(self):
        n=AuxiliaryLights();n.accept(dict(mode='beacon',color='BLUE',key='dock'),0)
        self.assertEqual(n.symbol(.1),'BLUE');self.assertEqual(n.symbol(2),'OFF')
        n.accept(dict(mode='off',key='stop'),2)
        self.assertFalse(n.monitoring(2))


    def test_completion_waits_for_transmitted_green_and_tail_once(self):
        n=AuxiliaryLights();c=dict(mode='pulse',key='1:pulse',off_seconds=.3,green_seconds=.45,tail_seconds=.2)
        n.accept(c,0,not_before=.6)
        self.assertIsNone(n.output(.4,'OFF'))
        n.accept(c,.9)
        self.assertIsNone(n.output(1.,n.symbol(1.)))
        self.assertIsNone(n.output(1.4,n.symbol(1.4)))
        self.assertEqual(n.output(1.56,n.symbol(1.56)),'1:pulse')
        self.assertIsNone(n.output(1.6,'OFF'))

    def test_skipped_green_or_cancelled_pulse_never_claims_transmitted(self):
        n=AuxiliaryLights();c=dict(mode='pulse',key='1:pulse',off_seconds=.3,green_seconds=.45,tail_seconds=.2)
        n.accept(c,0);n.accept(c,.8)
        self.assertIsNone(n.output(1.,'OFF'))
        n.accept(dict(mode='off',key='stop'),1.1)
        self.assertIsNone(n.output(1.2,'OFF'))


if __name__=='__main__':unittest.main()
