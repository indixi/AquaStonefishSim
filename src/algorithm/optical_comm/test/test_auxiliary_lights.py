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


if __name__=='__main__':unittest.main()
