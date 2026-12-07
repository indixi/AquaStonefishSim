"""A launcher exit must not hide living robot/simulator descendants."""
from pathlib import Path
import signal
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from multi_cooperate.experiments.process import OwnedLaunch, ProcessTable, OWNER_ENV


class OwnedLaunchTests(unittest.TestCase):
    def setUp(self):
        # Exercise Linux escalation when the offline tests run on Windows.
        kill_signal=patch.object(signal,'SIGKILL',9,create=True)
        kill_signal.start();self.addCleanup(kill_signal.stop)
        self.now=0.0;self.alive={(20,'123')};self.signals=[];self.launcher=NS(returncode=None)
        self.launcher.poll=lambda:self.launcher.returncode
        self.options=None
        def popen(command,**kwargs):
            self.options=kwargs
            return self.launcher
        table=NS(members=lambda token:set(self.alive),
                 signal=lambda member,token,sig:self.signals.append((member,sig)))
        self.owned=OwnedLaunch(['roslaunch','runtime.launch'],popen=popen,table=table,clock=lambda:self.now)

    def test_crashed_launcher_cannot_hide_live_descendant(self):
        self.launcher.returncode=-9
        self.assertIsNone(self.owned.poll())
        self.assertEqual(self.signals,[((20,'123'),signal.SIGINT)])
        self.assertIn(OWNER_ENV,self.options['env'])
        self.assertTrue(self.options['start_new_session'])
        self.alive.clear()
        self.assertEqual(self.owned.poll(),-9)

    def test_shutdown_escalation_finishes_before_outer_roslaunch_deadline(self):
        self.owned.stop()
        self.now=4.9;self.owned.poll()
        self.assertEqual(len(self.signals),1)
        self.now=5.;self.owned.poll()
        self.assertEqual(self.signals[-1][1],signal.SIGTERM)
        self.now=8.;self.owned.poll()
        self.assertEqual(self.signals[-1][1],signal.SIGKILL)
        self.launcher.returncode=0
        self.assertIsNone(self.owned.poll())  # SIGKILL sent is not proof of death.
        self.alive.clear()
        self.assertEqual(self.owned.poll(),0)

    def test_new_descendants_are_included_during_cleanup(self):
        self.owned.stop()
        self.alive.add((21,'124'))
        self.owned.poll()
        self.assertEqual(self.signals[-1],((21,'124'),signal.SIGINT))


class ProcessTableTests(unittest.TestCase):
    def test_token_identity_zombie_and_pid_reuse(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            def process(pid,owner,state='S',start='123'):
                folder=root/str(pid);folder.mkdir(exist_ok=True)
                (folder/'environ').write_bytes((OWNER_ENV+'='+owner+'\0OTHER=1\0').encode())
                (folder/'stat').write_text(str(pid)+' (a worker) '+state+' '+'0 '*18+start+' 0')
            process(10,'ours');process(11,'other');process(12,'ours','Z')
            sent=[]
            table=ProcessTable(root,kill=lambda pid,sig:sent.append((pid,sig)))
            self.assertEqual(table.members('ours'),{(10,'123')})
            table.signal((11,'123'),'ours',signal.SIGINT)
            process(10,'ours',start='456')  # PID reused since discovery.
            table.signal((10,'123'),'ours',signal.SIGINT)
            self.assertEqual(sent,[])
            table.signal((10,'456'),'ours',signal.SIGINT)
            self.assertEqual(sent,[(10,signal.SIGINT)])


if __name__=='__main__':unittest.main()
