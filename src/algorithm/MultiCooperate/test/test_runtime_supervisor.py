"""Lifecycle tests: no simulator or ROS master required."""
import unittest

from multi_cooperate.experiments.runtime import RuntimeSupervisor


class FakeProcess:
    def __init__(self):
        self.returncode = None
        self.signals = 0

    def poll(self):
        return self.returncode


class RuntimeSupervisorTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.processes = []
        self.failure = None
        self.runtime = RuntimeSupervisor(self.start, self.stop,
                                         clock=lambda: self.now, stop_timeout=30.0)

    def start(self):
        if self.failure:
            raise OSError(self.failure)
        self.assertTrue(all(p.poll() is not None for p in self.processes))
        process = FakeProcess()
        self.processes.append(process)
        return process

    def stop(self, process):
        process.signals += 1

    def test_initial_start_once_and_restart_only_after_previous_exit(self):
        self.runtime.step()
        self.runtime.step()
        self.assertEqual(len(self.processes), 1)
        self.assertTrue(self.runtime.request_restart()[0])
        self.assertFalse(self.runtime.request_restart()[0])
        self.runtime.step()
        self.assertEqual(self.processes[0].signals, 1)
        self.assertEqual(self.runtime.snapshot()['phase'], 'stopping')
        self.runtime.step()
        self.assertEqual(len(self.processes), 1)
        self.processes[0].returncode = 0
        self.runtime.step()
        self.assertEqual(len(self.processes), 2)
        self.assertEqual(self.runtime.snapshot()['run_number'], 2)
        self.assertEqual(self.runtime.snapshot()['phase'], 'running')

    def test_stop_timeout_never_starts_duplicate_and_can_retry_after_exit(self):
        self.runtime.step()
        self.runtime.request_restart()
        self.runtime.step()
        self.now = 31
        self.runtime.step()
        self.assertEqual(self.runtime.snapshot()['phase'], 'stop_failed')
        self.assertFalse(self.runtime.request_restart()[0])
        self.assertEqual(len(self.processes), 1)
        self.processes[0].returncode = 0
        self.runtime.step()
        self.assertEqual(len(self.processes), 1)  # A timed-out request is not replayed.
        self.assertTrue(self.runtime.request_restart()[0])
        self.runtime.step()
        self.assertEqual(len(self.processes), 2)

    def test_child_exit_does_not_loop_but_manual_restart_works(self):
        self.runtime.step()
        self.processes[0].returncode = 1
        self.runtime.step()
        self.assertEqual(self.runtime.snapshot()['phase'], 'failed')
        self.runtime.step()
        self.assertEqual(len(self.processes), 1)
        self.assertTrue(self.runtime.request_restart()[0])
        self.runtime.step()
        self.assertEqual(len(self.processes), 2)

    def test_spawn_failure_keeps_service_retryable(self):
        self.failure = 'missing roslaunch'
        self.runtime.step()
        self.assertEqual(self.runtime.snapshot()['phase'], 'failed')
        self.assertIn('missing roslaunch', self.runtime.snapshot()['error'])
        self.failure = None
        self.assertTrue(self.runtime.request_restart()[0])
        self.runtime.step()
        self.assertEqual(len(self.processes), 1)

    def test_shutdown_cancels_queued_restart_and_waits_for_exit(self):
        self.runtime.step()
        self.runtime.request_restart()
        self.runtime.shutdown()
        self.assertFalse(self.runtime.request_restart()[0])
        self.assertFalse(self.runtime.stopped)
        self.runtime.step()
        self.assertEqual(self.processes[0].signals, 1)
        self.processes[0].returncode = 0
        self.runtime.step()
        self.assertTrue(self.runtime.stopped)
        self.assertEqual(len(self.processes), 1)

    def test_shutdown_before_first_start_does_not_launch(self):
        self.runtime.shutdown()
        self.runtime.step()
        self.assertTrue(self.runtime.stopped)
        self.assertEqual(self.processes, [])

    def test_external_simulator_cannot_be_claimed_reset(self):
        runtime = RuntimeSupervisor(self.start, self.stop, restart_allowed=False)
        runtime.step()
        success, message = runtime.request_restart()
        self.assertFalse(success)
        self.assertIn('start_simulator', message)
        self.assertEqual(len(self.processes), 1)

    def test_unverifiable_exit_refuses_new_run(self):
        self.runtime.step()
        def unreadable():raise OSError('cannot inspect owned processes')
        self.processes[0].poll=unreadable
        self.runtime.step()
        self.assertEqual(self.runtime.snapshot()['phase'],'stop_failed')
        self.assertFalse(self.runtime.request_restart()[0])
        self.assertIn('cannot inspect',self.runtime.snapshot()['error'])
        self.assertEqual(len(self.processes),1)


if __name__ == '__main__':
    unittest.main()
