"""Own one pipeline runtime; never overlap two launches or retry automatically."""
import threading
import time


class RuntimeSupervisor:
    """step/shutdown run on the owner thread; ROS services may enqueue a restart.

    start returns a Popen-like object. stop requests graceful shutdown without
    blocking. A stop timeout keeps that object tracked and cancels the restart.
    """
    def __init__(self, start, stop, clock=time.monotonic, stop_timeout=30.0,
                 restart_allowed=True):
        self._start = start
        self._stop = stop
        self._clock = clock
        self._stop_timeout = stop_timeout
        self._restart_allowed = restart_allowed
        self._lock = threading.RLock()
        self._process = None
        self._pending = True  # First launch is automatic, later launches are manual.
        self._closing = False
        self._stop_started = None
        self._phase = 'queued'
        self._error = ''
        self._run_number = 0

    def snapshot(self):
        with self._lock:
            return dict(phase=self._phase, run_number=self._run_number,
                        error=self._error, restart_pending=self._pending,
                        restart_allowed=self._restart_allowed)

    @property
    def stopped(self):
        with self._lock:
            return self._closing and self._process is None

    def request_restart(self):
        with self._lock:
            if self._closing:
                return False, 'supervisor is shutting down'
            if not self._restart_allowed:
                return False, 'restart requires start_simulator:=true to reset robot poses'
            if self._phase == 'stop_failed':
                return False, 'old runtime has not exited; no second runtime will be started'
            if self._pending or self._phase == 'stopping':
                return False, 'start/restart already in progress'
            self._pending = True
            self._phase = 'queued'
            self._error = ''
            return True, 'restart accepted: reset simulator and all nodes, then start round 1; scene/trial reused'

    def shutdown(self):
        with self._lock:
            self._closing = True
            self._pending = False

    def _begin_stop(self):
        self._phase = 'stopping'
        self._stop_started = self._clock()
        try:
            self._stop(self._process)
        except OSError as exc:
            self._phase = 'stop_failed'
            self._pending = False
            self._error = 'cannot stop old runtime: ' + str(exc)

    def _launch(self):
        self._pending = False
        try:
            self._process = self._start()
        except OSError as exc:
            self._phase = 'failed'
            self._error = 'cannot start runtime: ' + str(exc)
            return
        self._run_number += 1
        self._phase = 'running'
        self._error = ''
        self._stop_started = None

    def step(self):
        with self._lock:
            if self._process is not None:
                try:
                    returncode = self._process.poll()
                except OSError as exc:
                    self._phase = 'stop_failed'
                    self._pending = False
                    self._error = 'cannot verify old runtime exit: ' + str(exc)
                    return
                if returncode is not None:
                    self._process = None
                    if not self._pending and not self._closing:
                        self._phase = 'failed'
                        if not self._error:
                            self._error = 'runtime exited (code %s); manual restart required' % returncode
                elif self._phase == 'stopping':
                    if self._clock() - self._stop_started >= self._stop_timeout:
                        self._phase = 'stop_failed'
                        self._pending = False
                        self._error = 'old runtime did not exit within %.1fs; restart cancelled' % self._stop_timeout
                    return
                elif self._phase == 'stop_failed':
                    return
                elif self._pending or self._closing:
                    self._begin_stop()
                    return
                else:
                    return
            if self._closing:
                self._phase = 'stopped'
            elif self._pending:
                self._launch()
