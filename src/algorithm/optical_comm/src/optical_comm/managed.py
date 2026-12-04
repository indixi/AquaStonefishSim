"""Optional, ROS-independent arbitration of discovery and formal optical traffic."""
import math
import numpy as np
from .protocol.frame import Kind

class BlueWakeDetector:
    def __init__(self, period, minimum_change=18, minimum_fraction=.005, leakage_ratio=.25):
        self.period, self.minimum_change = period, minimum_change
        if not 0 < minimum_fraction <= 1: raise ValueError('invalid changed-pixel fraction')
        self.minimum_fraction = minimum_fraction
        if not 0 <= leakage_ratio <= 1: raise ValueError('invalid leakage ratio')
        self.leakage_ratio = leakage_ratio
        self.reset()

    def reset(self):
        self.baseline = None
        self.last_time = None
        self.active = False
        self.edges = []
        self.high = False

    def observe(self, now, image):
        a = np.asarray(image)
        if a.ndim != 3 or a.shape[2] != 3 or a.dtype != np.uint8 or not a.size: raise ValueError('expected uint8 BGR image')
        if self.last_time is not None and (now <= self.last_time or now-self.last_time > self.period):
            self.reset()
        self.last_time = now
        level = a[:,:,:2].astype(np.float32)
        if self.baseline is None:
            self.baseline = level.copy()
            return []
        if level.shape != self.baseline.shape:
            self.reset(); self.baseline = level.copy(); self.last_time = now
            return []
        change = level - self.baseline
        blue_evidence = change[:,:,0] - self.leakage_ratio*np.maximum(change[:,:,1],0)
        high = float(np.mean(blue_evidence >= self.minimum_change)) >= self.minimum_fraction
        events = []
        if not self.active and not high:
            self.baseline = .99*self.baseline+.01*level
        if high != self.high:
            self.high = high
            if high and not self.active:
                self.active = True
                self.edges = [now]
                events.append('onset')
            elif self.active:
                duration = now-self.edges[-1]
                if not .45*self.period <= duration <= (2.0 if len(self.edges) == 1 else 1.55)*self.period:
                    self.active = False
                    self.edges = []
                else:
                    self.edges.append(now)
                    if len(self.edges) == 6:
                        events.append('complete')
                        self.active = False
                        self.edges = []
        return events

class ManagedLight:
    def __init__(self, timing, quiet_seconds=2):
        self.timing, self.quiet_seconds = timing, quiet_seconds
        self.phase = 'quiet'
        self.frequency = None
        self.protocol_allowed = False
        self._start = 0
        self._reset_done = False

    def control(self, command, now):
        if not isinstance(command, dict) or command.get('op') not in ('beacon_on','beacon_off','wake_sync','rearm','protocol','quiet'):
            raise ValueError('invalid operation')
        op = command['op']
        required = {'op','frequency'} if op == 'beacon_on' else {'op'}
        if set(command)-{'request_id'} != required: raise ValueError('invalid control fields')
        if 'request_id' in command and (not isinstance(command['request_id'],str) or not command['request_id']): raise ValueError('invalid request_id')
        if op == 'beacon_on':
            f = command['frequency']
            if isinstance(f,bool) or not isinstance(f,(int,float)) or not math.isfinite(f) or f <= 0: raise ValueError('invalid frequency')
            self.frequency, self.phase, self._start, self.protocol_allowed = f, 'beacon', now, False
        elif op == 'wake_sync':
            self.phase, self._start, self.protocol_allowed = 'wake', now, False
        elif op in ('rearm','quiet','beacon_off'):
            self.phase, self._start, self.protocol_allowed, self._reset_done = 'quiet', now, False, False
        elif op == 'protocol':
            if not self.protocol_allowed: raise ValueError('background not ready')
            self.phase = 'protocol'

    def on_sync(self, event, now):
        if event == 'onset':
            self.phase, self.protocol_allowed = 'sync', False
        elif event == 'complete':
            self.phase, self._start, self._reset_done, self.protocol_allowed = 'quiet', now, False, False

    def symbol(self, now):
        if self.phase == 'beacon': return 'GREEN_HIGH' if (now-self._start)*self.frequency % 1 < .5 else 'OFF'
        if self.phase == 'wake':
            i = int((now-self._start)/self.timing.period)-self.timing.guard_symbols
            return 'BLUE_HIGH' if 0 <= i < 6 and i % 2 == 0 else 'OFF'
        return 'OFF'

    def advance(self, now, background_ready):
        if self.phase == 'wake' and now-self._start >= (6+2*self.timing.guard_symbols)*self.timing.period:
            self.phase, self._start, self._reset_done = 'quiet', now, False
            return ['WAKE_COMPLETED']
        if self.phase == 'quiet' and now-self._start >= self.quiet_seconds:
            if not self._reset_done:
                self._reset_done = True
                return ['RESET_BACKGROUND']
            if background_ready:
                self.phase, self.protocol_allowed = 'protocol', True
                return ['QUIET_READY']
        return []

class PhysicalCloseGate:
    def __init__(self, guard):
        self.guard = guard
        self.current = self.pending = self.done_at = None

    def opened(self, session, peer_id):
        self.current = (session,peer_id)
        self.pending = self.done_at = None

    def ending(self, session, peer_id):
        if self.current == (session,peer_id): self.pending = self.current

    def sent(self, frame, now):
        if self.pending and frame.kind == Kind.ACK and frame.session == self.pending[0] and frame.ack_kind == Kind.END:
            self.done_at = now+self.guard

    def poll(self, now):
        if self.done_at is None or now < self.done_at: return None
        session,peer = self.pending
        self.current = self.pending = self.done_at = None
        return {'session':session, 'peer_id':peer}

