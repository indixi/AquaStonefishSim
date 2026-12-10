"""Recognize a fresh OFF/GREEN/OFF acknowledgment inside a protocol wait."""


class AckPulse:
    def __init__(self, timing):
        self.timing = timing
        self.reset()

    def reset(self):
        self.stage = 'guard'
        self.color = None
        self.since = self.last = None
        self.samples = 0
        self.green_start = None

    def observe(self, now, symbol, confidence):
        t = self.timing
        if self.last is not None and (now <= self.last or now - self.last > 2 * t.edge_margin * t.period):
            self.reset()
        if confidence < t.confidence or symbol not in ('OFF', 'GREEN'):
            self.reset()
            return False
        minimum = (1 - 2 * t.edge_margin) * t.period
        qualified = (self.since is not None and self.samples >= t.min_samples
                     and self.last - self.since >= minimum * (t.guard_symbols if self.color == 'OFF' else 1))
        changed = symbol != self.color
        if changed:
            edge = now if self.last is None else (now + self.last) * .5
            if self.stage == 'guard' and self.color == 'OFF' and symbol == 'GREEN' and qualified:
                self.stage = 'green'
                self.green_start = edge
            elif self.stage == 'green' and symbol == 'OFF' and qualified and (
                    minimum <= edge - self.green_start <= (1 + 2 * t.edge_margin) * t.period):
                self.stage = 'tail'
            else:
                self.stage = 'guard'
                self.green_start = None
            self.color, self.since, self.samples = symbol, now, 1
        else:
            self.samples += 1
        self.last = now
        if self.stage == 'green' and now - self.green_start > (1 + 2 * t.edge_margin) * t.period:
            self.stage = 'guard'
            self.green_start = None
        return (self.stage == 'tail' and self.samples >= t.min_samples
                and now - self.since >= minimum * t.guard_symbols)
