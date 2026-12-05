"""Timed light waveform and relative-time recovery from observed symbols.

One frame on the light:

    OFF x guard | (sync, OFF) x preamble_pairs | data symbols | OFF x guard

The receiver anchors on a credible non-sync->sync edge, checks the whole
preamble, then votes data symbols from the middle of each time slot.
UNKNOWN observations are treated as OFF before synchronization and voting.
Receive-side non-sync preamble slots also tolerate background colors.
This tolerance permits false sync candidates inside data; frame validation
and CRC reduce erroneous delivery, but do not guarantee unique delimiters.
"""
from collections import Counter,deque
from dataclasses import dataclass
import math
from optical_comm.codecs.base import OFF,UNKNOWN
from optical_comm.protocol.frame import FrameError

@dataclass(frozen=True)
class Timing:
    period: float = .2
    guard_symbols: int = 1
    preamble_pairs: int = 2
    min_samples: int = 2
    vote_fraction: float = .65
    edge_margin: float = .2
    confidence: float = .6

    def __post_init__(self):
        if any(type(v) is not int for v in (self.guard_symbols,self.preamble_pairs,self.min_samples)):
            raise ValueError("guard_symbols, preamble_pairs and min_samples must be integers")
        if (not math.isfinite(self.period) or self.period<=0 or self.guard_symbols<1
                or self.preamble_pairs<1 or self.min_samples<1):
            raise ValueError("invalid symbol timing")
        if not .5<self.vote_fraction<=1 or not 0<self.edge_margin<.45 or not 0<=self.confidence<=1:
            raise ValueError("invalid sampling window")

class Transmitter:
    def __init__(self,codec,frames,timing):
        self.codec,self.frames,self.timing=codec,frames,timing
        self.busy=False;self._frame=None;self._last_time=None

    def duration(self,frame):
        count=len(self.codec.encode(self.frames.encode(frame)))
        return (2*self.timing.guard_symbols+2*self.timing.preamble_pairs+count)*self.timing.period

    def start(self,frame,now):
        if self.busy:raise ValueError("transmitter is busy")
        data=self.codec.encode(self.frames.encode(frame))
        self._states=(OFF,)*self.timing.guard_symbols+(self.codec.sync_symbol,OFF)*self.timing.preamble_pairs+data+(OFF,)*self.timing.guard_symbols
        self._frame=frame;self._start=now;self._last_time=None;self.busy=True

    def step(self,now):
        if not self.busy:return OFF,None
        if now<self._start:return OFF,None
        reference=self._start if self._last_time is None else self._last_time
        if now-reference>self.timing.period*.75:
            self.busy=False;self._frame=None
            raise RuntimeError("scheduler missed a symbol deadline")
        self._last_time=now
        index=int((now-self._start)/self.timing.period)
        if index>=len(self._states):
            frame=self._frame;self.busy=False;self._frame=None
            return OFF,frame
        return self._states[index],None

    def abort(self):
        self.busy=False;self._frame=None

class Receiver:
    def __init__(self,codec,frames,timing):
        self.codec,self.frames,self.timing=codec,frames,timing
        self.errors=0;self.last_error="";self.last_error_detail={}
        self.sync_candidates_seen=0;self.sync_rejections=0;self.frames_received=0
        self.reset()

    def reset(self):
        self.history=deque();self.candidates=[]
        self.body_start=None;self.index=0;self.bits="";self.expected=None
        self._last_symbol=None;self._last_time=None

    def _vote(self,start,end,allowed):
        samples=[(symbol,confidence) for t,symbol,confidence in self.history if start<=t<=end]
        valid=[symbol for symbol,confidence in samples if symbol in allowed and confidence>=self.timing.confidence]
        if len(valid)<self.timing.min_samples:return None
        symbol,count=Counter(valid).most_common(1)[0]
        # OFF (including normalized UNKNOWN) is contrary evidence in DATA.
        # Other low-confidence observations do not participate in the vote.
        judged=sum(confidence>=self.timing.confidence for symbol,confidence in samples)
        if count/max(1,judged)<self.timing.vote_fraction:return None
        return symbol

    def _preamble_slot(self,start,end,sync):
        samples=[(s,c) for t,s,c in self.history if start<=t<=end]
        if len(samples)<self.timing.min_samples:return False
        matching=sum((s==self.codec.sync_symbol and c>=self.timing.confidence)==sync for s,c in samples)
        return matching/len(samples)>=self.timing.vote_fraction

    def _error(self,detail,context=None):
        self.errors+=1;self.last_error=detail
        self.last_error_detail=context if context is not None else {"symbol_index":self.index}
        self.reset()

    def _window_diagnostics(self,start,end):
        samples=[(t,s,c) for t,s,c in self.history if start<=t<=end]
        valid=sum(s in self.codec.data_symbols and c>=self.timing.confidence for _,s,c in samples)
        return dict(symbol_index=self.index,window_ms=(end-start)*1000,
                    samples=len(samples),valid_samples=valid,
                    required_samples=self.timing.min_samples,
                    confidence_threshold=self.timing.confidence,vote_fraction=self.timing.vote_fraction,
                    counts=dict(Counter(s for _,s,_ in samples)),
                    confident_counts=dict(Counter(s for _,s,c in samples if c>=self.timing.confidence)),
                    max_sample_gap_ms=max((b[0]-a[0] for a,b in zip(samples,samples[1:])),default=0)*1000,
                    reason='insufficient_valid_samples' if valid<self.timing.min_samples else 'no_symbol_majority')

    def observe(self,now,symbol,confidence=1.0):
        if not math.isfinite(now) or not math.isfinite(confidence):
            return None
        # Project semantics: UNKNOWN means OFF, even when the classifier has
        # zero color confidence. This is an OFF decision, not a color vote.
        if symbol==UNKNOWN:symbol,confidence=OFF,1.0
        if self.history and now<self.history[-1][0]:
            self._error("observation time moved backwards")
        self.history.append((now,symbol,confidence))
        period=self.timing.period
        preamble=2*self.timing.preamble_pairs
        if self.body_start is None:
            if confidence>=self.timing.confidence:
                if symbol==self.codec.sync_symbol and self._last_symbol is not None and self._last_symbol!=self.codec.sync_symbol:
                    self.candidates.append((now+self._last_time)*.5)
                    self.sync_candidates_seen+=1
                self._last_symbol=symbol;self._last_time=now
            for anchor in list(self.candidates):
                if now<anchor+(preamble-.15)*period:continue
                # Paper IV-C: off slots require non-sync observations, allowing
                # other colors/UNKNOWN from ambient light; validate every slot.
                good=all(self._preamble_slot(anchor+(i+self.timing.edge_margin)*period,
                                            anchor+(i+1-self.timing.edge_margin)*period,i%2==0)
                         for i in range(preamble))
                self.candidates.remove(anchor)
                if good:
                    self.body_start=anchor+preamble*period;self.candidates=[]
                    break
                self.sync_rejections+=1
            if self.body_start is None:
                cutoff=now-(preamble+2)*period
                while self.history and self.history[0][0]<cutoff:self.history.popleft()
                return None
        while now>=self.body_start+(self.index+1-self.timing.edge_margin)*period:
            start=self.body_start+(self.index+self.timing.edge_margin)*period
            end=self.body_start+(self.index+1-self.timing.edge_margin)*period
            picked=self._vote(start,end,self.codec.data_symbols)
            if picked is None:
                self._error("unreliable symbol window",self._window_diagnostics(start,end));return None
            self.bits+=self.codec.decode((picked,));self.index+=1
            try:
                self.expected=self.frames.expected_bits(self.bits)
                if self.expected is not None and len(self.bits)>=self.expected:
                    if any(c!="0" for c in self.bits[self.expected:]):
                        raise FrameError("nonzero symbol padding")
                    frame=self.frames.decode(self.bits[:self.expected])
                    self.frames_received+=1
                    self.reset();return frame
            except ValueError as error:
                self._error(str(error));return None
            cutoff=self.body_start+(self.index-.1)*period
            while self.history and self.history[0][0]<cutoff:self.history.popleft()
        return None
