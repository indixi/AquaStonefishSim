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
from optical_comm.codecs.base import OFF,UNKNOWN,Hue1BitCodec
from optical_comm.protocol.frame import Frame,FrameError,Kind,MAX_ADDRESS
from .ack_pulse import AckPulse

def _trace(owner, kind, **data):
    """Optional, read-only observer; diagnostics must never break the link."""
    callback = getattr(owner, 'trace', None)
    if callback:
        try: callback(kind, **data)
        except Exception: pass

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
    def __init__(self,codec,frames,timing,ack_without_preamble=False,result_frames=None,ack_pulse=False):
        if ack_pulse and not isinstance(codec,Hue1BitCodec):
            raise ValueError('pulse ACK requires hue_1bit')
        self.ack_pulse=ack_pulse
        if ack_without_preamble and not isinstance(codec,Hue1BitCodec):
            raise ValueError("ack_without_preamble requires hue_1bit")
        self.codec,self.frames,self.timing=codec,frames,timing
        self.ack_without_preamble=ack_without_preamble
        if result_frames is not None and not isinstance(codec,Hue1BitCodec):
            raise ValueError('compact results require hue_1bit')
        self.result_frames=result_frames
        self.busy=False;self._frame=None;self._last_time=None
        self.frame_number=0

    def _preamble(self,frame):
        if self.ack_pulse and frame.kind==Kind.ACK:return ()
        if self.result_frames is not None and frame.kind==Kind.REPLY:return ()
        if self.ack_without_preamble and frame.kind==Kind.ACK:return ()
        return (self.codec.sync_symbol,OFF)*self.timing.preamble_pairs

    def _bits(self,frame):
        if self.ack_pulse and frame.kind==Kind.ACK:return ''
        frames=self.result_frames if self.result_frames is not None and frame.kind==Kind.REPLY else self.frames
        return frames.encode(frame)

    def _data(self,frame):
        if self.ack_pulse and frame.kind==Kind.ACK:return ('GREEN',)
        return self.codec.encode(self._bits(frame))

    def duration(self,frame):
        count=len(self._data(frame))
        return (2*self.timing.guard_symbols+len(self._preamble(frame))+count)*self.timing.period

    def start(self,frame,now):
        if self.busy:raise ValueError("transmitter is busy")
        data=self._data(frame)
        self._states=(OFF,)*self.timing.guard_symbols+self._preamble(frame)+data+(OFF,)*self.timing.guard_symbols
        self._frame=frame;self._start=now;self._last_time=None;self.busy=True
        self._trace_index=None
        self.frame_number+=1
        _trace(self, 'tx_plan', mono=now, frame_kind=frame.kind.name, address=frame.address,
               frame_number=self.frame_number,
               bits=self._bits(frame), payload=frame.bits, symbols=list(self._states),
               period=self.timing.period, duration=self.duration(frame))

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
            _trace(self, 'tx_end', mono=now, symbol='OFF')
            return OFF,frame
        if index!=self._trace_index:
            _trace(self, 'tx_symbol', mono=now, symbol_index=index, symbol=self._states[index],
                   frame_number=self.frame_number,
                   planned_mono=self._start+index*self.timing.period)
            self._trace_index=index
        return self._states[index],None

    def abort(self):
        if self.busy: _trace(self, 'tx_abort', mono=self._last_time or self._start)
        self.busy=False;self._frame=None

class Receiver:
    def __init__(self,codec,frames,timing,ack_pulse=False):
        if ack_pulse and not isinstance(codec,Hue1BitCodec):
            raise ValueError('pulse ACK requires hue_1bit')
        self.ack_pulse=ack_pulse
        self._pulse=AckPulse(timing)
        self._ack_delivered=False
        self.codec,self.frames,self.timing=codec,frames,timing
        self.errors=0;self.last_error="";self.last_error_detail={}
        self.sync_candidates_seen=0;self.sync_rejections=0;self.frames_received=0
        self._ack_peer=None
        self._result_peer=None;self._result_frames=None;self._result_delivered=False
        self._ack_first_blue=None
        self.ack_off_edges=0;self.ack_header_edges=0;self.ack_edge_rejections=0
        self.ack_last_method='';self.ack_last_rejection=''
        self.reset()

    def set_ack_context(self,peer_id):
        """Expect only an edge-synchronized ACK from this peer, or resume sync.

        Call before observing images while a transmitted WRITE awaits ACK.
        Repeated assignments preserve partial reception. Errors/reset retain
        the context; the protocol owner must clear it when the wait ends.
        """
        if peer_id is not None:
            if not isinstance(self.codec,Hue1BitCodec):
                raise ValueError("preamble-free ACK context requires hue_1bit")
            if type(peer_id) is not int or not 0<=peer_id<=MAX_ADDRESS:
                raise ValueError("ACK peer address outside 2-bit range")
        if peer_id!=self._ack_peer:
            self._ack_peer=peer_id
            self._ack_delivered=False
            self._ack_first_blue=None if peer_id is None else ('11'+format(peer_id,'02b')+'0').index('0')
            self.reset()

    @property
    def ack_sync_status(self):
        return dict(peer=self._ack_peer,off_edges=self.ack_off_edges,header_edges=self.ack_header_edges,
                    rejected_edges=self.ack_edge_rejections,last_method=self.ack_last_method,
                    last_rejection=self.ack_last_rejection,
                    mode='green_off_pulse' if self.ack_pulse else 'frame',
                    pulse_stage=self._pulse.stage if self.ack_pulse else None)

    @property
    def phase(self):
        if self._result_peer is not None:return 'RECEIVING_RESULT' if self.body_start is not None else 'WAIT_RESULT_EDGE'
        if self.ack_pulse and self._ack_peer is not None:return 'ACK_PULSE_'+self._pulse.stage.upper()
        if self._ack_peer is not None:return 'RECEIVING_ACK' if self.body_start is not None else 'WAIT_ACK_EDGE'
        return 'RECEIVING_FRAME' if self.body_start is not None else 'SEARCHING_SYNC'

    def reset(self):
        self._pulse.reset()
        self.history=deque();self.candidates=[]
        self.body_start=None;self.index=0;self.bits="";self.expected=None
        self._last_symbol=None;self._last_time=None

    def set_result_context(self,peer_id,frames):
        if peer_id is not None and (not isinstance(self.codec,Hue1BitCodec) or
                type(peer_id) is not int or not 1<=peer_id<=MAX_ADDRESS or frames is None):
            raise ValueError('invalid compact result context')
        if peer_id!=self._result_peer or frames is not self._result_frames:
            self._result_peer=peer_id;self._result_frames=frames
            self._result_delivered=False;self.reset()

    def _result_edge(self,now,symbol,confidence):
        # A reply starts at the first data color after a full OFF guard.
        # No header is reconstructed and no new synchronization preamble is sent.
        if confidence<self.timing.confidence:return
        if symbol in self.codec.data_symbols and self._last_symbol==OFF and self._last_time is not None:
            period=self.timing.period;anchor=(now+self._last_time)*.5
            start=anchor-(self.timing.guard_symbols-self.timing.edge_margin)*period
            end=anchor-self.timing.edge_margin*period
            if now-self._last_time<=2*self.timing.edge_margin*period and self._vote(start,end,(OFF,))==OFF:
                self.body_start=anchor
                _trace(self,'rx_anchor',mono=now,body_start=anchor,method='result_off_transition',peer=self._result_peer)
        self._last_symbol=symbol;self._last_time=now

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
        _trace(self, 'rx_error', mono=getattr(self, '_trace_now', None), error=detail,
               symbol_index=self.index, bits=self.bits, detail=self.last_error_detail)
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

    def _ack_edge(self,now,symbol,confidence):
        """Prefer OFF->GREEN; recover a hidden guard using the known ACK header.

        In WAIT_ACK only, the first GREEN->BLUE transition has a known index
        in type=11/address/length=0. Retrospectively verify every preceding
        header symbol, then let normal voting/address/length/CRC validation
        decode the whole frame. A solid color alone can never confirm an ACK.
        """
        if confidence<self.timing.confidence:return
        period=self.timing.period
        fresh=self._last_time is not None and now-self._last_time<=2*self.timing.edge_margin*period
        if symbol=='GREEN' and self._last_symbol==OFF:
            self.ack_off_edges+=1
            anchor=(now+self._last_time)*.5
            start=anchor-(self.timing.guard_symbols-self.timing.edge_margin)*period
            end=anchor-self.timing.edge_margin*period
            if fresh and self._vote(start,end,(OFF,))==OFF:
                self.body_start=anchor;self.ack_last_method='off_transition';self.ack_last_rejection=''
                _trace(self, 'rx_anchor', mono=now, body_start=anchor, method=self.ack_last_method, peer=self._ack_peer)
            else:
                self.ack_edge_rejections+=1;self.ack_last_rejection='OFF guard missing or edge stale'
        elif symbol=='BLUE' and self._last_symbol=='GREEN':
            self.ack_header_edges+=1
            anchor=(now+self._last_time)*.5-self._ack_first_blue*period
            reliable=fresh and all(self._vote(anchor+(i+self.timing.edge_margin)*period,
                                             anchor+(i+1-self.timing.edge_margin)*period,
                                             self.codec.data_symbols)=='GREEN' for i in range(self._ack_first_blue))
            if reliable:
                self.body_start=anchor;self.ack_last_method='header_transition';self.ack_last_rejection=''
                _trace(self, 'rx_anchor', mono=now, body_start=anchor, method=self.ack_last_method, peer=self._ack_peer)
            else:
                self.ack_edge_rejections+=1;self.ack_last_rejection='ACK header history missing or edge stale'
        self._last_symbol=symbol;self._last_time=now

    def observe(self,now,symbol,confidence=1.0):
        self._trace_now=now
        if not math.isfinite(now) or not math.isfinite(confidence):
            return None
        # Project semantics: UNKNOWN means OFF, even when the classifier has
        # zero color confidence. This is an OFF decision, not a color vote.
        if symbol==UNKNOWN:symbol,confidence=OFF,1.0
        if self.ack_pulse and self._ack_peer is not None:
            if self._ack_delivered:return None
            if self._pulse.observe(now,symbol,confidence):
                self._ack_delivered=True
                self.ack_last_method='green_off_pulse'
                self.frames_received+=1
                # Address is local context, never transmitted in this pulse.
                frame=Frame(Kind.ACK,self._ack_peer)
                _trace(self,'rx_frame',mono=now,frame_kind='ACK',address=self._ack_peer,
                       bits='',payload='',crc_ok=None,method='green_off_pulse')
                return frame
            return None
        if self._result_peer is not None and self._result_delivered:return None
        if self.history and now<self.history[-1][0]:
            self._error("observation time moved backwards")
        self.history.append((now,symbol,confidence))
        period=self.timing.period
        preamble=2*self.timing.preamble_pairs
        if self.body_start is None and self._result_peer is not None:
            self._result_edge(now,symbol,confidence)
            if self.body_start is None:
                cutoff=now-(self.timing.guard_symbols+2)*period
                while self.history and self.history[0][0]<cutoff:self.history.popleft()
                return None
        if self.body_start is None and self._ack_peer is not None:
            # The ACK header starts 11 (GREEN, GREEN). Ordinary BLUE sync
            # search is deliberately disabled throughout this protocol wait.
            self._ack_edge(now,symbol,confidence)
            if self.body_start is None:
                cutoff=now-max(self.timing.guard_symbols+2,self._ack_first_blue+2)*period
                while self.history and self.history[0][0]<cutoff:self.history.popleft()
                return None
        if self.body_start is None:
            if confidence>=self.timing.confidence:
                if symbol==self.codec.sync_symbol and self._last_symbol is not None and self._last_symbol!=self.codec.sync_symbol:
                    self.candidates.append((now+self._last_time)*.5)
                    self.sync_candidates_seen+=1
                    _trace(self, 'sync_candidate', mono=now, anchor=self.candidates[-1])
                self._last_symbol=symbol;self._last_time=now
            for anchor in list(self.candidates):
                if now<anchor+(preamble-.15)*period:continue
                # Paper IV-C: off slots require non-sync observations, allowing
                # other colors/UNKNOWN from ambient light; validate every slot.
                good=True
                for i in range(preamble):
                    a=anchor+(i+self.timing.edge_margin)*period
                    b=anchor+(i+1-self.timing.edge_margin)*period
                    matched=self._preamble_slot(a,b,i%2==0)
                    _trace(self, 'sync_window', mono=now, anchor=anchor, slot_index=i,
                           expected=self.codec.sync_symbol if i%2==0 else 'NON_SYNC',
                           start=a, end=b, matched=matched,
                           samples=[list(s) for s in self.history if a<=s[0]<=b])
                    if not matched: good=False;break
                self.candidates.remove(anchor)
                if good:
                    self.body_start=anchor+preamble*period;self.candidates=[]
                    _trace(self, 'rx_anchor', mono=now, body_start=self.body_start, method='preamble')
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
            diagnostics=self._window_diagnostics(start,end)
            if picked is not None:diagnostics['reason']='accepted'
            _trace(self, 'rx_window', mono=now, start=start, end=end, symbol_index=self.index,
                   picked=picked, samples=[list(s) for s in self.history if start<=s[0]<=end],
                   detail=diagnostics)
            if picked is None:
                self._error("unreliable symbol window",self._window_diagnostics(start,end));return None
            self.bits+=self.codec.decode((picked,));self.index+=1
            try:
                if self._ack_peer is not None:
                    # Reject unrelated traffic promptly rather than trusting
                    # its length and occupying the ACK receiver for its body.
                    if len(self.bits)>=2 and self.bits[:2]!='11':
                        raise FrameError("expected ACK in preamble-free context")
                    if len(self.bits)>=4 and int(self.bits[2:4],2)!=self._ack_peer:
                        raise FrameError("unexpected ACK address")
                frames=self._result_frames if self._result_peer is not None else self.frames
                self.expected=frames.expected_bits(self.bits)
                if self.expected is not None and len(self.bits)>=self.expected:
                    if any(c!="0" for c in self.bits[self.expected:]):
                        raise FrameError("nonzero symbol padding")
                    frame=(frames.decode(self.bits[:self.expected],self._result_peer) if self._result_peer is not None
                           else frames.decode(self.bits[:self.expected]))
                    if self._ack_peer is not None:
                        if frame.kind!=Kind.ACK:
                            raise FrameError("expected ACK in preamble-free context")
                        if frame.address!=self._ack_peer:
                            raise FrameError("unexpected ACK address")
                    self.frames_received+=1
                    _trace(self, 'rx_frame', mono=now, frame_kind=frame.kind.name,
                           address=frame.address, bits=self.bits[:self.expected], payload=frame.bits,
                           crc_ok=None if self._result_peer is not None else True)
                    if self._result_peer is not None:self._result_delivered=True
                    self.reset();return frame
            except ValueError as error:
                self._error(str(error));return None
            cutoff=self.body_start+(self.index-.1)*period
            while self.history and self.history[0][0]<cutoff:self.history.popleft()
        return None
