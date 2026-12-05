"""Leader-polled half-duplex exchanges. No ROS, camera or LED dependencies.

Two confirmed exchanges and one optional unconfirmed transmission exist:

    write:  leader WRITE(addr, bits) -> follower ACK(addr)
    read:   leader READ(addr)        -> follower REPLY(addr, bits)
    send:   leader WRITE(addr, bits) -> application consumes without ACK

The leader is the only node that starts a transmission; a follower only
answers frames addressed to it. The leader keeps at most one operation in
flight and retransmits it when no answer arrives in time.

Known limitation (by design, no sequence numbers): if an ACK is lost the
leader repeats the WRITE and the follower delivers the same bits again.
"""
from collections import deque
from dataclasses import dataclass
import math
from optical_comm.codecs.base import validate_bits
from .frame import Frame, Kind, MAX_ADDRESS, MAX_PAYLOAD_BITS, PAYLOAD_RANGE


@dataclass(frozen=True)
class ProtocolConfig:
    ack_timeout: float = 4.0    # leader: WRITE sent -> ACK must arrive
    read_timeout: float = 8.0   # leader: READ sent -> REPLY must arrive
    app_timeout: float = 2.0    # follower: DATA_REQUEST -> upper layer must PROVIDE
    max_retries: int = 1

    def __post_init__(self):
        for value in (self.ack_timeout, self.read_timeout, self.app_timeout):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("timeouts must be finite and positive")
        if type(self.max_retries) is not int or self.max_retries < 0:
            raise ValueError("max_retries must be a non-negative integer")


@dataclass(frozen=True)
class Event:
    kind: str
    request_id: str = ""
    peer_id: int = 0
    bits: str = ""
    detail: str = ""


@dataclass
class Pending:
    frame: Frame
    request_id: str
    retries: int = 0
    deadline: float = None  # set when the frame has finished transmitting


def _payload(kind, bits, max_payload_bits=MAX_PAYLOAD_BITS):
    validate_bits(bits)
    low, high = PAYLOAD_RANGE[kind]
    if kind in (Kind.WRITE,Kind.REPLY):high=max_payload_bits
    if not low <= len(bits) <= high:
        raise ValueError("%s needs %d-%d payload bits, got %d" % (kind.name, low, high, len(bits)))


class Protocol:
    def __init__(self, role, node_id, leader_id=1, config=None, peers=None,
                 max_payload_bits=MAX_PAYLOAD_BITS,ack_after_accept=False):
        if role not in ("leader", "follower"):
            raise ValueError("invalid role")
        for value in (node_id, leader_id):
            if not 0 <= value <= MAX_ADDRESS:
                raise ValueError("node ids must fit the 2-bit address field")
        if (role == "leader") != (node_id == leader_id):
            raise ValueError("leader role and configured leader address disagree")
        self.role, self.node_id, self.leader_id = role, node_id, leader_id
        if type(max_payload_bits) is not int or not 1<=max_payload_bits<=255:raise ValueError("invalid payload limit")
        self.max_payload_bits=max_payload_bits;self.ack_after_accept=ack_after_accept
        self._waiting_write=None
        self.config = config or ProtocolConfig()
        self.peers = None if peers is None else frozenset(peers)
        self.pending = None   # leader: operation waiting for an answer
        self._unconfirmed = None  # leader: one frame awaiting transmitter completion
        self._waiting = None  # follower: (token, deadline) waiting for PROVIDE
        self._token = 0
        self._tx = deque()
        self._events = deque()

    # ---- queues consumed by the ROS bridge -------------------------------
    @property
    def state(self):
        if self._unconfirmed:return "SENDING"
        if self.pending:
            return "WAIT_ACK" if self.pending.frame.kind == Kind.WRITE else "WAIT_REPLY"
        if self._waiting or self._waiting_write:
            return "WAIT_APPLICATION"
        return "IDLE"

    @property
    def peer_id(self):
        if self.role == "follower":
            return self.leader_id
        active=self.pending or self._unconfirmed
        return active.frame.address if active else 0

    def pop_tx(self):
        return self._tx.popleft() if self._tx else None

    def drain_tx(self):
        result = list(self._tx)
        self._tx.clear()
        return result

    def drain_events(self):
        result = list(self._events)
        self._events.clear()
        return result

    def _event(self, kind, request_id="", bits="", detail="", peer=None):
        self._events.append(Event(kind, request_id, self.peer_id if peer is None else peer, bits, detail))

    # ---- leader: upper-layer commands ------------------------------------
    def submit(self, operation, peer_id, bits="", request_id="", now=0):
        if self.role != "leader":
            raise ValueError("followers only answer; use PROVIDE for a pending READ")
        if self.pending or self._unconfirmed:
            raise ValueError("an operation is already pending")
        try:
            kind = {"WRITE": Kind.WRITE, "READ": Kind.READ}[operation.upper()]
        except KeyError:
            raise ValueError("unsupported operation: " + str(operation)) from None
        if not 0 <= peer_id <= MAX_ADDRESS or peer_id == self.node_id or (
                self.peers is not None and peer_id not in self.peers):
            raise ValueError("invalid target")
        _payload(kind, bits,self.max_payload_bits)
        frame = Frame(kind, peer_id, bits)
        self.pending = Pending(frame, request_id)
        self._tx.append(frame)

    def submit_unconfirmed(self,peer_id,bits,request_id="",now=0):
        """Send one WRITE frame, with application-defined no-ACK semantics."""
        self.submit("WRITE",peer_id,bits,request_id,now)
        self._unconfirmed=self.pending
        self.pending=None

    # ---- follower: upper-layer answer to DATA_REQUEST --------------------
    def provide_bits(self, token, bits, now):
        if self.role != "follower" or not self._waiting or token != self._waiting[0]:
            raise ValueError("no matching optical READ request")
        _payload(Kind.REPLY, bits,self.max_payload_bits)
        self._waiting = None
        self._tx.append(Frame(Kind.REPLY, self.node_id, bits))

    def accept_write(self,token,now,ack=True):
        if type(ack) is not bool:raise ValueError("ack must be boolean")
        if self.role!="follower" or not self._waiting_write or token!=self._waiting_write[0]:
            raise ValueError("no matching optical WRITE acceptance")
        if now>=self._waiting_write[2]:raise ValueError("WRITE acceptance expired")
        self._waiting_write=None
        if ack:self._tx.append(Frame(Kind.ACK,self.node_id))

    # ---- transmitter feedback --------------------------------------------
    def tx_done(self, frame, now):
        """Answer timeout starts only after the whole frame has been shown."""
        if self._unconfirmed and self._unconfirmed.frame==frame:
            request=self._unconfirmed;self._unconfirmed=None
            self._event("SEND_COMPLETED",request.request_id,peer=frame.address)
            return
        if self.pending and self.pending.frame == frame:
            timeout = self.config.read_timeout if frame.kind == Kind.READ else self.config.ack_timeout
            self.pending.deadline = now + timeout

    def tx_failed(self, frame, now, detail):
        self._event("TX_FAILED", detail=detail)
        if self._unconfirmed and self._unconfirmed.frame==frame:
            request=self._unconfirmed;self._unconfirmed=None;self._tx.clear()
            self._event("FAILED",request.request_id,detail=detail,peer=frame.address)
            return
        if self.pending and self.pending.frame == frame:
            self.pending.deadline = now  # let tick() decide retry or failure

    def abort(self, detail):
        if self.pending:
            self._event("FAILED", self.pending.request_id, detail=detail)
        if self._unconfirmed:
            self._event("FAILED",self._unconfirmed.request_id,detail=detail,peer=self._unconfirmed.frame.address)
        self.pending = None
        self._unconfirmed = None
        self._waiting = None
        self._waiting_write = None
        self._tx.clear()

    # ---- receiver input --------------------------------------------------
    def receive(self, frame, now):
        if self.role == "leader":
            self._leader_received(frame)
        else:
            self._follower_received(frame, now)

    def _leader_received(self, frame):
        pending = self.pending
        if not pending or frame.address != pending.frame.address:
            return
        if pending.frame.kind == Kind.WRITE and frame.kind == Kind.ACK:
            self.pending = None
            self._event("WRITE_CONFIRMED", pending.request_id, peer=frame.address)
        elif pending.frame.kind == Kind.READ and frame.kind == Kind.REPLY:
            self.pending = None
            self._event("READ_COMPLETED", pending.request_id, frame.bits, peer=frame.address)

    def _follower_received(self, frame, now):
        if frame.address != self.node_id:
            return  # addressed to another follower, or a follower's answer
        if frame.kind == Kind.WRITE:
            if self.ack_after_accept:
                if self._waiting_write:return
                self._token+=1;token=str(self._token)
                self._waiting_write=(token,frame,now+self.config.app_timeout)
                self._event("DATA_RECEIVED",token,bits=frame.bits)
            else:
                self._tx.append(Frame(Kind.ACK, self.node_id))
                self._event("DATA_RECEIVED", bits=frame.bits)
        elif frame.kind == Kind.READ:
            if self._waiting:
                return  # leader retry while the upper layer is still answering
            self._token += 1
            token = str(self._token)
            self._waiting = (token, now + self.config.app_timeout)
            self._event("DATA_REQUEST", token)

    # ---- timers ----------------------------------------------------------
    def tick(self, now):
        if self._waiting_write and now>=self._waiting_write[2]:
            token=self._waiting_write[0];self._waiting_write=None
            self._event("FAILED",token,detail="application did not accept WRITE")
        if self._waiting and now >= self._waiting[1]:
            token = self._waiting[0]
            self._waiting = None
            self._event("FAILED", token, detail="application response timeout")
        pending = self.pending
        if pending and pending.deadline is not None and now >= pending.deadline:
            if pending.retries >= self.config.max_retries:
                self.pending = None
                self._event("FAILED", pending.request_id, detail="no answer after retries", peer=pending.frame.address)
            else:
                pending.retries += 1
                pending.deadline = None
                if pending.frame not in self._tx:
                    self._tx.append(pending.frame)
                self._event("RETRY", pending.request_id, detail=pending.frame.kind.name)
