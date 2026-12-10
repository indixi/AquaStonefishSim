"""Derive answer timeouts from frame durations. Shared by the ROS bridge and tests."""
from .protocol.frame import Frame, Kind, MAX_PAYLOAD_BITS
from .protocol.state_machine import ProtocolConfig
from .physical.link import Transmitter


def frame_durations(codec, frames, timing, ack_without_preamble=False, ack_pulse=False):
    """Seconds on the light for the shortest answer (ACK) and the longest frame."""
    tx = Transmitter(codec, frames, timing, ack_without_preamble=ack_without_preamble, ack_pulse=ack_pulse)
    ack = tx.duration(Frame(Kind.ACK, 1))
    longest = tx.duration(Frame(Kind.REPLY, 1, "0" * frames.max_payload_bits))
    return ack, longest


def derive_protocol_config(codec, frames, timing, turnaround, settings,ack_after_accept=False,
                           ack_without_preamble=False,result_frames=None,ack_pulse=False):
    """A configured timeout of 0 means "use the minimum safe value".

    leader WRITE finished -> follower turnaround -> ACK on the light -> margin
    leader READ finished  -> follower turnaround -> upper layer answers
                          -> longest REPLY on the light -> margin
    """
    cfg = dict(settings)
    ack, longest = frame_durations(codec, frames, timing, ack_without_preamble=ack_without_preamble, ack_pulse=ack_pulse)
    if result_frames is not None:
        longest=Transmitter(codec,frames,timing,result_frames=result_frames).duration(
            Frame(Kind.REPLY,1,result_frames.longest_payload()))
    margin = max(1., 2 * timing.period)
    app_timeout = float(cfg.get("app_timeout", ProtocolConfig.app_timeout))
    minimum = {"ack_timeout": turnaround + ack + margin,
               "read_timeout": turnaround + app_timeout + longest + margin}
    if ack_after_accept:minimum["ack_timeout"]+=app_timeout
    for key, low in minimum.items():
        configured = float(cfg.get(key, 0))
        if configured == 0:
            cfg[key] = low
        elif configured < low:
            raise ValueError(key + " is too short; minimum " + str(round(low, 2)))
    return ProtocolConfig(**cfg)
