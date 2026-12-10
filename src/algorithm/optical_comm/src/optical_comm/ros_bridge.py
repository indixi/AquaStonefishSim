"""ROS-only boundary. The receiver subscribes exclusively to its own camera."""
import json
import math
import threading
import uuid
from dataclasses import asdict
from .codecs import make_codec
from .protocol.frame import FrameCodec,ResultCodec
from .protocol.state_machine import Protocol
from .runtime_config import derive_protocol_config,frame_durations
from .physical.link import Timing,Transmitter,Receiver
from .vision import make_classifier
from .drivers.clock import MonotonicClock
from .drivers.stonefish_led import LedDriver
from .auxiliary import AuxiliaryLights
from .vision.presence import ColorPresence
from .diagnostics import TracePublisher

class OpticalCommNode:
    def __init__(self):
        import rospy
        from cv_bridge import CvBridge,CvBridgeError
        from sensor_msgs.msg import Image
        from std_msgs.msg import String,Float64,Bool
        from optical_comm.msg import CommRequest,CommEvent
        self.ros=rospy;self.String=String;self.EventMessage=CommEvent;self.CvBridgeError=CvBridgeError
        self.lock=threading.RLock();self.clock=MonotonicClock();self.cv=CvBridge()
        self.vehicle=rospy.get_param("~vehicle_name")
        self.node_id=int(rospy.get_param("~node_id"))
        self.role=rospy.get_param("~role")
        self.scene_auxiliary=rospy.get_param('~scene_auxiliary',False)
        self.ack_without_preamble=rospy.get_param('~ack_without_preamble',False)
        self.ack_pulse=rospy.get_param('~ack_pulse',False)
        if type(self.ack_pulse) is not bool:raise ValueError('ack_pulse must be boolean')
        if type(self.scene_auxiliary) is not bool or type(self.ack_without_preamble) is not bool:raise ValueError('auxiliary/ACK flags must be boolean')
        self.aux=AuxiliaryLights() if self.scene_auxiliary else None
        self.controlled_receiver=rospy.get_param("~controlled_receiver",False)
        if type(self.controlled_receiver) is not bool:raise ValueError("controlled_receiver must be boolean")
        self.receiver_enabled=not self.controlled_receiver
        self.expected_exposure_ev=rospy.get_param("~exposure_compensation_ev",None)
        if self.expected_exposure_ev is not None:
            if (type(self.expected_exposure_ev) not in (int,float) or not math.isfinite(self.expected_exposure_ev)
                    or not -12<=self.expected_exposure_ev<=12):
                raise ValueError("exposure_compensation_ev must be finite EV in [-12,12]")
        self.applied_exposure_ev=None
        self.codec=make_codec(rospy.get_param("~codec","blue_green_2bit"))
        self.timing=Timing(**rospy.get_param("~timing",{}))
        self.turnaround=float(rospy.get_param("~turnaround_symbols",self.timing.guard_symbols+1))*self.timing.period
        hz=float(rospy.get_param("~tick_hz",50))
        settle=float(rospy.get_param("~startup_settle",3))
        if not math.isfinite(hz) or hz<=0 or 1/hz>self.timing.period*.25:
            raise ValueError("tick_hz must provide at least four ticks per symbol")
        if not math.isfinite(settle) or settle<0 or not math.isfinite(self.turnaround) or self.turnaround<(self.timing.guard_symbols+1)*self.timing.period:
            raise ValueError("invalid startup/turnaround timing")
        cfg=rospy.get_param("~protocol",{})
        self.frame_format=rospy.get_param("~frame_format","legacy")
        if self.frame_format not in ("legacy","whole_task"):raise ValueError("unknown frame_format")
        self.ack_after_accept=self.frame_format=="whole_task"
        self.frames=FrameCodec(8,8) if self.ack_after_accept else FrameCodec()
        self.result_frames=None
        result_catalog=rospy.get_param('~result_catalog','')
        if result_catalog:
            from pathlib import Path
            catalog=json.loads(Path(result_catalog).read_text(encoding='utf-8'))
            self.result_frames=ResultCodec(len(catalog['regions']),catalog['max_results'])
        self.tx=Transmitter(self.codec,self.frames,self.timing,ack_without_preamble=self.ack_without_preamble,
                            result_frames=self.result_frames,ack_pulse=self.ack_pulse)
        self.rx=Receiver(self.codec,self.frames,self.timing,ack_pulse=self.ack_pulse)
        protocol_cfg=derive_protocol_config(self.codec,self.frames,self.timing,self.turnaround,cfg,self.ack_after_accept,
                                            self.ack_without_preamble,self.result_frames,ack_pulse=self.ack_pulse)
        _,longest=frame_durations(self.codec,self.frames,self.timing)
        # Upper bound for one WRITE or READ including every retry; demo clients wait this long.
        self.operation_wait_bound=(protocol_cfg.max_retries+1)*(max(protocol_cfg.ack_timeout,protocol_cfg.read_timeout)+longest+self.turnaround)+protocol_cfg.ack_timeout
        self.protocol=Protocol(self.role,self.node_id,int(rospy.get_param("~leader_id",1)),
                               protocol_cfg,rospy.get_param("~peers",[2,3]),
                               max_payload_bits=self.frames.max_payload_bits,ack_after_accept=self.ack_after_accept)
        self.vision_mode=rospy.get_param("~vision_mode","brightness")
        hue_settings=rospy.get_param('~hue_vision',{})
        if self.scene_auxiliary:
            if self.vision_mode!='hue' or rospy.get_param('~codec')!='hue_1bit':raise ValueError('scene auxiliary requires hue_1bit vision')
            self.presence=ColorPresence(**rospy.get_param('~presence',{}))
        self.vision=make_classifier(self.vision_mode,self.codec,
                                    vision=rospy.get_param("~vision",{}),
                                    hue_vision=hue_settings)
        self.led=LedDriver(self.vehicle,self.codec,rospy.get_param("~symbols"))
        self._settle_until=self.clock.now()+settle
        self._next_tx_at=0.;self._active_frame=None;self._was_ready=False
        self._last_status=-math.inf;self._last_observation=-math.inf
        self._last_debug=-math.inf
        self._last_image_at=None;self._last_symbol="UNKNOWN";self._last_received_frame=None
        self._last_camera_stamp=None
        self._image_count=0;self._image_window_start=self.clock.now();self._camera_fps=0.0
        self.events=rospy.Publisher("~event",CommEvent,queue_size=50)
        self.status=rospy.Publisher("~state",String,queue_size=1,latch=True)
        self.observations=rospy.Publisher("~observation",String,queue_size=1)
        if self.aux:
            self.aux_observations=rospy.Publisher('~auxiliary/observation',String,queue_size=1)
            self.aux_sub=rospy.Subscriber('~auxiliary/request',String,self._aux_request,queue_size=1)
        self.debug_images=rospy.Publisher("~debug_image",Image,queue_size=1)
        self.trace=TracePublisher(rospy,self.vehicle)
        self.tx.trace=self.rx.trace=self.trace.emit
        self.image_sub=rospy.Subscriber("/"+self.vehicle+"/rgb/image_color",Image,self._image,queue_size=1,buff_size=2**22)
        self.exposure_sub=rospy.Subscriber("/"+self.vehicle+"/rgb/exposure_compensation_ev",Float64,self._exposure,queue_size=1)
        self.request_sub=rospy.Subscriber("~request",CommRequest,self._request,queue_size=20)
        self.receive_enable_sub=(rospy.Subscriber("~receive_enabled",Bool,self._receive_enabled,queue_size=1)
                                 if self.controlled_receiver else None)
        self.timer=rospy.Timer(rospy.Duration(1/hz),self._tick)
        rospy.on_shutdown(self._shutdown)
        rospy.loginfo("Optical %s id=%d T=%.3fs preamble=%d guard=%d ACK timeout=%.2fs READ timeout=%.2fs",
                      self.role,self.node_id,self.timing.period,self.timing.preamble_pairs,self.timing.guard_symbols,
                      protocol_cfg.ack_timeout,protocol_cfg.read_timeout)

    @property
    def ready(self):
        exposure_ready=(self.expected_exposure_ev is None or
                        self.applied_exposure_ev is not None and
                        abs(self.applied_exposure_ev-self.expected_exposure_ev)<1e-5)
        camera_ready=(not getattr(self,'scene_auxiliary',False) or
                      self._last_image_at is not None and self.clock.now()-self._last_image_at<.5)
        return (camera_ready and getattr(self,"receiver_enabled",True) and exposure_ready and self.led.ready
                and self.vision.ready and self.clock.now()>=self._settle_until)

    def _aux_request(self,message):
        with self.lock:
            try:
                value=json.loads(message.data)
                if not isinstance(value,dict):raise ValueError('auxiliary request must be an object')
                if value.get('mode') in ('pulse','sync') and self.role!='leader':raise ValueError('only leader broadcasts signals')
                self.aux.accept(value,self.clock.now(),not_before=self._next_tx_at)
            except (ValueError,KeyError,TypeError) as error:self.ros.logwarn_throttle(5,'Invalid auxiliary light request: %s',error)

    def _aux_image(self,message,observation):
        # Share foreground pixels, not the dominant-symbol decision. Background
        # surfaces must not become extra lamps in auxiliary mode.
        colors=self.presence.classify(self.vision.pixel_counts)
        self.aux_observations.publish(self.String(data=json.dumps(dict(colors=colors,image_stamp=message.header.stamp.to_sec(),counts=self.vision.pixel_counts))))
        return colors

    def _receive_enabled(self,message):
        """Robot-local docking gate; moving images must not train the background."""
        with self.lock:
            if not self.controlled_receiver:return
            enabled=bool(message.data)
            if enabled==self.receiver_enabled:return
            self.receiver_enabled=enabled
            self.rx.reset();self._last_symbol="UNKNOWN"
            if enabled:
                # This scene returns to the same fixed camera berth. Keep its
                # calibrated all-lights-OFF reference instead of learning the
                # other robots' already-lit arrival beacons as background.
                if not (getattr(self,'scene_auxiliary',False) and self.vision.ready):self.vision.reset_background()
                self._settle_until=max(self._settle_until,self.clock.now()+.5)
            else:
                if self.tx.busy or self.protocol.state!='IDLE':
                    self.ros.logwarn('[通信被驻留门控中断] %s state=%s tx_busy=%s',self.vehicle,self.protocol.state,self.tx.busy)
                self.tx.abort();self._active_frame=None;self._was_ready=False
                self.protocol.abort("local receive gate disabled")
                self.led.set_symbol("OFF",force=True)
                self._flush()

    def _exposure(self,message):
        with self.lock:
            value=float(message.data)
            value=value if math.isfinite(value) else None
            if value!=self.applied_exposure_ev:
                self.applied_exposure_ev=value
                self.vision.reset_background()

    def _publish_event(self,kind,request_id="",peer=0,bits="",detail=""):
        self._trace('protocol_event', event=kind, request_id=request_id, peer=peer, bits=bits, detail=detail)
        msg=self.EventMessage()
        msg.header.stamp=self.ros.Time.now()
        msg.kind=kind;msg.node_id=self.node_id;msg.peer_id=peer
        msg.request_id=request_id;msg.bits=bits;msg.detail=detail
        self.events.publish(msg)

    def _trace(self,kind,**data):
        trace=getattr(self,'trace',None)
        if trace:trace.emit(kind,**data)

    def _trace_camera(self,message,now,reason,observation=None):
        if not getattr(self,'trace',None):return
        data=dict(mono=now,camera_stamp=message.header.stamp.to_sec(),camera_seq=message.header.seq,
                  gate=reason,phase=self.rx.phase,state=self.protocol.state,peer=self.protocol.peer_id,
                  symbol_index=self.rx.index,body_start=self.rx.body_start)
        if observation is not None:
            data.update(raw_symbol=observation.symbol,
                        normalized_symbol='OFF' if observation.symbol=='UNKNOWN' else observation.symbol,
                        confidence=observation.confidence,counts=getattr(self.vision,'pixel_counts',{}),
                        filters=getattr(self.vision,'diagnostics',{}))
        self._trace('camera',**data)

    def _sync_ack_context(self):
        contextual_ack=getattr(self,'ack_without_preamble',False) or getattr(self,'ack_pulse',False)
        if not contextual_ack and getattr(self,'result_frames',None) is None:return
        pending=self.protocol.pending
        waiting=pending is not None and pending.deadline is not None
        if contextual_ack:
            peer=pending.frame.address if waiting and pending.frame.kind.name=='WRITE' else None
            self.rx.set_ack_context(peer)
        result_frames=getattr(self,'result_frames',None)
        if result_frames is not None:
            peer=pending.frame.address if waiting and pending.frame.kind.name=='READ' else None
            self.rx.set_result_context(peer,result_frames)

    def _flush(self):
        for event in self.protocol.drain_events():
            if event.kind in ("RETRY","FAILED","TX_FAILED"):
                self.ros.logwarn("Optical %s %s peer=%s request=%s: %s; last_symbol=%s rx_errors=%d rx_last_error=%s camera_fps=%.1f",
                                 self.vehicle,event.kind,event.peer_id,event.request_id,event.detail,
                                 self._last_symbol,self.rx.errors,self.rx.last_error,self._camera_fps)
            self._publish_event(event.kind,event.request_id,event.peer_id,event.bits,event.detail)

    def _request(self,message):
        with self.lock:
            request_id=message.request_id or uuid.uuid4().hex[:12]
            try:
                if not self.ready:raise ValueError("not ready: need light backend, requested camera exposure and idle-camera background")
                names={1:"WRITE",2:"READ",3:"PROVIDE",4:"ACCEPT_WRITE",5:"SEND",6:"ACCEPT_SILENT"}
                operation=names.get(message.operation)
                if operation is None:raise ValueError("unknown operation")
                self._trace('application_request',operation=operation,request_id=request_id,peer=message.peer_id,bits=message.bits)
                now=self.clock.now()
                if operation in ("ACCEPT_WRITE","ACCEPT_SILENT"):
                    if message.bits:raise ValueError("ACCEPT operations must not carry data")
                    self.protocol.accept_write(request_id,now,ack=operation=="ACCEPT_WRITE")
                    if operation=="ACCEPT_SILENT":
                        self._publish_event("WRITE_ACCEPTED_SILENT",request_id,peer=self.protocol.leader_id)
                elif operation=="SEND":
                    self.protocol.submit_unconfirmed(message.peer_id,message.bits,request_id,now)
                elif operation=="PROVIDE":
                    if self.result_frames is not None:self.result_frames.decode(message.bits,self.node_id)
                    self.protocol.provide_bits(request_id,message.bits,now)
                else:
                    self.protocol.submit(operation,message.peer_id,message.bits,request_id,now)
            except ValueError as error:
                self.ros.logwarn('[光通信请求被拒绝] %s operation=%s token=%s: %s',self.vehicle,message.operation,request_id,error)
                self._publish_event("REJECTED",request_id,message.peer_id,detail=str(error))
            self._flush()

    def _image(self,message):
        try:
            image=self.cv.imgmsg_to_cv2(message,desired_encoding="bgr8")
        except self.CvBridgeError as error:
            self.ros.logwarn_throttle(5,"Optical image conversion failed: "+str(error));return
        with self.lock:
            now=self.clock.now()
            if getattr(self,'scene_auxiliary',False):
                stamp=message.header.stamp.to_sec()
                if stamp<=0 or not -.02<=self.ros.Time.now().to_sec()-stamp<=.25:
                    self._trace_camera(message,now,'STALE_STAMP');return
                if self._last_camera_stamp is not None and stamp<=self._last_camera_stamp:
                    self._trace_camera(message,now,'NONINCREASING_STAMP');return
                self._last_camera_stamp=stamp
            self._last_image_at=now;self._image_count+=1
            elapsed=now-self._image_window_start
            if elapsed>=1.0:
                self._camera_fps=self._image_count/elapsed
                self._image_count=0;self._image_window_start=now
            auxiliary=getattr(self,'aux',None)
            monitor=auxiliary and auxiliary.monitoring(now)
            receiving=getattr(self,"receiver_enabled",True)
            if not receiving and not (monitor and self.vision.ready):
                self._trace_camera(message,now,'RX_DISABLED')
                self._publish_debug(message,image,now,"RX_DISABLED")
                return
            if now<self._settle_until or self.tx.busy or auxiliary and auxiliary.pulse_active(now):
                self._trace_camera(message,now,'TX_PAUSED' if self.tx.busy else 'SETTLING')
                self._publish_debug(message,image,now,"TX (RX paused)" if self.tx.busy else "SETTLING")
                return
            try:
                observation=self.vision.classify(image)
                self._last_symbol=observation.symbol
            except ValueError as error:
                self.ros.logwarn_throttle(5,"Optical image rejected: "+str(error));return
            label="BACKGROUND" if not self.vision.ready else observation.symbol+" -> "+("OFF" if observation.symbol=="UNKNOWN" else observation.symbol)
            self._trace_camera(message,now,'BACKGROUND' if not self.vision.ready else
                               ('BEACON_PAUSED' if auxiliary and auxiliary.command['mode']=='beacon' else
                                ('AUX_ONLY' if not receiving else 'CLASSIFIED')),observation)
            if monitor:
                colors=self._aux_image(message,observation)
                label+=' | AUX '+','.join(colors)
            self._publish_debug(message,image,now,label,observation)
            if not receiving:return
            if now-self._last_observation>=.2:
                self.observations.publish(self.String(data=json.dumps(asdict(observation))))
                self._last_observation=now
            if not self.ready:return
            self._sync_ack_context()
            previous_errors=self.rx.errors
            if auxiliary and auxiliary.command['mode']=='beacon':return  # data begins only after scene sync silences beacons
            frame=self.rx.observe(now,observation.symbol,observation.confidence)
            if self.rx.errors!=previous_errors:
                detail=json.dumps(self.rx.last_error_detail,sort_keys=True)
                self.ros.logwarn('[光帧接收失败] %s state=%s expected_peer=%s error=%s detail=%s',
                                 self.vehicle,self.protocol.state,self.protocol.peer_id,self.rx.last_error,detail)
                self._publish_event("RX_REJECTED",detail=self.rx.last_error+' '+detail)
            if frame is not None:
                self._last_received_frame={"kind":frame.kind.name,"address":frame.address,"payload_bits":len(frame.bits)}
                self._next_tx_at=max(self._next_tx_at,now+self.turnaround)
                self.protocol.receive(frame,now)
                self._flush()

    def _publish_debug(self,message,image,now,label,observation=None,detector=None):
        trace=getattr(self,'trace',None)
        if trace:
            trace.image(message.header,image,getattr(self.vision,'debug_image',None) if observation else None,label)
        if self.vision_mode!="hue" or now-self._last_debug<.2 or not self.debug_images.get_num_connections():return
        import cv2
        import numpy as np
        detector=detector or self.vision
        mask=detector.debug_image if observation is not None else None
        canvas=np.zeros_like(image) if mask is None else mask.copy()
        counts=detector.pixel_counts if observation is not None else {}
        lines=[label," ".join("%s:%d"%(k,v) for k,v in counts.items())+" min:%d"%self.vision.min_pixels,
               "COLOR=counted pixels; GRAY=rejected hue"]
        for i,line in enumerate(lines):
            cv2.putText(canvas,line,(8,20+i*20),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,255,255),1,cv2.LINE_AA)
        result=self.cv.cv2_to_imgmsg(canvas,encoding="bgr8");result.header=message.header
        self.debug_images.publish(result);self._last_debug=now

    def _tick(self,_event):
        with self.lock:
            now=self.clock.now()
            ready=self.ready
            auxiliary=getattr(self,'aux',None)
            aux_symbol=auxiliary.symbol(now) if auxiliary else 'OFF'
            if self._was_ready and not ready:
                self.tx.abort();self._active_frame=None;self.rx.reset()
                self.protocol.abort("optical hardware became unavailable")
            self._was_ready=ready
            if ready:
                self.protocol.tick(now)
                if not self.tx.busy and now>=self._next_tx_at and not (auxiliary and auxiliary.pulse_active(now)):
                    frame=self.protocol.pop_tx()
                    if frame is not None:
                        self._active_frame=frame;self.rx.reset()
                        self.tx.start(frame,now)
                        pending=self.protocol.pending
                        self._trace('tx_context',frame_number=self.tx.frame_number,
                                    request_id=pending.request_id if pending else '',peer=self.protocol.peer_id)
                        if frame.kind.name=='ACK':
                            self.ros.loginfo('[ACK开始发送] %s address=%d',self.vehicle,frame.address)
                try:
                    symbol,finished=self.tx.step(now)
                    self.led.set_symbol(symbol if self.tx.busy or finished is not None else aux_symbol)
                    if finished is not None:
                        self.protocol.tx_done(finished,now)
                        self._active_frame=None;self.rx.reset()
                        self._publish_event("FRAME_SENT",detail=finished.kind.name)
                        if finished.kind.name=='ACK':
                            self.ros.loginfo('[ACK发送完成] %s address=%d',self.vehicle,finished.address)
                except RuntimeError as error:
                    failed=self._active_frame;self._active_frame=None
                    self.led.set_symbol("OFF");self.rx.reset()
                    self._next_tx_at=now+self.turnaround
                    if failed:self.protocol.tx_failed(failed,now,str(error))
            else:
                self.led.set_symbol(aux_symbol)
            self._flush()
            self._sync_ack_context()
            if (getattr(self,'_trace_last_command',None)!=self.led._last or
                    now-getattr(self,'_trace_command_at',-math.inf)>=1.):
                self._trace('light_command',mono=now,symbol=self.led._last,state=self.protocol.state,
                            peer=self.protocol.peer_id,auxiliary=auxiliary.command if auxiliary else None)
                self._trace_last_command=self.led._last;self._trace_command_at=now
            if now-self._last_status>=1:
                state={"ready":ready,"role":self.role,"node_id":self.node_id,"vehicle":self.vehicle,
                       "scene_auxiliary":self.scene_auxiliary,"ack_without_preamble":self.ack_without_preamble,
                       "ack_pulse":self.ack_pulse,
                       "controlled_receiver":self.controlled_receiver,"receiver_enabled":self.receiver_enabled,
                       "frame_format":self.frame_format,"ack_after_accept":self.ack_after_accept,
                       "compact_results":self.result_frames is not None,
                       "state":self.protocol.state,"peer_id":self.protocol.peer_id,
                       "tx_busy":self.tx.busy,"vision_ready":self.vision.ready,
                       "appearance_supported":self.led.capabilities,"rx_errors":self.rx.errors,
                       "rx_phase":self.rx.phase,"ack_sync":self.rx.ack_sync_status,
                       "rx_pending_sync":len(self.rx.candidates),"rx_last_error":self.rx.last_error,
                       "rx_last_error_detail":self.rx.last_error_detail,
                       "sync_candidates_seen":self.rx.sync_candidates_seen,"sync_rejections":self.rx.sync_rejections,
                       "frames_received":self.rx.frames_received,
                       "vision_mode":self.vision_mode,"vision_min_pixels":self.vision.min_pixels,
                       "vision_high_thresholds":getattr(self.vision,"high_thresholds",{}),
                       "vision_hue_centers":getattr(self.vision,"centers",{}),
                       "camera_fps":self._camera_fps,
                       "image_age":None if self._last_image_at is None else now-self._last_image_at,
                       "last_symbol":self._last_symbol,"last_received_frame":self._last_received_frame,
                       "exposure_expected_ev":self.expected_exposure_ev,"exposure_applied_ev":self.applied_exposure_ev,
                       "operation_wait_bound":self.operation_wait_bound}
                self.status.publish(self.String(data=json.dumps(state)))
                self._trace('state',**state)
                self._last_status=now

    def _shutdown(self):
        with self.lock:
            self.tx.abort()
            try:self.led.set_symbol("OFF",force=True)
            except self.ros.ROSException:pass

def run():
    import rospy
    rospy.init_node("optical_comm")
    try:
        node=OpticalCommNode()
    except (ValueError,KeyError,TypeError) as error:
        rospy.logfatal("Invalid optical communication configuration: %s",error)
        raise
    rospy.spin()
