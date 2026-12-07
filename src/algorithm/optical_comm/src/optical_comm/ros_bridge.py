"""ROS-only boundary. The receiver subscribes exclusively to its own camera."""
import json
import math
import threading
import uuid
from dataclasses import asdict
from .codecs import make_codec
from .protocol.frame import FrameCodec
from .protocol.state_machine import Protocol
from .runtime_config import derive_protocol_config,frame_durations
from .physical.link import Timing,Transmitter,Receiver
from .vision import make_classifier
from .drivers.clock import MonotonicClock
from .drivers.stonefish_led import LedDriver
from .auxiliary import AuxiliaryLights
from .vision.presence import ColorPresence
from .vision.lamp_roi import StartLampROI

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
        self.require_exposure_lock=rospy.get_param('~require_exposure_lock',False)
        if type(self.require_exposure_lock) is not bool:raise ValueError('require_exposure_lock must be boolean')
        self.exposure_locked=False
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
        self.tx=Transmitter(self.codec,self.frames,self.timing,ack_without_preamble=self.ack_without_preamble)
        self.rx=Receiver(self.codec,self.frames,self.timing)
        protocol_cfg=derive_protocol_config(self.codec,self.frames,self.timing,self.turnaround,cfg,self.ack_after_accept,self.ack_without_preamble)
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
        self.start_roi=(StartLampROI(self.presence.min_pixels)
                        if self.scene_auxiliary and self.role=='follower' else None)
        self._last_aux_detail={}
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
        self.image_sub=rospy.Subscriber("/"+self.vehicle+"/rgb/image_color",Image,self._image,queue_size=1,buff_size=2**22)
        self.exposure_sub=rospy.Subscriber("/"+self.vehicle+"/rgb/exposure_compensation_ev",Float64,self._exposure,queue_size=1)
        self.exposure_lock_sub=(rospy.Subscriber('/'+self.vehicle+'/rgb/exposure_locked',Bool,self._exposure_locked,queue_size=1)
                                if self.require_exposure_lock else None)
        self.request_sub=rospy.Subscriber("~request",CommRequest,self._request,queue_size=20)
        self.receive_enable_sub=(rospy.Subscriber("~receive_enabled",Bool,self._receive_enabled,queue_size=1)
                                 if self.controlled_receiver else None)
        self.timer=rospy.Timer(rospy.Duration(1/hz),self._tick)
        rospy.on_shutdown(self._shutdown)
        rospy.loginfo("Optical %s id=%d T=%.3fs preamble=%d guard=%d ACK timeout=%.2fs READ timeout=%.2fs",
                      self.role,self.node_id,self.timing.period,self.timing.preamble_pairs,self.timing.guard_symbols,
                      protocol_cfg.ack_timeout,protocol_cfg.read_timeout)
        if self.require_exposure_lock:rospy.loginfo('[等待曝光锁定] %s 相机确认后才采集背景并允许通信',self.vehicle)
        elif self.expected_exposure_ev is not None:
            rospy.loginfo('[曝光模式] %s 不要求曝光锁定，EV=%s',self.vehicle,self.expected_exposure_ev)

    @property
    def ready(self):
        exposure_ready=(self.expected_exposure_ev is None or
                        self.applied_exposure_ev is not None and
                        abs(self.applied_exposure_ev-self.expected_exposure_ev)<1e-5)
        camera_ready=(not getattr(self,'scene_auxiliary',False) or
                      self._last_image_at is not None and self.clock.now()-self._last_image_at<.5)
        lock_ready=not getattr(self,'require_exposure_lock',False) or getattr(self,'exposure_locked',False)
        return (lock_ready and camera_ready and getattr(self,"receiver_enabled",True) and exposure_ready and self.led.ready
                and self.vision.ready and self.clock.now()>=self._settle_until)

    def _aux_request(self,message):
        with self.lock:
            try:
                value=json.loads(message.data)
                if not isinstance(value,dict):raise ValueError('auxiliary request must be an object')
                if value.get('mode') in ('pulse','sync') and self.role!='leader':raise ValueError('only leader broadcasts signals')
                self.aux.accept(value,self.clock.now(),not_before=self._next_tx_at)
            except (ValueError,KeyError,TypeError) as error:self.ros.logwarn_throttle(5,'Invalid auxiliary light request: %s',error)

    def _aux_output(self,now,symbol):
        auxiliary=getattr(self,'aux',None)
        if auxiliary:
            key=auxiliary.output(now,symbol)
            if key is not None:
                self._publish_event('AUXILIARY_SENT',request_id=key,detail='pulse')
                self.ros.loginfo('[START广播发送完成] %s key=%s',self.vehicle,key)

    def _aux_image(self,message,observation):
        # Share foreground pixels, not the dominant-symbol decision. Background
        # surfaces must not become extra lamps in auxiliary mode.
        roi=getattr(self,'start_roi',None)
        use_roi=roi is not None and self.aux.command.get('purpose')=='start'
        counts=roi.counts(self.vision.symbol_image) if use_roi else self.vision.pixel_counts
        colors=self.presence.classify(counts)
        self._last_aux_detail=dict(source='task_lamp_roi' if use_roi else 'full_frame',counts=counts,
                                   full_counts=self.vision.pixel_counts,
                                   roi_ready=roi.ready if use_roi else None,
                                   roi_support_pixels=roi.support_pixels if use_roi else None)
        self.aux_observations.publish(self.String(data=json.dumps(dict(colors=colors,
            image_stamp=message.header.stamp.to_sec(),**self._last_aux_detail))))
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
                if getattr(self,'start_roi',None):self.start_roi.reset()

    def _exposure_locked(self,message):
        with self.lock:
            value=bool(message.data)
            if value!=self.exposure_locked:
                self.exposure_locked=value
                self.vision.reset_background()
                if getattr(self,'start_roi',None):self.start_roi.reset()

    def _publish_event(self,kind,request_id="",peer=0,bits="",detail=""):
        msg=self.EventMessage()
        msg.header.stamp=self.ros.Time.now()
        msg.kind=kind;msg.node_id=self.node_id;msg.peer_id=peer
        msg.request_id=request_id;msg.bits=bits;msg.detail=detail
        self.events.publish(msg)

    def _sync_ack_context(self):
        if not getattr(self,'ack_without_preamble',False):return
        pending=self.protocol.pending
        peer=pending.frame.address if pending and pending.frame.kind.name=='WRITE' and pending.deadline is not None else None
        self.rx.set_ack_context(peer)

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
                now=self.clock.now()
                if operation in ("ACCEPT_WRITE","ACCEPT_SILENT"):
                    if message.bits:raise ValueError("ACCEPT operations must not carry data")
                    self.protocol.accept_write(request_id,now,ack=operation=="ACCEPT_WRITE")
                    if operation=="ACCEPT_SILENT":
                        self._publish_event("WRITE_ACCEPTED_SILENT",request_id,peer=self.protocol.leader_id)
                elif operation=="SEND":
                    self.protocol.submit_unconfirmed(message.peer_id,message.bits,request_id,now)
                elif operation=="PROVIDE":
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
                if stamp<=0 or not -.02<=self.ros.Time.now().to_sec()-stamp<=.25:return
                if self._last_camera_stamp is not None and stamp<=self._last_camera_stamp:return
                self._last_camera_stamp=stamp
            self._last_image_at=now;self._image_count+=1
            if getattr(self,'require_exposure_lock',False) and not self.exposure_locked:
                self._publish_debug(message,image,now,'EXPOSURE WARMUP (not locked)')
                return
            elapsed=now-self._image_window_start
            if elapsed>=1.0:
                self._camera_fps=self._image_count/elapsed
                self._image_count=0;self._image_window_start=now
            auxiliary=getattr(self,'aux',None)
            monitor=auxiliary and auxiliary.monitoring(now)
            receiving=getattr(self,"receiver_enabled",True)
            if not receiving and not (monitor and self.vision.ready):
                self._publish_debug(message,image,now,"RX_DISABLED")
                return
            if now<self._settle_until or self.tx.busy or auxiliary and auxiliary.pulse_active(now):
                self._publish_debug(message,image,now,"TX (RX paused)" if self.tx.busy else "SETTLING")
                return
            try:
                observation=self.vision.classify(image)
                self._last_symbol=observation.symbol
                roi=getattr(self,'start_roi',None)
                if roi is not None:
                    if not self.vision.ready:roi.reset()
                    else:roi.observe(self.vision.symbol_image,now)
            except ValueError as error:
                self.ros.logwarn_throttle(5,"Optical image rejected: "+str(error));return
            label="BACKGROUND" if not self.vision.ready else observation.symbol+" -> "+("OFF" if observation.symbol=="UNKNOWN" else observation.symbol)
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
                if getattr(self,'start_roi',None) is not None and frame.kind.name=='WRITE' and frame.address==self.node_id:
                    if self.start_roi.lock(now):
                        self.ros.loginfo('[START灯区锁定] %s 蓝绿切换像素=%d',self.vehicle,self.start_roi.support_pixels)
                    else:
                        self.ros.logwarn('[START灯区未锁定] %s 没有足够的蓝绿切换像素，禁止用整图杂色代替START',self.vehicle)
                self._last_received_frame={"kind":frame.kind.name,"address":frame.address,"payload_bits":len(frame.bits)}
                self._next_tx_at=max(self._next_tx_at,now+self.turnaround)
                self.protocol.receive(frame,now)
                self._flush()

    def _publish_debug(self,message,image,now,label,observation=None,detector=None):
        if self.vision_mode!="hue" or now-self._last_debug<.2 or not self.debug_images.get_num_connections():return
        import cv2
        import numpy as np
        detector=detector or self.vision
        mask=detector.debug_image if observation is not None else None
        canvas=np.zeros_like(image) if mask is None else mask.copy()
        counts=detector.pixel_counts if observation is not None else {}
        diagnostics=getattr(detector,'diagnostics',{}) if observation is not None else {}
        lines=[label," ".join("%s:%d"%(k,v) for k,v in counts.items())+" min:%d"%self.vision.min_pixels,
               'REASON=%s peak=%.2f need=%.2f'%(diagnostics.get('reason','paused'),
                   diagnostics.get('dominant_fraction',0.),diagnostics.get('dominance_threshold',0.)),
               'GRAY=hue filtered:%d (not UNKNOWN); BLACK=not selected'%diagnostics.get('rejected_hue_pixels',0)]
        if getattr(self,'require_exposure_lock',False):
            lines.append('EXPOSURE=%s EV=%s'%('LOCKED' if self.exposure_locked else 'WARMUP',self.applied_exposure_ev))
        else:
            lines.append('EXPOSURE_LOCK=NOT_REQUESTED EV=%s'%getattr(self,'applied_exposure_ev',None))
        roi=getattr(self,'start_roi',None)
        if observation is not None and roi is not None and self.aux.command.get('purpose')=='start':
            selected=roi.counts(detector.symbol_image)
            lines.append('START ROI ready=%s BLUE:%d GREEN:%d'%(roi.ready,selected['BLUE'],selected['GREEN']))
            if roi.ready and roi.mask.shape==canvas.shape[:2]:
                contours,_=cv2.findContours(roi.mask.astype(np.uint8),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(canvas,contours,-1,(255,255,255),1)
        # Keep diagnostics outside the sensor image so small lamp/reflection
        # pixels near the top remain visible at their original coordinates.
        header=np.zeros((len(lines)*22+10,canvas.shape[1],3),dtype=np.uint8)
        for i,line in enumerate(lines):
            cv2.putText(header,line,(8,20+i*22),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,255,255),1,cv2.LINE_AA)
        canvas=np.concatenate((header,canvas),axis=0)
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
                        if frame.kind.name=='ACK':
                            self.ros.loginfo('[ACK开始发送] %s address=%d',self.vehicle,frame.address)
                try:
                    symbol,finished=self.tx.step(now)
                    self.led.set_symbol(symbol if self.tx.busy or finished is not None else aux_symbol)
                    if not self.tx.busy and finished is None:self._aux_output(now,aux_symbol)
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
                self._aux_output(now,aux_symbol)
            self._flush()
            self._sync_ack_context()
            if now-self._last_status>=1:
                state={"ready":ready,"role":self.role,"node_id":self.node_id,"vehicle":self.vehicle,
                       "scene_auxiliary":self.scene_auxiliary,"ack_without_preamble":self.ack_without_preamble,
                       "auxiliary_detection":getattr(self,'_last_aux_detail',{}),
                       "vision_diagnostics":getattr(self.vision,'diagnostics',{}),
                       "exposure_lock_required":getattr(self,'require_exposure_lock',False),
                       "exposure_locked":getattr(self,'exposure_locked',False),
                       "controlled_receiver":self.controlled_receiver,"receiver_enabled":self.receiver_enabled,
                       "frame_format":self.frame_format,"ack_after_accept":self.ack_after_accept,
                       "state":self.protocol.state,"peer_id":self.protocol.peer_id,
                       "tx_busy":self.tx.busy,"vision_ready":self.vision.ready,
                       "appearance_supported":self.led.capabilities,"rx_errors":self.rx.errors,
                       "rx_phase":self.rx.phase,"ack_sync":self.rx.ack_sync_status,
                       "rx_pending_sync":len(self.rx.candidates),"rx_last_error":self.rx.last_error,
                       "rx_last_error_detail":self.rx.last_error_detail,
                       "sync_candidates_seen":self.rx.sync_candidates_seen,"sync_rejections":self.rx.sync_rejections,
                       "sync_last_rejection":self.rx.last_sync_rejection,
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
