#!/usr/bin/env python3
"""Persistent, passive observer. No command/service publishers to robots."""
import json
import queue
import shutil
import threading
import time
import uuid
from collections import deque
from pathlib import Path

from multi_cooperate.diagnostics.timeline import (ROBOTS, ROWS, COLORS, image_name,
                                                 rows_for_event, trace_gaps, visible_rows)


class Recorder:
    def __init__(self):
        import rospy
        import rospkg
        from sensor_msgs.msg import Image, CompressedImage
        from std_msgs.msg import String
        from cv_bridge import CvBridge
        self.ros=rospy; self.cv=CvBridge()
        self.settings=rospy.get_param('/multi_cooperate/communication_diagnostics',{})
        self.enabled=self.settings.get('enabled',True)
        if not self.enabled: return
        root=Path(rospy.get_param('~output_dir')).expanduser()
        self.directory=root/(time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8])
        (self.directory/'frames').mkdir(parents=True)
        template=Path(rospkg.RosPack().get_path('multi_cooperate'))/'diagnostic_ui'/'report.html'
        shutil.copyfile(str(template),str(self.directory/'report.html'))
        self.file=(self.directory/'events.jsonl').open('w',encoding='utf-8',buffering=1)
        self.queue=queue.Queue(maxsize=int(self.settings.get('queue_size',20000)))
        self.lock=threading.Lock(); self.recent=deque(maxlen=30000)
        self.dropped=0;self.sequence_gaps=0;self.last_sequence={};self.failed=''
        self.written_dropped=0
        self.stopping=threading.Event()
        self.pub=rospy.Publisher('/multi_cooperate/communication_diagnostics/timeline',Image,queue_size=1,latch=True)
        self.state_pub=rospy.Publisher('/multi_cooperate/communication_diagnostics/state',String,queue_size=1,latch=True)
        self.String=String;self.subs=[]
        self.worker=threading.Thread(target=self._write,daemon=True);self.worker.start()
        for robot in ROBOTS:
            for topic in ('trace','trace_config'):
                self.subs.append(rospy.Subscriber('/'+robot+'/optical_comm/'+topic,String,
                    self._json,callback_args=(robot,None,None),queue_size=2000))
            for side in ('left','right'):
                self.subs.append(rospy.Subscriber('/'+robot+'/lights/'+side+'/cmd/applied',String,
                    self._json,callback_args=(robot,'applied',side),queue_size=200))
            for topic in ('pipeline/state','task_communication/state'):
                self.subs.append(rospy.Subscriber('/'+robot+'/'+topic,String,
                    self._json,callback_args=(robot,'application',None),queue_size=100))
            self.subs.append(rospy.Subscriber('/'+robot+'/optical_comm/trace_image/compressed',CompressedImage,
                self._image,callback_args=robot,queue_size=20,buff_size=2**24))
        self.subs.append(rospy.Subscriber('/multi_cooperate/restart/state',String,self._json,
                                        callback_args=('supervisor','session',None),queue_size=100))
        self._put(dict(kind='recording',stamp=rospy.Time.now().to_sec(),settings=self.settings,
                       output=str(self.directory),clock='ROS stamps; decoder windows mapped from source monotonic clock'))
        self.timer=rospy.Timer(rospy.Duration(1./max(.1,float(self.settings.get('live_hz',2)))),self._render)
        rospy.on_shutdown(self.close)
        rospy.loginfo('[通信诊断记录] %s；回放打开 report.html 并选择 events.jsonl',self.directory)

    def _put(self,event):
        try:self.queue.put_nowait(event)
        except queue.Full:self.dropped+=1

    def _json(self,message,args):
        robot,kind,side=args
        try:
            e=json.loads(message.data)
            if not isinstance(e,dict):return
            e['received_stamp']=self.ros.Time.now().to_sec()
            if kind in ('application','session'):
                e=dict(kind=kind,robot=robot,stamp=e['received_stamp'],stamp_source='collector_receipt',data=e)
            else:
                e['robot']=robot
                if kind:e['kind']=kind
                if side:e['side']=side
            if 'stamp' not in e:e['stamp']=e['received_stamp']
            self._put(e)
        except (ValueError,TypeError,KeyError) as error:
            self._put(dict(kind='record_error',stamp=self.ros.Time.now().to_sec(),error=str(error)))

    def _image(self,message,robot):
        self._put(dict(kind='image',robot=robot,stamp=message.header.stamp.to_sec(),
                       file='frames/'+image_name(robot,message.header.stamp.secs,message.header.stamp.nsecs),
                       _bytes=bytes(message.data)))

    def _write(self):
        try:
            while not self.stopping.is_set() or not self.queue.empty():
                try:e=self.queue.get(timeout=.2)
                except queue.Empty:continue
                image=e.pop('_bytes',None)
                if image is not None:(self.directory/e['file']).write_bytes(image)
                gap=trace_gaps(self.last_sequence,e)
                if gap:e['trace_gap_before']=gap;self.sequence_gaps+=gap
                if self.dropped!=self.written_dropped:
                    e['collector_dropped_total']=self.dropped;self.written_dropped=self.dropped
                e['rows']=rows_for_event(e)
                self.file.write(json.dumps(e,ensure_ascii=False,separators=(',',':'))+'\n')
                with self.lock:
                    self.recent.append(e)
            self.file.flush()
        except Exception as error:
            self.failed=str(error)
            self.ros.logerr('[通信诊断停止记录] %s',error)
        finally:self.file.close()

    def _render(self,_):
        import cv2
        import numpy as np
        end=self.ros.Time.now().to_sec();start=end-float(self.settings.get('live_seconds',20.))
        with self.lock:events=list(self.recent)
        events.sort(key=lambda e:e['stamp'])
        blocks=visible_rows(events,start,end)
        width=1400;left=235;top=85;step=27
        canvas=np.full((top+len(ROWS)*step+55,width,3),(30,23,18),dtype=np.uint8)
        def text(s,x,y,color=(220,225,235),scale=.43):
            cv2.putText(canvas,s,(x,y),cv2.FONT_HERSHEY_SIMPLEX,scale,color,1,cv2.LINE_AA)
        text('COMMUNICATION TRACE | Planned / Applied lights / Camera decisions / Decoder',15,25,scale=.65)
        text('BLUE=0  GREEN=1  gray=OFF  orange=UNKNOWN  purple=PAUSED  red=reject  blank=NO DATA',15,49)
        text('Live last %.0fs | source clocks retained | queue loss=%d trace gaps=%d'%(end-start,self.dropped,self.sequence_gaps),15,70)
        for i,name in enumerate(ROWS):
            y=top+i*step;text(name,10,y+18)
            cv2.line(canvas,(left,y+step-2),(width-10,y+step-2),(55,48,42),1)
        def x(t):return int(left+(t-start)/(end-start)*(width-left-10))
        for b in blocks:
            if b['row'] not in ROWS:continue
            y=top+ROWS.index(b['row'])*step
            color=COLORS.get(b['value'],'#748ca6').lstrip('#');rgb=tuple(int(color[i:i+2],16) for i in (0,2,4))
            a=max(left,x(b['start']));z=min(width-10,x(b['end']))
            if z>a:cv2.rectangle(canvas,(a,y+3),(z,y+step-5),rgb[::-1],-1)
        text('Open report.html + events.jsonl for zoom, exact samples, errors and paired RAW/MASK images.',15,canvas.shape[0]-22)
        if self.failed:text('RECORDING FAILED: '+self.failed[:100],15,canvas.shape[0]-3,(90,90,255))
        msg=self.cv.cv2_to_imgmsg(canvas,encoding='bgr8');msg.header.stamp=self.ros.Time.now();self.pub.publish(msg)
        self.state_pub.publish(self.String(data=json.dumps(dict(directory=str(self.directory),
            dropped=self.dropped,trace_gaps=self.sequence_gaps,error=self.failed,queued=self.queue.qsize()))))

    def close(self):
        self.timer.shutdown()
        for subscriber in self.subs:subscriber.unregister()
        self.stopping.set();self.worker.join(timeout=5.)
        if self.worker.is_alive():self.ros.logwarn('Diagnostic recorder still draining; trailing data may be incomplete')


if __name__=='__main__':
    import rospy
    rospy.init_node('communication_diagnostics')
    recorder=Recorder()
    rospy.spin()
