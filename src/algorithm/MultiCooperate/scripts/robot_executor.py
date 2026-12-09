#!/usr/bin/env python3
"""Per-robot local planning, route execution and neighbor-only avoidance."""
import json
import math
import threading
from pathlib import Path
import yaml
import rospy
from geometry_msgs.msg import TwistStamped,PoseStamped
from nav_msgs.msg import Odometry,Path as RosPath
from std_msgs.msg import String,Int32
from std_srvs.srv import SetBool,SetBoolResponse
from visualization_msgs.msg import MarkerArray,Marker
from multi_cooperate.interfaces import load_scene
from multi_cooperate.execution.follower import RouteExecutor
from multi_cooperate.execution.hold import StandbyHold
from multi_cooperate.visualization.markers import plan_markers,PALETTE

def state(msg):
    p=msg.pose.pose.position;q=msg.pose.pose.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    v=msg.twist.twist.linear;c,s=math.cos(yaw),math.sin(yaw)
    return [p.x,p.y,p.z,yaw],[c*v.x-s*v.y,s*v.x+c*v.y]

class ExecutorNode:
    def __init__(self):
        self.scene=load_scene(rospy.get_param("~scene_file"));self.name=rospy.get_param("~robot")
        self.config=yaml.safe_load(Path(rospy.get_param("~execution_file")).read_text(encoding="utf-8"))
        self.names=[r["name"] for r in self.scene["robots"]]
        self.lock=threading.RLock();self.odom={};self.pending=None;self.executor=None
        self.standby=StandbyHold(self.scene,self.name,self.config) if rospy.get_param("~hold_before_task",False) else None
        self.current_round=None;self.arrived=False;self.found=False;self.stopped=False;self.terminal_hold=False;self.error=None
        self.found_regions=set();self.search_regions=set()
        self.communication_paused=False;self.command_generation=0
        self.last_time=None;self.last_status=0.0;self.track=RosPath();self.track.header.frame_id="world_ned"
        self.velocity=rospy.Publisher("control/reference_velocity",TwistStamped,queue_size=1)
        self.status=rospy.Publisher("mission/status",String,queue_size=1,latch=True)
        self.markers=rospy.Publisher("planning/markers",MarkerArray,queue_size=1,latch=True)
        self.actual=rospy.Publisher("planning/actual",RosPath,queue_size=1,latch=True)
        self.subs=[rospy.Subscriber("/"+name+"/odometry",Odometry,self.observe,callback_args=name,queue_size=1) for name in self.names]
        self.subs.append(rospy.Subscriber("mission/found_region",Int32,self.detect))
        self.subscribe_commands()
        self.restart_service=rospy.Service('~communication_hold',SetBool,self.communication_hold)
        self.timer=rospy.Timer(rospy.Duration(0.05),self.tick);rospy.on_shutdown(self.shutdown)

    def subscribe_commands(self):
        generation=self.command_generation
        self.decision_sub=rospy.Subscriber('mission/decision',String,lambda msg:self.decide(msg,generation))
        self.stop_sub=rospy.Subscriber(rospy.get_param('~stop_topic','/multi_cooperate/mission/stop'),
                                      String,lambda msg:self.stop(msg,generation))

    def communication_hold(self,request):
        with self.lock:
            if self.standby is None or self.current_round is not None or self.executor is not None or self.pending is not None:
                return SetBoolResponse(success=False,message='communication restart requires an executor that has not departed')
            if request.data:
                if not self.communication_paused:
                    self.communication_paused=True;self.command_generation+=1
                    self.decision_sub.unregister();self.stop_sub.unregister()
                # Keep the existing station-keeping controller alive; only
                # remove the pre-departure failure latch and block old STARTs.
                self.stopped=False;self.terminal_hold=False;self.error=None
            elif self.communication_paused:
                self.communication_paused=False
                self.subscribe_commands()  # Old task publishers have exited.
            return SetBoolResponse(success=True,message='communication held' if request.data else 'communication released')
    def observe(self,msg,name):
        with self.lock:
            self.odom[name]=msg
            if name==self.name:
                p=PoseStamped();p.header=msg.header;p.pose=msg.pose.pose
                if not self.track.poses or math.hypot(p.pose.position.x-self.track.poses[-1].pose.position.x,p.pose.position.y-self.track.poses[-1].pose.position.y)>.05:
                    self.track.poses.append(p);self.track.poses=self.track.poses[-4000:]
    def decide(self,msg,generation=None):
        with self.lock:
            if getattr(self,'communication_paused',False) or (generation is not None and generation!=self.command_generation):return
            d=json.loads(msg.data)
            if d.get("round_id")!=self.current_round:self.pending=d
    def detect(self,msg):
        with self.lock:
            if self.current_round is not None and not self.stopped and not self.arrived and msg.data in self.search_regions:
                if msg.data not in self.found_regions:
                    rospy.loginfo('[发现目标] 第%d轮，%s 进入目标区域R%02d；完成本轮路径后汇合汇报',self.current_round,self.name,msg.data)
                self.found_regions.add(msg.data);self.found=True
    def stop(self,msg,generation=None):
        with self.lock:
            if getattr(self,'communication_paused',False) or (generation is not None and generation!=self.command_generation):return
            if msg.data not in ("complete", "failed"):return
            # Completion is a coordinator decision, independent of local drift
            # between publishing arrival and receiving this terminal message.
            self.terminal_hold=msg.data=="complete"
            self.stopped=True
    def publish_velocity(self,v,pose,now):
        c,s=math.cos(pose[3]),math.sin(pose[3])
        out=TwistStamped();out.header.stamp=now;out.header.frame_id=self.name+"/base_link"
        out.twist.linear.x=c*v[0]+s*v[1];out.twist.linear.y=-s*v[0]+c*v[1]
        out.twist.linear.z=v[2];out.twist.angular.z=v[3];self.velocity.publish(out)
    def tick(self,event):
        with self.lock:
            now=rospy.Time.now();t=now.to_sec();own=self.odom.get(self.name)
            if own is None:return
            pose,velocity=state(own)
            fresh=lambda msg:msg.header.stamp.to_sec()>0 and -.02<=t-msg.header.stamp.to_sec()<=.3
            if any(name not in self.odom or not fresh(self.odom[name]) for name in self.names):
                self.invalidate_standby(now)
                self.publish_velocity([0,0,0,0],pose,now);self.last_time=t;return
            dt=.05 if self.last_time is None else t-self.last_time;self.last_time=t
            if dt<=0 or dt>.25:
                self.invalidate_standby(now)
                self.publish_velocity([0,0,0,0],pose,now);return
            try:
                if self.error and self.pending is None:
                    self.publish_velocity([0,0,0,0],pose,now);return
                if self.pending is not None and not self.stopped:
                    decision=self.pending;self.pending=None;self.current_round=decision["round_id"]
                    self.executor=RouteExecutor(self.scene,self.name,decision,pose,self.config)
                    self.search_regions={v['region_id'] for v in decision['visits']}
                    self.rendezvous_id=decision['rendezvous_id']
                    self.found_regions=set();self.found=False
                    self.error=None;self.arrived=False
                    self.motion_logged=False;self.return_logged=False
                    clear=Marker();clear.action=Marker.DELETEALL
                    self.markers.publish(MarkerArray(markers=[clear]))
                    self.markers.publish(plan_markers(self.executor.plan,self.scene["depth"],PALETTE[self.names.index(self.name)%4]))
                neighbors=[]
                for name,msg in self.odom.items():
                    if name!=self.name:
                        p,v=state(msg);neighbors.append(dict(name=name,position=p[:2],velocity=v))
                if self.executor is None:
                    if getattr(self,"standby",None) is not None and (not self.stopped or self.terminal_hold):
                        result=self.standby.update(pose,velocity,neighbors,dt)
                        self.publish_velocity(result["velocity"],pose,now)
                        if t-self.last_status>.2:self.publish_waiting(now,result["ready"])
                        return
                    self.invalidate_standby(now)
                    self.publish_velocity([0,0,0,0],pose,now);return
                if self.stopped and not self.terminal_hold:
                    # Stop on failure without advancing the route.
                    self.publish_velocity([0,0,0,0],pose,now);return
                result=self.executor.update(pose,velocity,neighbors,dt)
                self.arrived=result["arrived"]
                self.publish_velocity(result["velocity"],pose,now)
                if not self.stopped and not self.arrived and not self.motion_logged and math.hypot(*velocity)>.03:
                    rospy.loginfo('[开始移动] 第%d轮，%s 里程计已检测到平面移动',self.current_round,self.name)
                    self.motion_logged=True
                if self.arrived and not self.return_logged:
                    rospy.loginfo('[返回汇合点] 第%d轮，%s 已到G%02d；分配区域=%s；本机结果：%s；检出区域=%s',
                                  self.current_round,self.name,self.rendezvous_id,sorted(self.search_regions),
                                  '找到目标' if self.found else '未找到目标',sorted(self.found_regions))
                    self.return_logged=True
                if t-self.last_status>.2:
                    payload=dict(round_id=self.current_round,phase=result["phase"],arrived=result["arrived"])
                    if result["arrived"]:
                        payload["found"]=self.found;payload['found_regions']=sorted(self.found_regions)
                    self.status.publish(String(data=json.dumps(payload)))
                    self.track.header.stamp=now;self.actual.publish(self.track);self.last_status=t
            except (ValueError,KeyError,TypeError) as e:
                self.error=str(e);self.publish_velocity([0,0,0,0],pose,now)
                self.status.publish(String(data=json.dumps(dict(round_id=self.current_round,phase="error",arrived=False,error=self.error))))
                rospy.logerr_throttle(2,"%s execution error: %s",self.name,self.error)
    def publish_waiting(self,now,ready):
        self.status.publish(String(data=json.dumps(dict(round_id=None,phase="waiting_task",arrived=False,
                                                       ready=ready and not getattr(self,'communication_paused',False)))))
        self.last_status=now.to_sec()
    def invalidate_standby(self,now):
        if self.executor is None and getattr(self,"standby",None) is not None:
            self.standby.reset();self.publish_waiting(now,False)
    def shutdown(self):
        try:self.velocity.publish(TwistStamped())
        except rospy.ROSException:pass
if __name__=="__main__":
    rospy.init_node("robot_executor");node=ExecutorNode();rospy.spin()
