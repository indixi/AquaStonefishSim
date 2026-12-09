#!/usr/bin/env python3
"""Per-robot optical/task/execution adapter; only leader loads allocation."""
import json
import math
import threading
import time
from pathlib import Path
import yaml
import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import String,Bool
from visualization_msgs.msg import MarkerArray
from optical_comm.msg import CommRequest,CommEvent
from multi_cooperate.interfaces import load_scene,plan_robot
from multi_cooperate.task_encoding.catalog import validate_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from multi_cooperate.communication.pipeline import PipelineEndpoint,LeaderPipeline,encode_start
from multi_cooperate.scenario_helpers.signals import ScenarioSignals
from multi_cooperate.visualization.markers import plan_markers,PALETTE


class PipelineNode:
    def __init__(self):
        self.lock=threading.RLock();self.name=rospy.get_param('~robot')
        self.scene=load_scene(rospy.get_param('~scene_file'))
        catalog=json.loads(Path(rospy.get_param('~catalog_file')).read_text(encoding='utf-8'))
        validate_catalog(catalog,self.scene)
        self.codec=TaskCodec(catalog,self.scene,self.name);self.identity=catalog['addresses'][self.name]
        self.signals=None
        if rospy.get_param('~scene_auxiliary',False):
            self.signals=ScenarioSignals(self.identity,rospy.get_param('~signals',{}))
        self.last_aux_stamp=None
        self.aux_requests=rospy.Publisher('optical_comm/auxiliary/request',String,queue_size=1)
        self.output=Path(rospy.get_param('~output_dir'))/self.name;self.output.mkdir(parents=True,exist_ok=True)
        self.requests=rospy.Publisher('optical_comm/request',CommRequest,queue_size=20)
        self.gate=rospy.Publisher('optical_comm/receive_enabled',Bool,queue_size=1,latch=True)
        self.decisions=rospy.Publisher('mission/decision',String,queue_size=1,latch=True)
        self.stops=rospy.Publisher('mission/stop',String,queue_size=1,latch=True)
        self.status=rospy.Publisher('pipeline/state',String,queue_size=1,latch=True)
        self.markers=rospy.Publisher('planning/markers',MarkerArray,queue_size=1,latch=True)
        self.endpoint=PipelineEndpoint(self.codec,self.prepare);self.leader=None
        self.timeout=float(rospy.get_param('~round_timeout',900.))
        self.startup_timeout=float(rospy.get_param('~startup_timeout',120.))
        if any(not math.isfinite(v) or v<=0 for v in (self.timeout,self.startup_timeout)):
            raise ValueError('timeouts must be finite and positive')
        if self.identity==1:
            mission=yaml.safe_load(Path(rospy.get_param('~mission_file')).read_text(encoding='utf-8'))
            self.leader=LeaderPipeline(self.scene,mission,self.codec,self.endpoint,self.timeout,auxiliary_start=self.signals is not None)
        self.execution={};self.execution_at=None;self.optical={};self.optical_at=None
        self.odom={};self.created=time.monotonic();self.last_task_at=None
        self.all_docked_since=None;self.last_publish=0.;self.last_phase=None;self.last_gate=None
        self.awaiting_silent=None;self.silent_deadline=None;self.request_deadline=None;self.current_request=None
        self.error='';self.finished_at=None
        self.subs=[rospy.Subscriber('mission/status',String,self.on_execution,queue_size=1),
                   rospy.Subscriber('optical_comm/state',String,self.on_optical,queue_size=1),
                   rospy.Subscriber('optical_comm/event',CommEvent,self.on_event,queue_size=50)]
        if self.signals:self.subs.append(rospy.Subscriber('optical_comm/auxiliary/observation',String,self.on_auxiliary,queue_size=1))
        names=[r['name'] for r in self.scene['robots']] if self.leader else [self.name]
        self.subs.extend(rospy.Subscriber('/'+n+'/odometry',Odometry,self.on_odometry,callback_args=n,queue_size=1) for n in names)
        self.gate.publish(Bool(data=False));self.last_gate=False
        self.timer=rospy.Timer(rospy.Duration(.1),self.tick)

    def prepare(self,decision):
        if self.endpoint.plan is not None:
            (self.output/'cached_plan.json').write_text(json.dumps(dict(
                scene_id=self.scene['scene_id'],robot=self.name,rounds=self.endpoint.plan),indent=2),encoding='utf-8')
        start_pose=None
        if self.endpoint.docked_rendezvous_id is not None:
            start_pose=next(d['poses'][self.name] for d in self.scene['rendezvous']
                            if d['id']==self.endpoint.docked_rendezvous_id)
        plan=plan_robot(self.scene,self.name,decision,start_pose=start_pose)
        (self.output/('round_%d_plan.json'%decision['round_id'])).write_text(json.dumps(plan,indent=2),encoding='utf-8')
        self.markers.publish(plan_markers(plan,self.scene['depth'],PALETTE[(self.identity-1)%len(PALETTE)]))
        rospy.logdebug('%s prepared round %d; waiting for optical START',self.name,decision['round_id'])

    def on_odometry(self,msg,name):
        with self.lock:self.odom[name]=msg

    def on_execution(self,msg):
        with self.lock:
            try:
                value=json.loads(msg.data)
                if not isinstance(value,dict):raise ValueError('execution status must be an object')
                self.execution=value;self.execution_at=time.monotonic()
                if value.get('phase')=='error':self.fail('local executor: '+str(value.get('error')));return
                if value.get('round_id')==self.endpoint.round_id:
                    self.endpoint.observe_execution(value['round_id'],value.get('arrived') is True,value.get('found') is True,
                                                    found_regions=value.get('found_regions',[]))
            except (ValueError,KeyError,TypeError) as error:self.fail('execution status: '+str(error))

    def on_optical(self,msg):
        with self.lock:
            try:
                value=json.loads(msg.data)
                if (value.get('node_id')!=self.identity or value.get('vehicle')!=self.name or
                        value.get('frame_format')!='whole_task' or not value.get('ack_after_accept') or
                        not value.get('controlled_receiver')):
                    raise ValueError('pipeline requires own controlled whole_task optical endpoint')
                if self.signals and (not value.get('scene_auxiliary') or not value.get('ack_without_preamble')):
                    raise ValueError('scene helper requires matching auxiliary and ACK settings on every robot')
                bound=value.get('operation_wait_bound')
                if type(bound) not in (int,float) or not math.isfinite(bound) or bound<=0:raise ValueError('invalid optical wait bound')
                self.optical=value;self.optical_at=time.monotonic()
            except (ValueError,KeyError,TypeError) as error:self.fail(str(error))

    def execution_fresh(self,now):return self.execution_at is not None and now-self.execution_at<.6

    def on_auxiliary(self,msg):
        with self.lock:
            try:
                value=json.loads(msg.data);now=time.monotonic();stamp=value['image_stamp']
                if not math.isfinite(stamp) or stamp<=0 or not -.02<=rospy.Time.now().to_sec()-stamp<=.25:return
                if self.last_aux_stamp is not None and stamp<=self.last_aux_stamp:return
                self.last_aux_stamp=stamp
                self.signals.observe(value['colors'],now)
                self.consume_signals(now)
            except (ValueError,KeyError,TypeError) as error:
                rospy.logwarn_throttle(5,'Invalid local auxiliary observation: %s',error)

    def consume_signals(self,now):
        for event in self.signals.drain_events():
            if event=='START':
                self.endpoint.receive(encode_start(self.endpoint.round_id))
                rospy.loginfo('[识别到广播START] %s 第%d轮，立即出发并短亮身份灯',self.name,self.endpoint.round_id)
            elif event=='START_CONFIRMED' and self.leader and self.leader.pending:
                self.leader.on_event('START_OBSERVED',self.leader.pending['request_id'],0,now=now)
                rospy.loginfo('[出发响应已识别] leader 已快速识别一蓝一绿，开始自身探索')
            elif event=='START_TIMEOUT':self.fail('未在观察窗口内识别到两台出发响应；不自动重发START')
            elif event=='RENDEZVOUS_TIMEOUT':self.fail('同步提示后到位灯未熄灭，停止发起数据通信')
            elif event=='BEACONS_OFF':rospy.loginfo('[到位灯已熄灭] leader 开始结果请求通信')
            elif event=='RENDEZVOUS_READY':rospy.loginfo('[光学汇合确认] leader 已识别两台到位灯，准备请求搜索结果')
            elif event=='SYNC_SEEN':rospy.loginfo('[识别到同步头] %s 熄灭到位灯，进入结果通信',self.name)
        self.flush_actions()

    def send_local(self,operation,token,bits=''):
        self.requests.publish(CommRequest(operation=operation,peer_id=1,bits=bits,request_id=token))

    def on_event(self,msg):
        with self.lock:
            if msg.node_id!=self.identity:return
            now=time.monotonic()
            try:
                if self.leader:
                    pending=self.leader.pending
                    dispatch_phase=self.leader.phase
                    task_ack=(dispatch_phase in ('distributing','continuing') and pending is not None and
                              msg.kind=='WRITE_CONFIRMED' and msg.request_id==pending['request_id'] and msg.peer_id==pending['peer_id'])
                    previous_results=dict(self.leader.results)
                    report_round=self.leader.round_id
                    self.leader.on_event(msg.kind,msg.request_id,msg.peer_id,msg.bits,msg.detail,now)
                    if task_ack:
                        if dispatch_phase=='distributing':
                            rospy.loginfo('[完整计划已确认] follower_%d 已缓存全部%d轮任务',msg.peer_id-1,len(self.leader.rounds))
                        else:
                            rospy.loginfo('[轮次启用已确认] follower_%d 已从本机缓存准备第%d轮',msg.peer_id-1,self.leader.round_id)
                    for name,found in self.leader.results.items():
                        if name not in previous_results:
                            rospy.loginfo('[收到搜索汇报] 第%d轮，%s：%s；检出区域=%s',report_round,name,
                                          '找到目标' if found else '未找到目标',self.leader.result_regions.get(name,[]))
                elif msg.peer_id==1:
                    if msg.kind=='DATA_RECEIVED':
                        previous=self.endpoint.round_id
                        acknowledge=self.endpoint.receive(msg.bits)
                        if self.endpoint.round_id!=previous:self.last_task_at=now
                        if msg.bits.startswith('01') and previous==0:
                            rospy.loginfo('[完整计划已缓存] %s 共%d轮；等待START',self.name,len(self.endpoint.plan))
                        if acknowledge:
                            self.send_local(CommRequest.ACCEPT_WRITE,msg.request_id)
                            rospy.loginfo('[申请发送ACK] %s round=%d token=%s local_accept_ms=%.1f new_round=%s',
                                          self.name,self.endpoint.round_id,msg.request_id,(time.monotonic()-now)*1000,
                                          self.endpoint.round_id!=previous)
                        else:
                            # Wait for this *local* delivery event before moving
                            # and disabling receive; there is no optical ACK.
                            self.awaiting_silent=msg.request_id;self.silent_deadline=now+5.
                            self.send_local(CommRequest.ACCEPT_SILENT,msg.request_id)
                    elif msg.kind=='WRITE_ACCEPTED_SILENT' and msg.request_id==self.awaiting_silent:
                        self.awaiting_silent=None;self.silent_deadline=None
                    elif msg.kind=='DATA_REQUEST':
                        fresh=self.execution_fresh(now) and self.docked_geometry([self.name])
                        bits=self.endpoint.result_bits(fresh)
                        if bits is not None:self.send_local(CommRequest.PROVIDE,msg.request_id,bits)
                        rospy.logdebug('%s replying round=%d ready=%s found=%s',self.name,self.endpoint.round_id,
                                      self.endpoint.phase=='docked' and fresh,self.endpoint.found if fresh and self.endpoint.phase=='docked' else False)
                self.flush_actions()
            except (ValueError,KeyError,TypeError,OSError) as error:
                self.error=str(error);rospy.logwarn('%s rejected optical application message: %s',self.name,error)

    def flush_actions(self):
        if self.awaiting_silent:return
        for action in self.endpoint.drain_actions():
            if action['kind']=='execute':
                self.decisions.publish(String(data=json.dumps(action['decision'])))
                decision=action['decision']
                rospy.loginfo('[出发指令已交付] 第%d轮，%s 区域/模式=%s，目的汇合点=G%02d；开始本机路径执行',
                              decision['round_id'],self.name,[(v['region_id'],v['mode']) for v in decision['visits']],decision['rendezvous_id'])
            else:self.stops.publish(String(data='failed' if action['failed'] else 'complete'))

    def docked_geometry(self,names):
        # Neighbor odometry is only a simulation stand-in for observing docking
        # geometry. Never subscribe to another robot's found/task status.
        if self.endpoint.docked_rendezvous_id is None:
            poses={r['name']:r['pose'] for r in self.scene['robots']}
        else:
            dock_id=self.endpoint.docked_rendezvous_id
            poses=next(d['poses'] for d in self.scene['rendezvous'] if d['id']==dock_id)
        stamp=rospy.Time.now().to_sec()
        for name in names:
            msg=self.odom.get(name)
            if msg is None or msg.header.stamp.to_sec()<=0 or not -.02<=stamp-msg.header.stamp.to_sec()<=.3:return False
            p=msg.pose.pose.position;q=msg.pose.pose.orientation;v=msg.twist.twist
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));target=poses[name]
            angle=math.atan2(math.sin(yaw-target[3]),math.cos(yaw-target[3]))
            if (math.hypot(p.x-target[0],p.y-target[1])>.15 or abs(p.z-target[2])>.12 or abs(angle)>.12 or
                    math.hypot(v.linear.x,v.linear.y)>.06 or abs(v.linear.z)>.04 or abs(v.angular.z)>.08):return False
        return True

    def fail(self,reason):
        self.error=str(reason)
        if self.leader:self.leader.fail(reason)
        elif self.endpoint.phase not in ('complete','failed'):
            self.endpoint.phase='failed';self.endpoint.actions.append(dict(kind='stop',failed=True))
        self.awaiting_silent=None;self.flush_actions()

    def tick(self,event):
        with self.lock:
            now=time.monotonic();fresh=self.execution_fresh(now)
            if self.signals:
                self.signals.update(self.endpoint.round_id,self.endpoint.phase,
                                    fresh and self.docked_geometry([self.name]),now)
                self.signals.tick(now);self.consume_signals(now)
            stationary=fresh and (self.execution.get('ready') is True or self.execution.get('arrived') is True)
            # A received START has already changed endpoint.phase, but its
            # silent local acceptance must be consumed before disabling RX.
            receiving=bool(stationary and self.docked_geometry([self.name]) and
                           (self.awaiting_silent or self.endpoint.phase in ('waiting_task','armed','docked','complete')))
            if receiving!=self.last_gate:self.gate.publish(Bool(data=receiving));self.last_gate=receiving
            link_ready=self.optical_at is not None and now-self.optical_at<3 and self.optical.get('ready') is True
            if self.awaiting_silent and now>=self.silent_deadline:self.fail('local silent acceptance timeout')
            # The second follower waits through the first full plan and ACK.
            # Use the advertised bounded operation time (including retries),
            # rather than assuming both full plans fit the old single-round timer.
            startup_bound=max(self.startup_timeout,2*(self.optical.get('operation_wait_bound',0.)+5.))
            if self.endpoint.round_id==0 and now-self.created>startup_bound:self.fail('pipeline startup timeout')
            if not self.leader and self.last_task_at is not None and now-self.last_task_at>self.timeout:
                if self.endpoint.phase not in ('complete','failed'):self.fail('local round timeout: missing START, return or next decision')
            if self.leader:
                geometry=self.docked_geometry([r['name'] for r in self.scene['robots']])
                if not geometry:self.all_docked_since=None
                elif self.all_docked_since is None:self.all_docked_since=now
                can_communicate=link_ready and self.all_docked_since is not None and now-self.all_docked_since>=2.
                if self.signals and self.leader.phase in ('exploring','reporting','waiting_report'):
                    can_communicate=link_ready and fresh and self.docked_geometry([self.name]) and self.signals.report_ready
                self.leader.tick(now,can_communicate,fresh)
                pending=self.leader.pending
                if pending and pending['request_id']==self.current_request and self.request_deadline is not None and now>=self.request_deadline:
                    self.leader.fail('optical operation watchdog expired')
                for request in self.leader.drain_requests():
                    if request['operation']=='SIGNAL_START':
                        self.signals.begin_start(now)
                        self.current_request=None;self.request_deadline=None
                        rospy.loginfo('[广播START] leader 灭→绿→灭；短窗口观察两台身份灯')
                        continue
                    operation={'WRITE':CommRequest.WRITE,'READ':CommRequest.READ,'SEND':CommRequest.SEND}[request['operation']]
                    self.requests.publish(CommRequest(operation=operation,peer_id=request['peer_id'],bits=request['bits'],request_id=request['request_id']))
                    self.current_request=request['request_id'];self.request_deadline=now+self.optical.get('operation_wait_bound',120.)+5.
                    rospy.logdebug('leader round %d %s peer=%d payload=%d bits',self.leader.round_id,request['operation'],request['peer_id'],len(request['bits']))
            self.flush_actions()
            if self.signals:
                self.aux_requests.publish(String(data=json.dumps(self.signals.command(now))))
            phase=self.leader.phase if self.leader else self.endpoint.phase
            if phase!=self.last_phase:
                rospy.logdebug('%s pipeline phase=%s round=%d',self.name,phase,self.leader.round_id if self.leader else self.endpoint.round_id)
                if self.leader and phase=='distributing':
                    rospy.loginfo('[开始完整计划下发] 共%d轮，首次依次发送两艇全部计划；各艇载荷bit=%s',
                                  len(self.leader.rounds),{n:len(b) for n,b in self.leader.session.tasks.items() if n!='leader'})
                elif self.leader and phase=='continuing':
                    rospy.loginfo('[启用缓存轮次] 第%d轮，仅发送7bit轮号控制载荷，不重发区域列表',self.leader.round_id)
                if self.leader and phase=='starting':
                    rospy.loginfo('[本轮准备完成] 第%d轮，两台 follower 已确认就绪，开始发送 START',self.leader.round_id)
                elif self.leader and phase=='exploring':
                    rospy.loginfo('[开始本轮探索] 第%d轮，等待三台搜索和返回',self.leader.round_id)
                if phase=='failed':rospy.logerr('[流程失败] %s：%s',self.name,self.leader.error if self.leader else self.error)
                elif phase=='complete' and self.leader:
                    remaining=self.leader.rounds[self.leader.round_index+1:]
                    rospy.loginfo('[流程完成] %s；执行%d/%d轮；未执行后续区域=%s；各轮结果：%s',
                                  '找到目标' if self.leader.found else '未找到目标',len(self.leader.history),len(self.leader.rounds),
                                  [v['region_id'] for r in remaining for visits in r['assignments'].values() for v in visits],
                                  json.dumps(self.leader.history))
                self.last_phase=phase
            if phase in ('complete','failed') and self.finished_at is None:self.finished_at=now
            if now-self.last_publish>=.5:
                result=dict(robot=self.name,phase=phase,round_id=self.leader.round_id if self.leader else self.endpoint.round_id,
                            local_phase=self.endpoint.phase,local_found=self.endpoint.found,optical_ready=link_ready,
                            cached_plan_rounds=len(self.endpoint.plan or []),
                            rendezvous_id=None if self.endpoint.task.decision is None else self.endpoint.task.decision['rendezvous_id'],
                            receiver_enabled=receiving,execution_fresh=fresh,
                            execution_phase=self.execution.get('phase'),execution_round_id=self.execution.get('round_id'),
                            error=self.leader.error if self.leader else self.error,
                            elapsed_seconds=(self.finished_at or now)-self.created)
                if self.signals:result.update(scene_auxiliary=True,auxiliary_mode=self.signals.command(now)['mode'],
                                              start_responses_seen=self.signals.start_confirmed,rendezvous_lights_seen=self.signals.rendezvous_ready)
                if self.leader:result.update(found=self.leader.found,round_results=self.leader.results,history=self.leader.history,
                                             pending=None if not self.leader.pending else {k:v for k,v in self.leader.pending.items() if k!='bits'})
                self.status.publish(String(data=json.dumps(result)))
                (self.output/'pipeline_state.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
                self.last_publish=now


if __name__=='__main__':
    rospy.init_node('pipeline');node=PipelineNode();rospy.spin()
