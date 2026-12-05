#!/usr/bin/env python3
"""Each robot owns this adapter. Only the leader reads fixed allocations.

The standalone launch plans and displays decoded tasks, but does NOT publish
mission/decision or start an executor. It never pretends a search was completed.
"""
import json
import math
import threading
import time
from pathlib import Path
import yaml
import rospy
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray
from optical_comm.msg import CommRequest,CommEvent
from multi_cooperate.interfaces import load_scene,plan_robot
from multi_cooperate.allocation.fixed import validate_mission
from multi_cooperate.task_encoding.catalog import validate_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from multi_cooperate.communication.session import TaskEndpoint
from multi_cooperate.communication.direct import WholeTaskSession
from multi_cooperate.visualization.markers import plan_markers,PALETTE

class TaskCommNode:
    def __init__(self):
        self.lock=threading.RLock();self.name=rospy.get_param("~robot")
        self.scene=load_scene(rospy.get_param("~scene_file"))
        self.catalog=json.loads(Path(rospy.get_param("~catalog_file")).read_text(encoding="utf-8"))
        validate_catalog(self.catalog,self.scene)
        self.codec=TaskCodec(self.catalog,self.scene,self.name)
        self.identity=self.catalog["addresses"][self.name]
        self.output=Path(rospy.get_param("~output_dir"))/self.name
        self.output.mkdir(parents=True,exist_ok=True)
        self.markers=rospy.Publisher("planning/markers",MarkerArray,queue_size=1,latch=True)
        self.decoded=rospy.Publisher("mission/decoded_decision",String,queue_size=1,latch=True)
        self.status=rospy.Publisher("task_communication/state",String,queue_size=1,latch=True)
        self.requests=rospy.Publisher("optical_comm/request",CommRequest,queue_size=10)
        self.endpoint=TaskEndpoint(self.codec,self.deliver,self.stop_local)
        self.session=None;self.error="";self.ready=False;self.ready_since=None
        self.operation_bound=None;self.deadline=None;self.current_request=None
        self.last_link_state=None;self.last_publish=0;self.last_terminal=None
        self.started_at=None;self.finished_at=None
        startup_timeout=float(rospy.get_param("~startup_timeout",120.0))
        if not math.isfinite(startup_timeout) or startup_timeout<=0:raise ValueError("invalid startup timeout")
        self.startup_deadline=time.monotonic()+startup_timeout
        if self.identity==1:
            mission=yaml.safe_load(Path(rospy.get_param("~mission_file")).read_text(encoding="utf-8"))
            validate_mission(self.scene,mission)
            round_id=rospy.get_param("~round_id",1)
            row=next((r for r in mission["rounds"] if r["id"]==round_id),None)
            if row is None:raise ValueError("unknown selected round")
            decisions={n:dict(round_id=row["id"],rendezvous_id=row["rendezvous_id"],visits=v)
                       for n,v in row["assignments"].items()}
            self.session=WholeTaskSession(self.codec,decisions,self.name,self.endpoint)
        self.subs=[rospy.Subscriber("optical_comm/event",CommEvent,self.on_event,queue_size=50),
                   rospy.Subscriber("optical_comm/state",String,self.on_link_state,queue_size=1)]
        self.timer=rospy.Timer(rospy.Duration(.1),self.tick)
    def deliver(self,decision):
        plan=plan_robot(self.scene,self.name,decision)
        (self.output/("round_%d_plan.json"%decision["round_id"])).write_text(json.dumps(plan,indent=2),encoding="utf-8")
        self.markers.publish(plan_markers(plan,self.scene["depth"],PALETTE[(self.identity-1)%len(PALETTE)]))
        self.decoded.publish(String(data=json.dumps(decision)))
        rospy.loginfo("%s locally decoded and planned round %d (preview, no movement)",self.name,decision["round_id"])
    def stop_local(self,failed):
        rospy.loginfo("%s received task stop: failed=%s",self.name,failed)
    def on_link_state(self,msg):
        with self.lock:
            try:
                s=json.loads(msg.data);bound=s.get("operation_wait_bound")
                if s.get("node_id")!=self.identity or s.get("vehicle")!=self.name:raise ValueError("optical endpoint identity mismatch")
                if s.get("frame_format")!="whole_task" or not s.get("ack_after_accept"):
                    raise ValueError("whole_task frame format and application-approved ACK required")
                if not isinstance(bound,(float,int)) or not math.isfinite(bound) or bound<=0:raise ValueError("invalid optical wait bound")
                now=time.monotonic();ready=s.get("ready") is True
                if ready and not self.ready:self.ready_since=now
                if not ready:self.ready_since=None
                self.ready=ready;self.operation_bound=bound;self.last_link_state=now
            except (ValueError,KeyError,TypeError) as e:
                self.ready=False;self.error=str(e)
    def on_event(self,msg):
        with self.lock:
            if msg.node_id!=self.identity:return
            try:
                if self.identity!=1:
                    if msg.peer_id!=1:return
                    if msg.kind=="DATA_RECEIVED":
                        self.endpoint.receive(msg.bits)
                        self.requests.publish(CommRequest(operation=CommRequest.ACCEPT_WRITE,peer_id=1,
                                                          bits="",request_id=msg.request_id))
                        rospy.loginfo("%s accepted whole task (%d bits); approving one ACK",self.name,len(msg.bits))
                elif self.session is not None:
                    before=len(self.session.confirmations)
                    self.session.on_event(msg.kind,msg.request_id,msg.peer_id,msg.bits,msg.detail)
                    if len(self.session.confirmations)>before:
                        rospy.loginfo("leader received task ACK from peer=%d (%d/%d followers confirmed)",
                                      msg.peer_id,len(self.session.confirmations),len(self.session.peers))
            except (ValueError,KeyError,TypeError,OSError) as e:
                self.error=str(e);rospy.logwarn("%s task communication: %s",self.name,e)
    def tick(self,event):
        with self.lock:
            now=time.monotonic()
            fresh=self.last_link_state is not None and now-self.last_link_state<3
            if self.session:
                if self.session.state=="idle" and now>=self.startup_deadline:
                    self.session.fail("optical startup timeout: check simulator, camera and light appearance support")
                if self.session.state=="idle" and fresh and self.ready and self.ready_since is not None and now-self.ready_since>=2:
                    if self.requests.get_num_connections()>0:self.started_at=now;self.session.start()
                if self.session.pending and self.current_request==self.session.pending["request_id"]:
                    if not fresh or not self.ready:self.session.fail("local optical endpoint unavailable")
                    elif self.deadline is not None and now>=self.deadline:self.session.fail("optical operation watchdog expired")
                for request in self.session.drain_requests():
                    rospy.loginfo("leader sending whole task: peer=%d round=%d payload=%d bits (one frame)",
                                  request["peer_id"],self.session.round_id,len(request["bits"]))
                    self.requests.publish(CommRequest(operation=CommRequest.WRITE if request["operation"]=="WRITE" else CommRequest.READ,
                                                      peer_id=request["peer_id"],bits=request["bits"],request_id=request["request_id"]))
                    self.current_request=request["request_id"];self.deadline=now+self.operation_bound+5
            if now-self.last_publish>=.5:
                payload=dict(robot=self.name,catalog_id=self.catalog["catalog_id"],scene_id=self.scene["scene_id"],
                             execution_enabled=False,local_report=self.endpoint.report,error=self.error,
                             optical_ready=self.ready and fresh)
                if self.session:
                    if self.session.state in ("complete","failed") and self.finished_at is None:self.finished_at=now
                    payload.update(state=self.session.state,error=self.session.error or self.error,reports=self.session.reports)
                    payload["confirmations"]=self.session.confirmations
                    payload["elapsed_seconds"]=None if self.started_at is None else (self.finished_at or now)-self.started_at
                    if self.session.pending:payload["pending"]={k:self.session.pending[k] for k in ("operation","peer_id","request_id")}
                    if self.session.failed_request:payload["failed_request"]={k:self.session.failed_request[k] for k in ("operation","peer_id","request_id")}
                else:
                    report=self.endpoint.report
                    payload["state"]="failed" if report and report["failed"] else ("planned" if report and report["planned"] else "waiting_task")
                if payload["state"] in ("complete","failed") and payload["state"]!=self.last_terminal:
                    log=rospy.logerr if payload["state"]=="failed" else rospy.loginfo
                    log("%s task communication %s: %s; elapsed=%.1fs",self.name,payload["state"],payload["error"],
                        0. if self.started_at is None else now-self.started_at)
                    self.last_terminal=payload["state"]
                self.status.publish(String(data=json.dumps(payload)));self.last_publish=now
                (self.output/"communication_state.json").write_text(json.dumps(payload,indent=2),encoding="utf-8")

if __name__=="__main__":
    rospy.init_node("task_communication")
    node=TaskCommNode();rospy.spin()
