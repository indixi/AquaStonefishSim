#!/usr/bin/env python3
"""Leader decision source. ROS is a temporary round-boundary transport."""
import json
import threading
from pathlib import Path
import yaml
import rospy
from std_msgs.msg import String
from multi_cooperate.interfaces import load_scene
from multi_cooperate.allocation.fixed import RoundCoordinator

class CoordinatorNode:
    def __init__(self):
        scene=load_scene(rospy.get_param("~scene_file"))
        config=yaml.safe_load(Path(rospy.get_param("~mission_file")).read_text(encoding="utf-8"))
        self.coordinator=RoundCoordinator(scene,config);self.lock=threading.RLock()
        self.pubs={r["name"]:rospy.Publisher("/"+r["name"]+"/mission/decision",String,queue_size=1,latch=True) for r in scene["robots"]}
        self.stop=rospy.Publisher("/multi_cooperate/mission/stop",String,queue_size=1,latch=True)
        self.state=rospy.Publisher("/multi_cooperate/mission/state",String,queue_size=1,latch=True)
        self.failed=False;self.latest={}
        self.subs=[rospy.Subscriber("/"+name+"/mission/status",String,self.report,callback_args=name) for name in self.pubs]
        self.publish()
    def publish(self):
        c=self.coordinator
        self.state.publish(String(data=json.dumps(dict(round_id=c.round_id,finished=c.finished,found=c.found,failed=self.failed))))
        if c.finished or self.failed:
            self.stop.publish(String(data="failed" if self.failed else "complete"));return
        for name,decision in c.decisions().items():
            self.pubs[name].publish(String(data=json.dumps(decision)))
    def report(self,msg,name):
        with self.lock:
            try:
                s=json.loads(msg.data)
                if self.coordinator.finished or self.failed:return
                if s.get("round_id")!=self.coordinator.round_id:return
                if s.get("phase")=="error":
                    self.failed=True;rospy.logerr("%s executor error: %s",name,s.get("error"));self.publish();return
                now=rospy.Time.now().to_sec()
                self.latest[name]=(now,s)
                # Require simultaneous fresh docking reports, not arrivals that
                # occurred at different times before a robot yielded its berth.
                if any(n not in self.latest or now-self.latest[n][0]>.6
                       or self.latest[n][1].get("round_id")!=self.coordinator.round_id
                       or not self.latest[n][1].get("arrived") for n in self.pubs):return
                for robot in self.pubs:
                    report=self.latest[robot][1]
                    self.coordinator.report(robot,report["round_id"],bool(report["found"]))
                self.latest.clear()
                self.publish()
            except (ValueError,KeyError,TypeError) as e:
                self.failed=True;rospy.logerr("Mission report invalid: %s",e);self.publish()
if __name__=="__main__":
    rospy.init_node("mission_coordinator");node=CoordinatorNode();rospy.spin()
