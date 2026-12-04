"""Application envelope around the PDF field-by-field task/result encoding.

Task: kind 00 + round(5) + PDF plan (one round K=1 in this phase).
Report: kind 01 + round(5) + five status flags + PDF detected-region list.
Stop: kind 10 + round(5) + failed(1).
Whole messages are fragmented; the 15-bit limit is NOT a task truncation.
"""
from copy import deepcopy
from .catalog import validate_catalog
from .paper import PaperCodec

class TaskCodec:
    def __init__(self,catalog,scene,robot_name="leader"):
        validate_catalog(catalog,scene)
        if robot_name not in catalog["addresses"]:raise ValueError("unknown robot")
        self.catalog=deepcopy(catalog);self.scene=scene;self.robot_name=robot_name
        self.paper=PaperCodec(scene,target_classes=1,max_rounds=catalog["max_rounds"],
                              max_visits=catalog["max_visits"],max_results=catalog["max_results"])
    def for_robot(self,name):
        return TaskCodec(self.catalog,self.scene,name)
    @staticmethod
    def _prefix(kind,round_id):
        if type(round_id) is not int or not 1<=round_id<=31:raise ValueError("round_id must be 1..31")
        return format(kind,"02b")+format(round_id,"05b")
    @staticmethod
    def _split(bits,kind):
        if not isinstance(bits,str) or len(bits)<8 or set(bits)-{"0","1"}:
            raise ValueError("invalid business bits")
        if int(bits[:2],2)!=kind or int(bits[2:7],2)==0:raise ValueError("wrong message kind or round")
        return int(bits[2:7],2),bits[7:]
    def encode_task(self,decision):
        if not isinstance(decision,dict) or set(decision)!={"round_id","visits","rendezvous_id"}:
            raise ValueError("invalid decision fields")
        plan=dict(robot_id=self.catalog["addresses"][self.robot_name],target_class=1,
                  rounds=[{k:deepcopy(decision[k]) for k in ("visits","rendezvous_id")}])
        return self._prefix(0,decision["round_id"])+self.paper.encode_plan(plan)
    def decode_task(self,bits):
        round_id,body=self._split(bits,0);plan=self.paper.decode_plan(body)
        if plan["robot_id"]!=self.catalog["addresses"][self.robot_name] or len(plan["rounds"])!=1:
            raise ValueError("task belongs to another robot or is not a single-round dispatch")
        return dict(round_id=round_id,**plan["rounds"][0])
    def encode_report(self,report):
        names=("accepted","planned","completed","found","failed")
        if set(report)!={"round_id","found_regions",*names} or any(type(report[n]) is not bool for n in names):
            raise ValueError("report requires boolean flags and detected regions")
        regions=report["found_regions"]
        if (report["planned"] and not report["accepted"] or report["completed"] and not report["planned"]
            or report["found"]!=bool(regions) or report["found"] and not report["completed"]):
            raise ValueError("inconsistent report flags")
        return (self._prefix(1,report["round_id"])+"".join("1" if report[n] else "0" for n in names)
                +self.paper.encode_result(regions))
    def decode_report(self,bits):
        round_id,body=self._split(bits,1)
        if len(body)<6:raise ValueError("incomplete report")
        result=dict(round_id=round_id,**{n:body[i]=="1" for i,n in
                    enumerate(("accepted","planned","completed","found","failed"))})
        result["found_regions"]=self.paper.decode_result(body[5:])
        self.encode_report(result)
        return result
    def encode_stop(self,round_id,failed=False):
        if type(failed) is not bool:raise ValueError("failed must be boolean")
        return self._prefix(2,round_id)+str(int(failed))
    def encode_stop_frames(self,round_id,failed=False):
        from .fragments import pack
        # Task for this round uses round_id % 3; STOP must start a new transfer.
        return pack(self.encode_stop(round_id,failed),(round_id+1)%3)
    def decode_stop(self,bits):
        round_id,body=self._split(bits,2)
        if len(body)!=1:raise ValueError("invalid stop bits")
        return round_id,body=="1"
