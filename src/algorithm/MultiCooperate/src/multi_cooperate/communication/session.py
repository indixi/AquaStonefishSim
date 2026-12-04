"""Robot-local task acceptance; leader-only stop-and-wait optical exchanges."""
from copy import deepcopy
from multi_cooperate.task_encoding.fragments import Assembler,pack

def query_frame(round_id,index):
    if type(round_id) is not int or not 1<=round_id<=31 or type(index) is not int or not 0<=index<=31:
        raise ValueError("invalid report fragment query")
    # transfer id 3 is reserved by the session for READ cursor selection.
    return "11"+format(index,"05b")+format(round_id,"05b")+"000"

class TaskEndpoint:
    def __init__(self,codec,dispatch,stop=None):
        self.codec=codec;self.dispatch=dispatch;self.stop_callback=stop or (lambda failed:None)
        self.decision=None;self.report=None;self.stopped=False;self.assembler=Assembler()
        self.reply_frames=[];self.reply_index=None;self.reply_round=None
    def accept_local(self,decision):
        return self.receive(self.codec.encode_task(decision))
    def receive_frame(self,frame):
        if not isinstance(frame,str) or len(frame)!=15 or set(frame)-{"0","1"}:raise ValueError("invalid fragment")
        if frame[:2]=="11":
            index=int(frame[2:7],2);round_id=int(frame[7:12],2)
            if frame[12:]!="000" or not round_id:raise ValueError("invalid READ cursor")
            if self.report is None or self.report["round_id"]!=round_id:raise ValueError("report for wrong round")
            if index==0:
                # Duplicate cursor 0 after a lost ACK must return the same snapshot.
                if not self.reply_frames or self.reply_index!=0 or self.reply_round!=round_id:
                    self.reply_frames=pack(self.report_bits(),round_id%3);self.reply_round=round_id
            if not self.reply_frames or self.reply_round!=round_id or index>=len(self.reply_frames):
                raise ValueError("report fragment outside snapshot")
            self.reply_index=index
            return False
        try:
            bits=self.assembler.receive(frame)
            return False if bits is None else self.receive(bits)
        except ValueError:
            if self.report is not None:
                self.report["failed"]=True
                self.reply_frames=[];self.reply_index=None
            raise
    def reply_frame(self):
        return "" if self.reply_index is None else self.reply_frames[self.reply_index]
    def receive(self,bits):
        if isinstance(bits,str) and bits.startswith("10"):
            round_id,failed=self.codec.decode_stop(bits)
            if self.report is None or round_id!=self.report["round_id"]:raise ValueError("stop for wrong round")
            if not self.stopped:self.stop_callback(failed)
            self.stopped=True
            return False
        decision=self.codec.decode_task(bits);round_id=decision["round_id"]
        if self.report is not None:
            previous=self.report["round_id"]
            if round_id<previous:raise ValueError("stale task")
            if round_id==previous:
                if decision!=self.decision:
                    self.report["failed"]=True;self.reply_frames=[];self.reply_index=None
                    raise ValueError("conflicting same-round task")
                if self.report["failed"]:raise ValueError("previous task failed")
                return False
            if not self.report["completed"] or self.stopped:raise ValueError("previous round not complete")
        self.decision=deepcopy(decision)
        self.report=dict(round_id=round_id,accepted=True,planned=False,completed=False,found=False,failed=False,found_regions=[])
        self.reply_frames=[];self.reply_index=None;self.reply_round=None
        try:self.dispatch(deepcopy(decision))
        except Exception:
            self.report["failed"]=True
            raise
        self.report["planned"]=True
        return True
    def update_execution(self,round_id,arrived,found_regions=None,failed=False):
        if self.report is None or round_id!=self.report["round_id"] or type(arrived) is not bool or type(failed) is not bool:
            raise ValueError("invalid current-round execution status")
        if not self.report["planned"]:raise ValueError("task is not planned")
        regions=list(found_regions or []) if arrived else []
        candidate=dict(self.report,completed=arrived,found=bool(regions),found_regions=regions,failed=failed)
        self.codec.encode_report(candidate);self.report=candidate
    def report_bits(self):
        return "" if self.report is None else self.codec.encode_report(self.report)

class LeaderSession:
    def __init__(self,codec,decisions,local_name,local_endpoint):
        addresses=codec.catalog["addresses"]
        if addresses.get(local_name)!=1:raise ValueError("only leader may create a dispatch session")
        if set(decisions)!=set(addresses) or len({d["round_id"] for d in decisions.values()})!=1:
            raise ValueError("one same-round decision per robot required")
        self.codec=codec;self.decisions=deepcopy(decisions);self.local_name=local_name;self.local=local_endpoint
        self.round_id=next(iter(decisions.values()))["round_id"]
        self.peers=sorted((addr,name) for name,addr in addresses.items() if addr!=1)
        self.frames={name:pack(codec.for_robot(name).encode_task(d),self.round_id%3) for name,d in decisions.items()}
        self.index=0;self.frame_index=0;self.read_index=0;self.reply_assembler=Assembler()
        self.state="idle";self.error="";self.reports={};self.pending=None;self.requests=[];self.sequence=0
        self.failed_request=None
    def start(self):
        if self.state!="idle":raise ValueError("session already started")
        try:self.local.accept_local(self.decisions[self.local_name])
        except Exception as e:self.fail("leader local task: "+str(e));return
        self.reports[self.local_name]=deepcopy(self.local.report);self._write_task()
    def _request(self,operation,bits,phase):
        peer,_=self.peers[self.index];self.sequence+=1
        request=dict(operation=operation,peer_id=peer,bits=bits,
                     request_id="task-%d-%d-%d"%(self.round_id,peer,self.sequence))
        self.pending=request;self.requests.append(request.copy());self.state=phase
    def _write_task(self):
        name=self.peers[self.index][1]
        self._request("WRITE",self.frames[name][self.frame_index],"writing")
    def _query(self):
        self._request("WRITE",query_frame(self.round_id,self.read_index),"selecting_report")
    def drain_requests(self):
        requests=self.requests;self.requests=[];return requests
    def fail(self,reason):
        if self.pending is not None:self.failed_request=deepcopy(self.pending)
        self.state="failed";self.error=str(reason);self.pending=None;self.requests=[]
    def on_event(self,kind,request_id,peer_id,bits="",detail=""):
        pending=self.pending
        if pending is None or request_id!=pending["request_id"] or peer_id!=pending["peer_id"]:return
        if kind in ("FAILED","REJECTED"):
            self.fail(detail or kind);return
        if pending["operation"]=="WRITE" and kind=="WRITE_CONFIRMED":
            if self.state=="writing":
                self.frame_index+=1
                if self.frame_index<len(self.frames[self.peers[self.index][1]]):self._write_task()
                else:self._query()
            elif self.state=="selecting_report":self._request("READ","","reading")
        elif pending["operation"]=="READ" and kind=="READ_COMPLETED":
            try:
                if bits[:2]!=format(self.round_id%3,"02b") or len(bits)!=15 or int(bits[2:7],2)!=self.read_index:
                    raise ValueError("unexpected report fragment")
                assembled=self.reply_assembler.receive(bits)
                if assembled is None:
                    self.read_index+=1
                    if self.read_index>31:raise ValueError("report exceeds fragment capacity")
                    self._query();return
                report=self.codec.decode_report(assembled)
                if report["round_id"]!=self.round_id or not report["accepted"] or not report["planned"] or report["failed"]:
                    raise ValueError("peer did not accept and plan this round")
            except ValueError as e:self.fail(str(e));return
            self.reports[self.peers[self.index][1]]=report;self.index+=1
            if self.index==len(self.peers):self.pending=None;self.state="complete"
            else:
                self.frame_index=0;self.read_index=0;self.reply_assembler=Assembler();self._write_task()
