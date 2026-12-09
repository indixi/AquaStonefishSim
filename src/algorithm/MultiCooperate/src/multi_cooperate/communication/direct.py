"""One complete WRITE and one application-approved ACK per follower."""
from copy import deepcopy

class WholeTaskSession:
    def __init__(self,codec,decisions,local_name,local_endpoint,payload_kind="task"):
        addresses=codec.catalog['addresses']
        if addresses.get(local_name)!=1:raise ValueError('only leader may allocate')
        if payload_kind not in ('task','plan','activate') or set(decisions)!=set(addresses):
            raise ValueError('one payload per robot and known payload kind required')
        if payload_kind=='plan':
            if any(not isinstance(rows,list) or not rows for rows in decisions.values()):
                raise ValueError('nonempty complete plan per robot required')
            if len({len(rows) for rows in decisions.values()})!=1:
                raise ValueError('all robot plans must have the same round count')
        elif len({d['round_id'] for d in decisions.values()})!=1:
            raise ValueError('one same-round decision per robot required')
        self.payload_kind=payload_kind
        self.decisions=deepcopy(decisions);self.local_name=local_name;self.local=local_endpoint
        self.round_id=1 if payload_kind=='plan' else next(iter(decisions.values()))['round_id']
        self.peers=sorted((addr,name) for name,addr in addresses.items() if addr!=1)
        self.tasks={}
        for name,decision in decisions.items():
            encoder=codec.for_robot(name)
            self.tasks[name]=(encoder.encode_plan(decision) if payload_kind=='plan' else
                              encoder.encode_activate(decision['round_id']) if payload_kind=='activate' else
                              encoder.encode_task(decision))
        if any(not 1<=len(bits)<=255 for bits in self.tasks.values()):raise ValueError('whole task exceeds 255 bits')
        self.index=0;self.state='idle';self.error='';self.pending=None;self.failed_request=None
        self.requests=[];self.reports={};self.confirmations={}
    def start(self):
        if self.state!='idle':raise ValueError('session already started')
        try:
            if self.payload_kind=='task':self.local.accept_local(self.decisions[self.local_name])
            else:self.local.receive(self.tasks[self.local_name])
        except Exception as error:self.fail('leader local task: '+str(error));return
        self.reports[self.local_name]=deepcopy(self.local.report);self._write()
    def _write(self):
        if self.index==len(self.peers):self.pending=None;self.state='complete';return
        peer,name=self.peers[self.index]
        self.pending=dict(operation='WRITE',peer_id=peer,bits=self.tasks[name],request_id='%s-%d-%d'%(self.payload_kind,self.round_id,peer))
        self.requests.append(self.pending.copy());self.state='writing'
    def drain_requests(self):
        requests=self.requests;self.requests=[];return requests
    def fail(self,reason):
        if self.pending is not None:self.failed_request=deepcopy(self.pending)
        self.state='failed';self.error=str(reason);self.pending=None;self.requests=[]
    def on_event(self,kind,request_id,peer_id,bits='',detail=''):
        if not self.pending or request_id!=self.pending['request_id'] or peer_id!=self.pending['peer_id']:return
        if kind in ('FAILED','REJECTED'):self.fail(detail or kind);return
        if kind=='WRITE_CONFIRMED':
            # ACK is emitted only after the follower application accepts this
            # entire task. No remote search-result report has been read here.
            self.confirmations[self.peers[self.index][1]]=dict(round_id=self.round_id,acknowledged=True)
            self.index+=1;self._write()
