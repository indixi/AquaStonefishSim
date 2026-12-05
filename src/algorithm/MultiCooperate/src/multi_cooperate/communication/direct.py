"""One complete WRITE and one application-approved ACK per follower."""
from copy import deepcopy

class WholeTaskSession:
    def __init__(self,codec,decisions,local_name,local_endpoint):
        addresses=codec.catalog['addresses']
        if addresses.get(local_name)!=1:raise ValueError('only leader may allocate')
        if set(decisions)!=set(addresses) or len({d['round_id'] for d in decisions.values()})!=1:
            raise ValueError('one same-round decision per robot required')
        self.decisions=deepcopy(decisions);self.local_name=local_name;self.local=local_endpoint
        self.round_id=next(iter(decisions.values()))['round_id']
        self.peers=sorted((addr,name) for name,addr in addresses.items() if addr!=1)
        self.tasks={name:codec.for_robot(name).encode_task(d) for name,d in decisions.items()}
        if any(not 1<=len(bits)<=255 for bits in self.tasks.values()):raise ValueError('whole task exceeds 255 bits')
        self.index=0;self.state='idle';self.error='';self.pending=None;self.failed_request=None
        self.requests=[];self.reports={};self.confirmations={}
    def start(self):
        if self.state!='idle':raise ValueError('session already started')
        try:self.local.accept_local(self.decisions[self.local_name])
        except Exception as error:self.fail('leader local task: '+str(error));return
        self.reports[self.local_name]=deepcopy(self.local.report);self._write()
    def _write(self):
        if self.index==len(self.peers):self.pending=None;self.state='complete';return
        peer,name=self.peers[self.index]
        self.pending=dict(operation='WRITE',peer_id=peer,bits=self.tasks[name],request_id='task-%d-%d'%(self.round_id,peer))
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
