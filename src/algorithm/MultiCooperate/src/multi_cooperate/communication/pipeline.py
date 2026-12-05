"""Robot-local execution and leader-only optical round coordination (no ROS)."""
from copy import deepcopy
from multi_cooperate.allocation.fixed import validate_mission
from .session import TaskEndpoint
from .direct import WholeTaskSession


def encode_start(round_id):
    if type(round_id) is not int or not 1 <= round_id <= 31:
        raise ValueError('invalid START round')
    return '11' + format(round_id, '05b')


def encode_result(round_id, ready, failed, found):
    if type(round_id) is not int or not 0 <= round_id <= 31:
        raise ValueError('invalid result round')
    if any(type(v) is not bool for v in (ready, failed, found)):
        raise ValueError('result flags must be bool')
    if found and (not ready or failed) or ready and not round_id:
        raise ValueError('invalid result flags')
    return format(round_id, '05b') + ''.join('1' if v else '0' for v in (ready, failed, found))


def decode_result(bits):
    if not isinstance(bits, str) or len(bits) != 8 or set(bits)-{'0','1'}:
        raise ValueError('invalid result payload')
    result=dict(round_id=int(bits[:5],2), ready=bits[5]=='1', failed=bits[6]=='1', found=bits[7]=='1')
    encode_result(**result)
    return result


class PipelineEndpoint:
    """Every robot owns its task, local result and movement actions."""
    def __init__(self, codec, prepare):
        self.codec=codec
        self.task=TaskEndpoint(codec,prepare)
        self.phase='waiting_task';self.started_round=None;self.found=False;self.actions=[]

    @property
    def report(self):return self.task.report

    @property
    def round_id(self):return 0 if self.report is None else self.report['round_id']

    def accept_local(self, decision):return self.receive(self.codec.encode_task(decision))

    def receive(self, bits):
        if not isinstance(bits,str) or set(bits)-{'0','1'}:raise ValueError('invalid pipeline payload')
        if bits.startswith('11'):
            if len(bits)!=7 or int(bits[2:],2)!=self.round_id or not self.round_id:
                raise ValueError('START for wrong round')
            if not self.report['planned'] or self.report['failed'] or self.task.stopped:
                raise ValueError('START requires an accepted task')
            if self.started_round!=self.round_id:
                self.started_round=self.round_id;self.phase='exploring'
                self.actions.append(dict(kind='execute',decision=deepcopy(self.task.decision)))
            return False  # User-selected one-way START: no ACK.
        if bits.startswith('10'):
            round_id,failed=self.codec.decode_stop(bits)
            was_stopped=self.task.stopped
            self.task.receive(bits)
            if not was_stopped:self.actions.append(dict(kind='stop',failed=failed))
            self.phase='failed' if failed else 'complete'
            return True  # Terminal notification must be confirmed; retries are idempotent.
        if self.phase in ('complete','failed'):raise ValueError('pipeline endpoint is terminal')
        changed=self.task.receive(bits)
        if changed:self.phase='armed';self.started_round=None;self.found=False
        return True  # Full task must be acknowledged, including identical retries.

    def observe_execution(self, round_id, arrived, found=False, failed=False):
        if round_id!=self.round_id or self.started_round!=round_id:return
        if self.phase in ('complete','failed'):return
        if any(type(v) is not bool for v in (arrived,found,failed)):raise ValueError('invalid execution flags')
        self.found=self.found or found
        if failed:
            self.task.report['failed']=True;self.phase='failed'
            self.actions.append(dict(kind='stop',failed=True));return
        self.phase='docked' if arrived else 'exploring'
        if arrived:
            # Search results are represented by the compact query reply, not
            # fabricated region lists in the older PaperCodec result envelope.
            self.task.update_execution(round_id,True)

    def result_bits(self,fresh=True):
        ready=self.phase=='docked' and fresh
        return encode_result(self.round_id,ready,self.phase=='failed',self.found if ready else False)

    def drain_actions(self):
        actions=self.actions;self.actions=[];return actions


class LeaderPipeline:
    def __init__(self,scene,mission,codec,local,round_timeout=900.,auxiliary_start=False):
        validate_mission(scene,mission)
        if codec.robot_name!='leader':raise ValueError('only leader coordinates pipeline')
        self.codec=codec;self.local=local;self.rounds=deepcopy(mission['rounds']);self.round_index=0
        self.peers=sorted((i,n) for n,i in codec.catalog['addresses'].items() if i!=1)
        self.phase='waiting_ready';self.error='';self.found=False;self.history=[];self.results={}
        self.requests=[];self.pending=None;self.session=None;self.sequence=0;self.peer_index=0
        self.next_poll=0.;self.round_started=None;self.round_timeout=round_timeout
        self.auxiliary_start=auxiliary_start

    @property
    def round_id(self):return self.rounds[self.round_index]['id']

    def _emit(self,operation,peer,bits=''):
        self.sequence+=1
        self.pending=dict(operation=operation,peer_id=peer,bits=bits,
                          request_id='pipe-%d-%d-%d'%(self.round_id,peer,self.sequence))
        self.requests.append(self.pending.copy())

    def _collect_allocation(self):
        self.requests.extend(self.session.drain_requests())
        self.pending=self.session.pending
        if self.session.state=='failed':self.fail(self.session.error)
        elif self.session.state=='complete':
            self.phase='starting';self.peer_index=0
            if self.auxiliary_start:self._emit('SIGNAL_START',0)
            else:self._emit('SEND',self.peers[0][0],encode_start(self.round_id))

    def _begin(self,now):
        row=self.rounds[self.round_index]
        decisions={n:dict(round_id=row['id'],rendezvous_id=row['rendezvous_id'],visits=v)
                   for n,v in row['assignments'].items()}
        self.round_started=now;self.results={};self.phase='distributing'
        self.session=WholeTaskSession(self.codec,decisions,'leader',self.local)
        self.session.start();self._collect_allocation()

    def tick(self,now,can_communicate,local_fresh=True):
        if self.phase in ('complete','failed'):return
        if self.local.phase=='failed':self.fail('leader execution failed');return
        if self.round_started is not None and now-self.round_started>self.round_timeout:
            self.fail('round timeout: missing START, return or optical report');return
        if self.phase=='waiting_ready' and can_communicate:self._begin(now)
        elif self.phase=='exploring' and self.local.phase=='docked' and local_fresh and can_communicate:
            self.results={'leader':self.local.found};self.peer_index=0
            self.phase='reporting';self._emit('READ',self.peers[0][0])
        elif self.phase=='waiting_report' and can_communicate and now>=self.next_poll:
            self.phase='reporting';self._emit('READ',self.peers[self.peer_index][0])

    def on_event(self,kind,request_id,peer_id,bits='',detail='',now=0.):
        if not self.pending or request_id!=self.pending['request_id'] or peer_id!=self.pending['peer_id']:return
        if self.phase=='distributing':
            self.session.on_event(kind,request_id,peer_id,bits,detail);self._collect_allocation();return
        if kind in ('FAILED','REJECTED'):self.fail(detail or kind);return
        if self.auxiliary_start and self.phase=='starting' and kind=='START_OBSERVED':
            self.pending=None;self.local.receive(encode_start(self.round_id));self.phase='exploring';return
        if (self.phase=='starting' and kind=='SEND_COMPLETED' or
                self.phase=='finishing' and kind=='WRITE_CONFIRMED'):
            self.peer_index+=1
            if self.peer_index<len(self.peers):
                payload=encode_start(self.round_id) if self.phase=='starting' else self.codec.encode_stop(self.round_id)
                self._emit('SEND' if self.phase=='starting' else 'WRITE',self.peers[self.peer_index][0],payload)
            else:
                self.pending=None
                if self.phase=='starting':self.local.receive(encode_start(self.round_id));self.phase='exploring'
                else:self.local.receive(self.codec.encode_stop(self.round_id));self.phase='complete'
        elif self.phase=='reporting' and kind=='READ_COMPLETED':
            try:result=decode_result(bits)
            except ValueError as error:self.fail(str(error));return
            self.pending=None
            if result['round_id']!=self.round_id or not result['ready']:
                if result['round_id']==self.round_id and result['failed']:self.fail('follower execution failed');return
                self.phase='waiting_report';self.next_poll=now+2.;return
            if result['failed']:self.fail('follower execution failed');return
            self.results[self.peers[self.peer_index][1]]=result['found'];self.peer_index+=1
            if self.peer_index<len(self.peers):
                self.phase='waiting_report';self.next_poll=now
            else:
                self.found=any(self.results.values())
                self.history.append(dict(round_id=self.round_id,results=deepcopy(self.results)))
                if self.found or self.round_index+1==len(self.rounds):
                    self.phase='finishing';self.peer_index=0
                    self._emit('WRITE',self.peers[0][0],self.codec.encode_stop(self.round_id))
                else:self.round_index+=1;self.phase='waiting_ready';self.round_started=None

    def fail(self,reason):
        if self.phase in ('failed','complete'):return
        self.error=str(reason);self.phase='failed';self.pending=None;self.requests=[]
        self.local.actions.append(dict(kind='stop',failed=True));self.local.phase='failed'

    def drain_requests(self):
        requests=self.requests;self.requests=[];return requests
