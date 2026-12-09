"""Robot-local execution and leader-only optical round coordination (no ROS)."""
from copy import deepcopy
from multi_cooperate.allocation.fixed import validate_mission
from .session import TaskEndpoint
from .direct import WholeTaskSession


def encode_start(round_id):
    if type(round_id) is not int or not 1 <= round_id <= 31:
        raise ValueError('invalid START round')
    return '11' + format(round_id, '05b')


class PipelineEndpoint:
    """Every robot owns its task, local result and movement actions."""
    def __init__(self, codec, prepare):
        self.codec=codec
        self.task=TaskEndpoint(codec,prepare)
        self.phase='waiting_task';self.started_round=None;self.found=False;self.actions=[]
        self.docked_rendezvous_id=None  # None = initial stations, independent of the next task destination.
        self.found_regions=[]
        self.plan=None

    @property
    def report(self):return self.task.report

    @property
    def round_id(self):return 0 if self.report is None else self.report['round_id']

    def accept_local(self, decision):return self.receive(self.codec.encode_task(decision))

    def receive(self, bits):
        if not isinstance(bits,str) or set(bits)-{'0','1'}:raise ValueError('invalid pipeline payload')
        if bits.startswith('01'):
            plan=self.codec.decode_plan(bits)
            if self.plan is not None:
                if plan!=self.plan:raise ValueError('conflicting complete plan')
                if self.phase=='failed' or self.task.report['failed']:raise ValueError('previous plan failed')
                return True  # Lost initial ACK: retain current phase and cached plan.
            if self.round_id or self.phase!='waiting_task':raise ValueError('plan received after mission began')
            self.plan=deepcopy(plan)
            self._accept_decision(plan[0])
            return True
        if bits.startswith('00') and len(bits)==7:
            round_id=self.codec.decode_activate(bits)
            if self.plan is None or not 1<=round_id<=len(self.plan):
                raise ValueError('round absent from cached plan')
            if self.phase in ('complete','failed') or self.task.report['failed']:
                raise ValueError('cannot activate terminal endpoint')
            if round_id==self.round_id:return True  # Identical retry never rearms START.
            if round_id!=self.round_id+1 or self.phase!='docked':
                raise ValueError('next round requires completed previous round')
            self._accept_decision(self.plan[round_id-1])
            return True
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
        if self.plan is not None:raise ValueError('cached plan cannot be replaced by a single-round task')
        self._accept_decision(self.codec.decode_task(bits))
        return True  # Legacy single-round entry remains available.

    def _accept_decision(self,decision):
        changed=self.task.receive(self.codec.encode_task(decision))
        if changed:self.phase='armed';self.started_round=None;self.found=False;self.found_regions=[]

    def observe_execution(self, round_id, arrived, found=False, failed=False, found_regions=None):
        if round_id!=self.round_id or self.started_round!=round_id:return
        if self.phase in ('complete','failed'):return
        if any(type(v) is not bool for v in (arrived,found,failed)):raise ValueError('invalid execution flags')
        regions=[] if found_regions is None else found_regions
        self.codec.paper.encode_result(regions)  # validate identifiers before retaining local evidence
        if found!=bool(regions):raise ValueError('found must match detected region list')
        assigned={v['region_id'] for v in self.task.decision['visits']}
        if any(r not in assigned for r in regions):raise ValueError('detected region is outside current task')
        self.found_regions=sorted(set(self.found_regions).union(regions))
        self.found=bool(self.found_regions)
        if failed:
            self.task.report['failed']=True;self.phase='failed'
            self.actions.append(dict(kind='stop',failed=True));return
        self.phase='docked' if arrived else 'exploring'
        if arrived:
            self.docked_rendezvous_id=self.task.decision['rendezvous_id']
            self.task.update_execution(round_id,True,self.found_regions)

    def result_bits(self,fresh=True):
        if self.phase!='docked' or not fresh:return None
        return self.codec.paper.encode_result(self.found_regions)

    def drain_actions(self):
        actions=self.actions;self.actions=[];return actions


class LeaderPipeline:
    def __init__(self,scene,mission,codec,local,round_timeout=900.,auxiliary_start=False):
        validate_mission(scene,mission)
        if codec.robot_name!='leader':raise ValueError('only leader coordinates pipeline')
        self.codec=codec;self.local=local;self.rounds=deepcopy(mission['rounds']);self.round_index=0
        self.plans={name:[dict(round_id=row['id'],rendezvous_id=row['rendezvous_id'],visits=row['assignments'][name])
                          for row in self.rounds] for name in codec.catalog['addresses']}
        for name,plan in self.plans.items():codec.for_robot(name).encode_plan(plan)
        self.peers=sorted((i,n) for n,i in codec.catalog['addresses'].items() if i!=1)
        self.phase='waiting_ready';self.error='';self.found=False;self.history=[];self.results={}
        self.requests=[];self.pending=None;self.session=None;self.sequence=0;self.peer_index=0
        self.next_poll=0.;self.round_started=None;self.round_timeout=round_timeout
        self.auxiliary_start=auxiliary_start
        self.result_regions={}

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
        self.round_started=now;self.results={};self.result_regions={}
        first=self.round_index==0
        self.phase='distributing' if first else 'continuing'
        self.session=WholeTaskSession(self.codec,self.plans if first else decisions,'leader',self.local,
                                      payload_kind='plan' if first else 'activate')
        self.session.start();self._collect_allocation()

    def tick(self,now,can_communicate,local_fresh=True):
        if self.phase in ('complete','failed'):return
        if self.local.phase=='failed':self.fail('leader execution failed');return
        if self.round_started is not None and now-self.round_started>self.round_timeout:
            self.fail('round timeout: missing START, return or optical report');return
        if self.phase=='waiting_ready' and can_communicate:self._begin(now)
        elif self.phase=='exploring' and self.local.phase=='docked' and local_fresh and can_communicate:
            self.results={'leader':self.local.found};self.peer_index=0
            self.result_regions={'leader':list(self.local.found_regions)}
            self.phase='reporting';self._emit('READ',self.peers[0][0])
        elif self.phase=='waiting_report' and can_communicate and now>=self.next_poll:
            self.phase='reporting';self._emit('READ',self.peers[self.peer_index][0])

    def on_event(self,kind,request_id,peer_id,bits='',detail='',now=0.):
        if not self.pending or request_id!=self.pending['request_id'] or peer_id!=self.pending['peer_id']:return
        if self.phase in ('distributing','continuing'):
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
            try:
                regions=self.codec.paper.decode_result(bits)
                name=self.peers[self.peer_index][1]
                assigned={v['region_id'] for v in self.rounds[self.round_index]['assignments'][name]}
                if any(r not in assigned for r in regions):raise ValueError('reported region is outside assigned task')
            except ValueError as error:self.fail(str(error));return
            self.pending=None
            self.results[name]=bool(regions);self.result_regions[name]=regions;self.peer_index+=1
            if self.peer_index<len(self.peers):
                self.phase='waiting_report';self.next_poll=now
            else:
                self.found=any(self.results.values())
                self.history.append(dict(round_id=self.round_id,rendezvous_id=self.rounds[self.round_index]['rendezvous_id'],
                                         assignments=deepcopy(self.rounds[self.round_index]['assignments']),
                                         results=deepcopy(self.results),found_regions=deepcopy(self.result_regions)))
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
