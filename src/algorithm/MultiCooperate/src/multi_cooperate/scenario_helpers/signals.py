"""Scene-only START and berth lamps, driven solely by local optical observations."""
import math

DEFAULTS=dict(stable_frames=3,stable_seconds=.08,max_image_gap=.2,
              start_off_seconds=.4,start_green_seconds=.8,start_tail_seconds=.2,
              start_min_green=.25,start_min_off=.12,start_confirm_timeout=5.,start_transmit_timeout=5.,
              start_max_green=1.2,start_listen_timeout=120.,
              departure_beacon_seconds=6.,sync_period=.2,sync_pairs=3,
              sync_settle_seconds=.25,sync_clear_timeout=5.)


class ScenarioSignals:
    def __init__(self,identity,config=None):
        if identity not in (1,2,3):raise ValueError('scene helper requires three fixed robot identities')
        self.identity=identity;self.cfg=dict(DEFAULTS)
        cfg=dict(config or {})
        if set(cfg)-set(DEFAULTS):raise ValueError('unknown scene signal settings')
        self.cfg.update(cfg)
        if any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in self.cfg.values()):
            raise ValueError('scene timing must be finite and positive')
        if type(self.cfg['stable_frames']) is not int or self.cfg['stable_frames']<2:raise ValueError('need at least two stable images')
        if type(self.cfg['sync_pairs']) is not int or not 2<=self.cfg['sync_pairs']<=8:raise ValueError('invalid sync pair count')
        if not self.cfg['start_min_green']<=self.cfg['start_green_seconds']<=self.cfg['start_max_green']:
            raise ValueError('START green duration must fit recognition limits')
        self.round_id=0;self.phase='waiting_task';self.docked=False;self.events=[]
        self._reset_round()

    def _reset_round(self):
        self.start_at=None;self.start_sent_at=None;self.departed_at=None;self.start_confirmed=False;self.start_failed=False
        self.armed_at=None
        self.rendezvous_ready=False;self.suppressed=False
        self.wake_at=None;self.report_ready=False;self.sync_stage=0
        self._reset_observations()

    def _reset_observations(self):
        self.last_at=None;self.colors=None;self.since=None;self.count=0
        self.green_qualified=False;self.tail_qualified=False;self.sync_stage=0

    @property
    def pulse_duration(self):return sum(self.cfg[k] for k in ('start_off_seconds','start_green_seconds','start_tail_seconds'))

    @property
    def wake_duration(self):return 2*self.cfg['sync_pairs']*self.cfg['sync_period']

    def update(self,round_id,phase,docked,now):
        if round_id!=self.round_id:
            self.round_id=round_id;self._reset_round()
        # START is recognized while armed from fresh local images. Fluctuating
        # docking geometry must not erase a valid in-progress color sequence.
        # Docking edges still invalidate arrival evidence in the docked phase.
        if phase!=self.phase or (phase=='docked' and bool(docked)!=self.docked):self._reset_observations()
        self.phase=phase;self.docked=bool(docked)
        if phase=='armed' and self.armed_at is None:self.armed_at=now

    def begin_start(self,now):
        if self.identity!=1 or not self.round_id:raise ValueError('only armed leader starts broadcast')
        if self.start_at is None:self.start_at=now;self._reset_observations()

    def start_sent(self,key,now):
        # Local optical driver completion only; this is not a peer ACK.
        if (self.identity!=1 or self.start_at is None or self.start_sent_at is not None
                or self.start_failed or key!='%d:pulse'%self.round_id):return False
        self.start_sent_at=now
        self._reset_observations()
        return True

    def diagnostics(self,now):
        return dict(colors=None if self.colors is None else sorted(self.colors),
                    stable_frames=self.count,image_age=None if self.last_at is None else now-self.last_at,
                    green_qualified=self.green_qualified,tail_qualified=self.tail_qualified,
                    color_seconds=None if self.since is None else now-self.since,
                    armed_seconds=None if self.armed_at is None else now-self.armed_at,
                    start_transmitted=self.start_sent_at is not None,
                    response_elapsed=None if self.start_sent_at is None else now-self.start_sent_at)

    def observe(self,colors,now):
        colors=frozenset(colors)
        if not colors<= {'BLUE','GREEN'}:raise ValueError('invalid auxiliary colors')
        if self.last_at is not None and (now<=self.last_at or now-self.last_at>self.cfg['max_image_gap']):
            self._reset_observations()
        previous=self.colors;duration=0 if self.since is None else now-self.since
        if colors!=previous:
            if self.identity!=1 and self.phase=='armed' and self.departed_at is None and not self.start_failed:
                if colors=={'GREEN'}:
                    self.green_qualified=previous==frozenset() and duration>=self.cfg['start_min_off']
                    self.tail_qualified=False
                elif not colors:
                    self.tail_qualified=(previous=={'GREEN'} and self.green_qualified
                                         and self.cfg['start_min_green']<=duration<=self.cfg['start_max_green'])
                    self.green_qualified=False
                else:self.green_qualified=False;self.tail_qualified=False
            self.colors=colors;self.since=now;self.count=0
        self.last_at=now;self.count+=1
        stable=self.count>=self.cfg['stable_frames'] and now-self.since>=self.cfg['stable_seconds']-1e-9
        if not stable:return
        if self.identity==1:
            if self.start_at is not None and not self.start_confirmed and not self.start_failed:
                if (self.start_sent_at is not None and now<=self.start_sent_at+self.cfg['start_confirm_timeout']
                        and colors=={'BLUE','GREEN'}):
                    self.start_confirmed=True;self.events.append('START_CONFIRMED')
            elif self.phase=='docked' and self.docked and not self.rendezvous_ready and colors=={'BLUE','GREEN'}:
                self.rendezvous_ready=True;self.wake_at=now;self.events.append('RENDEZVOUS_READY')
            elif self.wake_at is not None and now>=self.wake_at+self.wake_duration+self.cfg['sync_settle_seconds'] and not colors:
                if not self.report_ready:self.report_ready=True;self.events.append('BEACONS_OFF')
        elif self.phase=='armed' and self.departed_at is None and not self.start_failed and self.tail_qualified and not colors:
            self.departed_at=now;self.events.append('START')
        elif self.phase=='docked' and self.docked and not self.suppressed:
            if self.sync_stage==0 and colors=={'BLUE'}:self.sync_stage=1
            elif self.sync_stage==1 and not colors:self.sync_stage=2
            elif self.sync_stage==2 and colors=={'BLUE'}:
                self.suppressed=True;self.events.append('SYNC_SEEN')
            elif colors not in (frozenset(),frozenset({'BLUE'})):self.sync_stage=0

    def tick(self,now):
        if (self.identity!=1 and self.phase=='armed' and self.departed_at is None and not self.start_failed
                and self.armed_at is not None and now-self.armed_at>self.cfg['start_listen_timeout']):
            self.start_failed=True;self.events.append('START_LISTEN_TIMEOUT')
        if self.start_at is not None and not self.start_confirmed and not self.start_failed:
            if self.start_sent_at is None:
                if now-self.start_at>self.cfg['start_transmit_timeout']:
                    self.start_failed=True;self.events.append('START_TX_TIMEOUT')
            elif now-self.start_sent_at>self.cfg['start_confirm_timeout']:
                self.start_failed=True;self.events.append('START_TIMEOUT')
        if self.wake_at is not None and not self.report_ready and now-self.wake_at>self.cfg['sync_clear_timeout']:
            self.wake_at=None;self.events.append('RENDEZVOUS_TIMEOUT')

    def command(self,now):
        mode='off';color='GREEN' if self.identity==2 else 'BLUE'
        if self.phase not in ('complete','failed'):
            if self.identity==1:
                if self.start_at is not None and not self.start_confirmed and not self.start_failed:mode='pulse'
                elif self.phase=='docked' and self.docked:
                    if self.wake_at is not None and not self.report_ready:mode='sync'
                    elif not self.rendezvous_ready:mode='listen'
            elif self.phase=='docked' and self.docked:mode='listen' if self.suppressed else 'beacon'
            elif self.departed_at is not None and now-self.departed_at<self.cfg['departure_beacon_seconds']:mode='beacon'
            elif self.phase=='armed' and self.departed_at is None and not self.start_failed:mode='listen'
        result=dict(mode=mode,color=color,key='%d:%s'%(self.round_id,mode))
        if mode=='listen' and self.phase=='armed':result['purpose']='start'
        if mode=='pulse':result.update(off_seconds=self.cfg['start_off_seconds'],green_seconds=self.cfg['start_green_seconds'],tail_seconds=self.cfg['start_tail_seconds'])
        if mode=='sync':result.update(period=self.cfg['sync_period'],pairs=self.cfg['sync_pairs'])
        return result

    def drain_events(self):
        events=self.events;self.events=[];return events
