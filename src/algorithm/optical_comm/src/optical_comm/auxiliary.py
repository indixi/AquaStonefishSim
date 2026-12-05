"""Leased local lamp override. Data TX always has priority in the ROS adapter."""
import math


class AuxiliaryLights:
    def __init__(self):
        self.command={'mode':'off','key':''};self.started=0.;self.expires=0.
        self._green_output=False;self._completion_sent=False

    def accept(self,command,now,not_before=None):
        c=dict(command);mode=c.get('mode')
        if mode not in ('off','listen','beacon','pulse','sync') or not isinstance(c.get('key'),str):raise ValueError('invalid auxiliary command')
        if mode=='beacon' and c.get('color') not in ('BLUE','GREEN'):raise ValueError('invalid beacon color')
        if mode=='pulse':
            for key in ('off_seconds','green_seconds','tail_seconds'):
                v=c.get(key)
                if type(v) not in (int,float) or not math.isfinite(v) or not .05<=v<=5:raise ValueError('invalid pulse duration')
        if mode=='sync':
            if type(c.get('pairs')) is not int or not 2<=c['pairs']<=8:raise ValueError('invalid sync pair count')
            if type(c.get('period')) not in (int,float) or not math.isfinite(c['period']) or not .05<=c['period']<=1:raise ValueError('invalid sync period')
        if c!=self.command:
            self.started=max(now,now if not_before is None else not_before)
            self._green_output=False;self._completion_sent=False
        self.command=c;self.expires=now+1.

    def output(self,now,symbol):
        """Called only after the adapter applies our lamp output, not data TX."""
        if not self.monitoring(now) or self.command['mode']!='pulse':return None
        t=now-self.started;c=self.command
        if c['off_seconds']<=t<c['off_seconds']+c['green_seconds'] and symbol=='GREEN':
            self._green_output=True
        if (not self._completion_sent and self._green_output and symbol=='OFF'
                and t>=c['off_seconds']+c['green_seconds']+c['tail_seconds']):
            self._completion_sent=True
            return c['key']
        return None

    def monitoring(self,now):return now<self.expires and self.command['mode']!='off'

    def pulse_active(self,now):
        return (self.monitoring(now) and self.command['mode'] in ('pulse','sync') and
                now-self.started<(2*self.command['period']*self.command['pairs'] if self.command['mode']=='sync' else sum(self.command[k] for k in ('off_seconds','green_seconds','tail_seconds'))))

    def symbol(self,now):
        if not self.monitoring(now):return 'OFF'
        if self.command['mode']=='beacon':return self.command['color']
        if self.command['mode']=='sync':
            t=now-self.started
            return 'BLUE' if 0<=t<2*self.command['period']*self.command['pairs'] and int(t/self.command['period'])%2==0 else 'OFF'
        if self.command['mode']=='pulse':
            t=now-self.started;start=self.command['off_seconds']
            if start<=t<start+self.command['green_seconds']:return 'GREEN'
        return 'OFF'
