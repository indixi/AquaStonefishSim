"""ROS-free time mapping shared by the recorder and offline tests."""
import colorsys
ROBOTS = ('leader', 'follower_1', 'follower_2')
ROWS = ([r+' / planned' for r in ROBOTS] +
        [r+' / commanded' for r in ROBOTS] +
        [r+' / applied '+s for r in ROBOTS for s in ('left','right')] +
        [r+' / '+s for r in ROBOTS for s in ('camera','normalized','decode','state')])
COLORS = dict(BLUE='#398bff', GREEN='#36d18b', OFF='#465164', UNKNOWN='#ffb454',
              BLUE_CYAN='#39baff', CYAN_GREEN='#36d1a7',
              ERROR='#ff5c72', TX_PAUSED='#a68de0', RX_DISABLED='#716584',
              SETTLING='#716584', BACKGROUND='#716584', NO_DATA='#252f40')


def image_name(robot, secs, nsecs):
    if robot not in ROBOTS: raise ValueError('unknown robot')
    return '{}_{}_{:09d}.jpg'.format(robot, int(secs), int(nsecs))


def trace_gaps(last, event):
    if 'seq' not in event or 'boot' not in event: return 0
    key = (event['robot'], event['boot'], event.get('side') if event.get('kind')=='applied' else 'optical')
    seq = event['seq']; previous = last.get(key, 0)
    last[key] = max(seq, previous)
    return max(0, seq-previous-1)


def rows_for_event(e):
    robot, kind = e.get('robot'), e.get('kind')
    if robot not in ROBOTS: return []
    t = e['stamp']
    def row(name, value, start=t, end=None, hold=False):
        return dict(row=robot+' / '+name, value=value, start=start,
                    end=start+.035 if end is None else end, hold=hold,
                    gap_before=e.get('trace_gap_before',0))
    if kind == 'tx_plan':
        return [row('planned',symbol,t+i*e['period'],t+(i+1)*e['period'])
                for i,symbol in enumerate(e['symbols'])]
    if kind == 'light_command':return [row('commanded',e['symbol'],end=t+1.5,hold=True)]
    if kind == 'applied':
        rgb=e.get('rgb',[0,0,0])
        if not e.get('on') or e.get('brightness',0)<=0: symbol='OFF'
        elif not e.get('appearance_supported'): symbol='UNKNOWN'
        else:
            hue,saturation,_=colorsys.rgb_to_hsv(*rgb)
            centers={'BLUE':240.,'BLUE_CYAN':200.,'CYAN_GREEN':160.,'GREEN':120.}
            distance={s:abs((hue*360-h+180)%360-180) for s,h in centers.items()}
            symbol=min(distance,key=distance.get)
            if saturation<.01 or distance[symbol]>15.:symbol='UNKNOWN'
        return [row('applied '+e['side'],symbol,end=t+1.5,hold=True)]
    if kind == 'camera':
        t=e.get('camera_stamp',t)
        gate=e['gate']; active=gate=='CLASSIFIED'
        return [row('camera',e.get('raw_symbol','UNKNOWN') if active else gate,t,t+.05),
                row('normalized',e.get('normalized_symbol','UNKNOWN') if active else gate,t,t+.05)]
    if kind in ('rx_window','sync_window'):
        offset=e['stamp']-e['mono']
        symbol=(e.get('picked') or 'ERROR') if kind=='rx_window' else ('SYNC' if e['matched'] else 'ERROR')
        return [row('decode',symbol,e['start']+offset,e['end']+offset)]
    if kind=='state': return [row('state',e['state'],end=t+1.5,hold=True)]
    if kind=='rx_error': return [row('decode','ERROR',end=t+.05)]
    return []


def visible_rows(records, start, end):
    """Clip hold rows at the next update; never carry a stale camera indefinitely."""
    result=[]; holds={}
    for event in records:
        for value in event.get('rows',[]):
            item=dict(value)
            if item.get('hold'):
                previous=holds.get(item['row'])
                if previous:
                    previous['end']=min(previous['end'],previous['start']+.035 if item.get('gap_before') else item['start'])
                holds[item['row']]=item
            result.append(item)
    return [v for v in result if v['end']>=start and v['start']<=end]
