"""Stage J2 reducers. Run once on closed log and CSV files in a fresh job."""
import sys,math,itertools
from pathlib import Path
from collections import defaultdict
import BrakeReport as br

O=Path(sys.argv[1])
fields='step event variant index wheel t dt rx ry rz nx ny nz depth projection stroke k c vn after j stopJ x y initial spin inertia meff hx hy hz U0 U1 stopWork damp work heat sliding support error iterations target b brake radius vx vy vz jx jy jz'.split()
wh='step t leaf dt name clearance compression stroke separator rate N spin nx ny nz'.split()
def unpack(line,keys):
    a=line.strip().split(',')[1:]
    assert len(a)==len(keys)
    return dict(zip(keys,[float(v) if k!='name' else v for v,k in zip(a,keys)]))

def reduce(tag):
    src=O/tag/'Telemetry'
    def rows(end):return br.read(next(src.glob('*_'+end+'.csv')))
    phase=next(br.read(O/tag/'PhaseSummary.csv'))
    data=list(rows('On'))
    leaves=list(rows('Leaves'))
    hard=[r for r in leaves if float(r['stop'])>1]
    pods=[r for r in leaves if 'pod' in r['name']]
    dp=dh=deficit=0.
    for count,r in enumerate(rows('Rotation'),1):
        dt=float(r['h'])
        dp=max(dp,float(r['Jerr']))
        dh=max(dh,float(r['Herr']))
        deficit=max(deficit,math.hypot(*(float(r['deficit'+k]) for k in 'xyz')))
    def episodes(a):
        v=sorted(set(round(float(r['t'])/dt)+int(r['leaf']) for r in a))
        return sum(y>x+1 for x,y in zip([-100],v))
    def impulse(a):return sum(float(r['stop'])*float(r['dt']) for r in a)
    def high(a,k):return max((r[k] for r in a),default=0.)
    def tot(a,k):return sum(r[k] for r in a)
    w=defaultdict(list)
    active=[];shadow=[]
    for line in (O/(tag+'.log')).open(errors='replace'):
        if line.startswith('WH,'):
            x=unpack(line,wh)
            x['end']=x['t']+x['leaf']*x['dt']
            x['demand']=max(0.,-x['clearance'])/max(.2,x['ny'])
            x['overflow']=max(0.,x['demand']-x['stroke'])
            x['bump']=max(0.,x['compression']-.8*x['stroke'])
            w[x['name']].append(x)
        if line.startswith('TR,'):
            x=unpack(line,fields)
            (active if not x['event'] else shadow).append(x)
    wheels=[a for rows_ in w.values() for a in rows_]
    first=next((x for x in sorted(wheels,key=lambda x:x['step']) if x['overflow']>0),None)
    hull=next((x for x in active if not x['wheel'] and x['j']>0),None)
    centres=[x['t'] for x in (first,hull) if x]
    if hard:centres.append(float(max(hard,key=lambda x:float(x['stop']))['t']))
    nz=[float(x['nz']) for x in data]
    ip=nz.index(max(nz))
    centres.append(float(data[ip]['seconds']))
    def near(t):return any(abs(t-u)<.12 for u in centres)
    main=tag in ('WideB0','WideB1','WideB2','NarrowB0','NarrowB1','NarrowB2','WideA','NarrowA')
    for name,a in w.items():
        gear.append(dict(run=tag,name=name,stroke=a[0]['stroke'],firstExcess=next((x['end'] for x in a if x['overflow']>0),''),
            demand=high(a,'demand'),travel=high(a,'compression'),separator=high(a,'separator'),bump=high(a,'bump'),
            excess=high(a,'overflow'),secondsAtLimit=sum(x['dt'] for x in a if x['compression']>=x['stroke']-1e-7),
            peakN=high(a,'N'),normalNs=sum(x['dt']*x['N'] for x in a)))
        if main:window.extend(dict(run=tag,**x) for x in a if near(x['t']))
    if main:
        traces.extend(dict(run=tag,**x) for x in active if near(x['t']))
        for x in data:
            if near(float(x['seconds'])):
                phases.append(dict(run=tag,**{k:x[k] for k in 'seconds nz vertical_speed_mps pitch_deg pitch_rate_degps spoiler_deg spoiler_target nose_loaded main_loaded ground_pitch_Nm aero_pitch_Nm auto_status'.split()}))
    common.extend(dict(run=tag,**x) for x in shadow)
    batches=[x for x in active if x['index']==0]
    for step,g in itertools.groupby(active,key=lambda r:r['step']):
        a=list(g);x=a[0]
        energy=x['work']+tot(a,'U1')-tot(a,'U0')-x['support']
        hardWork=sum(.5*r['j']*(r['vn']+r['after']) for r in a if not r['wheel'])
        if main or ((x['iterations']==128 or energy>.01) and not tag.startswith(('Final','Repeat'))):
            ledger.append(dict(run=tag,step=step,t=x['t'],dt=x['dt'],work=x['work'],dU=tot(a,'U1')-tot(a,'U0'),
                net=energy,stopWork=tot(a,'stopWork'),hardWork=hardWork,damper=tot(a,'damp'),heat=x['heat'],sliding=x['sliding'],
                balance=energy+tot(a,'damp')+x['heat']+x['sliding']-hardWork-tot(a,'stopWork'),
                iterations=x['iterations'],error=x['error'],stopNs=tot(a,'stopJ'),wheelNs=sum(r['j'] for r in a if r['wheel']),
                structuralNs=sum(r['j'] for r in a if not r['wheel']),**{k:tot(a,k) for k in 'jx jy jz hx hy hz'.split()}))
    rate=1/float(data[1]['seconds']) if float(data[0]['seconds'])==0 else 1/(float(data[1]['seconds'])-float(data[0]['seconds']))
    width=round(rate*.1)
    hist.append(dict(run=tag,status=phase['status'],seconds=phase['seconds'],leaves=count,Hz=1/dt,
        nose=phase['first_nose_s'],main=phase['first_main_s'],peakG=phase['peak_nz'],peakTime=data[ip]['seconds'],
        max100ms=max(sum(nz[i:i+width])/width for i in range(len(nz)-width+1)),
        rebound1s=max(float(r['vertical_speed_mps']) for r in data[ip:ip+round(rate)]),
        firstExcess=first['end'] if first else '',gear=first['name'] if first else '',maxDemand=high(wheels,'demand'),
        maxTravel=high(wheels,'compression'),maxExcess=high(wheels,'overflow'),stopNs=tot(active,'stopJ'),
        peakStopN=max((r['stopJ']/r['dt'] for r in active),default=0),peakStorage=high(active,'U0'),
        structuralNs=impulse(hard),episodes=episodes(hard),firstHard=hard[0]['t'] if hard else '',
        features=' '.join(sorted(set(x['name'] for x in hard))),podNs=impulse(pods),
        podExcess=max([0.]+[.1-float(x['gap'])-float(x['separator']) for x in pods]),
        exhausted=sum(x['iterations']==128 for x in batches),batches=len(batches),error=high(batches,'error'),
        maxDP=dp,maxDH=dh,deficit=deficit,
        **{k:tot(active,k) for k in 'hx hy hz'.split()}))

gear=[];window=[];traces=[];phases=[];hist=[];common=[];ledger=[]
for path in sorted(O.glob('*/PhaseSummary.csv')):
    tag=path.parent.name
    if tag.startswith(('Wide','Narrow','Mass','Clock','Final','Repeat')):reduce(tag)
for name,a in zip('Gear TravelWindow Reactions PhaseWindow Trajectories Frozen Energy'.split(),[gear,window,traces,phases,hist,common,ledger]):
    br.write(O/(name+'.csv'),a)
