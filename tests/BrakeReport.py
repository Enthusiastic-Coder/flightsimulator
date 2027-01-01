"""Stream D2 CSV. No implicit historical path or release substitution."""
import csv
import itertools
import math
from pathlib import Path
import sys


def read(path):
    with path.open(newline='') as f:
        yield from csv.DictReader(f)


def groups(path, field='case'):
    for key, group in itertools.groupby(read(path),lambda row:row[field]):
        yield key,list(group)


def write(path,rows):
    rows=list(rows)
    if not rows:
        return
    with path.open('x',newline='') as f:
        out=csv.DictWriter(f,fieldnames=list(rows[0]))
        out.writeheader()
        out.writerows(rows)


def value(r,key):
    return float(r[key])


def rms(series):
    return math.sqrt(sum(x*x for x in series)/max(1,len(series)))


def wrap(d):
    return (d+180)%360-180


def roads(root,tag):
    folder=root/tag
    columns=(root/'Plans/Columns.txt').read_text().strip().split(',')
    plan={r['name']:r for r in csv.DictReader(open(root/'Plans'/(tag+'.csv')),fieldnames=columns)}
    dyn=iter(groups(folder/'Dynamics.csv'))
    chassis=iter(groups(folder/'Chassis.csv'))
    for name,rows in groups(folder/'Motion.csv'):
        spec=plan[name]
        spec['seed']=spec.pop('yaw')
        ck,ch=next(chassis)
        assert ck==name and len(ch)==len(rows)
        patches=[]
        if int(spec['mode']):
            pk,patches=next(dyn)
            assert pk==name and len(patches)==4*len(rows)
        start=next((i for i,r in enumerate(rows) if value(r,'t')>=2),len(rows)-1)
        stop=next((i for i in range(start,len(rows)) if value(rows[i],'speed')<=.5),None)
        end=len(rows)-1 if stop is None or not float(spec['speed']) else stop
        a=rows[start:end+1]
        def delta(r,key):
            return value(r,key)-value(a[0],key)
        path=yaw=absolute=peakDecel=0
        for r,s in zip(a,a[1:]):
            dt=value(s,'t')-value(r,'t')
            path+=math.hypot(value(s,'x')-value(r,'x'),value(s,'z')-value(r,'z'))
            dy=math.degrees(.5*(value(r,'yaw')+value(s,'yaw'))*dt)
            yaw+=dy
            absolute+=abs(dy)
            peakDecel=max(peakDecel,(value(r,'speed')-value(s,'speed'))/dt)
        last=patches[-4:]
        def peak(k):
            return max((value(p,k) for p in last),default='')
        locks=sorted((value(p,'lock'),p['id']) for p in last if value(p,'lock')>=0)
        rad=[value(r,'r')-value(r,'target') for r in a]
        axles=[]
        for i in range(start,min(end,len(rows)-1)):
            data=patches[i*4:i*4+4]
            weight=sum(value(p,'N') for p in data)
            if weight and 2.5<value(rows[i],'t')<5:
                axles.append(sum(value(p,'N') for p in data if 'Front' in p['id'])/weight)
        pulse=min(range(len(ch)),key=lambda i:abs(value(ch[i],'t')-3))
        elapsed=delta(a[-1],'t')
        # Historical 4F-D protocol. Interpolate the 0.5 m/s crossing.
        dist=0
        half=''
        for x,y in zip(rows,rows[1:]):
            t0,t1,v0,v1=map(float,[x['t'],y['t'],x['speed'],y['speed']])
            if t1<=2 or half:
                continue
            t=max(2,t0)
            dv=(v1-v0)/(t1-t0)
            if v1<=.5 and dv<0 and v0>=.5:
                t1+=(.5-v1)/dv
                half=t1-2
            dist+=(t1-t)*(v0+dv*((t+t1)*.5-t0))
        tail=rows[start:]
        fullYaw=math.degrees(sum(.5*(float(x['yaw'])+float(y['yaw']))*
                               (float(y['t'])-float(x['t'])) for x,y in zip(tail,tail[1:])))
        yield dict(group=tag,**spec,leafHz=int(spec['hz'])*int(ch[-1]['leaves']),
                   achievedT=value(rows[-1],'t'),entry=value(a[0],'speed'),
                   stopped=int(stop is not None and abs(float(spec['speed']))>0),
                   path=path,forward=-delta(a[-1],'z')*int(spec['dir']),time=elapsed,
                   meanDecel=(value(a[0],'speed')-value(a[-1],'speed'))/max(elapsed,1e-9),
                   peakDecel=peakDecel,departure=max(abs(delta(r,'x')) for r in a),
                   stopRMS=rms(rad),rmsAll=rms([value(r,'r')-value(r,'target') for r in rows]),
                   peakYaw=max(abs(math.degrees(value(r,'yaw'))) for r in a),
                   yaw=yaw,absYaw=absolute,heading=wrap(value(ch[end],'heading')-value(ch[start],'heading')),
                   heading3=wrap(value(ch[pulse],'heading')-value(ch[start],'heading')),
                   fullYaw=fullYaw,distance=dist if half!='' else '',half=half,
                   RMS10=rms([value(r,'r')-value(r,'target') for r in rows if value(r,'t')<=10.00001]),
                   endSpeed=value(rows[-1],'speed'),after=math.hypot(value(rows[-1],'x')-value(a[-1],'x'),value(rows[-1],'z')-value(a[-1],'z')),
                   lockSequence=' '.join(f'{k}@{v:.5f}' for v,k in locks),
                   duration=peak('lockedSeconds'),grip=peak('peakGrip'),gain=value(ch[-1],'netGainJ'),
                   axle=sum(axles)/len(axles) if axles else '',heat=sum(value(p,'heatJ') for p in last),
                   work=sum(value(p,'workJ') for p in last),residual=last[0]['residualJ'] if last else '',
                   torqueError=peak('torqueExcess'),angularError=peak('angularError'),
                   missingSpinNs=ch[-1]['missingSpinNs'],iterations=max(int(c['iterations']) for c in ch),
                   minLoad=min(int(r['loaded']) for r in rows))


def energy(r):
    return sum(value(r,k) for k in ('KE','rotJ','spinJ','springJ','stopJ','gravityJ'))


def loops(path,plan,arcs=None):
    specs={r[0]:r for r in csv.reader(plan.open())}
    for name,rows in groups(path/'Motion.csv','id'):
        c=specs[name]
        loop=[r for r in rows if int(r['part'])==1 and int(r['loaded'])]
        top=min(loop,key=lambda r:abs(value(r,'angle')-180)) if loop else None
        inv=any(value(r,'up')<-.98 and 150<value(r,'angle')<210 for r in loop)
        out=next((r for r in rows if int(r['part'])==2 and value(r,'up')>.85 and int(r['loaded'])
                  and value(r,'entry') and value(r,'angle')>=350 and top and value(r,'t')>value(top,'t')),None)
        loss=next((r for r in rows if value(r,'maxAir')>0),None)
        ok=bool(out and inv and not value(out,'maxAir') and not value(out,'structureNs')
                and max(value(r,'angle') for r in loop)>340)
        if arcs is not None and loop:
            for angle in range(0,361,45):
                r=min(loop,key=lambda r:abs(value(r,'angle')-angle))
                if abs(value(r,'angle')-angle)<6:
                    arcs.append(dict(batch=path.name,requested=angle,**r))
        end=rows[-1]
        cut=out or end
        delta=energy(cut)-energy(rows[0])
        work=sum(value(cut,k)-value(rows[0],k) for k in ['tyreJ','dampingJ','driveJ','brakeJ'])
        yield dict(batch=path.name,id=name,preset=c[1],start=c[3],initial=c[4],hz=c[5],leaf=rows[0]['leaf'],
                   I=c[13] if len(c)>13 else '0',entry=float(end['entry'])*3.6,continuous=int(ok),
                   apex=value(top,'speed') if inv else '',topN=value(top,'N') if inv else '',
                   minLoaded=min(int(r['loaded']) for r in loop) if loop else '',
                   lossTime=loss['t'] if loss else '',lossAngle=loss['angle'] if loss else '',
                   firstKE=rows[0]['KE'],firstSpin=rows[0]['spinJ'],topSpin=top['spinJ'] if inv else '',
                   topKE=top['KE'] if inv else '',delta=delta,work=work,residual=delta-work,
                   stopJ=cut['stopJ'],drive=cut['driveJ'],structure=cut['structureNs'],bottom=cut['bottom'],
                   landing=end['landingNs'],impact=end['impact'],air=end['maxAir'],end=end['t'])


if __name__=='__main__':
    root=Path(sys.argv[1])
    write(root/'CaseResults.csv', (row for tag in sys.argv[2:] for row in roads(root,tag)))
