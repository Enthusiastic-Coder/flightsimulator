"""4F-G. Stream synchronized 10 Hz records, preserve censoring and bypass."""
import csv
import math
from pathlib import Path
import sys
import BrakeReport as br


def results(root, tag):
    folder = root / tag
    motion = br.groups(folder / 'Motion.csv')
    pressure = br.groups(folder / 'Pressure.csv')
    for row in br.roads(root, tag):
        case, m = next(motion)
        assert case == row['name']
        def get(k):
            return [float(x[k]) for x in m]
        t, v = get('t'), get('speed')
        start = next(i for i,x in enumerate(t) if x>=2)
        end = min(range(start,len(t)),key=lambda i:abs(t[i]-t[start]-row['time']))
        r = [float(x['r'])-float(x['target']) for x in m]
        row.update(radEnd=r[end],radLast=r[-1],inward=min(r[start:end+1]),outward=max(r[start:end+1]),
                   lateral=float(m[end]['x'])-float(m[start]['x']),
                   coastPath=sum(math.hypot(float(x['x'])-float(y['x']),float(x['z'])-float(y['z']))
                                 for x,y in zip(m,m[1:start+1])),
                   v3=v[min(range(len(t)),key=lambda i:abs(t[i]-3))],
                   near=int(max(x for x,s in zip(v,t) if s>=t[-1]-.5)<=.02),
                   early=int(t[-1]<int(row['seconds'])-.01),
                   drift60=math.hypot(float(m[-1]['x'])-float(m[50]['x']),float(m[-1]['z'])-float(m[50]['z'])) if t[-1]>=65 else '')
        data=[]
        if row.get('dist'):
            key,data=next(pressure)
            assert key==case and len(data)==4*len(m)
        last=data[-4:]
        def total(k):
            return sum(float(x[k]) for x in last)
        def peak(k):
            return max((float(x[k]) for x in last),default='')
        eligible=total('eligible')
        row.update(wheelSec=total('locked') if last else '',worst=peak('locked'),severe=total('severe') if last else '',
                   rmsExcess=math.sqrt(total('excess')/eligible) if eligible else '',
                   refRMSE=math.sqrt(total('estError')/eligible) if eligible else '',
                   cycles=total('cycles') if last else '',active=total('active') if last else '',
                   firstDump=min((float(x['first']) for x in last if float(x['first'])>=0),default=''),
                   recover=peak('recovery'),missed=total('missed') if last else '',ticks=peak('ticks'),
                   minDt=peak('minDt'),maxDt=peak('maxDt'),maxP=max((float(x['pressure']) for x in data),default=''),
                   excessNm=max((abs(float(x['torque']))-float(x['allowance']) for x in data),default=''),
                   releaseP=max((float(x['pressure']) for x in data if float(x['pedal'])==0),default=''))
        yield row


if __name__=='__main__':
    root=Path(sys.argv[1])
    for tag in sys.argv[2:]:
        br.write(root/(tag+'Summary.csv'), results(root,tag))
