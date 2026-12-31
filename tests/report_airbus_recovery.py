"""Evaluate centred-input longitudinal recovery from production telemetry."""
import csv
import sys
from pathlib import Path



def stream(path):
    with path.open(newline='') as f:
        rows = csv.reader(f)
        header = next(rows)
        for row in rows:
            yield dict(zip(header, row))


def measure(path):
    keys = ('seconds cas_kt vls_kt sensor_q_Pa alpha_deg alpha_prot_deg alpha_max_deg pitch_deg '
            'q_degps vertical_mps altitude_m elevator_actual_deg stabiliser_deg pitch_I nz_measured '
            'effective_pct kinetic_Jkg potential_Jkg flags auto_ths_rate_degps sensor_valid terrain_clearance_m').split()
    data = []
    with path.open(newline='') as f:
        rows = csv.reader(f)
        header = next(rows)
        index = [header.index(k) for k in keys]
        recovery = [header.index(k) for k in ('unload_g', 'recovery_deg') if k in header]
        for row in rows:
            if float(row[0]) >= 2:
                data.append(tuple(float(row[i]) for i in index) + (any(abs(float(row[i])) > .001 for i in recovery),))
    t,v,vl,dyn,al,pr,mx,ph,q,vs,h,el,trim,inte,g,cmd,ke,pe,flags,rate,valid,clear,active = zip(*data)
    margin = [x-y for x,y in zip(v,vl)]
    energy = [x+y for x,y in zip(ke,pe)]
    def duration(f):
        return sum(t[i]-t[i-1] for i in range(1,len(t)) if f(i))
    events = sum(bool(int(b)&1) and not int(a)&1 for a,b in zip(flags,flags[1:]))
    start = len(t)-1
    for i in reversed(range(len(t))):
        if (margin[i]<2 or al[i]>=pr[i] or abs(q[i])>=1 or abs(vs[i])>=5 or
                abs(el[i])>=34.9 or int(flags[i])&1 or abs(rate[i])>.1 or not valid[i] or active[i]):
            break
        start=i
    j=next(i for i,x in enumerate(t) if x>=t[-1]-30)
    variation=max(cmd[j:])-min(cmd[j:])
    slope=(energy[-1]-energy[j])/max(.01,t[-1]-t[j])
    settled=t[-1]-t[start]
    good=(settled>=30 and variation<=10 and slope>=-20 and max(map(abs,ph))<45 and min(vs)>-20)
    return dict(case=path.stem,seconds=t[-1],minCAS=min(v),minMargin=min(margin),minQ=min(dyn),
                peakAlpha=max(al),peakPitch=max(ph),minPitch=min(ph),peakRate=max(map(abs,q)),
                belowVLS=duration(lambda i:margin[i]<0),aboveProt=duration(lambda i:al[i]>pr[i]),
                aboveMax=duration(lambda i:al[i]>mx[i]),minG=min(g),maxG=max(g),
                elevatorStop=duration(lambda i:abs(el[i])>=34.99),integralLimit=duration(lambda i:abs(inte[i])>=7.999),
                invalidSeconds=duration(lambda i:not valid[i]),minClearance=min(clear),heightChange=h[-1]-h[0],minVS=min(vs),entries=events,
                finalCAS=v[-1],finalMargin=margin[-1],finalAlpha=al[-1],finalPitch=ph[-1],finalVS=vs[-1],
                finalTrim=trim[-1],finalThrottle=cmd[-1],last30Range=variation,last30Power=slope,
                finalBand_s=settled,screen=good)


if __name__=='__main__':
    for arg in sys.argv[1:]:
        for file in sorted((Path(arg)/'Telemetry').glob('*Drop*.csv')):
            x=measure(file)
            print(Path(arg).name,file.stem[:4],file.stem[27:],*[round(x[k],2) for k in
                  'seconds minCAS peakAlpha peakPitch minVS finalMargin finalVS finalPitch finalBand_s'.split()])
