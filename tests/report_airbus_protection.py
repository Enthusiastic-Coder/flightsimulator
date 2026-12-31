"""Summarise protection-off and protection-on calibration directories."""
import csv
import sys
from pathlib import Path
from collections import Counter


def metrics(p):
    """Use the historical t >= 2 s window. Weight durations by actual trace intervals."""
    fields='seconds cas_kt vls_kt alpha_deg alpha_prot_deg alpha_max_deg pitch_deg q_degps nz_measured sensor_q_Pa altitude_m vertical_mps elevator_actual_deg pitch_I stabiliser_deg thrust_N effective_pct'.split()
    z={k:[] for k in fields}
    event=''
    active=False
    with p.open(newline="") as stream:
        reader=csv.reader(stream)
        header=next(reader)
        cols=[header.index(k) for k in fields]
        ap,reason,mode=[header.index(k) for k in ("ap_active","ap_reason","at_mode")]
        for row in reader:
            if float(row[0])<2:
                continue
            if row[ap]=='1':
                active=True
            elif active and not event:
                event=row[0]+' '+row[reason]
            for k,index in zip(fields,cols):
                z[k].append(float(row[index]))
    if not z['seconds']:
        return dict(group=p.parents[1].name,test=p.stem)
    t,v,vl,al,pr,mx,ph,q,g,dyn,h,vs,el,inte,trim,th,cmd=z.values()
    margin=[x-y for x,y in zip(v,vl)]
    def dur(f):
        return sum(t[i]-t[i-1] for i in range(1,len(t)) if f(i))

    last=max((i for i in range(len(t)) if margin[i]<0 or al[i]>pr[i] or abs(q[i])>1 or abs(vs[i])>5),default=-1)
    return dict(
        group=p.parents[1].name, test=p.stem, end_s=t[-1],
        minCAS=min(v), minVLSmargin=min(margin), minQ=min(dyn),
        peakAlpha=max(al), peakPitch=max(ph), minPitch=min(ph),
        aboveProt_s=dur(lambda i: al[i]>pr[i]), aboveMax_s=dur(lambda i: al[i]>mx[i]),
        belowVLS_s=dur(lambda i: margin[i]<0),
        maxG=max(g), minG=min(g), peakAbsPitchRate=max(map(abs,q)), maxDown=max(el),
        atStop_s=dur(lambda i: abs(el[i])>=34.99), atIlimit_s=dur(lambda i: abs(inte[i])>=7.999),
        minAlt=min(h), drop_m=h[0]-min(h), gain_m=max(h)-h[0],
        minVS=min(vs), finalVS=vs[-1], finalCAS=v[-1], finalAlpha=al[-1],
        trimFinal=trim[-1], peakThrust=max(th), maxCmd=max(cmd), APexit=event, ATend=row[mode],
        settledFrom=t[last+1] if last+1<len(t) and t[-1]-t[last+1]>=10 else '')


def summarise(root):
    records=[]
    for group in ('Off','On'):
        with (root/group/'Cases.csv').open(newline="") as manifest:
            for case in csv.DictReader(manifest):
                path=root/group/'Telemetry'/(case['test']+'.csv')
                row=metrics(path) if path.exists() else dict(group=group,test=case['test'])
                row.update(status=case['status'],reason=case['detail'])
                records.append(row)
    with (root/'RecoverySummary.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream, list(dict.fromkeys(k for row in records for k in row)))
        writer.writeheader()
        writer.writerows(records)
    print(Counter((r['group'],r['status']) for r in records))

if __name__=='__main__':
    summarise(Path(sys.argv[1]))
