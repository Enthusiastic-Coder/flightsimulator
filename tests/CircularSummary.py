"""Summarise Stage 4F-B raw CSVs. No GUI, no external packages."""
import collections
import csv
import hashlib
import math
import statistics
import sys
from pathlib import Path

vehicles=['Audi','SR22','A320','A380','Harrier']
centre=(-1750+25/math.tan(math.pi/218),25)


def read(p):
    with p.open(encoding='utf-8-sig', newline='') as f:
        yield from csv.DictReader(f)


def save(p, rows, empty=()):
    rows=list(rows)
    with p.open('w',newline='',encoding='utf8') as f:
        w=csv.DictWriter(f,list(dict.fromkeys(k for row in rows for k in row)) or list(empty))
        w.writeheader()
        w.writerows(rows)


def sha(p):
    with p.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def match(a,b):
    return dict(file=str(a.parent.name+'/'+a.name),sha=sha(a),repeat=sha(b),identical=int(sha(a)==sha(b)))


def numeric(row):
    return {k:(float(v) if v and k not in ['id','case','kind'] else v) for k,v in row.items()}


def groups(path):
    data=collections.defaultdict(list)
    for row in read(path):
        data[row['case'],int(row['hz'])].append(numeric(row))
    return data


def rms(a):
    return math.sqrt(statistics.mean(v*v for v in a))


def summarise(vehicle,key,trajectory,wheels,events):
    name,hz=key
    first,last=trajectory[0],trajectory[-1]
    r0=first['target']
    angles=[math.atan2(x['z']-centre[1],x['x']-centre[0]) for x in trajectory]
    arc=sum(math.remainder(b-a,math.tau) for a,b in zip(angles,angles[1:]))
    structural=[x for x in events if x['kind']=='structural_Ns']
    clips=sum(x['kind']=='limiter' for x in events)
    guard=any(x['kind']=='stop' for x in events)
    excess=0
    low=0
    for x in trajectory:
        low=low+1 if x['loaded']<4 else 0
        excess=max(excess,low)
    drift=rms(x['r']-r0 for x in trajectory)
    speed=rms(x['speed']-first['speed'] for x in trajectory)
    turns=abs(arc/math.tau)
    valid=all(x['valid'] and all(math.isfinite(v) for v in x.values() if isinstance(v,float)) for x in trajectory)
    complete=turns>=1 and min(x['r'] for x in trajectory)>1576.1 and max(x['r'] for x in trajectory)<1734.5
    outcome='sampled'
    if name.startswith('lap') and name!='lapStress':
        outcome='controlled lap' if complete and drift<10 and speed<3 and excess<=5 else 'geometric lap' if complete else 'incomplete lap'
    if guard:outcome='screen stop'
    if structural or clips:outcome='structural / limiter'
    if not valid:outcome='invalid'
    gaps=[x for x in trajectory if not x['loaded']]
    loaded=[x for x in trajectory if x['loaded']]
    tail=trajectory[-10:]
    times=[x['t'] for x in trajectory if x['speed']<.5 and x['t']>2]
    distance=sum((b['t']-a['t'])*(b['speed']+a['speed'])/2 for a,b in zip(trajectory,trajectory[1:]) if a['t']>=2 and (not times or b['t']<=times[0]))
    return dict(vehicle=vehicle,case=name,hz=hz,seconds=last['t'],status=outcome,valid=int(valid),guard=int(guard),
                mass=last['weightN']/9.80665,laps=turns,radialRms=drift,peakDrift=max(abs(x['r']-r0) for x in trajectory),
                finalDrift=last['r']-r0,v0=first['speed'],v1=last['speed'],speedRms=speed,
                vPeak=max(x['speed'] for x in trajectory),aInMean=statistics.mean(x['inwardAcceleration'] for x in trajectory),
                idealMean=statistics.mean(x['speed']**2/x['r'] for x in trajectory),
                yawAbsMean=statistics.mean(abs(x['yaw']) for x in trajectory),
                yawIdeal=statistics.mean(x['speed']/x['r'] for x in trajectory),
                peakAbsA=max(abs(x['inwardAcceleration']) for x in trajectory),
                peakAbsRoll=max(abs(x['roll']) for x in trajectory),finalRoll=last['roll'],pitch=last['pitch'],
                firstLoad=loaded[0]['t'] if loaded else '',firstClear=gaps[0]['t'] if gaps else '',
                loadEnd=statistics.mean(x['load'] for x in tail),lastLoadFraction=last['load']/last['weightN'],
                peakWheelN=max(x['load'] for x in wheels),peakCompression=max(x['compression'] for x in wheels),
                peakUtil=max(x['util'] for x in wheels),overCircle=sum(x['util']>1.001 for x in wheels),
                peakSide=max(abs(x['side']) for x in wheels),stopTime=times[0] if times and name.endswith('Brake') else '',
                brakeDistance=distance if times and name.endswith('Brake') else '',
                peakAeroUp=max((x['aeroUp'] for x in trajectory if x['aeroUp']!=''),default=''),
                finalVy=last['vy'],endHeight=last['height'],initialHeight=first['height'],specificEnergyChange=last['energy']-first['energy'],
                peakImpulseError=max(x['residual'] for x in trajectory),structuralSamples=len(structural),
                structuralAbsNs=sum(x['value'] for x in structural),limitSamples=clips)


def generate(d):
    # When both runs exist, Final is the earlier SDK-frame comparator.
    f=d/'Corrected' if (d/'Corrected').is_dir() else d/'Final'
    summary=[]
    transfers=[]
    traces=[]
    compare=[match(f/'SurfaceRun.csv',f/'SurfaceRepeat.csv')]
    compare.extend(match(a,d/'RepeatReference'/a.name) for a in sorted((d/'Reference').glob('*.csv')))
    events=[]
    for vehicle in vehicles:
        folder=f/('Run'+vehicle)
        compare.extend(match(folder/n,f/('Repeat'+vehicle)/n) for n in ['Motion.csv','Wheels.csv','Events.csv','Placement.csv'])
        track,tyres,hits=[groups(folder/name) for name in ['Motion.csv','Wheels.csv','Events.csv']]
        for key,t in track.items():
            w=tyres[key]
            summary.append(summarise(vehicle,key,t,w,hits[key]))
            events.extend(dict(vehicle=vehicle,**x) for x in hits[key])
            if key[1]==60:
                for tire in [x for x in w if x['t']==w[-1]['t']]:
                    transfers.append(dict(vehicle=vehicle,**tire))
                if key[0] in ('ride','planeCross','park','partial','launch','touch','vector','conventional','gust1','lapCW','lapCCW','lapSlow','landing'):
                    traces.extend(dict(vehicle=vehicle,**x) for x in t)
        save(d/(vehicle+'CircularRunway.csv'),(x for x in summary if x['vehicle']==vehicle))
    save(d/'DeterminismComparison.csv',compare)
    save(d/'Dynamic.csv',summary)
    save(d/'SuspensionLoadTransfer.csv',transfers)
    save(d/'WheelContactTelemetry.csv',(x for x in transfers if x['hz']==60 and x['case']=='ride'))
    save(d/'TyreSlipAndGrip.csv',({k:x[k] for k in ['vehicle','case','hz','peakUtil','overCircle','peakSide','peakWheelN']} for x in summary))
    for filename,cases in {
        'StaticSlopeEquilibrium':'planeUp planeDown planeFlat park',
        'CrossSlopeTests':'planeCross planeCrossUp planeCrossReverse',
        'BrakingComparison':'partial fullBrake planeDownBrake planeUpBrake',
        'CircularTakeoffResults':'launch',
        'CircularLandingResults':'touch',
        'SurfaceTransitionResults':'inner outer released lapCW lapCCW lapSlow',
        'CandidateComparison':'lapCW lapTangent lapDisk lapTangentDisk lapSlow lapCCW',
        'TimestepComparison':'park coast fullBrake lapStress planeDownBrake planeUpBrake',
        'WindInteraction':'wind gust1 gust2',
        'AerodynamicWheelInteraction':'vector conventional landing flaps touch launch ride'
    }.items():
        save(d/(filename+'.csv'),(x for x in summary if x['case'] in cases.split() and not(vehicle_is_car(x) and filename in ['CircularTakeoffResults','AerodynamicWheelInteraction'])))
    for name,fields in [('EnergyBalance','energy height speed vy'),('MomentumBalance','residual branchG intervalG springImpulseX springImpulseY springImpulseZ angularImpulseX angularImpulseY angularImpulseZ')]:
        save(d/(name+'.csv'),({k:x[k] for k in ['vehicle','case','hz','t']+fields.split()} for x in traces))
    for name,kind in [('StructuralContactEvents','structural_Ns'),('TorqueLimiterEvents','limiter'),('Stops','stop')]:
        save(d/(name+'.csv'),(x for x in events if x['kind']==kind),['vehicle','case','hz','t','kind','id','value'])
    print('Runs',len(summary),collections.Counter(x['status'] for x in summary))
    print('SHA',sum(x['identical'] for x in compare),len(compare))


def vehicle_is_car(x):
    return x['vehicle']=='Audi'


if __name__=='__main__':
    generate(Path(sys.argv[1]))
