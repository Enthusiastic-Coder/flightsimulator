"""Stage 4F-I. Analyse a fresh managed result directory after native runs."""
import math, csv, itertools, statistics, sys, hashlib, json
from pathlib import Path
O=Path(sys.argv[1])
def rows(name):
    with (O/name).open(encoding='utf-8-sig') as f:
        yield from csv.DictReader(f)
def save(name,data):
    with (O/name).open('x',newline='') as f:
        w=csv.DictWriter(f,list(data[0]))
        w.writeheader()
        w.writerows(data)
rates=[120,150,180,240,480,960]
def analytical():
    result=[];trace=[]
    for m,k,c in [(400,40000,z*8000) for z in (0,.05,.3,1,2)]+[(358,83356.525,16000),(231,60474.3416666667,8000)]:
        a=c/(2*m);w=math.sqrt(k/m);z=a/w
        def exact(t):
            if abs(z-1)<1e-10:return .03*(1+a*t)*math.exp(-a*t)
            if z>1:
                b=math.sqrt(a*a-w*w)
                return .015*((1+a/b)*math.exp((b-a)*t)+(1-a/b)*math.exp((-b-a)*t))
            b=math.sqrt(w*w-a*a)
            return .03*math.exp(-a*t)*(math.cos(b*t)+a/b*math.sin(b*t))
        for hz in rates:
            h=1/hz;n=10*hz
            truth=[exact(i*h) for i in range(n+1)]
            def settle(x):
                last=max(i for i,v in enumerate(x) if abs(v)>.0006)
                return (last+1)*h if last<n else 0
            def zeros(x):
                return [(i+v/(v-u))*h for i,(v,u) in enumerate(zip(x,x[1:])) if v>0>=u]
            for model in ['separator','semiImplicit','midpoint','backward']:
                def update(x,v):
                    if model=='midpoint':
                        u=(v-.5*h*k*x/m)/(1+.5*h*(c+.5*h*k)/m)
                        return x+h*u,2*u-v
                    if model=='separator':v=(v-h*k*x/m)*max(0,1-h*c/m)
                    if model=='semiImplicit':v-=h*(k*x+c*v)/m
                    if model=='backward':v=(v-h*k*x/m)/(1+h*(c+h*k)/m)
                    return x+h*v,v
                x=.03;v=loss=0.;e0=.5*k*x*x;xs=[x];positive=0
                gx=-m*9.80665/k;gv=0.
                for i in range(n):
                    old=x;u=v;x,v=update(x,v);xs.append(x)
                    gx,gv=update(gx,gv)
                    damper=-c*((v+u)/2 if model=='midpoint' else v if model=='backward' else u if model=='semiImplicit' else u-h*k*old/m)
                    work=damper*(x-old);loss-=work;positive+=work>1e-12
                    E=.5*(k*x*x+m*v*v)
                    if hz==180 and m==400 and i<540 and z in (0,.3):
                        trace.append(dict(model=model,zeta=z,t=(i+1)*h,x=x,truth=truth[i+1],force=-k*x,E=E,loss=loss,residual=E+loss-e0))
                A=update(1,0);B=update(0,1);tr=A[0]+B[1];det=A[0]*B[1]-A[1]*B[0]
                root=(tr*tr-4*det)**.5;rho=max(abs(tr+root),abs(tr-root))/2
                cross=zeros(xs);ref=zeros(truth)
                period=(cross[-1]-cross[0])/(len(cross)-1) if len(cross)>1 else 0
                s=settle(xs);target=settle(truth)
                result.append(dict(model=model,m=m,k=k,c=c,hz=hz,zeta=z,omega=w,critical=2*m*w,period=period,
                    freqPct=100*(2*math.pi/(period*math.sqrt(w*w-a*a))-1) if period and z<1 else '',
                    phaseDelay=cross[0]-ref[0] if cross and ref else '',maxError=max(abs(x-y) for x,y in zip(xs,truth)),
                    settle=s,settlePct=100*(s/target-1) if target else '',gravityPct=abs(gx)*100*k/(m*9.80665) if c else '',
                    peak=max(map(abs,xs)),peakSpring=k*max(map(abs,xs)),energyChange=E-e0,loss=loss,residual=E+loss-e0,
                    positiveDamperSteps=positive,spectralRadius=rho))
    save('Analytical.csv',result);save('Oscillation.csv',trace)

def contact():
    result=[];trace=[]
    for tag in ['Joint','New','Reversed']:
        for (key,hz),gg in itertools.groupby(rows(tag+'.log'),lambda r:(r['case'],int(r['hz']))):
            a=[{k:float(x) for k,x in r.items() if k!='case'} for r in gg]
            def total(k):return sum(r[k] for r in a)
            def maximum(k):return max(abs(r[k]) for r in a)
            result.append(dict(tag=tag,case=key,hz=hz,n=len(a),hits=sum(r['iterations']==128 for r in a),
                median=statistics.median(r['iterations'] for r in a),endError=a[-1]['error'],maxError=maximum('error'),
                residual=total('numerical'),damper=total('damper'),friction=total('sliding'),heat=total('brake'),
                deck=total('deck'),impulse=total('J'),peak=maximum('load'),depth=maximum('depth'),bottom=maximum('bottom'),
                grip=maximum('grip'),endSpeed=a[-1]['speed'],maxClosure=maximum('closure'),maxP=maximum('Perror'),
                maxH=maximum('Herror'),contactTime=a[-1]['contactTime'],pathBound=sum(r['speed']/hz for r in a[hz:])))
            if key not in ('Drop','Hard','Step','Park') or hz!=180 or tag=='Reversed':continue
            # Reconstruct geometry and simultaneous endpoint energies independently.
            m=1833.5;g=9.80665;h=1/hz
            y=.15 if key in ('Drop','Hard') else 0
            v=-2 if key=='Drop' else -6 if key=='Hard' else 0
            roll=pitch=0.;cumulative=0.
            def depths(y,roll,pitch,step):
                return [.06-y-roll*(.80184 if i%2 else -.80184)+pitch*(-1.199 if i<2 else 1.65414)+
                        (.04 if key=='Step' and i==1 and step*h>.25 else 0.) for i in range(4)]
            def spring(i,d):return (510,565,370,389)[i]*g/.06*max(d,0)+28e6*max(0,d-.16)**2
            def U(ds):return sum(.5*(510,565,370,389)[i]*g/.06*max(d,0)**2+28e6*max(0,d-.16)**3/3 for i,d in enumerate(ds))
            K=.5*m*v*v
            for i,r in enumerate(a):
                d=depths(y,roll,pitch,i);end=depths(r['y'],r['roll'],r['pitch'],i)
                geom=U(d)-U(depths(y,roll,pitch,i-1))
                v1=(r['y']-y)/h;K1=r['KE']+r['rotation']+r['spinJ']
                loss=sum((r[col]-spring(j,end[j]))*(end[j]-d[j]) for j,col in enumerate(['FL','FR','RL','RR']))
                elastic=U(end)-U(d)-sum(spring(j,end[j])*(end[j]-d[j]) for j in range(4))
                grav=m*g*h*(v1-v+.5*g*h)
                normal=r['normalWork']+sum(r[col]*(end[j]-d[j]) for j,col in enumerate(['FL','FR','RL','RR']))
                err=K1-K+m*g*(r['y']-y)+U(end)-U(d)+loss+r['brake']+r['sliding']
                cumulative+=err+geom
                trace.append(dict(case=key,tag=tag,t=(i+1)*h,K=K1,U=U(end),gravity=m*g*r['y'],geometry=geom,
                    actualDamperLoss=loss,reportedLoss=r['damper'],elasticDefect=elastic,gravityDefect=grav,impulseDefect=normal,
                    residual=err,unresolved=err-grav-elastic-normal,cumulative=cumulative,iterations=int(r['iterations']),error=r['error']))
                K,y,v,roll,pitch=K1,r['y'],v1,r['roll'],r['pitch']
    save('Contact.csv',result);save('Energy.csv',trace)

def clocks():
    perf=[];checks=[];base={};fixed={}
    for tag in ['Audi','Repeat','Reverse','GLM']+[v+str(m) for v in ['A320','A380','Harrier','SR22'] for m in [0,2]]:
        keys=['mode','hz','fps','interp']
        for key,group in itertools.groupby(rows(tag+'/Schedule.csv'),lambda r:tuple(r[x] for x in keys)):
            a=list(group);r=a[-1]
            costs=sorted(float(x['ns'])/int(x['substeps']) for x in a if int(x['substeps']))
            frames=[int(x['substeps']) for x in a]
            assert sum(int(x['units']) for x in a)==1440000 and abs(float(r['time'])-2)<1e-10
            d={k:v for k,v in r.items() if k not in ['frame','units','substeps','fps','interp','view','ns']}
            payload=''.join(str([y for x,y in row.items() if x!='ns']) for row in a)
            sha=hashlib.sha256(payload.encode()).hexdigest()
            if tag=='Audi':base[key]=sha
            if tag in ['Repeat','Reverse']:checks.append(dict(tag=tag,key='/'.join(key),hash=sha,exact=sha==base[key]))
            if key[0]!='0':
                ref=fixed.setdefault((tag,*key[:2]),d)
                assert int(r['calls'])==int(r['hz'])*2
                checks.append(dict(tag=tag,key='/'.join(key),hash=hashlib.sha256(str(d).encode()).hexdigest(),exact=ref==d))
            perf.append(dict(tag=tag,**{k:v for k,v in r.items() if k not in ('ns','frame','view','substeps','units')},
                medianUs=statistics.median(costs)/1000,p95Us=costs[math.ceil(.95*len(costs))-1]/1000,
                msPerSecond=sum(float(x['ns']) for x in a)/2e6,maxCatchup=max(frames),evalHz=int(r['springs'])/2))
    save('ScheduleSummary.csv',perf);save('Determinism.csv',checks)
if __name__=='__main__':
    analytical()
    clocks()
    contact()
