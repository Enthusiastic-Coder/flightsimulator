"""Analyse rotation calibration output without substituting for failed steps."""
from pathlib import Path
import sys,csv,math,itertools,hashlib
import numpy as np
import BrakeReport as br
import RotationReference as ref

def key(r):
    return r['case'],int(r['method']),int(r['hz'])

def quaternion(r):
    return tuple(float(r[k]) for k in ('qw','qx','qy','qz'))

def main(root):
    def hashes(tag):
        with (root/(tag+'.log')).open('rb') as f:
            header=f.readline()
            for k,rows in itertools.groupby(f,lambda b:b.split(b',',3)[:3]):
                h=hashlib.sha256(header)
                for b in rows:h.update(b)
                yield tuple(x.decode() for x in k),h.hexdigest()
    h=[dict(hashes(tag)) for tag in ('Trace','Repeat','Back')]
    br.write(root/'DeterminismComparison.csv',[dict(case=k[0],method=k[1],hz=k[2],first=v,repeat=h[1].get(k),back=h[2].get(k),exact=int(v==h[1].get(k)==h[2].get(k))) for k,v in h[0].items()])
    plans={}
    for line in (root/'Plans/Rotation.txt').read_text().splitlines():
        a=line.split();plans[(a[0],int(a[2]),int(a[3]))]=a
    refs={(r['case'],round(float(r['t']),5)):r for r in br.read(root/'Reference.csv')}
    summary=[]
    tensors={}
    curves={}
    cases=['History','Small','Tensor0','Rotated','FloatState','Irregular','Torqueworld','Torquebody','Torquesine','Principal','Sphere10','Sym1','Sym4','Axis1','Gyro1_1','Endurance600','Spin4','Force1','Force7','Slender']+[v+str(n) for v in ['Audi','A320','A380','SR22','Harrier'] for n in [1,3,4]]
    for k,group in itertools.groupby(br.read(root/'Trace.log'),key):
        name,m,hz=k
        plan=plans[k]
        rows=list(group);first=rows[0];end=rows[-1]
        if name not in tensors:
            I=ref.tensor(plan)
            eig=np.linalg.eigvalsh(I)
            tensors[name]=dict(case=name,xx=I[0,0],yy=I[1,1],zz=I[2,2],xy=I[0,1],xz=I[0,2],yz=I[1,2],minimum=eig[0],middle=eig[1],maximum=eig[2],triangle=eig[0]+eig[1]-eig[2],condition=eig[2]/eig[0],det=np.linalg.det(I))
        parts=[]
        phase=[]
        flip=None
        previous=None
        export=name in cases and (hz==150 or name=='History' and hz in (30,60,120,240,480,960)) and m in (0,1,2,3,4,5,6,7)
        for i,r in enumerate(rows):
            t=float(r['t'])
            match=refs.get((name,round(t,5))) if abs(t*10-round(t*10))<1e-5 else None
            if name=='Axis1' and i and float(r['wy'])<=0 and flip is None:
                frac=float(previous['wy'])/(float(previous['wy'])-float(r['wy']))
                flip=float(previous['t'])+(t-float(previous['t']))*frac
            previous=r
            err=None
            if match:
                err=math.degrees(ref.dist(quaternion(r),quaternion(match)))
                phase.append(err)
            if export and (match or (name.startswith('Force') and i%5==0)):
                q=quaternion(r)
                vec=lambda p:tuple(float(r[p+j]) for j in 'xyz')
                H=vec('H')
                H0=[float(first['H'+j])+float(r['L'+j]) for j in 'xyz']
                w=vec('w')
                point=[t,*w,*ref.rotate(q,w),*ref.rotate(ref.conjugate(q),H),*H,math.hypot(*H),
                       math.degrees(math.atan2(math.hypot(*np.cross(H,H0)),sum(x*y for x,y in zip(H,H0)))),
                       float(r['E']),float(r['E'])-float(first['E'])-float(r['work']),*vec('g'),*q,
                       float(r['norm'])-1,err,*vec('a'),float(r['work']),math.dist(H,H0),*vec('T')]
                parts.append(point)
        if export:curves['/'.join(map(str,k))]=parts
        sigma=''
        if name=='Axis1':
            r=next(r for r in rows if float(r['t'])>=.9999)
            sigma=math.log(float(r['wx'])/.001)/float(r['t'])
        summary.append(dict(case=name,method=m,hz=hz,complete=int(int(end['index'])==int(plan[4])),duration=end['t'],
            deltaJ=float(end['E'])-float(first['E']),finalH=math.sqrt(sum((float(end['H'+x])-float(first['H'+x])-float(end['L'+x]))**2 for x in 'xyz')),
            maxRawNorm=max(abs(float(r['rawNorm'])-1) for r in rows),maxOrth=max(float(r['orth']) for r in rows),maxDet=max(abs(float(r['det'])-1) for r in rows),
            maxDeg=max(phase) if phase else '',rmsDeg=br.rms(phase) if phase else '',finalDeg=phase[-1] if phase else '',flip=flip,growth=sigma,
            **{p:end[p] for p in 'wx wy wz qw qx qy qz E work maxH rmsH maxE rmsE maxNorm maxP limits failures iterations'.split()}))
    assert len(plans)==len(summary)==len(h[0])==len(h[1])==len(h[2])
    br.write(root/'TensorChecks.csv',tensors.values())
    br.write(root/'Cases.csv',summary)
    lib=[]
    for row in br.read(root/'Libraries.log'):
        lookup=refs.get((row['case'],int(row['steps'])/int(row['hz'])))
        row['glmDegrees']=math.degrees(ref.dist(quaternion(lookup),quaternion(row))) if lookup else ''
        lib.append(row)
    br.write(root/'MathComparison.csv',lib)
    import json
    (root/'Data.json').write_text(json.dumps(curves,separators=(',',':'),allow_nan=False))
    print(len(summary),len(curves),sum(1-r['complete'] for r in summary))
if __name__=='__main__':main(Path(sys.argv[1]))
