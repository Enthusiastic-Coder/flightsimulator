"""Generate reproducible rotation study inputs. CLI accepts space-separated fields."""
import math
import random
import sys
from pathlib import Path

fleet={
 'A320':(42800,(.00102732,3.88644481,-.982947826),(5104543,6558638,2382769,59.2410393,-192.062073,-322454.875)),
 'A380':(276800,(-.00657698419,6.37984705,-2.96835423),(115029264,179224928,99366464,16361.0293,43649.0234,-480819.656)),
 'SR22':(1400,(0,1,-1.45),(3000,4650,1800,0,0,0)),
 'Harrier':(8000,(-.0216314923,1.9121238,.05476616),(136857.359,160755.828,64614.457,623.122131,-1211.83386,5154.53076)),
 'Audi':(1833.5,(0,.6,-.29),(3612.6822,4784.15374,1171.47155,0,0,0))}
zero=(0,0,0)
sphere=(5,5,5)
def plans(root):
    rows=[]
    def case(name,I=(3,4,6),w=(.7,1.3,-.55),q=(1,0,0,0),law='free',T=zero,F=zero,r=zero,v=zero,
             rates=(150,480),seconds=10,methods=range(8),mass=10,cg=zero,jitter=0,rounded=0,trace=10):
        for hz in rates:
            for mode in methods:
                stride=max(1,hz//trace) if trace else int(hz*seconds)
                rows.append([name,law,mode,hz,int(seconds*hz),stride,jitter,rounded,mass,*cg,*I,*([0]*3 if len(I)==3 else []),*w,*q,*T,*F,*r,*v])
    rates=(30,60,120,150,180,240,480,960,1920,3840)
    case('History',rates=rates,trace=30)
    case('EveryLeaf',rates=(150,),trace=150)
    case('Irregular',jitter=1)
    case('FloatState',rounded=1)
    for t in (1,10,60,600,1200):
        case('Sphere'+str(t),sphere,seconds=t,trace=10 if t<=10 else 1)
    for t in (60,180,600):
        case('Endurance'+str(t),seconds=t,trace=1)
    for i,w in enumerate([zero,(0,0,2*math.pi),(-.2,.5,-.1),(1e-12,0,0),(0,60,0)]):
        case('Spin'+str(i),sphere,w,(1,.2,.4,-.1))
    for i,w in enumerate([(3,.001,.001),(.001,3,-.0005),(.001,.001,3)]):
        case('Axis'+str(i),w=w,seconds=20,trace=30)
    for i,w in enumerate([(0,0,1),(.1,0,1),(.1,0,-1),(.4,.7,2),(.02,0,20),(.02,0,-20)]):
        case('Sym'+str(i),(4,4,6),w,rates=(150,480,960))
    for i in (-1,1):
        for j in (-1,1):
            case(f'Gyro{i}_{j}',(4,4,6),(0,0,20*i),law='world',T=(j*.3,0,0))
    case('Rotated',q=(.4,.1,.2,-.9))
    rng=random.Random(407)
    for i in range(6):
        # I = trace(C) Id - C for C = Id + u u^T + diag(a,b,c)
        x,y,z=[rng.uniform(-2,2) for _ in range(3)]
        a,b,c=[1+rng.random()+v*v for v in (x,y,z)]
        case('Tensor'+str(i),(b+c,a+c,a+b,-x*y,-x*z,-y*z),q=(.2,-.7,.4,.3))
    for name,I in [('Slender',(.1,5,5.05)),('Huge',(3e8,4e8,6e8)),('Small',(.003,.004,.006))]:
        case(name,I)
    case('Principal',w=zero,T=(.3,0,0),law='body',rates=rates[:8])
    for law in ['body','world','sine','step','reverse','alternate','pulse','kick']:
        case('Torque'+law,law=law,T=(.2,-.4,.15),rates=(60,120,150,240,480,960))
    for i,(law,r) in enumerate([('worldForce',zero),('body',(0,1,0)),('body',(0,-1,0)),('couple',(1,0,0)),('worldForce',(1,0,0)),('gravity',zero),('impact',zero),('impact',(1,0,0)),('impact',(-1,0,0)),('pair',(1,0,0)),('repeat',(1,0,0))]):
        case('Force'+str(i),law=law,F=(0,-98.0665,0) if law=='gravity' else (1,2,-3),r=r,v=(1,2,3),cg=(.5,1,0),seconds=2,trace=150)
    case('Limit',(1e7,1e7,1e7),zero,T=(2e8,0,0),seconds=1,law='body')
    case('RateLimit',sphere,(1.1e8,0,0),seconds=1,rates=(150,),methods=(0,3,4))
    for name,(m,cg,I) in fleet.items():
        for j,w in enumerate([(.001,0,.001),(.1,.05,.2),(.6,.1,-.4),(1,1.1,.9),(-.2,.02,.05),(.8,-.5,.3)]):
            case(name+str(j),I,w,q=(0,0,0,1) if j==5 else (1,0,0,0),cg=cg,mass=m,
                 law='body' if j==4 else 'free',T=(.02*I[0],0,0) if j==4 else zero,rates=(150,480),trace=2)
    for tag,batch in [('Rotation',rows),('Reversed',rows[::-1]),('Timing',[x for x in rows if x[0]=='History' and x[3]==150])]:
        with (root/(tag+'.txt')).open('x') as f:
            for row in batch:print(*row,file=f)
    print(len(rows))
if __name__=='__main__':
    plans(Path(sys.argv[1]))
