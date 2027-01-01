"""H2 matched plans for the native simulator. Run with the managed job path."""
from pathlib import Path
import sys,math,random

def write(root):
    p=root/'Plans'
    cases=[]
    for line in (p/'Rotation.txt').read_text().splitlines():
        x=line.split()
        if x[2] in ('0','3','4','5') and (x[3] in ('150','480') or x[0]=='History'):
            x[5]=str(max(1,int(x[4])//20))
            cases.append(x)
    base=next(x for x in cases if x[:4]==['History','free','0','150'])
    for mode in (0,3,4,5):
        for j,s in enumerate([1e-12,1e-9,1e-6,.001,1.,1e3,1e6,1e9,1e12]+[(2**-23/72)**(1/3)*v for v in (.999999999,1.000000001)]):
            for force in (0,1):
                x=base.copy()
                x[0]=f"Scale{force}_{j}"
                x[1]='body' if force else 'free'
                x[2]=str(mode)
                x[12:15]=map(str,(3*s,4*s,6*s))
                # Keep torque below the L0 component threshold even at 1e12.
                x[25:28]=map(str,(s*force*v for v in (2e-5,-4e-5,1e-5)))
                cases.append(x)
    for hz in (30,60,120,150,180,240,480,960):
        for axis,v in enumerate([(1,0,0),(1,1,1),(-1,-1,0)]):
            for k,peak in enumerate([math.nextafter(1e8,0),1e8,math.nextafter(1e8,math.inf),1.5e8]):
                x=base.copy()
                x[:6]=[f'Clip{axis}_{k}','body','0',str(hz),'1','1']
                x[12:15]=['1e7']*3
                x[18:21]=['0']*3
                x[25:28]=[str(i*peak) for i in v]
                cases.append(x)
    for name,items in [('Forward',cases),('Reverse',reversed(cases))]:
        with (p/(name+'.txt')).open('x') as out:
            for x in items: print(*x,file=out)
    print(len(cases))
if __name__=='__main__':write(Path(sys.argv[1]))
