"""Stage 4F-D2 plans. python tests/BrakePlans.py NEW_JOB/Plans"""
import csv
import math
from pathlib import Path
import sys


def plans(root):
    root.mkdir()
    groups = {}
    fields = 'name mode front inertia demand hz dir speed seconds grade bank left right pulse yaw side offset'.split()

    def add(group, label, mode=6, front=None, inertia=None, demand=1, hz=60,
            direction=1, speed=20, seconds=16, grade=0, bank=0, left=1, right=1,
            pulse=0, yaw=0, side=0, offset=0):
        front = front if front is not None else (.58 if mode==1 else .65)
        inertia = inertia if inertia is not None else (1.6 if mode>=6 else 2)
        rows = groups.setdefault(group, [])
        name = label + '_B%d_%04d' % (mode,len(rows))
        rows.append([name,mode,front,inertia,demand,hz,direction,speed,seconds,grade,bank,
                     left,right,pulse,yaw,side,offset])

    for mode in range(8):
        for road in ('planeSlopeBrake','ringBrake'):
            add('Focus',road,mode)
    for bias in (45,50,55,58,60,62,64,65,66,68,70,72,75,80):
        for road in ('planeSlopeBrake','ringBrake'):
            add('Bias',road,3,front=bias/100)
    for mode in (1,2,4,5,6,7):
        for hz in (30,120,240,480):
            for road in ('planeSlopeBrake','ringBrake'):
                add('Rates',road,mode,hz=hz)
        for v in (1,2,5,10,15,20,30,40,54,60):
            add('Speeds','planeSlopeBrake',mode,speed=v,seconds=6+int(v*.51))
            if v>=5:
                add('Speeds','ringBrake',mode,speed=v,seconds=6+int(v*.64),direction=-1)
        for demand in (0,.1,.25,.5,.75,.9,1):
            add('Service','planeSlopeBrake',mode,demand=demand,seconds=18)
            add('Service','ringBrake',mode,demand=demand,seconds=18)
        for sign in (-1,1):
            add('Mirror','planeSlopeBrake',mode,yaw=sign*.001)
            add('Mirror','planeSlopeBrake',mode,side=sign*.2)
            add('Mirror','planeSlopeBrake',mode,left=.5 if sign<0 else 1,right=.5 if sign>0 else 1)
            for d in (0,.5,1):
                add('Mirror','planeSlopeBrake',mode,demand=d,pulse=sign)
            add('Mirror','ringBrake',mode,offset=sign*.3,pulse=sign*.15)
        for g in (.5,1.5):
            add('Special','planeSlopeBrake',mode,left=g,right=g,seconds=24)
        add('Special','planeSlopeBrake',mode,speed=-15)
        for label in ('ringBrakeCycle','ringBrakeRamp','ringBrakeOpen','releaseBrake','planeSlopeBrakeCycle'):
            add('Special',label,mode)
    for inertia in (1.1,1.6,2,2.3,18.827):
        for road in ('planeSlopeBrake','ringBrake'):
            add('Inertia',road,6,inertia=inertia)
    for sign in (1,-1):
        for angle in (0,2,5,10,12,13,14,15,20,25):
            if angle==0 and sign<0:
                continue
            for mode in (1,6,7):
                add('Slope','planeSlopeBrake',mode,speed=10,grade=angle*sign,seconds=10)
                add('Slope','planeSlopeHold',mode,speed=0,grade=angle*sign,seconds=10)
                add('Slope','planeSlopeHold',mode,speed=0,bank=angle*sign,seconds=10)
            add('Slope','planeSlopeBrake',7,speed=5,grade=sign*angle,bank=3,pulse=.5,seconds=8)
        for mode in (6,7):
            add('Slope','planeSlopePark',mode,speed=0,grade=5*sign)
            add('Slope','planeSlopeHold',mode,speed=0,grade=5*sign,seconds=65)
            add('Slope','ringHold',mode,speed=0,direction=sign,seconds=65)
            add('Laps','lap',mode,speed=54,direction=sign,seconds=205)
    for k in range(3):
        for mode in (0,1,4,5,6,7):
            add('Cost','planeSlopeBrake',mode)
    add('Films','planeSlopeBrake',1)
    add('Films','ringBrake',6)
    add('Films','planeSlopeBrakeRamp',6,pulse=.5)
    for name,rows in groups.items():
        with (root/(name+'.csv')).open('x',newline='') as f:
            csv.writer(f).writerows(rows)
    (root/'Columns.txt').write_text(','.join(fields))
    loops=[]
    for preset,r in enumerate((15,50,10,30,30)):
        for inertia in (0,1.1,1.6,2,2.3,18.827):
            for factor in (.80,.9,1,1.05,1.12,1.22):
                v=factor*math.sqrt(5*9.80665*r)
                loops.append([f'L{len(loops)}',preset,15,1,v,60,[7,15,7,11,13][preset],0,'none',0,0,0,2,inertia])
    for hz in (30,60,120,240,480):
        for preset,start,v in ((0,1,28),(3,1,38),(3,1,41),(3,2,30),(4,1,38)):
            for inertia in (0,1.6):
                loops.append([f'T{len(loops)}',preset,15,start,v,hz,10,0,'none',0,0,0,2,inertia])
    with (root/'Loops.csv').open('x',newline='') as f:
        csv.writer(f).writerows(loops)


if __name__=='__main__':
    plans(Path(sys.argv[1]))
