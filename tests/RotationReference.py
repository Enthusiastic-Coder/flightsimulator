"""Independent inertial-momentum reference. No simulator math helpers."""
import csv
import math
from pathlib import Path
import sys
import numpy as np


def multiply(a,b):
    r,x,y,z=a
    s,u,v,w=b
    return r*s-x*u-y*v-z*w,r*u+x*s+y*w-z*v,r*v+y*s+z*u-x*w,r*w+z*s+x*v-y*u


def rotate(q,v):
    r,x,y,z=q
    u,b,c=v
    a=2*(y*c-z*b)
    d=2*(z*u-x*c)
    e=2*(x*b-y*u)
    return u+r*a+y*e-z*d,b+r*d+z*a-x*e,c+r*e+x*d-y*a


def conjugate(q):
    return q[0],-q[1],-q[2],-q[3]


def norm(q):
    n=math.hypot(*q)
    return tuple(x/n for x in q)


def dist(a,b):
    q=multiply(conjugate(a),b)
    return 2*math.atan2(math.hypot(*q[1:]),abs(q[0]))


def tensor(r):
    x,y,z,a,b,c=map(float,r[12:18])
    return np.array([[x,a,b],[a,y,c],[b,c,z]])


def solve(row,rate):
    I=tensor(row)
    w=list(map(float,row[18:21]))
    q=norm(list(map(float,row[21:25])))
    torque=tuple(map(float,row[25:28]))
    law=row[1]
    n=int(row[4])//int(row[3])
    initial=rotate(q,I.dot(w).tolist())
    A,B,C,D,E,F,G,H,J=np.linalg.inv(I).ravel().tolist()

    def omega(q,L):
        x,y,z=rotate(conjugate(q),L)
        return A*x+B*y+C*z,D*x+E*y+F*z,G*x+H*y+J*z

    # World H and attitude, no body gyro term in the reference.
    def derivative(z,t):
        q=norm(z[:4])
        w=omega(q,z[4:])
        moment=torque if law=='world' else rotate(q,torque)
        if law=='sine':
            moment=tuple(x*math.sin(2*t) for x in moment)
        return tuple(.5*x for x in multiply(q,(0,*w)))+moment

    def add(z,v,scale):
        return tuple(x+u*scale for x,u in zip(z,v))

    z=q+initial
    h=1/rate
    out=[]
    for i in range(n*rate+1):
        if i%(rate//10)==0:
            q=norm(z[:4]);w=omega(q,z[4:])
            out.append((i/rate,*q,*w,*z[4:]))
        if i==n*rate:break
        t=i/rate
        a=derivative(z,t)
        b=derivative(add(z,a,h/2),t+h/2)
        c=derivative(add(z,b,h/2),t+h/2)
        d=derivative(add(z,c,h),t+h)
        z=tuple(x+h*(l+2*(m+n)+p)/6 for x,l,m,n,p in zip(z,a,b,c,d))
        z=norm(z[:4])+z[4:]
    return out


def main(root):
    plans={}
    for line in (root/'Plans/Rotation.txt').read_text().splitlines():
        r=line.split()
        if r[1] in ['free','world','body','sine'] and r[0] not in ('RateLimit','Limit') and not r[0].startswith('Force'):
            plans.setdefault(r[0],r)
    with (root/'Reference.csv').open('x',newline='') as f,(root/'Refinement.csv').open('x',newline='') as g:
        w=csv.writer(f);v=csv.writer(g)
        w.writerow('case t qw qx qy qz wx wy wz Hx Hy Hz'.split())
        v.writerow('case hz coarseFineRad energyChange principalRateError'.split())
        for key,row in plans.items():
            if key.startswith('Sphere') or key.startswith('Spin'):
                q=norm(list(map(float,row[21:25])))
                a=list(map(float,row[18:21]))
                m=math.hypot(*a)
                H=rotate(q,[5*x for x in a])
                for i in range(int(row[4])*10//int(row[3])+1):
                    angle=m*i/20
                    dq=(math.cos(angle),*(x*math.sin(angle)/(m or 1) for x in a))
                    w.writerow([key,i/10,*multiply(q,dq),*a,*H])
                continue
            rate=1600 if key.startswith(('Gyro','Sym4','Sym5')) else 200
            if key.startswith('Endurance'):rate=100
            coarse=solve(row,rate)
            fine=solve(row,rate*2)
            # Richardson extrapolation for smooth reference samples.
            error=max(dist(x[1:5],y[1:5]) for x,y in zip(coarse,fine))
            energy=lambda x:.5*np.array(x)@tensor(row)@np.array(x)
            v.writerow([key,2*rate,error,energy(fine[-1][5:8])-energy(fine[0][5:8]),fine[-1][5]-1 if key=='Principal' else ''])
            for x,y in zip(coarse,fine):
                z=[b+(b-a)/15 for a,b in zip(x,y)]
                w.writerow([key,y[0],*norm(z[1:5]),*z[5:]])
    print('references',len(plans),np.__version__)

if __name__=='__main__':
    main(Path(sys.argv[1]))
