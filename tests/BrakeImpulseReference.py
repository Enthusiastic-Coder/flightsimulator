"""Independent sagittal one-contact impulse reference. No simulator imports."""
import math
import sys
from pathlib import Path
from BrakeReport import write


def trial(m,c,r,i,h,load,mu,dt,v,omega,brake):
    # z=(forward velocity, nose-up pitch rate, absolute rolling spin).
    # Hub and wheel receive the same contact impulse. A positive brake
    # impulse reduces relative spin omega + pitch. No external brake torque.
    arm=h-r
    k11=1/m+arm**2/c+r*r/i
    k22=1/c+1/i
    k12=-arm/c+r/i
    limit=mu*load*dt
    def clip(x,a):
        return max(-a,min(a,x))
    j=b=0.
    u=v-r*omega
    for n in range(500):
        j=clip(-(u+b*k12)/k11,limit)
        b=clip((omega-j*k12)/k22,brake*dt)
        if abs(j-clip(-(u+b*k12)/k11,limit))<1e-10:
            break
    speed=v+j/m
    pitch=(arm*j-b)/c
    spin=omega-(r*j+b)/i
    delta=.5*(m*(speed**2-v*v)+c*pitch**2+i*(spin**2-omega**2))
    work=j*u-b*omega+.5*(k11*j*j+2*k12*j*b+k22*b*b)
    return dict(N=load,radius=r,I=i,initial=v,brake=brake,omega=omega,
                spin=spin,pitch=pitch,j=j,b=b,deltaJ=delta,closureJ=delta-work,
                linear=m*(speed-v)-j,angular=c*pitch-i*(spin-omega)-h*j,iterations=n+1)


def cases():
    for vehicle,m,c,r,i,h,n,mu in [
            ('Audi',1833.5,3612.6822,.35577,1.6,.8,4500,math.tan(math.pi/12)),
            ('A320',62500,1e6,.6363,48,2,250000,.72),
            ('A380',350000,1e7,.62,215,3,800000,.74),
            ('SR22',1400,2000,.1935,.86,1,5560,.68),
            ('Harrier',8000,45000,.3377,.125*300*.3377**2,1,18500,math.tan(math.pi/6))]:
        for hz in (30,60,120,240,480,960):
            for sign in (-1,1):
                for speed in (0,.05,1,20,50):
                    for fraction in (0,.5,1):
                        for factor in (0,.5,1.5):
                            for state,spin in [('touch',0),('rolling',speed/r),('stress',1038)]:
                                yield dict(vehicle=vehicle,hz=hz,state=state,**trial(
                                    m,c,r,i,h,n*fraction,mu,1/hz,sign*speed,sign*spin,n*mu*r*factor))


if __name__=='__main__':
    rows=list(cases())
    write(Path(sys.argv[1]),rows)
    for key in ('linear','angular','closureJ','deltaJ','iterations'):
        print(key,max(abs(r[key]) if key!='deltaJ' else r[key] for r in rows))
