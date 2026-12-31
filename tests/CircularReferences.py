"""Stage 4F-B isolated SI references. Run with a new output directory."""
import csv
import sys
from pathlib import Path
from math import radians, tan, sin, cos, sqrt, pi, hypot, degrees, atan2

G = 9.80665
M = 1000.


def save(path, rows):
    with path.open('x', newline='') as f:
        writer = csv.DictWriter(f, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def incline():
    rows = []
    for angle in [0] + [sign*a for a in [1, 3, 5, 10, 15, 20, 30] for sign in (-1, 1)]:
        s, c = sin(radians(angle)), cos(radians(angle))
        for hz in (30, 60, 120, 240):
            # x points uphill at positive angle. Reaction derived by rejecting
            # the normal component of gravity in world axes.
            nx, ny = -s, c
            reaction = M * G * ny
            for mode, mu, factor in [('free slide', 0, 0), ('locked', .3, 0),
                                      ('parking', .7, 0), ('rolling', .7, .06)]:
                required = M * G * s * (factor/(1+factor) if factor else 1.)
                friction = max(-mu*reaction, min(required, mu*reaction))
                ax = (reaction*nx + friction*c)/M
                ay = (reaction*ny + friction*s)/M - G
                a = ax*c+ay*s
                assert abs(ax*nx + ay*ny) < 1e-8
                v = x = 0.
                for _ in range(2*hz):
                    x += (v+.5*a/hz)/hz
                    v += a/hz
                delta = .5*M*(1+factor)*v*v + M*G*x*s
                residual = delta - (0 if factor else friction*x)
                assert abs(residual) < 1e-8
                rows.append(dict(deg=angle,hz=hz,mode=mode,mu=mu,min_mu=abs(s/c),N=reaction,
                                 frictionN=friction,slideReference=-G*s,acceleration=a,velocity=v,
                                 distance=x,energyChangeJ=delta,residualJ=residual))
    return rows


def turns():
    rows = []
    for r, angle in [(r,a) for r in (100,250,500,1000,2000) for a in range(0,31,5)] + [(1656.58221433,140/13)]:
        s,c = sin(radians(angle)),cos(radians(angle))
        design = sqrt(r*G*s/c)
        for scale in (.5,.75,.9,1.,1.1,1.25):
            v = (design or 25)*scale
            required = v*v/r
            n = M*(G*c+required*s)
            cross = M*(G*s-required*c)
            if design and scale == 1:
                assert abs(cross)<1e-8
            for mu in (0,.3,1.):
                actual = max(-mu*n,min(mu*n,cross))
                inward = (n*s-actual*c)/M
                up = (n*c+actual*s)/M-G
                if actual == cross:
                    assert abs(inward-required)<1e-8 and abs(up)<1e-8
                rows.append(dict(radius=r,bank=angle,design=design,speed=v,mu=mu,normal=n,
                                 crossRequired=cross,crossAvailable=mu*n,crossApplied=actual,
                                 aRequired=required,inward=inward,up=up,
                                 outwardResidual=required-inward,feasible=int(actual==cross)))
    return rows


def orbit():
    # Free motion of a particle on a frictionless conical surface.
    # Angular momentum is conserved. Project gravity and angular motion
    # on the cone generator to integrate its remaining radial degree of freedom.
    out=[]
    r0=1656.58221433
    k=tan(radians(140/13))
    for ratio in (.75,1.,1.25):
        for sign in (-1,1):
            for hz in (30,60,120,240):
                v=sign*ratio*sqrt(G*k*r0)
                h=r0*v
                r,u,phi=r0,0.,0.
                peak=drift=0.
                for i in range(30*hz):
                    u+=(h*h/r**3-G*k)/(1+k*k)*.5/hz
                    phi+=h/((r+u*.5/hz)**2*hz)
                    r+=u/hz
                    u+=(h*h/r**3-G*k)/(1+k*k)*.5/hz
                    peak=max(peak,abs(.5*((1+k*k)*u*u+(h/r)**2-v*v)+G*k*(r-r0)))
                    drift=max(drift,abs(r-r0))
                if ratio==1:
                    assert drift<1e-8
                out.append(dict(hz=hz,speed=v,time=30,angle=phi,finalR=r,peakDrift=drift,
                                peakSpecificEnergyError=peak))
    return out


def geometry():
    x=-1750.
    y=40.
    cx=x+25/tan(pi/218)
    data=[]
    for i in range(13):
        bank=20*(1-i/13)
        a=radians(bank)
        dx=12.5*cos(a)
        dy=-12.5*sin(a)
        r=hypot(cx-x-dx/2,25)
        data.append(dict(band=i,outerR=hypot(x-cx,25),innerR=hypot(x+dx-cx,25),
                         outerY=y,innerY=y+dy,bank=bank,designMps=sqrt(r*G*tan(a))))
        x+=dx
        y+=dy
    return data


if __name__ == '__main__':
    folder = Path(sys.argv[1])
    folder.mkdir(exist_ok=True,parents=True)
    for name, fn in [('InclineAnalyticalTests',incline),('BankedTurnAnalyticalTests',turns),
                     ('ConicalOrbit',orbit),('CircularRunwayGeometry',geometry)]:
        save(folder/(name+'.csv'),fn())
