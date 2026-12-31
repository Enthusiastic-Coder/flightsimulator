#include "../AircraftWheelContact.h"
#include <cstdio>

// SI units. Prescribe velocity relative to the deck, never an aircraft pose.
int main()
{
    using namespace AircraftWheel;
    constexpr double load=4000, radius=.35, inertia=4, mu=.72;
    std::puts("hz,speed,deck,relative,side,spin0,brake,rolling,forceX,forceY,spin1,workJ");
    for (int hz : {30,60,120,240,480}) {
        for (double speed : {-12.,0.,12.})
        for (double deck : {-3.,0.,3.})
        for (double side : {-2.,0.,2.})
        for (double u : {0.,speed-deck})
        for (double brake : {0.,1.})
        for (double rolling : {0.,.012}) {
            Parameters p;
            p.inertia=inertia;
            p.brakeForcePerDesignLoad=.45;
            p.rollingResistance=rolling;
            Contact x;
            x.normal=load;
            x.surfaceFriction=mu;
            x.speed=speed-deck;
            x.lateralSpeed=side;
            x.omega=u/radius;
            x.brakeRequest=brake;
            resolveTyre(x,p,1./hz,radius,load,false);
            const double end=x.omega*radius;
            const double work=(x.speed*x.longitudinal+side*x.lateral)/hz+
                .5*inertia*(end*end-u*u)/(radius*radius);
            if (!(work<=1.e-8 && end*x.speed>=-1.e-10 &&
                  std::hypot(x.longitudinal,x.lateral)<=mu*load+1.e-8)) return 1;
            if (!brake && !rolling && u==x.speed && std::abs(x.longitudinal)>1.e-8) return 2;
            std::printf("%d,%g,%g,%g,%g,%g,%g,%g,%.12g,%.12g,%.12g,%.12g\n",
                hz,speed,deck,x.speed,side,u,brake,rolling,x.longitudinal,x.lateral,end,work);
        }
        for (double grade : {-.35,-.19,0.,.19,.35}) {
            Contact x;
            x.normal=load;
            x.surfaceFriction=mu;
            x.lateralSpeed=.4*std::atanh(grade/mu);
            Parameters p;
            p.inertia=inertia;
            resolveTyre(x,p,1./hz,radius,load,false);
            if (std::abs(x.lateral+grade*load)>1.e-8) return 3;
        }
        // Closed compression loop with the progressive bump stop engaged.
        double work=0, damping=0;
        for (int i=0; i<2*hz; ++i) {
            const double dx=(i<hz?1.:-1.)*.3/hz;
            const double x=(i<hz?i:2*hz-i)*.3/hz;
            const auto terms=compliantLoad(x+.5*dx,.3,dx*hz,50000,500);
            work+=(terms.spring+terms.bumpStop)*dx;
            damping-=terms.damper*dx;
            if (i==hz-1 && std::abs(work-(2250.+36.))>40./(hz*hz)*100) return 4;
        }
        if (std::abs(work)>1.e-8 || !(damping<0)) return 5;
    }
}
