#pragma once
#include "ForceMeasurement.h"
#include "SimulationTiming.h"
#include <vector>
#include <cstdio>

inline int testLeafSensor()
{
    using namespace ForceMeasurement;
    int failures=0;
    std::puts("test,hz,error,pass");
    for (int hz:{30,60,120,180,240,480,960}) {
        const Vector3D g(0,-g0,0),zero(0,0,0);
        const QuarternionD id(1,0,0,0);
        const double h=1./hz,m=62500.;
        auto check=[&](const char* label,double x) {
            const bool ok=std::abs(x)<1e-10;
            std::printf("%s,%d,%.17g,%d\n",label,hz,x,int(ok));
            failures+=!ok;
        };
        Interval a;
        Sample s{};
        for (int i=-32;i<=32;++i) {
            const double theta=i*.09,c=std::cos(theta),b=std::sin(theta);
            const QuarternionD q(std::cos(theta/2),0,0,std::sin(theta/2));
            a.begin({},zero,id,m,h);
            a.leaf({zero,zero},id,g,m,.25*h);
            a.leaf({zero,zero},q,g,m,.75*h);
            s=a.finish(zero,q,m);
            check("valid",!s.clean);
            check("changing_axes",s.leafMean.y/g0-(.25+.75*c));
            check("cross_axis",s.leafMean.x/g0-.75*b);
            check("end_axes",s.specificEnd.y/g0-c);
            a.begin({},zero,q,m,h);
            a.leaf({g*m,zero},q,g,m,h);
            s=a.finish(g*h,q,m);
            check("ballistic",s.leafMean.Magnitude());
        }
        for (int i=1;i<=hz;++i) {
            a.begin(s,zero,id,m,h);
            a.leaf({zero,zero},id,g,m,h);
            s=a.finish(zero,id,m);
            check("step",s.filtered.y/g0-(1-std::exp(-i*h/.040)));
        }
        a.begin(s,zero,id,m,h);
        a.active.contact=true;
        a.leaf({zero,zero},id,g,m,h);
        s=a.finish(zero,id,m);
        check("mixed_contact",s.clean);
        a.begin(s,zero,id,m,h);
        a.leaf({g*m,zero},id,g,m,h);
        check("release",a.finish(g*h,id,m).filtered.Magnitude());
        a.begin({},zero,id,m,h);
        a.leaf({{NAN,0,0},zero},id,g,m,h);
        check("bad_leaf",a.finish(zero,id,m).valid);
        a.begin({},zero,id,m,h);
        check("missing",a.finish(zero,id,m).valid);
    }
    // Compare every completed physics tick with the same simulated force history.
    using namespace SimulationTiming;
    for (int rate:{180,240,480,960}) {
        std::vector<double> reference;
        for (int fps:{60,15,30,90,120,144,0}) {
            Clock clock(rate);
            ForceMeasurement::Sample last;
            std::vector<double> path;
            auto tick=[&](I i,double h) {
                const double t=i*h,angle=.6*std::sin(7*t);
                const QuarternionD q(std::cos(.5*angle),0,0,std::sin(.5*angle));
                const Vector3D g(0,-g0,0),zero(0,0,0);
                const auto load=g0*(1+.25*std::cos(t*3));
                const Vector3D a(-load*std::sin(angle),load*std::cos(angle)-g0,0);
                Interval acc;
                acc.begin(last,zero,q,10,h);
                acc.leaf({a*10.,zero},q,g,10,h);
                last=acc.finish(a*h,q,10);
                if (!last.clean || std::abs(last.leafMean.y-load)>1e-10) ++failures;
                path.push_back(last.filtered.y);
            };
            for (I f=0;clock.elapsed<4*second;++f) {
                const I jitter[]={10500000,22000000,100000000,250000000,650000000};
                const I delta=fps ? (f+1)*second/fps-f*second/fps : jitter[f%5];
                clock.advance(std::min(delta,4*second-clock.elapsed),false,tick);
            }
            while (clock.due()) clock.advance(0,false,tick);
            if (reference.empty()) reference=path;
            const bool ok=path==reference && path.size()==std::size_t(rate*4);
            std::printf("schedule_fps%d,%d,%d,%d\n",fps,rate,!ok,ok);
            failures+=!ok;
        }
    }
    return failures ? 1 : 0;
}

// Compare against analytic rotations as well as round trips. SI except g.
inline int testForceMeasurement()
{
    using namespace ForceMeasurement;
    int failures=0;
    std::puts("test,hz,absolute_error,tolerance,pass");
    for (int hz:{30,60,120,240})
    {
        auto check=[&](const char* name,double error,double tolerance=1.e-10) {
            const bool ok=std::isfinite(error) && std::abs(error)<=tolerance;
            std::printf("%s,%d,%.17g,%.17g,%d\n",name,hz,std::abs(error),tolerance,int(ok));
            failures+=!ok;
        };
        const double dt=1./hz,m=20;
        const Vector3D zero(0,0,0),gravity(0,-g0,0),v(10,2,-20),r(2,-1,4),force(11,7,-5);
        const auto id=MathSupport<double>::MakeQ(0,0,0);
        const QuarternionD z90(std::sqrt(.5),0,0,std::sqrt(.5));
        check("force_sign",(bodyAt({{0,1,0},zero},z90).force-Vector3D(1,0,0)).Magnitude());
        Sample previous;
        check("constructed",previous.valid);
        for (int i=0;i<36;++i)
        {
            const auto q=MathSupport<double>::MakeQ(3.*i,11.*i,-7.*i);
            const auto body=bodyAt({force,r^force},q);
            check("force_rotation",(QVRotate(q,body.force)-force).Magnitude());
            check("moment_arm",(body.moment-(QVRotate(~q,r)^body.force)).Magnitude());
            check("moment_rotation",(QVRotate(q,body.moment)-(r^force)).Magnitude());
            Interval a;
            const auto g=QVRotate(q,gravity);
            a.begin(previous,v,q,m,dt);
            a.leaf({zero,zero},q,g,m,dt);
            const auto rest=a.finish(v,q,m);
            check("supported",rest.specificEnd.y/g0-1);
            check("cache_valid",!rest.valid || rest.step!=previous.step+1);
            a.begin(rest,v,q,m,dt);
            a.leaf({g*m,zero},q,g,m,dt);
            previous=a.finish(v+g*dt,q,m);
            check("free_fall",previous.specificEnd.Magnitude());
            check("acceleration",(previous.acceleration-g).Magnitude());
        }
        Interval a;
        a.begin(previous,v,id,m,dt);
        a.leaf({zero,force},id,gravity,m,dt);
        auto s=a.finish(v,z90,m);
        check("torque_only",s.acceleration.Magnitude()+(s.body.moment-force).Magnitude());
        check("sample_orientation",s.normal(Feedback::Branch,0)-1);
        check("legacy",s.normal(Feedback::Legacy,3)-3);
        check("end_orientation",s.normal(Feedback::IntervalEnd,1));
        check("start_orientation",s.normal(Feedback::IntervalStart,0)-1);
        a.begin(s,v,id,m,dt);
        a.leaf({force,zero},id,zero,m,.25*dt);
        a.leaf({force*3.,zero},id,zero,m,.75*dt);
        s=a.finish(v+force*(2.5*dt/m),id,m);
        check("weighted_branches",(s.acceleration-force*(2.5/m)).Magnitude());
        check("final_branch",(s.branch.force-force*3.).Magnitude());
        check("momentum",s.residual.Magnitude());
        a.begin(s,v,id,m,dt);
        a.leaf({force/dt,zero},id,zero,m,dt);
        s=a.finish(v+force/m,id,m);
        check("impulse",s.residual.Magnitude());
        a.begin(s,v,id,m,dt);
        a.leaf({zero,zero},id,zero,m,dt);
        check("discrete_impulse",(a.finish(v+force/m,id,m).residual-force).Magnitude());
        a.begin(s,v,id,m,0);
        check("invalid_dt",a.finish(v,id,m).valid);
        a.begin(s,v,id,m,dt);
        a.leaf({force,zero},id,zero,m,dt);
        check("changed_mass",a.finish(v,id,m+1).valid);
        check("invalid_velocity",a.finish({NAN,0,0},id,m).valid);
    }
    return failures ? 1 : 0;
}
