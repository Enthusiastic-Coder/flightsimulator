#pragma once
#include "ForceMeasurement.h"
#include <cstdio>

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
