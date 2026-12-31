#pragma once
#include "StructuralContact.h"
#include <cstdio>

inline int testStructuralContact()
{
    using StructuralContact::evaluate;
    const Matrix3x3D I(4,0,1,0,5,0,1,0,3);
    const Vector3D zero(0,0,0), up(0,1,0), r(2,0,0), v(0,-3,0);
    int failures=0;
    std::puts("test,hz,absolute_error,tolerance,pass");
    for (int hz:{30,60,120,240})
    {
        const double dt=1./hz;
        auto check=[&](const char* name,double error){
            const bool pass=std::abs(error)<1e-9;
            failures+=!pass;
            std::printf("%s,%d,%.17g,1e-9,%d\n",name,hz,std::abs(error),int(pass));
        };
        const auto a=evaluate(2,I,zero,up,v,.5,dt);
        check("central",a.impulse-9);
        check("rebound",v.y+a.impulse/2-1.5);
        const auto b=evaluate(2,I,r,up,v,0,dt);
        check("offset_mass",b.mass-22./43);
        check("linear",b.impulse/2-33./43);
        auto dw=I.Inverse()*(r^(up*b.impulse));
        check("angular",(dw-Vector3D(-12./43,0,48./43)).Magnitude());
        check("post_normal",v.y+b.impulse/2+(dw^r).y);
        const auto q=MathSupport<double>::MakeQ(20.,40.,-35.);
        const auto world=QVRotate(q,up*b.impulse);
        check("rotated",QVRotate(q,v)*QVRotate(q,up)+world.Magnitude()/b.mass);
        check("slope",(evaluate(2,I,zero,{.6,.8,0},v,0,dt).impulse-4.8));
        check("spin",evaluate(2,I,r,up,v+(Vector3D(0,0,1)^r),0,dt).speed+1);
        check("separating",evaluate(2,I,r,up,up,0,dt).impulse);
        check("penetration_velocity_only",evaluate(2,I,r,up,zero,0,dt).impulse);
        double speed=0,sum=0;
        for (int i=0;i<hz;++i)
        {
            speed-=9.81*dt;
            double j=evaluate(2,I,zero,up,up*speed,0,dt).impulse;
            speed+=j/2; sum+=j;
        }
        check("support",speed);
        check("duration",sum-19.62);
        check("symmetry",((r^(up*b.impulse))+((-r)^(up*evaluate(2,I,-r,up,v,0,dt).impulse))).Magnitude());
        for (double m:{.001,1e6}) check("mass_range",evaluate(m,I,zero,up,v,0,dt).mass/m-1);
        check("mass_invalid",evaluate(-1,I,r,up,v,0,dt).valid);
        check("tensor_invalid",evaluate(2,Matrix3x3D(1,0,0,0,0,0,0,0,1),r,up,v,0,dt).valid);
        check("normal_invalid",evaluate(2,I,r,zero,v,0,dt).valid);
        check("time_invalid",evaluate(2,I,r,up,v,0,0).valid);
        check("velocity_invalid",evaluate(2,I,r,up,{NAN,0,0},0,dt).valid);
    }
    return failures;
}
