#include "WheelStudy.h"
inline int testTyre(){
    using namespace WheelStudy;
    const Vector3D up(0,1,0),front(0,0,-1);
    if(Basis(up,up).valid || Basis(Vector3D(0,0,0),front).valid)return 1;
    for(double a:{-20.,0.,20.})for(double yaw:{0.,72.,179.}){
        auto q=MathSupport<double>::MakeQ(a,yaw,13.);
        Basis f(QVRotate(q,up),QVRotate(q,front));
        auto velocity=QVRotate(q,Vector3D(5,2,-7));
        const auto omega=QVRotate(q,up);
        const auto arm=QVRotate(q,front*2.);
        const auto rel=velocity+(omega^arm)-QVRotate(q,Vector3D(3,2,0));
        if(!f.valid || std::abs(rel*f.t-7)>1e-9 || std::abs(rel*f.s)>1e-9 ||
            std::abs(f.s*f.t)+std::abs(f.t*f.n)+std::abs(f.s*f.n)>1e-9)return 2;
    }
    std::puts("hz,v,side,u,normal,lock,fx,fy,end,slipJ");
    for(int hz:{30,60,120,240,480})for(double v:{-20.,-.01,0.,.01,20.})
    for(double side:{-4.,0.,4.})for(double u:{-20.,0.,20.})
    for(double n:{-1.,0.,4000.})for(int lock:{0,1}){
        const auto r=solve(v,side,u,n,.3,1./hz,100,lock,Coupled);
        const double loss=(r.x*v+r.y*side)/hz+50*(r.u*r.u-u*u)+r.brakeJ;
        if(!(std::hypot(r.x,r.y)<=.3*std::max(0.,n)+1e-8 && loss<=1e-8 &&
             r.y*side<=0 && (!lock || r.u*u>=0) && std::isfinite(slip(v,u))))return 3;
        if(v==u && !lock && r.x!=0)return 4;
        std::printf("%d,%.9g,%.9g,%.9g,%.9g,%d,%.12g,%.12g,%.12g,%.12g\n",hz,v,side,u,n,lock,r.x,r.y,r.u,loss);
    }
    return 0;
}
