#pragma once
#include "../PhysicsKernel.h"
#include <random>
namespace PhysicsMath {
inline int audit(bool verbose){
    std::mt19937_64 rng(42802);
    auto random=[&]{return double(rng()>>11)*0x1p-52-1;};
    int errors=0,n=0;
    Q out;
    if(unitQuaternion(Q(0.,0.,0.,0.),out)||unitQuaternion(Q(NAN,1.,0.,0.),out)||
       unitQuaternion(Q(1e-25,0.,0.,0.),out))++errors;
    if(verbose)std::cout<<std::setprecision(17)<<"id,name,inertia,status,scale,kappa,left,right,backward,solutionError,legacyError,a,b,c,d,e,f,g,h,i\n";
    auto test=[&](const char* tag,M m,bool inertia,int expect){
        V x{},truth(.23,-.8,.43),b=m*truth;
        auto r=invert(m,inertia,&x,b);
        const double residual=r.ok()?norm(m*x-b)/(norm(m)*norm(x)+norm(b)):0;
        if((expect>=0&&r.ok()!=bool(expect))||(r.ok()&&(!finite(x)||!finite(r.inverse)||residual>1e-12)))++errors;
        if(verbose){
            std::cout<<n<<','<<tag<<','<<inertia<<','<<label(r.status)<<','<<r.scale<<','<<r.condition
                     <<','<<r.left<<','<<r.right<<','<<residual<<','<<norm(x-truth)<<',';
            if(finite(m))std::cout<<norm(m*toGL(sdk(m).Inverse())-M(1.));
            for(int j=0;j<3;++j)for(int k=0;k<3;++k)std::cout<<','<<m[k][j];
            std::cout<<'\n';
        }
        ++n;
    };
    auto diag=[](double x,double y,double z){return M({x,0,0},{0,y,0},{0,0,z});};
    const auto d=diag(3,4,6);
    for(double s:{1e-12,1e-9,1e-6,.001,1.,1e3,1e6,1e9,1e12}){
        test("scale",d*s,true,1);
        for(double k:{1.,10.,100.,1e4,1e6,1e8,1e10,1e12,1e14,1e16}){
            M a=diag(1/k,1,1)*s;
            test("conditioning",a,true,k==1e12?-1:int(k<1e12));
            test("general",a,false,k==1e12?-1:int(k<1e12));
        }
    }
    for(double factor:{.999999999,1.000000001})
        test("threshold",d*(factor*std::cbrt(double(std::numeric_limits<float>::epsilon())/72)),true,1);
    for(bool spd:{false,true}){
        test("zero",M(0.),spd,0);
        test("negative",M(-1.),spd,!spd);
        test("indefinite",diag(-1,1,2),spd,!spd);
        test("impossible",diag(1,1,3),spd,!spd);
        test("repeat",M({1,1,0},{1,1,0},{0,0,1}),spd,0);
        test("NaN",diag(NAN,1,2),spd,0);
        test("Inf",diag(INFINITY,1,2),spd,0);
        test("shear",M({1,2,0},{0,1,0},{0,1,2}),spd,!spd);
    }
    for(int j=0;j<12000;++j){
        const Q q=glm::normalize(Q(1.,random(),random(),random()));
        const M R=glm::mat3_cast(q);
        const V v(random(),random(),random());
        const double s=std::pow(10.,12*random());
        const auto u=sdk(q);
        if(norm(toGL(QVRotate(u,sdk(v)))-R*v)>1e-12 || norm(glm::transpose(R)*R-M(1.))>1e-12 ||
           std::abs(glm::determinant(R)-1)>1e-12 || norm(toGL(sdk(R))-R)>0 ||
           norm(toGL(sdk(v)^sdk(R*v))-glm::cross(v,R*v))>1e-12)++errors;
        if(j%2)test("rotated",R*d*glm::transpose(R)*s,true,1);
        else test("generalSeed",R*d*s,false,1);
    }
    for(int id=0;id<=2;++id){
        Override scope(id);
        RotationStudy::Setup s;
        RotationStudy::Laboratory l;
        s.mode=4;
        l.reset(s);for(int i=0;i<1500;++i)l.tick();
        auto w=l.b.angularVelocity();
        s.I=s.I*.001;
        l.reset(s);for(int i=0;i<1500;++i)l.tick();
        double change=(l.b.angularVelocity()-w).Magnitude();
        if(!std::isfinite(change)||(id==0?change<1.:change>1e-11))++errors;
        for(double t:{1e8,std::nextafter(1e8,INFINITY)}){
            s=RotationStudy::Setup{};s.hz=180;s.w={};s.torque={t,t,0};
            l.reset(s);l.tick();
            if(l.info.torqueLimit!=(t>1e8))++errors;
            const double expected=t>1e8?1e8/180.:std::sqrt(2.)*t/180.;
            if(std::abs(l.L.Magnitude()-expected)>1e-8)++errors;
        }
    }
    std::cerr<<"H2 cases "<<n<<" errors "<<errors<<'\n';
    return errors?1:0;
}
}
