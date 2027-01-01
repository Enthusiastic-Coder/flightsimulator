#pragma once
#include "../PhysicsKernel.h"
#include <random>
#include <type_traits>
namespace PhysicsMath {
// Test-only compatibility with the older pinned submodule and archived H2 columns.
template<class T, class = void> struct CheckedSDK : std::false_type {};
template<class T> struct CheckedSDK<T, std::void_t<decltype(&T::TryInverse)>> : std::true_type {};
inline Matrix3x3D historicalSDKInverse(Matrix3x3D a){
    double d=a.det();
    if(std::abs(d)<std::numeric_limits<float>::epsilon())d=1;
    return {(a.e22*a.e33-a.e23*a.e32)/d, (a.e13*a.e32-a.e12*a.e33)/d, (a.e12*a.e23-a.e13*a.e22)/d,
            (a.e23*a.e31-a.e21*a.e33)/d, (a.e11*a.e33-a.e13*a.e31)/d, (a.e13*a.e21-a.e11*a.e23)/d,
            (a.e21*a.e32-a.e22*a.e31)/d, (a.e12*a.e31-a.e11*a.e32)/d, (a.e11*a.e22-a.e12*a.e21)/d};
}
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
            if(finite(m))std::cout<<norm(m*toGL(historicalSDKInverse(sdk(m)))-M(1.));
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
        const bool original=id==0 && !CheckedSDK<Matrix3x3D>::value;
        if(!std::isfinite(change)||(original?change<1.:change>1e-11))++errors;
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
