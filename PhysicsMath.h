#pragma once
#include "RigidBody.h"
#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <cmath>
#include <limits>

// Simulator-owned policy. Never reinterpret SDK or recording memory.
namespace PhysicsMath {
using V=glm::dvec3;
using M=glm::dmat3;
using Q=glm::dquat;
inline V toGL(const Vector3D& a){return {a.x,a.y,a.z};}
inline bool unitQuaternion(Q q,Q& result){
    const double m=glm::length(q);
    result=Q(0.,0.,0.,0.);
    if(!std::isfinite(m)||m<=std::numeric_limits<double>::epsilon())return false;
    result=q/m;
    return true;
}
inline Q toGL(const QuarternionD& a){return {a.n,a.v.x,a.v.y,a.v.z};}
inline M toGL(const Matrix3x3D& a){
    return {{a.e11,a.e21,a.e31},{a.e12,a.e22,a.e32},{a.e13,a.e23,a.e33}};
}
inline Vector3D sdk(V a){return {a.x,a.y,a.z};}
inline QuarternionD sdk(Q a){return {a.w,a.x,a.y,a.z};}
inline Matrix3x3D sdk(M a){
    return {a[0][0],a[1][0],a[2][0],a[0][1],a[1][1],a[2][1],a[0][2],a[1][2],a[2][2]};
}
inline double norm(V v){return std::max({std::abs(v.x),std::abs(v.y),std::abs(v.z)});}
inline double norm(M m){return norm(glm::abs(m[0])+glm::abs(m[1])+glm::abs(m[2]));}
inline bool finite(V a){return std::isfinite(a.x)&&std::isfinite(a.y)&&std::isfinite(a.z);}
inline bool finite(M a){return finite(a[0])&&finite(a[1])&&finite(a[2]);}
enum class Backend { Legacy, Corrected, GLM };
inline Backend backend=Backend::Legacy; // Fixed at process startup.
enum class Status { Good, Marginal, Invalid, Singular, IllConditioned, Asymmetric, NotPositive, Triangle, Residual, Range };
inline const char* label(Status s){
    constexpr const char* names[]={"OK","Marginal","Invalid","Singular","IllConditioned","Asymmetric","NotPositive","Triangle","Residual","Range"};
    return names[int(s)];
}
struct Result {
    Status status=Status::Invalid;
    double scale=0,condition=0,left=0,right=0;
    M inverse{0.};
    bool ok()const{return status==Status::Good || status==Status::Marginal;}
};
// Inertia is physically realisable iff C = tr(I)/2 Id - I is PSD.
// Test all principal minors with a small tolerance after scaling.
inline bool physical(M a){
    const M c=M(.5*(a[0][0]+a[1][1]+a[2][2]))-a;
    constexpr double tol=128*std::numeric_limits<double>::epsilon();
    for(int i=0;i<3;++i){
        if(c[i][i]< -tol)return false;
        for(int k=0;k<i;++k)if(c[i][i]*c[k][k]-c[i][k]*c[k][i]< -tol)return false;
    }
    return glm::determinant(c)>=-tol;
}
struct Factor {
    M lu{0.};
    int perm[3]={0,1,2};
    bool symmetric=false;
    Status factor(M a,bool spd){
        symmetric=spd;
        if(spd){
            if(norm(a-glm::transpose(a))>128*std::numeric_limits<double>::epsilon())return Status::Asymmetric;
            for(int i=0;i<3;++i)for(int j=0;j<=i;++j){
                double d=a[j][i];
                for(int k=0;k<j;++k)d-=lu[k][i]*lu[k][j];
                if(i==j && d<=0)return d==0?Status::Singular:Status::NotPositive;
                lu[j][i]=i==j?std::sqrt(d):d/lu[j][j];
            }
        }else{
            lu=a;
            V scale{};
            for(int i=0;i<3;++i){
                scale[i]=norm(glm::transpose(a)[i]);
                if(!scale[i])return Status::Singular;
            }
            for(int k=0;k<3;++k){
                int p=k;
                for(int i=k+1;i<3;++i)
                    if(std::abs(lu[k][i])/scale[i]>std::abs(lu[k][p])/scale[p])p=i;
                if(lu[k][p]==0)return Status::Singular;
                std::swap(perm[k],perm[p]);std::swap(scale[k],scale[p]);
                for(int j=0;j<3;++j)std::swap(lu[j][k],lu[j][p]);
                for(int i=k+1;i<3;++i){
                    lu[k][i]/=lu[k][k];
                    for(int j=k+1;j<3;++j)lu[j][i]-=lu[k][i]*lu[j][k];
                }
            }
        }
        return Status::Good;
    }
    V solveScaled(V b)const{
        V x{};
        for(int i=0;i<3;++i){
            x[i]=b[perm[i]];
            for(int j=0;j<i;++j)x[i]-=lu[j][i]*x[j];
            if(symmetric)x[i]/=lu[i][i];
        }
        for(int i=2;i>=0;--i){
            for(int j=i+1;j<3;++j)x[i]-=(symmetric?lu[i][j]:lu[j][i])*x[j];
            x[i]/=lu[i][i];
        }
        return x;
    }
};
inline Result invert(M a,bool inertia=true,V* solution=nullptr,V rhs=V(0.)){
    Result r;
    if(solution)*solution=V(0.);
    if(!finite(a)||!finite(rhs))return r;
    for(int i=0;i<3;++i)r.scale=std::max(r.scale,norm(a[i]));
    if(!r.scale){r.status=Status::Singular;return r;}
    a/=r.scale;
    Factor f;
    r.status=f.factor(a,inertia);
    if(!r.ok())return r;
    if(inertia&&!physical(a)){r.status=Status::Triangle;return r;}
    M b(0.);
    for(int j=0;j<3;++j)b[j]=f.solveScaled(M(1.)[j]);
    if(!finite(b)){r.status=Status::Range;return r;}
    r.condition=norm(a)*norm(b);
    if(r.condition>1e12){r.status=Status::IllConditioned;return r;}
    r.left=norm(a*b-M(1.));r.right=norm(b*a-M(1.));
    if(std::max(r.left,r.right)>std::max(1e-12,64*std::numeric_limits<double>::epsilon()*r.condition)){
        r.status=Status::Residual;return r;
    }
    const M inv=b/r.scale;
    if(!finite(inv)){r.status=Status::Range;return r;}
    if(solution){
        V x=f.solveScaled(rhs/r.scale);
        if(!finite(x)){r.status=Status::Range;return r;}
        const V scaled=rhs/r.scale;
        const double error=norm(a*x-scaled);
        if(!std::isfinite(error)||error>1e-12*(norm(a)*norm(x)+norm(scaled))){
            r.status=Status::Residual;return r;
        }
        *solution=x;
    }
    r.inverse=inv;
    if(r.condition>1e8)r.status=Status::Marginal;
    return r;
}
}
