#pragma once

#include "RigidBody.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <tuple>

namespace MassProperties
{
inline Matrix3x3D diagonal(Vector3D d)
{
    return {d.x,0,0, 0,d.y,0, 0,0,d.z};
}

struct PrincipalInertia
{
    std::array<double,3> moments;
    std::array<Vector3D,3> axes;
};

struct State
{
    double mass=0;
    Vector3D cg;
    Matrix3x3D inertia;
};

struct Component
{
    const char* name;
    double mass;
    Vector3D position;
    Matrix3x3D localInertia;
    QuarternionD orientation{1,0,0,0};
    bool variable=false;
};

inline bool finite(Vector3D v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline Matrix3x3D fromColumns(Vector3D x,Vector3D y,Vector3D z)
{
    return {x.x,y.x,z.x, x.y,y.y,z.y, x.z,y.z,z.z};
}

inline Matrix3x3D parallelAxis(Vector3D d,double mass)
{
    return diagonal({d*d,d*d,d*d})*mass -
        fromColumns(d*(mass*d.x),d*(mass*d.y),d*(mass*d.z));
}

inline std::optional<PrincipalInertia> principal(const Matrix3x3D& i)
{
    const auto fields=std::array{i.e11,i.e12,i.e13,i.e21,i.e22,i.e23,i.e31,i.e32,i.e33};
    if (!std::all_of(fields.begin(),fields.end(),[](double x) { return std::isfinite(x); }))
        return {};
    const double scale=std::max({1.,std::abs(i.e11),std::abs(i.e22),std::abs(i.e33)});
    const double tolerance=1e-12*scale;
    if (std::abs(i.e12-i.e21)>tolerance || std::abs(i.e13-i.e31)>tolerance || std::abs(i.e23-i.e32)>tolerance)
        return {};
    double a[3][3]{{i.e11,i.e12,i.e13},{i.e12,i.e22,i.e23},{i.e13,i.e23,i.e33}};
    std::array<Vector3D,3> axes{Vector3D(1,0,0),Vector3D(0,1,0),Vector3D(0,0,1)};
    for (int iteration=0;iteration<32;++iteration)
    {
        int p=0,q=1;
        for (const auto& pair : {std::array{0,2},std::array{1,2}})
            if (std::abs(a[pair[0]][pair[1]])>std::abs(a[p][q]))
                std::tie(p,q)=std::pair(pair[0],pair[1]);
        if (std::abs(a[p][q])<=tolerance)
        {
            std::array<int,3> order{0,1,2};
            std::stable_sort(order.begin(),order.end(),[&](int l,int r) { return a[l][l]<a[r][r]; });
            PrincipalInertia result;
            for (int j=0;j<3;++j)
            {
                result.moments[j]=a[order[j]][order[j]];
                result.axes[j]=axes[order[j]];
            }
            if (((result.axes[0]^result.axes[1])*result.axes[2])<0)
                result.axes[2]=-result.axes[2];
            return result;
        }
        const double angle=.5*std::atan2(2*a[p][q],a[q][q]-a[p][p]);
        const double c=std::cos(angle),s=std::sin(angle);
        const double diagonalP=a[p][p],diagonalQ=a[q][q],off=a[p][q];
        const int r=3-p-q;
        const double rp=a[r][p],rq=a[r][q];
        a[p][p]=c*c*diagonalP-2*c*s*off+s*s*diagonalQ;
        a[q][q]=s*s*diagonalP+2*c*s*off+c*c*diagonalQ;
        a[p][q]=a[q][p]=0;
        a[p][r]=a[r][p]=c*rp-s*rq;
        a[q][r]=a[r][q]=s*rp+c*rq;
        const auto old=axes[p];
        axes[p]=c*old-s*axes[q];
        axes[q]=s*old+c*axes[q];
    }
    return {};
}

inline bool realizable(const PrincipalInertia& inertia,bool allowZero=false)
{
    const auto& p=inertia.moments;
    const double tolerance=1e-10*std::max(1.,p[2]);
    return (allowZero ? p[0]>=-tolerance : p[0]>0) && p[2]<=p[0]+p[1]+tolerance;
}

inline Matrix3x3D rotatedInertia(const Component& component)
{
    const auto& q=component.orientation;
    const auto rotation=fromColumns(QVRotate(q,Vector3D(1,0,0)),QVRotate(q,Vector3D(0,1,0)),QVRotate(q,Vector3D(0,0,1)));
    return rotation*component.localInertia*rotation.Transpose();
}

template<class Components>
std::optional<State> aggregate(const Components& components)
{
    State result;
    for (const auto& c : components)
    {
        const auto local=principal(c.localInertia);
        if (!std::isfinite(c.mass) || c.mass<0 || !finite(c.position) ||
            !local || !realizable(*local,true) || std::abs(c.orientation.Magnitude()-1)>1e-10 ||
            !std::isfinite(c.orientation.Magnitude()) || (c.mass==0 && local->moments[2]!=0))
            return {};
        result.mass+=c.mass;
        result.cg+=c.position*c.mass;
    }
    if (!(result.mass>0) || !std::isfinite(result.mass))
        return {};
    result.cg/=result.mass;
    if (!finite(result.cg))
        return {};
    for (const auto& c : components)
        result.inertia+=rotatedInertia(c)+parallelAxis(c.position-result.cg,c.mass);
    const auto p=principal(result.inertia);
    return p && realizable(*p) ? std::optional(result) : std::nullopt;
}

inline Matrix3x3D conventional(const Matrix3x3D& i)
{
    // Forward, right, down from native right, up, aft.
    const Matrix3x3D axes{0,0,-1, 1,0,0, 0,-1,0};
    return axes*i*axes.Transpose();
}

inline State read(const RigidBody& body)
{
    return {body.getMass(),body.cg(),body.inertiaMatrix()};
}
}
