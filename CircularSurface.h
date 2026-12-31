#pragma once
#include <jibbs/gps/GPSLocation.h>
#include <jibbs/boundary/BoundaryHelperT.h>
#include <vector>
#include <cmath>

// The authored surface is faceted. Use the exact triangles, including
// the index-buffer diagonal, rather than fitting a cone or a quad plane.
namespace CircularSurface {
// With zero yaw the SDK rotates up by bank first, then pitch.
// Recover pitch in the YZ plane after factoring out cos(bank).
inline Quarternion<float> contactFrame(const Vector3D& n) {
    return MathSupport<float>::MakeQ(
        float(RadiansToDegrees(std::atan2(n.z,n.y))),0.f,
        float(-RadiansToDegrees(std::atan2(n.x,std::hypot(n.y,n.z)))));
}
inline GPSLocation origin() { return GPSLocation(51.441866,-0.465477); }
inline Vector3D local(const GPSLocation& p) {
    const auto o=origin();
    return QVRotate(~o.makeQOrientation(),p.position()-o.position());
}
struct Hit { Vector3D point,normal; double gap=0; int face=-1; };
inline bool triangle(Vector3D p,Vector3D a,Vector3D b,Vector3D c,Hit& out) {
    const auto u=b-a,v=c-a,w=p-a;
    const double det=u.x*v.z-v.x*u.z;
    if (std::abs(det)<1e-12) return false;
    const double s=(w.x*v.z-w.z*v.x)/det,t=(u.x*w.z-u.z*w.x)/det;
    if (!(s>=-1e-9 && t>=-1e-9 && s+t<=1.+1e-9)) return false;
    auto n=(u^v).Unit();
    if (n.y<0) n=-n;
    out.point=a+u*s+v*t;
    out.normal=n;
    out.gap=n*w;
    return std::isfinite(out.gap);
}
inline bool query(const std::vector<QuadPlaneBoundaryT>& cells,Vector3D p,Hit& out) {
    int i=0;
    for (const auto& q:cells) {
        // Every triangle lies within one 50 m chord and a 12.5 m
        // transverse step of its first vertex.
        if (std::abs(p.x-q[0].x)>64 || std::abs(p.z-q[0].z)>64) { i+=2;continue; }
        if (triangle(p,q[0].toDouble(),q[1].toDouble(),q[2].toDouble(),out)) {out.face=i;return true;}
        if (triangle(p,q[0].toDouble(),q[2].toDouble(),q[3].toDouble(),out)) {out.face=i+1;return true;}
        i+=2;
    }
    return false;
}
// Keep the original incremental chord construction, including its offset
// centre and bank schedule. Weld only the duplicated final texture row.
inline std::vector<Vector3F> vertices(float height,float radius,float step,float bank,int rows,int cols,bool weld=true) {
    std::vector<Vector3F> points;
    Vector3F p(-radius,height,0),d(0,0,-step);
    auto turn=MathSupport<float>::MakeQHeading(360.f/(rows-1));
    for (int z=0;z<rows;++z) {
        const auto h=MathSupport<float>::MakeQHeading(z*360.f/(rows-1));
        auto side=p;
        for (int x=0;x<cols;++x) {
            points.push_back(weld && z==rows-1 ? points[x] : side);
            auto b=MathSupport<float>::MakeQBank(bank*(1-float(x)/(cols-1)));
            side+=QVRotate(h*b,Vector3F(step/4,0,0));
        }
        d=QVRotate(turn,d);
        p+=d;
    }
    return points;
}
inline Vector3D centre() { return {-1750.+25./std::tan(3.141592653589793/218),0,25}; }
inline const auto& layout() {
    static const auto grid=vertices(40,1750,50,20,219,14);
    return grid;
}
inline Vector3D start(int lane) {
    const auto& v=layout();
    return (v[lane].toDouble()+v[lane+1].toDouble()+v[lane+14].toDouble()+v[lane+15].toDouble())*.25;
}
inline double radius(Vector3D p) { auto c=centre();return std::hypot(p.x-c.x,p.z-c.z); }
}
