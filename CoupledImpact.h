#pragma once
#include "StructuralContact.h"
#include <stdexcept>

// Calibration-only velocity constraints in the body's pre-step basis.
// dv and dw are accumulated changes from the free (continuous) prediction.
namespace ImpactLab {
struct Point {
    Vector3D r{}, n{}, free{}, tangent{};
    double mu=0, target=0, lambda=0;
    Vector3D* force=nullptr;
    double* stop=nullptr;
    Vector3D impulse() const { return n*lambda+tangent; }
};
struct Set {
    static constexpr int capacity=32;
    Point points[capacity];
    int count=0, iterations=0;
    Vector3D dv{},dw{},angular{};
    double residual=0,work=0;
    Point& append() {
        if (count==capacity) throw std::runtime_error("impact capacity exceeded");
        return points[count++];
    }
    Vector3D delta(const Point& p) const { return dv+(dw^p.r); }
    void solve(double mass, const Matrix3x3D& inv) {
        if (!(mass>0)) throw std::runtime_error("invalid impact mass");
        auto apply=[&](const Point& p,Vector3D j){
            dv+=j/mass;
            angular+=p.r^j;
            dw=inv*angular;
        };
        for (int sweep=0;sweep<128;++sweep) {
            double change=0;
            for (int i=0;i<count;++i) {
                auto& p=points[i];
                const auto a=p.r^p.n;
                const double k=1/mass+a*(inv*a);
                if (!(k>0) || std::abs(p.n*p.n-1)>1e-6 || !ForceMeasurement::finiteVector(p.free))
                    throw std::runtime_error("invalid contact basis");
                const double old=p.lambda;
                p.lambda=std::max(0.,old+(p.target-p.n*(p.free+delta(p)))/k);
                apply(p,p.n*(p.lambda-old));
                change=std::max(change,k*std::abs(p.lambda-old));
                if (p.mu<=0) continue;
                // Project the accumulated two-dimensional impulse onto the disk.
                // trace(Kpoint) bounds its largest eigenvalue.
                const double bound=3/mass+(p.r*p.r)*(inv.e11+inv.e22+inv.e33);
                const auto v=p.free+delta(p);
                auto t=p.tangent-(v-p.n*(p.n*v))/bound;
                const double limit=p.mu*p.lambda;
                if (t.Magnitude()>limit) t=t*(limit/t.Magnitude());
                change=std::max(change,bound*(t-p.tangent).Magnitude());
                apply(p,t-p.tangent);
                p.tangent=t;
            }
            iterations=sweep+1;
            if (change<1e-10) break;
        }
        for (int i=0;i<count;++i) {
            const auto& p=points[i];
            const double error=p.n*(p.free+delta(p))-p.target;
            residual=std::max(residual,p.lambda>0 ? std::abs(error) : std::max(0.,-error));
            work+=p.impulse()*(p.free+delta(p)*.5);
        }
        if (!std::isfinite(work) || !(dv.Magnitude()<200) || !(dw.Magnitude()<20))
            throw std::runtime_error("impact increment outside laboratory envelope");
    }
};
inline thread_local Set* active=nullptr;
inline Vector3D limited(Vector3D m) {
    return std::max({std::abs(m.x),std::abs(m.y),std::abs(m.z)})>1e8 ? m.Unit()*1e8 : m;
}
inline double bias(double overlap,double dt) {
    return std::min(.25,.1*std::max(0.,overlap)/dt);
}
}
