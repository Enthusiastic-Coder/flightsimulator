#pragma once
#include "ReferenceFrame.h"
#include "RigidBody.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

// Samples use SI and a CG origin. The solver and UI share one simulation
// thread. Only a completed, per-vehicle Sample is exposed to consumers.
namespace ForceMeasurement {
constexpr double g0=9.80665;
enum class Feedback { Legacy, Branch, IntervalEnd, IntervalStart, LeafMean, Sensor };

// Set only by the isolated calibration entry point. No saved user setting.
inline thread_local Feedback comparison=Feedback::Legacy;
inline thread_local bool trace=false;
inline const char* label(Feedback f)
{
    switch (f) {
    case Feedback::LeafMean:return "F4 leaf mean";
    case Feedback::Sensor:return "F5 causal 40 ms";
    case Feedback::Branch:return "branch";
    case Feedback::IntervalEnd:return "interval / end";
    case Feedback::IntervalStart:return "interval / start";
    default:return "legacy compatibility";
    }
}

struct WorldWrench { Vector3D force{}, moment{}; };
struct BodyWrench { Vector3D force{}, moment{}; };
inline BodyWrench bodyAt(const WorldWrench& w,const QuarternionD& q)
{
    return {QVRotate(~q,w.force),QVRotate(~q,w.moment)};
}
inline bool validRotation(const QuarternionD& q)
{
    return std::abs(q.n*q.n+q.v*q.v-1.)<1.e-8;
}
inline bool finiteVector(const Vector3D& a)
{
    return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z);
}
struct Sources {
    Vector3D propulsion{}, support{}, aero{};
    bool contact=false;
};
struct Sample {
    Vector3D leafMean{}, filtered{};
    Sources contributions{};
    bool clean=false;
    std::uint64_t step=0;
    int branches=0;
    bool valid=false;
    double end=0,dt=0,branchDt=0,mass=0;
    QuarternionD startQ{},branchQ{},endQ{};
    WorldWrench branch{}; // last leaf, before integration and torque limiting
    BodyWrench body{};
    Vector3D appliedMoment{},gravity{},specificBranch{},specificEnd{},specificStart{};
    Vector3D impulse{},gravityIntegral{},velocityDelta{},acceleration{},residual{};
    double normal(Feedback selected,double legacy) const
    {
        switch (selected) {
        case Feedback::LeafMean:return leafMean.y/g0;
        case Feedback::Sensor:return filtered.y/g0;
        case Feedback::Branch:return specificBranch.y/g0;
        case Feedback::IntervalEnd:return specificEnd.y/g0;
        case Feedback::IntervalStart:return specificStart.y/g0;
        default:return legacy;
        }
    }
};
struct Interval {
    Sample sample{};
    Sources active{};
    Vector3D prior{};
    bool continuing=false;
    Vector3D initialVelocity{};
    double duration=0;
    bool consistent=true;
    void begin(const Sample& previous,const Vector3D& velocity,const QuarternionD& q,double mass,double dt)
    {
        sample={};
        active={};
        prior=previous.filtered;
        continuing=previous.valid && previous.clean && previous.mass==mass;
        sample.step=previous.step+1;
        sample.end=previous.end;
        sample.dt=dt;
        sample.mass=mass;
        sample.startQ=q;
        initialVelocity=velocity;
        duration=0;
        consistent=dt>0 && std::isfinite(dt) && mass>0 && std::isfinite(mass) && validRotation(q);
    }
    void leaf(const WorldWrench& world,const QuarternionD& q,const Vector3D& gravity,double mass,double dt)
    {
        consistent=consistent && mass==sample.mass && dt>0 && validRotation(q);
        if (!consistent || !finiteVector(world.force) || !finiteVector(world.moment) ||
            !finiteVector(gravity) || !std::isfinite(dt)) {
            consistent=false;
            return;
        }
        sample.leafMean+=QVRotate(~q,world.force/mass-gravity)*dt;
        auto& c=sample.contributions;
        c.contact|=active.contact;
        c.propulsion+=QVRotate(~q,active.propulsion)*(dt/mass);
        c.support+=QVRotate(~q,active.support)*(dt/mass);
        c.aero+=QVRotate(~q,active.aero)*(dt/mass);
        ++sample.branches;
        sample.branch=world;
        sample.branchQ=q;
        sample.gravity=gravity;
        sample.branchDt=dt;
        duration+=dt;
        sample.impulse+=world.force*dt;
        sample.gravityIntegral+=gravity*dt;
    }
    Sample finish(const Vector3D& velocity,const QuarternionD& q,double mass)
    {
        auto& s=sample;
        if (!consistent || !s.branches || mass!=s.mass || !validRotation(q) ||
            std::abs(duration-s.dt)>1.e-10*s.dt) return s;
        s.end+=s.dt;
        s.leafMean=s.leafMean/s.dt;
        auto& c=s.contributions;
        c.propulsion=c.propulsion/s.dt;
        c.support=c.support/s.dt;
        c.aero=c.aero/s.dt;
        s.filtered=continuing && !c.contact ?
            prior+(s.leafMean-prior)*(-std::expm1(-s.dt/.040)) : s.leafMean;
        s.endQ=q;
        s.body=bodyAt(s.branch,s.branchQ);
        s.specificBranch=QVRotate(~s.branchQ,s.branch.force/mass-s.gravity);
        s.velocityDelta=velocity-initialVelocity;
        s.acceleration=s.velocityDelta/s.dt;
        const auto specific=s.acceleration-s.gravityIntegral/s.dt;
        s.specificStart=QVRotate(~s.startQ,specific);
        s.specificEnd=QVRotate(~q,specific);
        s.residual=s.velocityDelta*mass-s.impulse;
        s.valid=finiteVector(s.body.force) && finiteVector(s.body.moment) && finiteVector(s.appliedMoment) &&
            finiteVector(s.specificBranch) && finiteVector(s.specificEnd) && finiteVector(s.specificStart) &&
            finiteVector(s.residual) && std::isfinite(s.end) && finiteVector(s.leafMean) && finiteVector(s.filtered);
        s.clean=s.valid && !c.contact;
        return s;
    }
};
}
