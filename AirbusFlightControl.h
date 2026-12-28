#pragma once

#include <algorithm>
#include <cmath>

namespace AirbusFBW
{
enum class Law { Direct, Normal };
enum class Phase { Direct, Ground, Transition, Flight, Unavailable, Replay };
enum Limiter : unsigned { Alpha=1, Load=2, Pitch=4, Bank=8, OverspeedAdvisory=16,
    Position=32, Rate=64, LowAuthority=128 };

struct Settings
{
    Law law=Law::Direct;
    bool alpha=true, load=true, pitch=true, bank=true, yaw=true, coordination=true;
};

struct Axes { double pitch=0, roll=0, yaw=0; };
struct Pilot
{
    Axes raw, processed; // Nose up, right bank, right yaw are positive.
    Axes directDegrees; // Native left elevator, left aileron, rudder commands.
};
struct State
{
    double tas=0, cas=0, mach=0, pressure=0, qbar=0;
    double alpha=0, beta=0, pitch=0, bank=0;
    double pitchRate=0, rollRate=0, yawRate=0;
    double nz=1, lateralG=0, mass=0, pitchInertia=0, rollInertia=0, yawInertia=0;
    double flap=0, slat=0, stabiliser=0;
    double alphaProt=0, alphaMax=0, vmax=0;
    bool wow=false, gearOut=false, envelope=false, valid=false;
    Axes actual;
};

struct Parameters
{
    double mass, pitchInertia, rollInertia, yawInertia;
    double rollRate, bankHold, bankLimit, noseUp, noseDown;
    double pitchP, pitchI, pitchD, rollP, rollI, rollDampingClean, rollDampingFlap;
    double yawD;
    double elevatorTravel=35, aileronTravel=25, rudderTravel=25, surfaceRate=80;
};

inline constexpr Parameters a320{62500,5104543,2382769,6558638,
    15,33,67,30,15, 5.5,2.2,.85, .62,.30,.69,.86,.75};
inline constexpr Parameters a380{400000,115029264,99366464,179224928,
    15,33,67,30,15, 6.5,2.0,1.05,.47,.24,.41,.82,.47};

struct Diagnostic
{
    Phase phase=Phase::Direct;
    unsigned flags=0;
    double blend=0, nzDemand=1, nzFiltered=1, rollDemand=0, bankTarget=0, yawDemand=0;
    double pitchScale=1, rollScale=1, yawScale=1, minNz=-1, maxNz=2.5;
    Axes proportional, integral, damping, command;
    bool antiWindup=false, inputLimited=false, wow=false;
};

inline double approach(double value,double target,double step)
{
    return value + std::clamp(target-value,-step,step);
}
inline double ramp(double value,double low,double high)
{
    const auto x=std::clamp((value-low)/(high-low),0.0,1.0);
    return x*x*(3-2*x);
}
inline double filter(double value,double target,double dt,double tau)
{
    return value+(target-value)*-std::expm1(-dt/tau);
}
inline double stick(double value)
{
    return std::isfinite(value) ? std::clamp(value,-1.0,1.0) : 0.0;
}

class Computer
{
public:
    void reset() { *this=Computer{}; }
    const Diagnostic& diagnostics() const { return _d; }
    void inhibit(Phase phase) { reset(); _d.phase=phase; }
    Axes update(double dt,const Pilot& input,const State& s,const Parameters& p,const Settings& settings)
    {
        if (settings.law==Law::Direct)
        {
            inhibit(Phase::Direct);
            return input.directDegrees;
        }
        if (!std::isfinite(dt) || dt<=0)
            return s.actual;
        const Axes pilot{stick(input.processed.pitch),stick(input.processed.roll),stick(input.processed.yaw)};
        const Axes direct{std::clamp(input.directDegrees.pitch,-p.elevatorTravel,p.elevatorTravel),
            std::clamp(input.directDegrees.roll,-p.aileronTravel,p.aileronTravel),
            std::clamp(input.directDegrees.yaw,-p.rudderTravel,p.rudderTravel)};
        if (!_initialised)
        {
            _initialised=true;
            _d.command=s.actual;
            _contact=s.wow;
            if (!_contact)
            {
                _d.blend=availableAirData(s) ? 1.0 : 0.0;
                _trimmedLoop.pitch=std::clamp(s.actual.pitch,-8.0,8.0);
                _trimmedLoop.roll=std::clamp(s.actual.roll,-5.0,5.0);
            }
            _d.bankTarget=s.valid ? s.bank : 0;
            _d.nzFiltered=s.valid ? s.nz : 1;
            _reference=_d.nzFiltered;
        }
        _d.flags=0;
        _d.antiWindup=false;
        _d.inputLimited=pilot.pitch!=input.processed.pitch || pilot.roll!=input.processed.roll ||
            pilot.yaw!=input.processed.yaw;
        _d.wow=s.wow;
        // Main/nose gear load controls engagement. Debounce touchdown and
        // liftoff independently; the command blends over an actuator-limited interval.
        if (s.wow!=_contact)
        {
            _contactTime+=dt;
            if (_contactTime >= (s.wow ? .22 : .35))
            {
                _contact=s.wow;
                _contactTime=0;
            }
        }
        else
            _contactTime=0;
        const bool available=availableAirData(s);
        _d.blend=approach(_d.blend,!_contact && available ? 1 : 0,dt/(s.wow ? .55 : .70));
        if (_d.blend==0 || !available)
        {
            _d.phase=s.wow ? Phase::Ground : (available ? Phase::Transition : Phase::Unavailable);
            if (!available && !s.wow)
                _d.flags|=LowAuthority;
            _trimmedLoop={};
            _d.proportional=_d.integral=_d.damping={};
            _d.nzDemand=1;
            _d.rollDemand=_d.yawDemand=0;
            _d.nzFiltered=s.valid ? s.nz : 1;
            _d.bankTarget=s.valid ? s.bank : 0;
            _reference=1;
            return move(direct,p,dt);
        }
        _d.phase=_d.blend<1 ? Phase::Transition : Phase::Flight;
        const double highLift=std::clamp(std::max(s.flap/35,s.slat/40),0.0,1.0);
        const double dynamic=std::clamp(7500/s.qbar,.48,2.4);
        const double gearScale=s.gearOut ? 1.06 : 1;
        _d.pitchScale=std::clamp(dynamic*gearScale*
            (.7*s.mass/p.mass+.3*s.pitchInertia/p.pitchInertia)*(1-.16*highLift),.38,2.8);
        _d.rollScale=std::clamp(std::sqrt(dynamic)*gearScale*s.rollInertia/p.rollInertia*
            (1+.18*highLift),.55,2.3);
        _d.yawScale=std::clamp(dynamic*s.yawInertia/p.yawInertia,.4,2.3);

        _d.nzFiltered=filter(_d.nzFiltered,std::clamp(s.nz,-3.0,5.0),dt,.15);
        const double bankComp=1/std::max(.72,std::cos(s.bank*rad));
        _d.minNz=settings.load ? -1+highLift : -1;
        _d.maxNz=settings.load ? 2.5-.5*highLift : 3;
        const double requested=bankComp+pilot.pitch*(pilot.pitch>=0 ? 1.5 : 2.0);
        double nz=std::clamp(requested,_d.minNz,_d.maxNz);
        if (settings.load && nz!=requested) _d.flags|=Load;
        double ceiling=_d.maxNz;
        double floor=_d.minNz;
        if (settings.pitch)
        {
            const double upper=ramp(s.pitch,p.noseUp-8,p.noseUp);
            const double lower=ramp(-s.pitch,p.noseDown-6,p.noseDown);
            ceiling+=(.68-ceiling)*upper;
            floor+=(1.32-floor)*lower;
            if (ceiling<nz || floor>nz) _d.flags|=Pitch;
        }
        if (settings.alpha && s.envelope && s.cas>=70 && s.alphaMax>s.alphaProt)
        {
            const double severity=ramp(s.alpha,s.alphaProt-1.5,s.alphaMax);
            // Limit aft demand first. A forward command remains available.
            const double alphaCeiling=_d.maxNz+(.38-_d.maxNz)*severity;
            if (alphaCeiling<ceiling)
            {
                if (alphaCeiling<nz) _d.flags|=Alpha;
                ceiling=alphaCeiling;
            }
        }
        // A high-alpha nose-down ceiling takes precedence over a low-pitch floor.
        nz=std::min(ceiling,std::max(floor,nz));
        if (s.envelope && s.cas>s.vmax) _d.flags|=OverspeedAdvisory;
        _reference=filter(_reference,nz,dt,.20);
        _d.nzDemand=_reference;

        const double absBank=std::abs(s.bank);
        const double holdLimit=settings.bank ? p.bankHold : 80;
        if (std::abs(pilot.roll)>.025 || _d.blend<.35)
            _d.bankTarget=std::clamp(s.bank,-holdLimit,holdLimit);
        double rate=std::abs(pilot.roll)>.025 ? pilot.roll*p.rollRate :
            std::clamp(.85*(_d.bankTarget-s.bank),-p.rollRate,p.rollRate);
        if (settings.bank && rate*s.bank>0)
        {
            const auto remaining=1-ramp(absBank,p.bankLimit-12,p.bankLimit);
            if (remaining<1) _d.flags|=Bank;
            rate*=remaining;
        }
        if (settings.bank && absBank>p.bankLimit)
        {
            const auto inward=std::copysign(std::min(p.rollRate,1.2*(absBank-p.bankLimit)),s.bank);
            rate=s.bank>0 ? std::min(rate,-inward) : std::max(rate,-inward);
            _d.flags|=Bank;
        }
        if (settings.bank && std::abs(pilot.roll)<=.025 && absBank>p.bankHold)
            _d.flags|=Bank;
        _d.rollDemand=rate;
        const double coordinated=9.80665*std::sin(s.bank*rad)/std::max(60.0,s.tas)/rad;
        _d.yawDemand=settings.coordination ? coordinated : 0;
        const double assist=1-.70*std::abs(pilot.yaw);
        const double yawAuto=assist*_d.yawScale*
            ((settings.yaw ? .43*s.beta-p.yawD*s.yawRate : 0) +
             (settings.coordination ? p.yawD*coordinated-1.5*s.lateralG : 0));
        const double nError=_reference-_d.nzFiltered;
        const double rError=rate-s.rollRate;
        _d.proportional={-p.pitchP*_d.pitchScale*nError,p.rollP*_d.rollScale*rError,0};
        _d.damping={p.pitchD*std::sqrt(_d.pitchScale)*s.pitchRate,
            (p.rollDampingClean+(p.rollDampingFlap-p.rollDampingClean)*highLift)*rate,yawAuto};

        const auto integrate=[&](double error,double gain,double feed,double previous,double actual,
                                  double limit,double travel) {
            const double target=feed+previous;
            const bool blocked=std::abs(target)>=travel && error*target>0;
            const bool lagging=std::abs(std::clamp(target,-travel,travel)-actual)>2.0 &&
                               error*(target-actual)>0;
            if (blocked || lagging || _d.blend<.85)
            {
                _d.antiWindup=true;
                return previous;
            }
            return std::clamp(previous+gain*error*dt,-limit,limit);
        };
        _trimmedLoop.pitch=integrate(-nError,p.pitchI*_d.pitchScale,_d.proportional.pitch+_d.damping.pitch,
                                  _trimmedLoop.pitch,s.actual.pitch,8,p.elevatorTravel);
        _trimmedLoop.roll=integrate(rError,p.rollI*_d.rollScale,_d.proportional.roll+_d.damping.roll,
                                 _trimmedLoop.roll,s.actual.roll,5,p.aileronTravel);
        _d.integral=_trimmedLoop;
        const double rudderLimit=p.rudderTravel*(1-.72*ramp(s.cas,145,330));
        const Axes flight{_d.proportional.pitch+_d.damping.pitch+_d.integral.pitch,
                          _d.proportional.roll+_d.damping.roll+_d.integral.roll,
                          std::clamp(std::clamp(direct.yaw,-rudderLimit,rudderLimit)+yawAuto,-rudderLimit,rudderLimit)};
        if (std::abs(flight.pitch)>p.elevatorTravel || std::abs(flight.roll)>p.aileronTravel ||
            std::abs(direct.yaw+yawAuto)>rudderLimit)
            _d.flags|=Position;
        const auto blend=[&](double from,double to) {return from+(to-from)*_d.blend;};
        return move({blend(direct.pitch,std::clamp(flight.pitch,-p.elevatorTravel,p.elevatorTravel)),
                     blend(direct.roll,std::clamp(flight.roll,-p.aileronTravel,p.aileronTravel)),
                     blend(direct.yaw,flight.yaw)},p,dt);
    }
private:
    static bool availableAirData(const State& state)
    {
        return state.valid && state.tas>=38 && state.qbar>=600;
    }
    static constexpr double rad=.017453292519943295;
    Axes move(Axes target,const Parameters& p,double dt)
    {
        const double step=p.surfaceRate*dt;
        const auto moveAxis=[&](double from,double to) {
            if (std::abs(to-from)>step) _d.flags|=Rate;
            return approach(from,to,step);
        };
        _d.command={moveAxis(_d.command.pitch,target.pitch),moveAxis(_d.command.roll,target.roll),
                    moveAxis(_d.command.yaw,target.yaw)};
        return _d.command;
    }
    Diagnostic _d;
    Axes _trimmedLoop;
    double _contactTime=0,_reference=1;
    bool _initialised=false,_contact=true;
};
}
