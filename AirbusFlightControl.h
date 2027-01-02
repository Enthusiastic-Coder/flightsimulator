#pragma once

#include <algorithm>
#include <cmath>
#include "AirbusFlare.h"

namespace AirbusFBW
{
enum class Law { Direct, Normal };
enum class Phase { Direct, Ground, Transition, Flight, Unavailable, Replay };
enum Limiter : unsigned { Alpha=1, Load=2, Pitch=4, Bank=8, OverspeedAdvisory=16,
    Position=32, Rate=64, LowAuthority=128 };

// Nonpersistent, per-aircraft experiments. Diagnostic ablations are calibration-only.
enum class RecoveryStudy { Original, Conditional, TrimGate, Combined, Reserve, ReserveOnly,
                           FreezeIntegral, NoIntegral, HalfGain, FreezeTrim, Transfer, TransferReserve };
inline double transferBias(double prior,double stabiliserDelta)
{
    // Only transfer the like-signed stored component. Do not reverse it.
    return prior-std::clamp(3.*stabiliserDelta,std::min(0.,prior),std::max(0.,prior));
}
inline bool coordinateTrim(RecoveryStudy mode,double unload,double pitchRate)
{
    return mode==RecoveryStudy::FreezeTrim ||
        ((mode==RecoveryStudy::TrimGate || mode==RecoveryStudy::Combined || mode==RecoveryStudy::Reserve) &&
         (unload>.001 || std::abs(pitchRate)>.5));
}
inline double recoveryIntegral(RecoveryStudy mode,double prior,double proposed,double unload)
{
    if (mode==RecoveryStudy::NoIntegral) return 0;
    if (mode==RecoveryStudy::FreezeIntegral) return prior;
    // Do not charge a positive unloading bias from a transient energy ceiling.
    // Preserve unwinding of a negative bias and the existing stop back-out.
    if ((mode==RecoveryStudy::Conditional || mode==RecoveryStudy::Combined || mode==RecoveryStudy::Reserve)
        && unload>.001 && proposed>prior)
        return std::min(proposed,std::max(0.,prior));
    return proposed;
}
struct Settings
{
    Law law=Law::Direct;
    bool alpha=true, load=true, pitch=true, bank=true, yaw=true, coordination=true;
    bool automaticTrim=false;
    bool flare=false;
    bool independentAilerons=false;
    bool recovery=false;
    bool sustained=false;
    bool handover=false;
    RecoveryStudy study=RecoveryStudy::Original;
};

struct Axes { double pitch=0, roll=0, yaw=0; };
// Optional guidance in physical Normal Law demand units.
struct Guidance { double deltaNz=0, bankTarget=0; };
struct Pilot
{
    Axes raw, processed; // Nose up, right bank, right yaw are positive.
    Axes directDegrees; // Native left elevator, left aileron, rudder commands.
};
struct State
{
    // Valid motion and valid previous force solve are independent at reset.
    bool loadMeasured=true;
    double tas=0, cas=0, mach=0, pressure=0, qbar=0;
    double alpha=0, beta=0, pitch=0, bank=0;
    double pitchRate=0, rollRate=0, yawRate=0;
    double nz=1, lateralG=0, mass=0, pitchInertia=0, rollInertia=0, yawInertia=0;
    double flap=0, slat=0, stabiliser=0;
    double vls=0, recoveryClearance=-1;
    double alphaProt=0, alphaMax=0, vmax=0;
    bool wow=false, gearOut=false, envelope=false, alphaEnvelope=false, valid=false;
    Axes actual;
    bool flareLandingConfiguration=false, goAround=false;
    double flareClearance=-1, verticalSpeed=0, groundSpeed=0;
    double scheduledRollTravel=0; // Zero selects the legacy aircraft limit.
};

struct Parameters
{
    double mass, pitchInertia, rollInertia, yawInertia;
    double rollRate, bankHold, bankLimit, noseUp, noseDown;
    double pitchP, pitchI, pitchD, rollP, rollI, rollDampingClean, rollDampingFlap;
    double yawD, approachYawRateScale, approachBetaScale, approachCoordinationScale;
    AirbusFlare::Parameters flare;
    double elevatorTravel=35, aileronTravel=25, rudderTravel=25, surfaceRate=80;
    bool filteredRecovery=false;
};

inline constexpr Parameters a320{62500,5104543,2382769,6558638,
    15,33,67,30,15, 5.5,2.2,.85, .62,.30,.59,.86,.75,1,1,1,AirbusFlare::a320};
inline constexpr Parameters a380{400000,115029264,99366464,179224928,
    15,33,67,30,15, 6.5,2.0,1.05,.47,.24,.33,.82,.47,1.25,.52,.55,AirbusFlare::a380,35,25,25,80,true};

struct Diagnostic
{
    Phase phase=Phase::Direct;
    unsigned flags=0;
    double blend=0, nzDemand=1, nzFiltered=1, rollDemand=0, bankTarget=0, yawDemand=0;
    double pitchScale=1, rollScale=1, yawScale=1, minNz=-1, maxNz=2.5;
    double pilotRollDemand=0, requestedNz=1, protectedNz=1, alphaWeight=0, bankCompensation=1;
    double spoilerDemand=0, yawRateTerm=0, yawBetaTerm=0, yawCoordinationTerm=0;
    Axes proportional, integral, damping, command;
    enum Axis : unsigned { Elevator=1, Aileron=2, Rudder=4 };
    unsigned positionAxes=0, rateAxes=0, antiWindupAxes=0;
    Limiter pitchPriority=static_cast<Limiter>(0);
    bool antiWindup=false, inputLimited=false, wow=false, alphaAvailable=false, loadMeasured=false;
    AirbusFlare::Diagnostic flare;
    double normalElevatorDemand=0;
    double alphaRate=0, recovery=0, unload=0, integralCorrection=0;
    bool energyEligible=false, contactLock=false;
    double clearTime=0, authority=0;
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
inline double lerp(double a,double b,double fraction)
{
    return a+(b-a)*fraction;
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
    Axes update(double dt,const Pilot& input,const State& s,const Parameters& p,const Settings& settings,
                const AirbusFlare::Parameters* flareOverride=nullptr,const Guidance* guidance=nullptr)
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
        const auto alphaAvailable=canUseAlpha(s,settings) && !s.wow;
        const auto alphaWeight=alphaAvailable
            ? ramp(s.alpha,s.alphaProt-1.5,s.alphaMax)*ramp(s.cas,42,68) : 0.;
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
            _d.bankTarget=s.valid ? holdTarget(s.bank,p,settings) : 0;
            _d.nzFiltered=s.loadMeasured && s.valid ? std::clamp(s.nz,-3.,5.) : 1.;
            _reference=std::clamp(_d.nzFiltered,-1.,2.5);
            _lastLoadMeasured=s.loadMeasured && s.valid;
        }
        _d.integralCorrection=0;
        _d.normalElevatorDemand=_d.recovery=_d.unload=0;
        _d.energyEligible=false;
        _d.alphaRate=alphaAvailable && _hadAlpha ? (s.alpha-_previousAlpha)/dt : 0.;
        _previousAlpha=s.alpha;
        _hadAlpha=alphaAvailable;
        _d.flags=0;
        _d.positionAxes=_d.rateAxes=_d.antiWindupAxes=0;
        _d.pitchPriority=static_cast<Limiter>(0);
        _d.antiWindup=false;
        _d.alphaAvailable=alphaAvailable;
        _d.alphaWeight=alphaWeight;
        _d.loadMeasured=s.valid && s.loadMeasured;
        _d.pilotRollDemand=pilot.roll*p.rollRate;
        _d.requestedNz=_d.protectedNz=1;
        _d.bankCompensation=1;
        _d.spoilerDemand=_d.yawRateTerm=_d.yawBetaTerm=_d.yawCoordinationTerm=0;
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
        _d.flare=_flare.update(dt,{settings.flare,available,s.flareLandingConfiguration,s.wow,s.goAround,
            s.flareClearance,s.verticalSpeed,s.pitch,s.pitchRate,pilot.pitch,direct.pitch,_d.command.pitch,s.groundSpeed},
            flareOverride ? *flareOverride : p.flare);
        // Latch on the first resolved load, before Normal Law's contact debounce.
        // Losing contact or leaving flare alone cannot establish a go-around.
        if (s.wow) _d.contactLock=true;
        const bool clear=available && s.loadMeasured && !s.wow && !_d.flare.holdTrim &&
            s.recoveryClearance>45 && std::isfinite(s.recoveryClearance);
        if (_d.contactLock)
        {
            const bool departing=clear && s.verticalSpeed>1 && (s.goAround || s.recoveryClearance>120);
            _d.clearTime=departing ? _d.clearTime+dt : 0.;
            if (_d.clearTime>=2.) _d.contactLock=false;
        }
        _d.authority=clear && !_d.contactLock ? std::min(1.,_d.authority+dt) : 0.;
        const double trimMotion=_transferReady ? s.stabiliser-_lastTrim : 0.;
        _lastTrim=s.stabiliser;
        _transferReady=false;
        if (_d.blend==0 || !available)
        {
            _risk=0;
            _d.phase=s.wow ? Phase::Ground : (available ? Phase::Transition : Phase::Unavailable);
            if (!available && !s.wow)
                _d.flags|=LowAuthority;
            _trimmedLoop={};
            _d.proportional=_d.integral=_d.damping={};
            _d.nzDemand=1;
            _d.rollDemand=_d.yawDemand=0;
            _d.nzFiltered=_d.loadMeasured ? std::clamp(s.nz,-3.,5.) : 1.;
            _lastLoadMeasured=_d.loadMeasured;
            _d.bankTarget=s.valid ? holdTarget(s.bank,p,settings) : 0;
            _reference=1;
            return move(lowSpeedCommand(direct,alphaWeight,p),p,dt);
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

        if (_d.loadMeasured)
        {
            const auto load=std::clamp(s.nz,-3.0,5.0);
            _d.nzFiltered=_lastLoadMeasured ? filter(_d.nzFiltered,load,dt,.15) : load;
        }
        _lastLoadMeasured=_d.loadMeasured;
        const auto absBank=std::abs(s.bank);
        const auto bankAllowance=(1-ramp(absBank,55,78))*(1-alphaWeight);
        const auto bankComp=1+(1/std::max(.72,std::cos(s.bank*rad))-1)*bankAllowance;
        _d.bankCompensation=bankComp;
        _d.minNz=settings.load ? -1+highLift : -1;
        _d.maxNz=settings.load ? 2.5-.5*highLift : 3;
        const double requested=bankComp+(guidance ? guidance->deltaNz : pilot.pitch*(pilot.pitch>=0 ? 1.5 : 2.0));
        _d.requestedNz=requested;
        double nz=std::clamp(requested,_d.minNz,_d.maxNz);
        if (settings.load && nz!=requested)
        {
            _d.flags|=Load;
            _d.pitchPriority=Load;
        }
        double ceiling=_d.maxNz;
        double floor=_d.minNz;
        if (settings.pitch)
        {
            const double upper=ramp(s.pitch,p.noseUp-8,p.noseUp);
            const double lower=ramp(-s.pitch,p.noseDown-6,p.noseDown);
            ceiling+=(.68-ceiling)*upper;
            floor+=(1.32-floor)*lower;
            if (ceiling<nz || floor>nz)
            {
                _d.flags|=Pitch;
                _d.pitchPriority=Pitch;
            }
        }
        // Blend in only below the existing AP pressure boundary. A short
        // high-q gust must retain the accepted Normal Law response.
        const double recoveryWeight=!settings.handover && !settings.sustained && settings.recovery && alphaWeight>0. && _d.loadMeasured
            ? 1.-ramp(s.qbar,1700.,1800.) : 0.;
        if (alphaWeight>0)
        {
            double alphaCeiling=lerp(_d.maxNz,.38,alphaWeight);
            // Optional simulator recovery. Use the existing alpha blend onset
            // but reach the existing load ceiling earlier as tail authority falls.
            if (recoveryWeight>0.)
                alphaCeiling=lerp(alphaCeiling,lerp(_d.maxNz,.38,
                    ramp(s.alpha,s.alphaProt-1.5,s.alphaProt-.45)*ramp(s.cas,42,68)),recoveryWeight);
            // Fade the nose-low recovery floor as alpha protection takes over.
            // At and above alpha max the forward pilot command is unopposed.
            floor=lerp(floor,_d.minNz,alphaWeight);
            if (alphaCeiling<std::max(floor,nz))
            {
                _d.flags|=Alpha;
                if (alphaCeiling<=ceiling) _d.pitchPriority=Alpha;
            }
            ceiling=std::min(ceiling,alphaCeiling);
        }
        // Manual Normal Law only. Limit the load request while positive
        // air-relative climb consumes a small speed margin. No path target.
        _d.energyEligible=(settings.handover ? _d.authority>0 : settings.sustained) && !guidance && alphaAvailable && _d.loadMeasured &&
            s.envelope && s.vls>0 && std::isfinite(s.vls) && std::isfinite(s.cas) &&
            std::isfinite(s.alpha) && !_d.flare.holdTrim && _d.phase==Phase::Flight;
        if (_d.energyEligible)
        {
            const double margin=s.cas-s.vls;
            // Small-bank, small-sideslip approximation to sin(air path angle).
            const double climb=std::clamp(std::sin((s.pitch-s.alpha)*rad),0.,.5);
            if (p.filteredRecovery)
            {
                // The stronger narrow-body schedule produced clearance stops
                // on the wide-body. Filter the risk, but release at zero climb.
                const double risk=(1-ramp(margin,-2.,6.))*ramp(climb,0.,.045);
                _risk=filter(_risk,risk,dt,risk>_risk ? .7 : 2.);
                _d.unload=_risk*std::min(.25,.5*climb);
            }
            else
                _d.unload=(1-ramp(margin,0.,10.))*std::min(.2,1.6*climb);
            if (settings.handover)
                _d.unload*=_d.authority*ramp(s.recoveryClearance,45.,65.);
            if (_d.unload>0)
                ceiling=std::min(ceiling,bankComp-_d.unload);
        }
        else _risk=0;
        nz=std::min(ceiling,std::max(floor,nz));
        _d.flare.protectionPriority=_d.flare.blend>0 && (alphaWeight>0 || _d.pitchPriority!=0 ||
            (_d.loadMeasured && (s.nz<_d.minNz || s.nz>_d.maxNz)));
        const double flareBlend=_d.flare.protectionPriority ? 0. : _d.flare.blend;
        _d.protectedNz=nz;
        if (s.envelope && s.cas>s.vmax) _d.flags|=OverspeedAdvisory;
        _reference=std::clamp(filter(_reference,nz,dt,.20),_d.minNz,ceiling);
        _d.nzDemand=_reference;

        const bool lateralInput=!guidance && std::abs(pilot.roll)>.025;
        if (lateralInput || _d.blend<.35)
            _d.bankTarget=holdTarget(s.bank,p,settings);
        if (_wasRolling && !lateralInput)
            _d.bankTarget=holdTarget(s.bank+std::clamp(s.rollRate*.32,-4.,4.),p,settings);
        if (guidance)
            _d.bankTarget=holdTarget(guidance->bankTarget,p,settings);
        _wasRolling=lateralInput;
        double rate=lateralInput ? _d.pilotRollDemand :
            std::clamp(.85*(_d.bankTarget-s.bank),-p.rollRate,p.rollRate);
        if (settings.bank)
        {
            const auto boundary=lerp(p.bankLimit,45.,alphaWeight);
            if (rate*s.bank>0)
            {
                const auto remaining=1-ramp(absBank,boundary-12,boundary);
                if (remaining<1) _d.flags|=Bank;
                rate*=remaining;
            }
            if (absBank>boundary)
            {
                const auto inward=std::copysign(std::min(p.rollRate,1.2*(absBank-boundary)),s.bank);
                rate=s.bank>0 ? std::min(rate,-inward) : std::max(rate,-inward);
                _d.flags|=Bank;
            }
            if (!lateralInput && absBank>p.bankHold)
                _d.flags|=Bank;
        }
        _d.rollDemand=rate;
        // r = heading rate * cos(bank) * cos(pitch) for a steady turn.
        const double coordinated=9.80665*std::sin(s.bank*rad)*std::cos(s.pitch*rad)/std::max(60.0,s.tas)/rad;
        _d.yawDemand=settings.coordination ? coordinated : 0;
        const auto approachScale=ramp(highLift,.20,.65);
        const auto yawD=p.yawD*lerp(1.,p.approachYawRateScale,approachScale);
        const auto betaP=.43*lerp(1.,p.approachBetaScale,approachScale);
        const auto coordScale=lerp(1.,p.approachCoordinationScale,approachScale);
        const double assist=(1-std::abs(pilot.yaw))*_d.yawScale;
        _d.yawRateTerm=settings.yaw ? -assist*yawD*s.yawRate : 0;
        _d.yawBetaTerm=settings.yaw ? assist*betaP*s.beta : 0;
        _d.yawCoordinationTerm=settings.coordination
            ? assist*coordScale*(yawD*coordinated-1.5*s.lateralG) : 0;
        const double yawAuto=_d.yawRateTerm+_d.yawBetaTerm+_d.yawCoordinationTerm;
        const double nError=_reference-_d.nzFiltered;
        const double rError=rate-s.rollRate;
        const double rollTravel=s.scheduledRollTravel>0 ? std::min(s.scheduledRollTravel,p.aileronTravel) : p.aileronTravel;
        _d.proportional={-p.pitchP*_d.pitchScale*nError,p.rollP*_d.rollScale*rError,0};
        _d.damping={p.pitchD*std::sqrt(_d.pitchScale)*s.pitchRate,
            (p.rollDampingClean+(p.rollDampingFlap-p.rollDampingClean)*highLift)*rate,yawAuto};

        // Positive native elevator unloads. Include the bounded contribution
        // in the existing anti-windup test before position and slew limiting.
        if (recoveryWeight>0.)
        {
            _d.recovery=16.*recoveryWeight*ramp(s.alpha,s.alphaProt-1.5,s.alphaProt+.5)*ramp(s.cas,42,68);
            _d.flags|=Alpha;
        }
        const auto integrate=[&](double error,double gain,double feed,double previous,double actual,
                                  double limit,double travel,unsigned axis,bool measured) {
            const double target=feed+previous;
            const double limited=std::clamp(target,-travel,travel);
            const bool blocked=std::abs(target)>=travel && error*target>0;
            const bool lagging=std::abs(limited-actual)>2.0 && error*(limited-actual)>0;
            if (blocked || lagging || _d.blend<.85 || !measured)
            {
                _d.antiWindupAxes|=axis;
                _d.antiWindup=true;
                // Only back out the integral part that drives farther into the stop.
                if (blocked && previous*target>0)
                    return filter(previous,std::clamp(limited-feed,std::min(0.,previous),std::max(0.,previous)),dt,.35);
                return previous;
            }
            return std::clamp(previous+gain*error*dt,-limit,limit);
        };
        if (flareBlend<.5)
        {
            const auto mode=settings.handover && _d.energyEligible ? settings.study : RecoveryStudy::Original;
            const double gain=mode==RecoveryStudy::HalfGain ? .5*p.pitchI : p.pitchI;
            const double proposed=integrate(-nError,gain*_d.pitchScale,_d.proportional.pitch+_d.damping.pitch+_d.recovery,
                                      _trimmedLoop.pitch,s.actual.pitch,8,p.elevatorTravel,Diagnostic::Elevator,_d.loadMeasured);
            _trimmedLoop.pitch=recoveryIntegral(mode,_trimmedLoop.pitch,proposed,_d.unload);
            _transferReady=settings.automaticTrim && (mode==RecoveryStudy::Transfer ||
                mode==RecoveryStudy::TransferReserve) && std::isfinite(s.stabiliser);
            if (_transferReady && std::isfinite(trimMotion))
                _trimmedLoop.pitch=transferBias(_trimmedLoop.pitch,trimMotion);
            _d.integralCorrection=_trimmedLoop.pitch-proposed;
        }
        _trimmedLoop.roll=integrate(rError,p.rollI*_d.rollScale,_d.proportional.roll+_d.damping.roll,
                                 _trimmedLoop.roll,s.actual.roll,5,rollTravel,Diagnostic::Aileron,true);
        _d.integral=_trimmedLoop;
        const double rudderLimit=p.rudderTravel*(1-.72*ramp(s.cas,145,330));
        const auto position=[&](double command,double limit,unsigned axis) {
            if (std::abs(command)>limit)
            {
                _d.flags|=Position;
                _d.positionAxes|=axis;
            }
            return std::clamp(command,-limit,limit);
        };
        const double normalPitch=_d.proportional.pitch+_d.damping.pitch+_d.integral.pitch+_d.recovery;
        _d.normalElevatorDemand=normalPitch;
        const auto flight=Axes{
            position(lerp(normalPitch,_d.flare.target,flareBlend),p.elevatorTravel,Diagnostic::Elevator),
            position(_d.proportional.roll+_d.damping.roll+_d.integral.roll,rollTravel,Diagnostic::Aileron),
            position(position(direct.yaw,rudderLimit,Diagnostic::Rudder)+yawAuto,rudderLimit,Diagnostic::Rudder)};
        if ((_d.positionAxes&Diagnostic::Aileron) && std::abs(rError)>2 && rError*flight.roll>0)
            _d.flags|=LowAuthority;
        const auto lowSpeed=lowSpeedCommand(direct,alphaWeight,p);
        const auto command=move({lerp(lowSpeed.pitch,flight.pitch,_d.blend),
                                 lerp(direct.roll,flight.roll,_d.blend),
                                 lerp(direct.yaw,flight.yaw,_d.blend)},p,dt);
        // Single shared scheduler. Shape partial assist only in high lift
        // while the demanded rate and control effort agree. Endpoints stay
        // unchanged, and manual speedbrakes and loaded-contact rules remain there.
        const double effort=command.roll/p.aileronTravel;
        const double magnitude=std::abs(effort);
        const double assistScale=rError*effort>0 ? .60*highLift*ramp(std::abs(rError),2,8)*_d.blend : 0;
        _d.spoilerDemand=std::copysign(magnitude+assistScale*magnitude*(1-magnitude),effort);
        return command;
    }
private:
    static double holdTarget(double bank,const Parameters& p,const Settings& settings)
    {
        const auto limit=settings.bank ? p.bankHold : 80.;
        return std::clamp(bank,-limit,limit);
    }
    static bool canUseAlpha(const State& state,const Settings& settings)
    {
        return settings.alpha && state.valid && state.alphaEnvelope && state.cas>42 && state.alphaMax>state.alphaProt;
    }
    static bool availableAirData(const State& state)
    {
        return state.valid && state.tas>=38 && state.qbar>=600;
    }
    Axes lowSpeedCommand(Axes direct,double alphaWeight,const Parameters& p)
    {
        if (alphaWeight<=0) return direct;
        const auto recovery=lerp(-p.elevatorTravel,.35*p.elevatorTravel,alphaWeight);
        if (direct.pitch<recovery)
        {
            if (_d.blend<1)
            {
                _d.flags|=Alpha;
                _d.pitchPriority=Alpha;
            }
            direct.pitch=recovery;
        }
        return direct;
    }
    static constexpr double rad=.017453292519943295;
    Axes move(Axes target,const Parameters& p,double dt)
    {
        const double step=p.surfaceRate*dt;
        const auto moveAxis=[&](double from,double to,unsigned axis) {
            if (std::abs(to-from)>step)
            {
                _d.flags|=Rate;
                _d.rateAxes|=axis;
            }
            return approach(from,to,step);
        };
        _d.command={moveAxis(_d.command.pitch,target.pitch,Diagnostic::Elevator),
                    moveAxis(_d.command.roll,target.roll,Diagnostic::Aileron),
                    moveAxis(_d.command.yaw,target.yaw,Diagnostic::Rudder)};
        return _d.command;
    }
    Diagnostic _d;
    AirbusFlare::Computer _flare;
    Axes _trimmedLoop;
    double _risk=0;
    double _lastTrim=0;
    bool _transferReady=false;
    bool _hadAlpha=false;
    double _previousAlpha=0;
    double _contactTime=0,_reference=1;
    bool _initialised=false,_contact=true,_wasRolling=false,_lastLoadMeasured=false;
};
}
