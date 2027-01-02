#pragma once

#include "FlightEnvelopeSpeeds.h"
#include <algorithm>
#include <cmath>
#include <optional>

namespace AirbusAT
{
enum class Mode { Off, Pending, Speed, Mach, Disconnected };
struct Sample
{
    double cas=0, mach=0, pressure=0, mass=0, available=0, thrust=0, vls=0, vmax=0;
    double height=0, groundSquared=0, clearance=0;
    bool airborne=false, normal=false, flare=false, valid=false;
    double tas=0, climb=0, bankDegrees=0;
    std::optional<double> pathSpeed;
    double pathBound=24; // selected V/S magnitude or altitude-loop bound, m/s
    const char* invalidReason=nullptr;
    bool recovery=false, reserveStudy=false;
    double unload=0;
    const char* inhibition() const
    {
        if (!std::isfinite(pathBound) || pathBound<0 || !std::isfinite(tas) || !std::isfinite(climb) || (pathSpeed && !std::isfinite(*pathSpeed))) return "Invalid velocity";
        if (!normal) return "Select Normal Law";
        if (!airborne || !(clearance>45)) return "Ground or below 45 m";
        if (flare) return "Flare or landing";
        for (double v:{cas,mach,pressure,mass,available,thrust,vls,vmax,height,groundSquared,clearance})
            if (!std::isfinite(v)) return "Invalid measurement";
        if (!valid || groundSquared<0 || groundSquared>1e8 || std::abs(height)>1e6 || !(mass>0 && pressure>0 && cas>0 && mach>0 && mach<1 && vls>0 && vmax>vls))
            return invalidReason ? invalidReason : "Invalid flight data";
        if (available<=0 || thrust<0) return "Engine unavailable";
        return nullptr;
    }
};
struct Options
{
    bool smooth=false, coordinate=false;
    double inducedEstimate=0; // Calibration-only ratio Di/W, never enabled by F11.
    bool robust=false; // optional approach prediction and finite release
    bool trial=false; // off-line attenuation comparison
};

struct Diagnostic
{
    Mode mode=Mode::Off;
    const char* reason="Off";
    double pilot=0, request=0, command=0, selected=0, target=0, reference=0;
    double acceleration=0, integral=0, kinetic=0, potential=0, power=0;
    double floorSeconds=0, envelopeTarget=0, extraMargin=0, stableTime=0, damping=0;
    bool marginHold=false;
    double maxSeconds=0, idleSeconds=0, relief=0, filteredCas=0;
    double turbulenceWeight=0, roughness=0, feedbackWeight=1;
    bool anticipatory=false, releasing=false, pressureBound=false;
    int energy=0, reversals=0; // +1 deficit, -1 excess
    bool high=false, low=false, constrained=false, frozen=false;
    bool active() const { return mode==Mode::Speed || mode==Mode::Mach; }
    bool requested() const { return active() || mode==Mode::Pending; }
    const char* label() const
    {
        if (mode==Mode::Pending) return "WAIT";
        if (!active()) return mode==Mode::Off ? "OFF" : "DISC";
        return mode==Mode::Mach ? "MACH" : "SPD";
    }
    const char* limit() const { return energy>0 ? " LOW E" : energy<0 ? " HIGH E" : high ? " MAX" : low ? " IDLE" : constrained ? " LIM" : ""; }
};

class Controller
{
public:
    const Diagnostic& state() const { return d; }
    void disconnect(const char* reason)
    {
        if (!d.requested()) return;
        const double last=d.command;
        *this={};
        d.mode=Mode::Disconnected;
        d.pilot=d.command=last;
        d.reason=reason;
    }
    void select(bool mach,std::optional<double> value,double current)
    {
        if (!std::isfinite(current) || current<0 || current>100 ||
            (value && (!std::isfinite(*value) || (mach ? *value<.1 || *value>=1 : *value<60 || *value>450))))
        {
            disconnect("Invalid target");
            d.mode=Mode::Disconnected;
            d.reason="Invalid target";
            return;
        }
        if (!d.active())
        {
            *this={};
            d.pilot=d.command=d.request=current;
            d.mode=Mode::Pending;
            d.reason="Awaiting air data";
        }
        pending=true;
        useMach=mach;
        target=value;
    }

    double update(double dt,const Sample& s,bool wide,Options options={})
    {
        if (!d.requested() || !(dt>0) || !std::isfinite(dt)) return d.command;
        if (const auto* reason=s.inhibition())
        {
            disconnect(reason);
            return d.command;
        }
        const bool first=!d.active();
        if (pending)
        {
            d.mode=useMach ? Mode::Mach : Mode::Speed;
            d.selected=target.value_or(useMach ? s.mach : s.cas);
            pending=false;
        }
        const double raw=useMach ? FlightEnvelope::calibratedKnots(d.selected,s.pressure).value_or(0) : d.selected;
        const double bounded=std::clamp(raw,s.vls,s.vmax);
        d.target=bounded;
        // Protect a reference margin over the AP/trim pressure gate. Convert
        // the pressure reserve with the same subsonic pitot relation as CAS.
        // The existing 1 kt/s reference slew governs entry and withdrawal.
        if (options.robust && options.coordinate && s.pathSpeed)
        {
            constexpr double reservePa=2050.;
            const auto floor=FlightEnvelope::calibratedKnots(std::sqrt(reservePa/(.7*s.pressure)),s.pressure);
            if (floor) d.target=std::clamp(*floor,bounded,s.vmax);
        }
        d.pressureBound=d.target>bounded;
        d.envelopeTarget=d.target;
        if (s.recovery && !useMach && s.reserveStudy)
        {
            // A test floor on bounded CAS only. Preserve the selected reference.
            d.marginHold=false;
            d.floorSeconds=d.stableTime=0;
            const double reserve=std::clamp(s.vls+6.-d.envelopeTarget,0.,6.);
            d.extraMargin+=std::clamp(reserve-d.extraMargin,-.15*dt,.6*dt);
            d.target=std::clamp(d.envelopeTarget+d.extraMargin,d.envelopeTarget,s.vmax);
        }
        else if (s.recovery && !useMach && wide)
        {
            if (s.cas<s.vls-1. && s.unload>.001 && !d.extraMargin) d.marginHold=true;
            d.floorSeconds=d.marginHold ? d.floorSeconds+dt : 0.;
            d.stableTime=d.marginHold && s.cas>s.vls+2 && s.unload<.001 ? d.stableTime+dt : 0.;
            if (d.stableTime>=20 || d.floorSeconds>=60 || bounded>=s.vls+6) d.marginHold=false;
            const double requested=d.marginHold ? 3. : 0.;
            d.extraMargin+=std::clamp(requested-d.extraMargin,-.15*dt,.6*dt);
            d.target=std::clamp(s.vls+d.extraMargin,d.target,s.vmax);
        }
        else { d.marginHold=false; d.stableTime=d.extraMargin=0; }
        d.constrained=d.target!=raw;
        d.kinetic=.5*s.groundSquared;
        d.potential=9.80665*s.height;
        const double energy=d.kinetic+d.potential;
        d.power=first ? 0 : (energy-lastEnergy)/dt;
        lastEnergy=energy;
        d.reason=d.pressureBound ? "AP pressure reserve" : d.constrained ? "Target bounded by VLS / VMAX" : "Tracking";
        if (d.target>d.envelopeTarget) d.reason="Temporary recovery margin";
        if (first)
        {
            d.filteredCas=lastCas=d.reference=s.cas;
            initialClimb=s.climb;
            pivot=bias=d.command;
            return d.command;
        }
        // Use the local pitot slope to express CAS errors in equivalent m/s.
        const double slope=(FlightEnvelope::calibratedKnots(s.mach,s.pressure).value_or(0)-
            FlightEnvelope::calibratedKnots(s.mach-.001,s.pressure).value_or(0))*1000;
        const double scale=std::clamp(340./std::max(1.,slope),.45,1.5);
        d.reference+=std::clamp(d.target-d.reference,-dt,dt);
        // Use a short low-pass only for rapidly changing accelerations at cruise.
        const double rawAcceleration=(s.cas-lastCas)*scale/dt;
        roughness+=(1-std::exp(-dt/2.))*(
            std::min(10.,std::abs(rawAcceleration-d.acceleration))-roughness);
        const double previous=d.filteredCas;
        const auto fraction=[](double v){return std::clamp(v,0.,1.);};
        const double noise=options.smooth ? fraction((roughness-.08)/.12)*
            fraction((s.tas-150)/30)*fraction((s.cas-s.vls-12)/8) : 0;
        d.turbulenceWeight+=(1-std::exp(-dt/.5))*(noise-d.turbulenceWeight);
        const double w=d.turbulenceWeight;
        d.filteredCas=w<.001 ? s.cas : previous+(1-std::exp(-dt/(.75*w)))*(s.cas-previous);
        const double measured=std::clamp(w<.001 ? rawAcceleration : (d.filteredCas-previous)*scale/dt,-6.,6.);
        lastCas=s.cas;
        d.acceleration+=(1-std::exp(-dt/.8))*(measured-d.acceleration);
        const double error=(d.reference-d.filteredCas)*scale;
        const double gain=std::clamp(100*s.mass/s.available,10.,180.);
        // Feed forward the change in potential power per unit airspeed.
        // Only follow a selected path, never impose one on the flight controls.
        const double path=s.pathSpeed.value_or(initialClimb);
        const double climbTerm=9.80665*(path-initialClimb)/std::max(50.,s.tas);
        const double approach=std::clamp((150.-s.tas)/50.,0.,1.);
        const double kp=(wide?.32:.36)*(1-.5*approach);
        const double kd=(wide?.70:.60)*(1-.35*approach);
        // Attenuate small, noisy innovations. Large sustained errors keep full gain.
        const double quiet=1-.96*w*fraction((3.-std::abs(error))/(options.trial ? 1.4 : 1.8));
        d.roughness=roughness;
        d.feedbackWeight=quiet;
        // Project four seconds of deceleration at fixed density. Only the
        // optional coordinator can spend this margin on early intervention.
        const double margin=s.cas-s.vls;
        const double q=.7*s.pressure*s.mach*s.mach;
        const double ratio=1+std::clamp(4*d.acceleration/std::max(38.,s.tas),-.5,0.);
        const double exposure=options.robust && options.coordinate && s.pathSpeed ?
            fraction((12-margin)/5)*std::max(fraction((7+s.vls-bounded)/2)*fraction((2300-q*ratio*ratio)/200),
                                               fraction(1+s.vls-bounded)) : 0.;
        // Account for at most 1.5 m/s of pending loss during spool-up.
        // Use proportional feedback only. No change to the tracked target.
        double feedback=gain*(quiet*(kp*error-kd*d.acceleration)+climbTerm);
        if (s.recovery && !wide && s.cas<s.vls+12.)
            d.damping+=std::clamp((s.unload>.001 ? 1. : 0.)-d.damping,-dt/60.,dt/2.);
        else d.damping=0;
        if (d.damping>0)
            feedback-=d.damping*gain*std::clamp(.8*d.acceleration,-.25,.25);
        if (exposure>0) feedback+=gain*kp*exposure*std::clamp(-3*d.acceleration,0.,1.5);
        if (options.inducedEstimate>0 && std::isfinite(s.bankDegrees))
        {
            const double tangent=std::tan(std::clamp(s.bankDegrees,-30.,30.)*.0174532925199433);
            feedback+=gain*9.80665*options.inducedEstimate*tangent*tangent;
        }
        const double rate=(wide ? 11. : 14.)*dt;
        const double lo=std::max(0.,d.command-rate), hi=std::min(100.,d.command+rate);
        const double effort=bias+d.integral+feedback;
        d.frozen=(effort>=hi && error>0) || (effort<=lo && error<0);
        if (!d.frozen)
            d.integral=std::clamp(d.integral+gain*(.032-.018*approach)*quiet*error*dt,-bias,100.-bias);
        d.request=std::clamp(bias+d.integral+feedback,0.,100.);
        d.command=std::clamp(d.request,lo,hi);
        if (std::abs(d.command-pivot)>=.5)
        {
            const int sign=d.command>pivot ? 1 : -1;
            if (direction && direction!=sign) ++d.reversals;
            direction=sign;
            pivot=d.command;
        }
        d.high=d.command>=99.999;
        d.low=d.command<=.001;
        d.maxSeconds=d.high ? d.maxSeconds+dt : 0;
        d.idleSeconds=d.low ? d.idleSeconds+dt : 0;
        const double gap=d.reference-s.cas;
        if (d.maxSeconds>=3 && gap>1) d.energy=1;
        else if (d.idleSeconds>=3 && gap< -1) d.energy=-1;
        else if (d.energy*gap<.3) d.energy=0;

        // Accumulate only against an active selected path. Positive relief
        // reduces climb. Release more slowly than the existing V/S slew.
        d.anticipatory=d.releasing=false;
        if (!options.coordinate || !s.pathSpeed) d.relief=0;
        else
        {
            const bool falling=q<2160 && d.target<s.vls+6 && s.cas<s.vls+12 && d.acceleration<-.1 && s.climb> -3;
            // During a level-off, waiting for falling CAS can leave less
            // than one spool response before the climb consumes the margin.
            const bool exposed=exposure>.25 && (s.climb< -1.5 || d.acceleration<-.10);
            d.anticipatory=falling || exposed;
            double rate=0;
            if (exposed && !d.energy && d.relief<=4) rate=std::min(.8,(4-d.relief)/dt);
            else if (falling && d.relief<4) rate=.8;
            else if (d.energy && (d.high || d.low))
                rate=std::clamp(.12*gap,-.7,.7);
            else if ((!d.energy || d.energy*d.relief<0) && (!d.high || d.relief<0) && (!d.low || d.relief>0))
            {
                d.releasing=d.relief!=0;
                const double release=.22-.12*exposure;
                rate=options.robust ? std::clamp(-d.relief/dt,-release,release) : std::clamp(-d.relief,-.18,.18);
            }
            d.relief=std::clamp(d.relief+rate*dt,-std::min(s.pathBound,24.),std::min(s.pathBound,16.));
            if (std::abs(d.relief)<.001 && !d.energy && !d.anticipatory) d.relief=0;
        }
        if (d.high) d.reason="Maximum thrust command";
        if (d.low) d.reason="Idle thrust command";
        return d.command;
    }
private:
    Diagnostic d;
    bool pending=false,useMach=false;
    std::optional<double> target;
    double pivot=0,roughness=0;
    int direction=0;
    double initialClimb=0;
    double bias=0,lastCas=0,lastEnergy=0;
};
}
