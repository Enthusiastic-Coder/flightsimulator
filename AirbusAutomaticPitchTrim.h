#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

namespace AirbusAutoTrim
{
enum class Status { Off, Direct, Replay, Manual, Ground, AirData, Asymmetric,
                    Manoeuvre, Protection, Settled, Waiting, TravelLimit, Trimming, Flare };

inline const char* statusName(Status status)
{
    switch (status)
    {
    case Status::Off: return "Off";
    case Status::Direct: return "Direct";
    case Status::Replay: return "Replay";
    case Status::Manual: return "Manual override (switch off and on to re-arm)";
    case Status::Ground: return "Ground / low clearance";
    case Status::AirData: return "Air data or load unavailable";
    case Status::Asymmetric: return "Asymmetric pitch surfaces";
    case Status::Manoeuvre: return "Transient manoeuvre";
    case Status::Protection: return "Protection priority";
    case Status::Settled: return "Elevator within deadband";
    case Status::Waiting: return "Waiting for sustained demand";
    case Status::TravelLimit: return "Stabiliser travel limit";
    case Status::Trimming: return "Trimming";
    case Status::Flare: return "Flare / pitch law handover";
    }
    return "";
}

struct Parameters
{
    double gain, rate, filterTime, persistence, deadband;
    double noseUpSign, transferSign;
    double travel=10;
};

// Simulator degrees, degrees/s and seconds. Physical travel is unchanged.
inline constexpr Parameters a320{.080,.30,1.5,1.5,.25,-1,1};
inline constexpr Parameters a380{.065,.25,1.8,1.8,.30,-1,1};

struct Input
{
    double elevatorL, elevatorR, stabiliserL, stabiliserR;
    Status inhibit=Status::Settled;
    bool protectNoseUp=false;
};

struct Diagnostic
{
    Status status=Status::Off;
    double elevator=0, filtered=0, actualL=0, actualR=0, targetL=0, targetR=0;
    double rate=0, persistence=0, clearance=0;
    bool noseUpBlocked=false, atLimit=false;
};

class Computer
{
public:
    const Diagnostic& diagnostics() const { return _diagnostic; }
    void reset(Status status) { *this={}; _diagnostic.status=status; }

    std::optional<double> update(double dt, const Input& input, const Parameters& p)
    {
        _diagnostic={};
        auto& d=_diagnostic;
        d.actualL=d.targetL=input.stabiliserL;
        d.actualR=d.targetR=input.stabiliserR;
        d.elevator=.5*(input.elevatorL+input.elevatorR);
        d.status=input.inhibit;
        if (d.status==Status::Settled)
        {
            if (!std::isfinite(dt) || dt<=0 || !std::isfinite(d.elevator) ||
                !std::isfinite(d.actualL) || !std::isfinite(d.actualR))
                d.status=Status::AirData;
            else if (std::abs(input.elevatorL-input.elevatorR)>1 ||
                     std::abs(d.actualL-d.actualR)>.1)
                d.status=Status::Asymmetric;
        }
        if (d.status!=Status::Settled)
        {
            _filtered=0;
            _time=0;
            _direction=0;
            return {};
        }

        _filtered+=(d.elevator-_filtered)*-std::expm1(-dt/p.filterTime);
        d.filtered=_filtered;
        const int direction=_filtered>p.deadband ? 1 : (_filtered<-p.deadband ? -1 : 0);
        if (!direction || direction!=_direction ||
            direction*d.elevator<=p.deadband)
            _time=0;
        else
            _time=std::min(p.persistence,_time+dt);
        _direction=direction;
        d.persistence=_time;
        if (!direction)
            return {};
        if (input.protectNoseUp && direction*p.transferSign*p.noseUpSign>0)
        {
            _time=0;
            d.persistence=0;
            d.noseUpBlocked=true;
            d.status=Status::Protection;
            return {};
        }
        if (_time<p.persistence)
        {
            d.status=Status::Waiting;
            return {};
        }

        const double rate=std::clamp(p.transferSign*p.gain*(_filtered-direction*p.deadband),
                                     -p.rate,p.rate);
        const double delta=rate>0 ?
            std::min(rate*dt,std::max(0.,p.travel-std::max(d.actualL,d.actualR))) :
            std::max(rate*dt,std::min(0.,-p.travel-std::min(d.actualL,d.actualR)));
        d.atLimit=std::abs(delta)<std::abs(rate*dt);
        d.rate=delta/dt;
        if (delta==0)
        {
            d.status=Status::TravelLimit;
            return {};
        }
        d.targetL+=delta;
        d.targetR+=delta;
        d.status=Status::Trimming;
        return delta;
    }

    void setClearance(double clearance) { _diagnostic.clearance=clearance; }

private:
    Diagnostic _diagnostic;
    double _filtered=0, _time=0;
    int _direction=0;
};
}
