#pragma once

#include "HarrierAssistance.h"
#include <optional>

namespace HarrierHover
{
enum class Mode { Off, VerticalSpeed, Altitude, Hover, Landing };
enum class Status { Off, WaitingInput, Nozzle, Airspeed, Surface, Ground, Manual, Active, Limited, Touchdown, Transition };

constexpr double maxClimb=1.5;
constexpr double altitudeGain=.26;
constexpr double verticalGain=.92;
constexpr double integralGain=.16;
constexpr double accelerationFeedback=.72;
constexpr double maximumVerticalAcceleration=2.2;
constexpr double positionGain=.28;
constexpr double velocityGain=.68;
constexpr double maximumHorizontalAcceleration=1.30;
constexpr double maximumHorizontalSpeed=2.5;
constexpr double throttleUpRate=24.;
constexpr double throttleDownRate=22.;
constexpr double manualThreshold=1.;

inline bool isHorizontal(Mode mode) { return mode==Mode::Hover || mode==Mode::Landing; }
inline Vector3D horizontal(const Vector3D& value,const Vector3D& up) { return value-up*(value*up); }

inline Vector3D bounded(const Vector3D& value,double limit)
{
    const double length=value.Magnitude();
    return length>limit ? value*(limit/length) : value;
}

inline Vector3D approach(const Vector3D& from,const Vector3D& to,double limit)
{
    return from+bounded(to-from,limit);
}

struct Settings
{
    Mode mode=Mode::Off;
    double verticalSpeed=0, descentSpeed=.5;
    std::optional<double> altitude;
    bool positionHold=true;
    bool landingArmed=false;
};

struct Ground
{
    bool valid=false;
    double clearance=0;
    int contacts=0;
    std::array<double,4> loads{};
};

struct Input
{
    bool pilotAvailable=false;
    bool transitionReady=true;
    double manualThrottle=0, nozzle=0, nozzleCommand=0, tas=0;
    double altitude=0, mass=0, gravity=0, verticalAcceleration=0, aeroUp=0, bleedLoss=0;
    double available=0, upFraction=0;
    Vector3D position, velocity, up, pilot, aero;
    QuarternionD attitude=QuarternionD::Q0(), levelHeading=QuarternionD::Q0();
    Vector3D mainDirection;
    Ground ground;
};

struct Output
{
    Mode activeMode=Mode::Off;
    Status status=Status::Off;
    Ground ground;
    double altitude=0, altitudeTarget=0, verticalSpeed=0, verticalDemand=0;
    double manual=0, throttle=0, grossTarget=0, maximumMargin=0, integrator=0;
    bool drivingThrottle=false, altitudeCaptured=false, positionCaptured=false, attitudeCommand=false;
    Vector3D groundVelocity, positionError, velocityDemand;
    QuarternionD reference=QuarternionD::Q0();
};

class Controller
{
public:
    const Output& output() const { return _output; }
    bool needsStep(Mode mode) const { return mode!=Mode::Off || _mode!=mode || _output.drivingThrottle; }
    void reset() { *this=Controller{}; }
    void suspend()
    {
        clearTargets();
        _output.activeMode=Mode::Off;
        _output.attitudeCommand=false;
        _output.altitudeCaptured=false;
        _output.positionCaptured=false;
    }

    // Inverse uses a read-only model estimate. Only the caller commands the
    // production spool, which retains its own rate and thrust limitations.
    template<class Inverse>
    const Output& step(const Settings& settings,const Input& in,double dt,Inverse inverse)
    {
        if (!(dt>0 && std::isfinite(dt)))
            return _output;
        if (_mode!=settings.mode)
        {
            _override=false;
            _touchdown=false;
            _groundInhibited=false;
            clearTargets();
            _mode=settings.mode;
        }
        Output next;
        next.altitude=in.altitude;
        next.verticalSpeed=in.velocity*in.up;
        next.groundVelocity=horizontal(in.velocity,in.up);
        next.ground=in.ground;
        next.manual=in.manualThrottle;
        next.maximumMargin=in.available*in.upFraction+in.aeroUp-in.bleedLoss-in.mass*in.gravity;
        next.throttle=_output.drivingThrottle ? _output.throttle : in.manualThrottle;

        if (_mode!=Mode::Off && (_engaged || _touchdown) &&
            std::abs(in.manualThrottle-_manualReference)>=manualThreshold)
            _override=true;
        if (!_override && _mode==Mode::Landing && _engaged && in.ground.contacts>0)
            _touchdown=true;
        if (_mode!=Mode::Off && in.ground.contacts>0 && !_touchdown)
            _groundInhibited=true;
        const bool canLand=_mode==Mode::Landing && settings.landingArmed && in.ground.valid;
        if (_mode==Mode::Off) next.status=Status::Off;
        else if (_override) next.status=Status::Manual;
        else if (_touchdown) next.status=Status::Touchdown;
        else if (!in.pilotAvailable) next.status=Status::WaitingInput;
        else if (_groundInhibited) next.status=Status::Ground;
        else if (!in.transitionReady) next.status=Status::Transition;
        else if (in.nozzle<(isHorizontal(_mode)?81.:74.) || in.nozzleCommand<(isHorizontal(_mode)?81.:74.) ||
                 in.upFraction<.75) next.status=Status::Nozzle;
        else if (in.tas>30.) next.status=Status::Airspeed;
        else if (_mode==Mode::Landing && !canLand) next.status=Status::Surface;
        else next.status=in.mass>0 && in.available>0 && in.upFraction>0 ? Status::Active : Status::Limited;

        if (next.status==Status::Touchdown)
        {
            next.throttle=move(next.throttle,0.,dt,throttleDownRate);
            next.drivingThrottle=true;
            clearTargets();
        }
        else if (next.status==Status::Active)
        {
            if (!_engaged)
            {
                clearTargets();
                _engaged=true;
                _manualReference=in.manualThrottle;
                _altitude=in.altitude;
                _anchor=in.position;
                _heading=in.levelHeading;
                _attitudeReference=in.attitude;
            }
            next.activeMode=_mode;
            next.altitudeCaptured=_mode==Mode::Altitude || _mode==Mode::Hover;
            next.altitudeTarget=next.altitudeCaptured?settings.altitude.value_or(_altitude):in.altitude;
            next.verticalDemand=next.altitudeCaptured ?
                std::clamp(altitudeGain*(next.altitudeTarget-in.altitude),-maxClimb,maxClimb) :
                std::clamp(settings.verticalSpeed,-maxClimb,maxClimb);
            if (_mode==Mode::Landing)
                next.verticalDemand=-std::min(std::clamp(settings.descentSpeed,.25,1.),
                                               .21+.26*std::max(0.,in.ground.clearance));
            if (isHorizontal(_mode))
                horizontalControl(settings,in,dt,next);

            const double error=next.verticalDemand-next.verticalSpeed;
            const double feedback=verticalGain*error+_integral-
                                  accelerationFeedback*std::clamp(in.verticalAcceleration,-3.,3.);
            const double requested=in.mass*(in.gravity+std::clamp(feedback,-maximumVerticalAcceleration,
                                                                  maximumVerticalAcceleration))-
                                   in.aeroUp+in.bleedLoss;
            next.grossTarget=requested/in.upFraction;
            const double lever=inverse(next.grossTarget);
            const double response=move(next.throttle,lever,dt,lever<next.throttle?throttleDownRate:throttleUpRate);
            const bool limited=next.grossTarget>in.available || std::abs(feedback)>maximumVerticalAcceleration;
            if (limited || next.maximumMargin<0)
                next.status=Status::Limited;
            const bool low=lever<=.001 || feedback< -maximumVerticalAcceleration;
            const bool high=limited || lever>=99.999;
            const bool slewAgainstError=(lever-response)*error>0.1;
            if (!(error>0 && high) && !(error<0 && low) && !slewAgainstError)
                _integral=std::clamp(_integral+dt*integralGain*error,-.8,.8);
            next.integrator=_integral;
            next.throttle=response;
            next.drivingThrottle=true;
        }
        else
        {
            clearTargets();
            // Manual takeover and loss of input relinquish the input
            // immediately. The physical engine still spools continuously.
            if (next.status==Status::Manual || next.status==Status::WaitingInput ||
                next.status==Status::Ground)
                next.throttle=in.manualThrottle;
            else
                next.throttle=move(next.throttle,in.manualThrottle,dt,throttleDownRate);
            next.drivingThrottle=std::abs(next.throttle-in.manualThrottle)>.001;
        }
        _output=next;
        return _output;
    }

private:
    static double move(double from,double to,double dt,double rate)
    {
        return from+std::clamp(to-from,-dt*rate,dt*rate);
    }

    void clearTargets()
    {
        _engaged=false;
        _moving=false;
        _integral=0.;
        _velocityDemand={};
    }

    void horizontalControl(const Settings& settings,const Input& in,double dt,Output& next)
    {
        const auto axis=[](double x) {
            return std::copysign(std::clamp((std::abs(x)-.04)/.96,0.,1.),x);
        };
        if (std::abs(in.pilot.y)>.07)
            _heading=in.levelHeading;
        const Vector3D bodyMotion{axis(in.pilot.z),0,-axis(in.pilot.x)};
        const bool moving=bodyMotion.Magnitude()>.001;
        if (moving || _moving)
            _anchor=in.position;
        _moving=moving;
        next.positionCaptured=settings.positionHold && !moving;
        next.positionError=next.positionCaptured ? horizontal(_anchor-in.position,in.up) : Vector3D{};
        const auto demand=moving ? horizontal(QVRotate(_heading,bounded(bodyMotion,1.)),in.up)*
                                   maximumHorizontalSpeed : bounded(next.positionError*positionGain,maximumHorizontalSpeed);
        _velocityDemand=approach(_velocityDemand,demand,dt*.9);
        next.velocityDemand=_velocityDemand;
        const auto correction=bounded((next.velocityDemand-next.groundVelocity)*velocityGain-
                                      horizontal(in.aero,in.up)/in.mass,maximumHorizontalAcceleration);
        const auto target=(in.up*in.gravity+correction).Unit();
        const auto main=QVRotate(_heading,in.mainDirection).Unit();
        const auto axisWorld=main^target;
        const double sine=axisWorld.Magnitude();
        const double angle=std::min(std::atan2(sine,main*target),.23);
        const auto orientation=sine>1.e-9 ?
            HarrierAssistance::rotation(axisWorld*(angle/sine))*_heading : _heading;
        const auto change=HarrierAssistance::rotationError(_attitudeReference,orientation);
        _attitudeReference=_attitudeReference*HarrierAssistance::rotation(bounded(change,.18*dt));
        _attitudeReference.Normalize();
        next.reference=_attitudeReference;
        next.attitudeCommand=true;
    }

    Output _output;
    Mode _mode=Mode::Off;
    bool _engaged=false,_moving=false,_override=false,_touchdown=false,_groundInhibited=false;
    double _manualReference=0, _altitude=0, _integral=0;
    Vector3D _anchor,_velocityDemand;
    QuarternionD _heading=QuarternionD::Q0(),_attitudeReference=QuarternionD::Q0();
};
}
