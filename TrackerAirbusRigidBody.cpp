#include "stdafx.h"
#include "TrackerAirbusRigidBody.h"
#include "tests/FeedbackShadow.h"
#include "AeroForceGenerator.h"
#include "AeroSectionElementForceGenerator.h"
#include "AeroSectionSubElementForceGenerator.h"
#include "AirProperties.h"
#include "WorldSystem.h"
#include <HeightData.h>
#include "AircraftLandingGear.h"
#include "FlightEnvelopeSpeeds.h"
#include <QSettings>

namespace
{
struct MassProperties
{
    Vector3F cg;
    Matrix3x3F inertia;
};

// Values from the simulator's deployed legacy binary meshes at the original
// masses (42,800 kg and 276,800 kg), including the legacy 3x inertia factor.
const MassProperties a320Mass{
    {0.00102732179f, 3.88644481f, -0.982947826f},
    {5104543.f, 59.2410393f, -192.062073f,
     59.2410393f, 6558638.f, -322454.875f,
     -192.062073f, -322454.875f, 2382769.f}
};

const MassProperties a380Mass{
    {-0.00657698419f, 6.37984705f, -2.96835423f},
    {115029264.f, 16361.0293f, 43649.0234f,
     16361.0293f, 179224928.f, -480819.656f,
     43649.0234f, -480819.656f, 99366464.f}
};

const MassProperties& massProperties(TrackerAircraftExterior::Type type)
{
    return type == TrackerAircraftExterior::Type::A380 ? a380Mass : a320Mass;
}
}

TrackerAirbusRigidBody::TrackerAirbusRigidBody(std::string name, TrackerAircraftExterior::Type type)
    : JSONRigidBody(std::move(name)), _type(type), _exterior(type),
      _spoilerModel(type==TrackerAircraftExterior::Type::A380 ? AirbusSpoilers::a380Parameters : AirbusSpoilers::a320Parameters),
      _spoilerController(type==TrackerAircraftExterior::Type::A380 ? AirbusSpoilers::a380Schedule : AirbusSpoilers::a320Schedule)
{
}

void TrackerAirbusRigidBody::initialiseSpoilers(AeroForceGenerator& left,AeroForceGenerator& right,
                                               const std::array<AeroControlSurface*,4>& existing)
{
    const bool large=_type==TrackerAircraftExterior::Type::A380;
    const auto* groups=large ? AirbusSpoilers::a380Groups.data() : AirbusSpoilers::a320Groups.data();
    const auto count=large ? AirbusSpoilers::a380Groups.size() : AirbusSpoilers::a320Groups.size();
    _spoilerCount=count*2;
    for (std::size_t side=0;side<2;++side)
    {
        auto& wing=side==0 ? left : right;
        for (std::size_t i=0;i<count;++i)
        {
            const auto id=side*count+i;
            const auto& shape=groups[i];
            if (large)
                _ownedSpoilerControls[id]=std::make_unique<AeroControlSurface>(Vector3F(1,0,0));
            auto* control=large ? _ownedSpoilerControls[id].get() : existing[id];
            _spoilerControls[id]=control;
            control->useExternalAerodynamics();
            hydraulics().setResponseRate(control,shape.rateDegPerSecond);

            const double start=shape.inboard,end=shape.outboard;
            const double meanChord=shape.projectedArea/(end-start);
            for (std::size_t s=0;s<wing.size();++s)
                for (std::size_t e=0;e<wing.element(s)->size();++e)
                {
                    auto* strip=wing.element(s)->element(e);
                    for (std::size_t k=0;k<strip->size();++k)
                    {
                        auto* panel=strip->element(k);
                        double lo=1e6,hi=0;
                        for (int j=0;j<4;++j)
                        {
                            const double x=std::abs((*panel)[j].x);
                            lo=std::min(lo,x);
                            hi=std::max(hi,x);
                        }
                        const double overlap=std::min(hi,end)-std::max(lo,start);
                        if (overlap>0 && panel->getChord()>0)
                            panel->addSpoilerBinding({_spoilerControls[id],&_spoilerModel,id,overlap/(hi-lo),
                                std::clamp(meanChord/panel->getChord(),0.0,1.0),shape.chordStation});
                    }
                }
        }
    }
}

double TrackerAirbusRigidBody::spoilerAngle(std::size_t group) const
{
    return group<_spoilerCount ? -_spoilerControls[group]->getDeflection() : 0;
}

double TrackerAirbusRigidBody::spoilerTarget(std::size_t group)
{
    return group<_spoilerCount ? -hydraulics().getDeflection(_spoilerControls[group]) : 0;
}

void TrackerAirbusRigidBody::setSpoilerRequest(std::size_t group,double fraction)
{
    if (group>=_spoilerCount || getState()==STATE::PLAYBACK)
        return;
    if (_type==TrackerAircraftExterior::Type::A380 && !_spoilerModel.enabled)
        fraction=0;
    const double bounded=std::isfinite(fraction) ? std::clamp(fraction,0.0,1.0) : 0;
    hydraulics().setDeflection(_spoilerControls[group],static_cast<float>(-_spoilerModel.limitDeg*bounded),0);
}

void TrackerAirbusRigidBody::airSpoilerToggle(bool left)
{
    toggleSpoilers(left ? AirbusSpoilers::Mode::Left : AirbusSpoilers::Mode::Right);
}

void TrackerAirbusRigidBody::toggleSpoilers(AirbusSpoilers::Mode mode)
{
    using AirbusSpoilers::Mode;
    if (getState()==STATE::PLAYBACK || !_spoilerCount)
        return;
    if (mode==Mode::Left || mode==Mode::Right)
        _spoilerController.toggleDiagnosticSide(mode==Mode::Left);
    else if (mode==Mode::Speedbrake)
        _spoilerController.toggleDiagnosticSpeedbrake();
    else if (spoilerMainContact().both())
        _spoilerController.toggleDiagnosticDump();
}

void TrackerAirbusRigidBody::updateSpoilerScheduling(double dt,IWeather* weather,bool conf3,bool full)
{
    if (!_spoilerSchedulingActive || !_spoilerCount || dt<=0 || getState()==STATE::PLAYBACK)
        return;
    double throttle=0;
    for (int i=0;i<(_type==TrackerAircraftExterior::Type::A380 ? 4 : 2);++i)
    {
        const double lever=getPower(i)*.01;
        throttle=std::isfinite(lever) ? std::max(throttle,lever) : 1.;
    }
    float roll=0,pitch=0;
    readRollPitchCommands(roll,pitch);
    const auto& flight=_fbw.diagnostics();
    const auto allocated=normalFlightControl() && flight.blend>0 ?
        flight.spoilerDemand : roll/_spoilerRollInputRange;
    _spoilerController.setRollDemand(allocated);
    const auto ground=QVRotate(~getQGps(),velocity());
    const auto air = relativeAirflow(weather, cg());
    const double tas=air.Magnitude(), altitude=Height();
    const double ias=AirProperties::Airspeed(tas/.514444,altitude,0);
    const double mach=tas/AirProperties::SpeedOfSound(altitude,0);
    const auto& positions=_spoilerController.update(
        {spoilerMainContact(),std::hypot(ground.x,ground.z)/.514444,ias,mach,throttle,conf3,full},dt);
    for (std::size_t i=0;i<_spoilerCount;++i)
        setSpoilerRequest(i,positions[i]);
}

void TrackerAirbusRigidBody::resetSpoilers()
{
    _spoilerController.reset();
    for (std::size_t i=0;i<_spoilerCount;++i)
    {
        hydraulics().setDeflection(_spoilerControls[i],0,0);
        _spoilerControls[i]->setDeflection(0);
    }
}

void TrackerAirbusRigidBody::initialiseGeometry()
{
    setMassProperties(getMass(),massProperties(_type).cg.toDouble(),physicalInertia().toDouble());
}

Matrix3x3F TrackerAirbusRigidBody::physicalInertia() const
{
    return massProperties(_type).inertia;
}

std::optional<BoundingBox> TrackerAirbusRigidBody::renderBounds() const
{
    // Enclose all LODs and their animated parts, including the model alignment.
    const float radius = static_cast<float>(_exterior.projectionDiameter() * 0.5 + 2.0);
    return BoundingBox({-radius, -radius, -radius}, {radius, radius, radius});
}

void TrackerAirbusRigidBody::renderMesh(Renderer* renderer, unsigned int shadowMapCount)
{
    _exterior.render(*renderer, exteriorPose(), shadowMapCount);
}

const AirbusFBW::Parameters& TrackerAirbusRigidBody::flightControlParameters() const
{
    return _type==TrackerAircraftExterior::Type::A380 ? AirbusFBW::a380 : AirbusFBW::a320;
}

void TrackerAirbusRigidBody::onInitialise(WorldSystem* world)
{
    JSONRigidBody::onInitialise(world);
    _flightWorld=world;
}

void TrackerAirbusRigidBody::resetFlightControl()
{
    _at={};
    _manualLever.reset();
    _atSample={};
    _autopilot.reset();
    fcu={};
    _fbw.reset();
    _fbwMeasurements={};
    _fbwPilot={};
    _autoTrim.reset(getState()==STATE::PLAYBACK ? AirbusAutoTrim::Status::Replay :
        (normalFlightControl() ? AirbusAutoTrim::Status::Off : AirbusAutoTrim::Status::Direct));
    _manualTrimOverride=false;
    _automaticStabiliserPending=false;
    _trimClearanceEstablished=false;
    _trimSurfaceAltitude.reset();
    _trimClearanceSampleIn=0;
}

void TrackerAirbusRigidBody::reset()
{
    suspendAutomaticTrim();
    JSONRigidBody::reset();
    selectFeedback(ForceMeasurement::Feedback::Legacy);
    resetFlightControl();
}

void TrackerAirbusRigidBody::playbackStateChanged()
{
    selectFeedback(ForceMeasurement::Feedback::Legacy);
    suspendAutomaticTrim();
    resetSpoilers();
    resetFlightControl();
    if (getState()==STATE::PLAYBACK)
        _fbw.inhibit(AirbusFBW::Phase::Replay);
}

void TrackerAirbusRigidBody::setControlledElevator(const FlightControlSurfaces& surfaces,float target)
{
    hydraulics().setDeflection(surfaces.elevatorL,target,0);
    hydraulics().setDeflection(surfaces.elevatorR,target,0);
}

const AirbusAutoTrim::Parameters& TrackerAirbusRigidBody::automaticTrimParameters() const
{
    return &flightControlParameters()==&AirbusFBW::a380 ? AirbusAutoTrim::a380 : AirbusAutoTrim::a320;
}

std::array<float,2> TrackerAirbusRigidBody::stabiliserDeflections()
{
    const auto surfaces=controlledSurfaces();
    return {surfaces.stabiliser->getDeflection(),surfaces.stabiliserR->getDeflection()};
}

void TrackerAirbusRigidBody::setAutomaticStabiliser(const FlightControlSurfaces& s,float left,float right)
{
    hydraulics().setDeflection(s.stabiliser,left,0);
    hydraulics().setDeflection(s.stabiliserR,right,0);
}

void TrackerAirbusRigidBody::suspendAutomaticTrim()
{
    if (!_automaticStabiliserPending)
        return;
    const auto s=controlledSurfaces();
    if (getState()==STATE::PLAYBACK)
    {
        hydraulics().clearDeflection(s.stabiliser);
        hydraulics().clearDeflection(s.stabiliserR);
    }
    else
        setAutomaticStabiliser(s,s.stabiliser->getDeflection(),s.stabiliserR->getDeflection());
    _automaticStabiliserPending=false;
}

void TrackerAirbusRigidBody::manualPitchTrimRequested()
{
    if (autopilot().requested()) disconnectAutopilot("Manual trim");
    if (!normalFlightControl() || !_fbwSettings.automaticTrim)
        return;
    suspendAutomaticTrim();
    _manualTrimOverride=true;
}

void TrackerAirbusRigidBody::setFlightControlSettings(const AirbusFBW::Settings& settings)
{
    if (getState()==STATE::PLAYBACK)
        return;
    if (_fbwSettings.law!=settings.law)
    {
        suspendAutomaticTrim();
        // Seed the existing actuator targets at the current positions when
        // releasing the FBW writer. New manual input owns the next Direct target.
        if (settings.law==AirbusFBW::Law::Direct)
        {
            const auto s=controlledSurfaces();
            setControlledElevator(s,s.elevatorL->getDeflection());
            for (auto* axis:{s.aileronL,s.aileronR,s.rudder})
                hydraulics().setDeflection(axis,axis->getDeflection(),0);
        }
        const auto pilot=_fbwPilot;
        const bool manualOverride=_manualTrimOverride;
        const bool lostChannel=autopilot().requested();
        const auto targets=fcu.targets;
        resetFlightControl();
        fcu.targets=targets;
        if (lostChannel) _autopilot.disconnect("Flight law changed");
        _fbwPilot=pilot;
        _manualTrimOverride=manualOverride;
    }
    if (_fbwSettings.automaticTrim!=settings.automaticTrim || _fbwSettings.law!=settings.law)
    {
        suspendAutomaticTrim();
        if (_fbwSettings.automaticTrim!=settings.automaticTrim)
            _manualTrimOverride=false;
        _trimClearanceEstablished=false;
        _trimSurfaceAltitude.reset();
        _trimClearanceSampleIn=0;
        _autoTrim.reset(settings.law==AirbusFBW::Law::Direct ? AirbusAutoTrim::Status::Direct :
            (settings.automaticTrim ? AirbusAutoTrim::Status::Waiting : AirbusAutoTrim::Status::Off));
    }
    if (_fbwSettings.flare!=settings.flare)
    {
        _trimSurfaceAltitude.reset();
        _trimClearanceSampleIn=0;
    }
    _fbwSettings=settings;
    if (!settings.handover) _fbwSettings.study=AirbusFBW::RecoveryStudy::Original;
    if (settings.handover) _fbwSettings.sustained=false;
    if (settings.handover || settings.sustained) _fbwSettings.recovery=false;
}

void TrackerAirbusRigidBody::readFlightControlPreferences()
{
    QSettings settings;
    settings.beginGroup(&flightControlParameters()==&AirbusFBW::a380 ?
        QStringLiteral("AirbusFBW/A380") : QStringLiteral("AirbusFBW/A320"));
    _fbwSettings={settings.value(QStringLiteral("normal"),false).toBool() ? AirbusFBW::Law::Normal : AirbusFBW::Law::Direct,
        settings.value(QStringLiteral("alpha"),true).toBool(),settings.value(QStringLiteral("load"),true).toBool(),
        settings.value(QStringLiteral("pitch"),true).toBool(),settings.value(QStringLiteral("bank"),true).toBool(),
        settings.value(QStringLiteral("yaw"),true).toBool(),settings.value(QStringLiteral("coordination"),true).toBool(),
        settings.value(QStringLiteral("automaticTrim"),false).toBool(),
        settings.value(QStringLiteral("flare"),true).toBool(),
        &flightControlParameters()==&AirbusFBW::a380 && settings.value(QStringLiteral("independentAilerons"),false).toBool()};
    _fbwSettings.sustained=settings.value(QStringLiteral("energyRecovery4C"),false).toBool();
    _fbwSettings.recovery=!_fbwSettings.sustained && settings.value(QStringLiteral("alphaRecovery4B"),false).toBool();
    _spoilerController.rollEnabled=settings.value(QStringLiteral("rollSpoilers"),true).toBool();
}

void TrackerAirbusRigidBody::saveFlightControlPreferences() const
{
    QSettings settings;
    settings.beginGroup(&flightControlParameters()==&AirbusFBW::a380 ?
        QStringLiteral("AirbusFBW/A380") : QStringLiteral("AirbusFBW/A320"));
    settings.setValue(QStringLiteral("normal"),normalFlightControl());
    settings.setValue(QStringLiteral("alpha"),_fbwSettings.alpha);
    settings.setValue(QStringLiteral("load"),_fbwSettings.load);
    settings.setValue(QStringLiteral("pitch"),_fbwSettings.pitch);
    settings.setValue(QStringLiteral("bank"),_fbwSettings.bank);
    settings.setValue(QStringLiteral("yaw"),_fbwSettings.yaw);
    settings.setValue(QStringLiteral("coordination"),_fbwSettings.coordination);
    settings.setValue(QStringLiteral("automaticTrim"),_fbwSettings.automaticTrim);
    settings.setValue(QStringLiteral("flare"),_fbwSettings.flare);
    if (&flightControlParameters()==&AirbusFBW::a380)
        settings.setValue(QStringLiteral("independentAilerons"),_fbwSettings.independentAilerons);
    settings.setValue(QStringLiteral("energyRecovery4C"),_fbwSettings.sustained);
    settings.setValue(QStringLiteral("alphaRecovery4B"),_fbwSettings.recovery);
    settings.setValue(QStringLiteral("rollSpoilers"),_spoilerController.rollEnabled);
}

void TrackerAirbusRigidBody::setPower(float value)
{
    if (getState()==STATE::PLAYBACK || !std::isfinite(value)) return;
    _at.disconnect("Manual thrust");
    _manualLever.reset();
    applyPower(std::clamp(value,0.f,100.f));
}

void TrackerAirbusRigidBody::moveThrottleLever(float value)
{
    if (getState()==STATE::PLAYBACK || !std::isfinite(value)) return;
    if (!_at.state().requested() && !_manualLever) return setPower(value);
    _at.disconnect("Lever takeover");
    _manualLever=std::clamp(value,0.f,100.f);
}

void TrackerAirbusRigidBody::setDirector(bool enabled)
{
    fcu.disable();
    if (!enabled || getState()==STATE::PLAYBACK || !normalFlightControl()) return;
    fcu.fd=true;
    if (!autopilot().requested()) fcu.director.request(true);
}

void TrackerAirbusRigidBody::selectGuidance(AirbusAP::Lateral mode,double angle)
{
    if (getState()==STATE::PLAYBACK || !cue().active() || !std::isfinite(angle)) return;
    (autopilot().active() ? _autopilot : fcu.director).select(mode,angle);
    if (mode!=AirbusAP::Lateral::Attitude) {
        auto& t=fcu.targets;
        t.track=AirbusAP::usesTrack(mode);
        fcu.syncLateral=mode==AirbusAP::Lateral::TrackHold || mode==AirbusAP::Lateral::HeadingHold;
        if (!fcu.syncLateral) t.set(t.bearing(),AirbusAP::bearing(std::round(angle)));
    }
}

void TrackerAirbusRigidBody::selectGuidance(AirbusAP::Vertical mode,double speed,std::optional<double> altitude)
{
    if (getState()==STATE::PLAYBACK || !cue().active() || !std::isfinite(speed) ||
        std::abs(speed)>31 || (altitude && !std::isfinite(*altitude))) return;
    (autopilot().active() ? _autopilot : fcu.director).select(mode,speed,altitude);
    if (mode==AirbusAP::Vertical::Speed) fcu.targets.set(AirbusFCU::VS,speed*60/.3048);
    if (altitude) fcu.targets.set(AirbusFCU::Altitude,*altitude/.3048);
    fcu.syncVertical=mode==AirbusAP::Vertical::Altitude;
}

void TrackerAirbusRigidBody::selectAutothrust(bool mach,std::optional<double> value)
{
    if (getState()==STATE::PLAYBACK) return;
    _at.select(mach,value,getPower(0));
    if (_at.state().requested()) {
        fcu.targets.mach=mach;
        fcu.syncSpeed=!value;
        if (value) fcu.targets.set(fcu.targets.speed(),*value*(mach?1000.:1.));
    }
    if (!normalFlightControl()) _at.disconnect("Select Normal Law");
    _manualLever.reset();
}

void TrackerAirbusRigidBody::onBeforeUpdate(double dt)
{
    JSONRigidBody::onBeforeUpdate(dt);
    if (_manualLever && dt>0 && std::isfinite(dt) && getState()!=STATE::PLAYBACK)
    {
        const auto command=AirbusAP::slew(getPower(0),*_manualLever,80,dt);
        applyPower(float(command));
        if (float(command)==*_manualLever) _manualLever.reset();
    }
    if (!normalFlightControl() || !_flightWorld || getState()==STATE::PLAYBACK || !std::isfinite(dt) || dt<=0)
        return;

    const auto surfaces=controlledSurfaces();
    const auto configuration=controlConfiguration();
    const auto rates=angularVelocity();
    const auto attitude=getEuler();
    auto* weather=_flightWorld->getWeather();
    const auto air = toLocalFrame(velocity()) - ambientWindBody(weather, cg());
    const auto force=legacyControllerForce();
    const auto gravityVector=toLocalFrame(position().Unit()*gravity().Magnitude());
    auto& s=_fbwMeasurements;
    s={};
    double vls=0;
    s.loadMeasured=false;
    s.mass=getMass();
    s.tas=air.Magnitude();
    const auto altitude=Height();
    const auto sound=AirProperties::SpeedOfSound(altitude,0);
    const auto density=AirProperties::Density(altitude);
    s.mach=s.tas/sound;
    s.pressure=AirProperties::Pressure(altitude);
    s.qbar=.5*density*s.tas*s.tas;
    s.pitch=-attitude.x;
    s.bank=attitude.z;
    s.pitchRate=RadiansToDegrees(rates.x);
    s.rollRate=RadiansToDegrees(-rates.z);
    s.yawRate=RadiansToDegrees(-rates.y);
    s.flap=configuration.flap;
    s.slat=configuration.slat;
    s.gearOut=!landingGearState().upLocked();
    s.wow=mainGearOnGround() || configuration.noseLoaded;
    s.actual={surfaces.elevatorL->getDeflection(),surfaces.aileronL->getDeflection(),surfaces.rudder->getDeflection()};
    s.stabiliser=surfaces.stabiliser->getDeflection();
    s.pitchInertia=inertiaMatrix().e11;
    s.yawInertia=inertiaMatrix().e22;
    s.rollInertia=inertiaMatrix().e33;
    if (s.mass>0 && s.tas>0 && -air.z>0)
    {
        s.alpha=RadiansToDegrees(std::atan2(-air.y,-air.z));
        s.beta=RadiansToDegrees(std::asin(std::clamp(air.x/s.tas,-1.0,1.0)));
        const auto specific=(force/s.mass+gravityVector)/9.80665;
        // Separate force validity from air data. A Direct or force-only
        // update can provide the initial load for a Normal Law engagement.
        s.loadMeasured=hasCompletedForceStep() && std::isfinite(specific.y) && std::isfinite(specific.x);
        // Isolate longitudinal measurement migration from lateral feedback.
        const auto mode=feedbackMode();
        const auto& input=forceSample();
        if (mode!=ForceMeasurement::Feedback::Legacy)
            s.loadMeasured=s.loadMeasured && input.valid;
        if (mode==ForceMeasurement::Feedback::LeafMean || mode==ForceMeasurement::Feedback::Sensor) {
            s.loadMeasured=hasCompletedForceStep() && input.clean && input.step>_lastInput &&
                !s.wow && std::isfinite(specific.x) && input.mass==s.mass;
            _lastInput=input.step;
        }
        s.nz=s.loadMeasured ? input.normal(mode,specific.y) : 1.0;
        s.lateralG=s.loadMeasured ? specific.x : 0.0;
        const FlightEnvelope::State envelope{s.mass,s.mach,s.pressure,density,sound,s.alpha,
            configuration.lever,configuration.detent,s.flap,s.slat,s.gearOut,!s.wow,false};
        const auto reading=&flightControlParameters()==&AirbusFBW::a380 ?
            A380FlightEnvelope::calculate(envelope) : A320FlightEnvelope::calculate(envelope);
        s.cas=FlightEnvelope::calibratedKnots(s.mach,s.pressure).value_or(0);
        if (reading && reading->vmaxKnots)
        {
            vls=reading->vlsKnots;
            s.vmax=*reading->vmaxKnots;
            s.envelope=true;
        }
        if (reading && reading->sampledPeakAlphaDeg)
        {
            s.alphaProt=reading->alphaProtDeg;
            s.alphaMax=reading->alphaMaxDeg;
            s.alphaEnvelope=true;
        }
        s.valid=std::isfinite(s.nz) && std::isfinite(s.lateralG) &&
            std::isfinite(s.qbar) && std::isfinite(s.pitch) && std::isfinite(s.bank) &&
            std::isfinite(s.pitchRate) && std::isfinite(s.rollRate) && std::isfinite(s.yawRate) &&
            s.pitchInertia>0 && s.rollInertia>0 && s.yawInertia>0;
    }
    // Isolated calibration worlds have no selected vehicle. In the live
    // world only the selected aircraft retains the player's input.
    auto* selected=_flightWorld->focusedRigidBody();
    if (selected && selected!=this)
        _fbwPilot={};
    auto pilot=_fbwPilot;
    const auto& params=flightControlParameters();
    if (_fbwSettings.flare || _fbwSettings.automaticTrim)
        s.flareClearance=sampleFlightControlClearance(dt);
    if (_fbwSettings.flare)
    {
        const auto ground=QVRotate(~getQGps(),velocity());
        s.verticalSpeed=ground.y;
        s.groundSpeed=ground.MagnitudeXZ();
        s.flareLandingConfiguration=landingGearState().downLocked() && configuration.detent>=3 && s.flap>=10;
        // Linked throttle command is the simulator's takeoff-power input.
        s.goAround=getPower(0)>=85;
    }
    pilot.directDegrees.pitch=-AirbusFBW::stick(pilot.processed.pitch)*params.elevatorTravel;
    pilot.directDegrees.roll=AirbusFBW::stick(pilot.processed.roll)*params.aileronTravel;
    pilot.directDegrees.yaw=AirbusFBW::stick(pilot.processed.yaw)*params.rudderTravel;
    prepareRollAllocation(surfaces,s);
    const AirbusFBW::Guidance* guidance=nullptr;
    if (autopilot().requested() || fcu.fd)
    {
        if (selected && selected!=this)
            _autopilot.disconnect("Aircraft changed");
        else
        {
            HeightData terrain;
            const double clearance=_flightWorld->getHeightFromPosition(getGPSLocation(),terrain) ? terrain.Height() : -1.;
            const auto& config=&params==&AirbusFBW::a380 ? AirbusAP::a380 : AirbusAP::a320;
            const auto ground=QVRotate(~getQGps(),velocity());
            const AirbusAP::Navigation nav{AirbusAP::bearing(attitude.y),
                AirbusAP::bearing(GPSLocation::calcBearingXZ({},ground)),ground.MagnitudeXZ(),altitude,ground.y,
                thrustOptions.coordinate && autothrust().active() ? autothrust().relief : 0.};
            const bool trim=_fbwSettings.automaticTrim && !_manualTrimOverride;
            if (autopilot().requested()) {
                guidance=_autopilot.update(dt,s,_fbw.diagnostics(),pilot,config,clearance,trim,nav);
                fcu.director.reset();
                if (!guidance) fcu.disable();
            } else {
                // Advisory only. Ignore manual stick override on this private channel.
                fcu.director.update(dt,s,_fbw.diagnostics(),{},config,clearance,trim,nav);
            }
            if (cue().active()) {
                const auto& path=cue().path;
                auto& t=fcu.targets;
                if (fcu.syncLateral) t.set(t.bearing(),AirbusAP::bearing(std::round(path.direction)));
                if (fcu.syncVertical) t.set(AirbusFCU::Altitude,path.altitude/.3048);
            }
            fcu.syncLateral=fcu.syncVertical=false;
        }
    }
    {
        auto& a=_atSample;
        a={};
        a.normal=true;
        a.valid=s.valid && s.envelope && s.alphaEnvelope && (!selected || selected==this);
        if (!a.valid)
            a.invalidReason=!s.valid ? "Invalid air or motion data" :
                !s.alphaEnvelope ? AirbusAP::alphaReason(s,&params==&AirbusFBW::a380) :
                !s.envelope ? "Speed envelope unavailable" : "Aircraft changed";
        a.airborne=!s.wow && _fbw.diagnostics().phase==AirbusFBW::Phase::Flight;
        a.flare=_fbw.diagnostics().flare.holdTrim;
        a.cas=s.cas; a.mach=s.mach; a.pressure=s.pressure; a.mass=s.mass;
        a.vls=vls; a.vmax=s.vmax; a.height=altitude;
        HeightData terrain;
        a.clearance=_flightWorld->getHeightFromPosition(getGPSLocation(),terrain) ? terrain.Height() : -1;
        s.recoveryClearance=a.clearance;
        if (_fbwSettings.handover)
        {
            s.verticalSpeed=QVRotate(~getQGps(),velocity()).y;
            s.goAround=getPower(0)>=85;
            const auto& last=_fbw.diagnostics();
            a.recovery=!guidance && last.energyEligible && s.loadMeasured && a.valid && _fbwSettings.alpha;
            a.unload=last.unload;
            a.reserveStudy=feedbackMode()==ForceMeasurement::Feedback::LeafMean &&
                (_fbwSettings.study==AirbusFBW::RecoveryStudy::Reserve ||
                 _fbwSettings.study==AirbusFBW::RecoveryStudy::TransferReserve ||
                 _fbwSettings.study==AirbusFBW::RecoveryStudy::ReserveOnly);
        }
        for (int i=0;i<engineCountAT();++i)
        {
            const auto engine=thrustEngine(i);
            a.valid &= engine.availableThrustNewtons>0 && std::isfinite(engine.n1);
            a.available+=engine.availableThrustNewtons;
            a.thrust+=engine.thrustNewtons;
        }
        if (_at.state().requested())
        {
            const auto speed=velocity().Magnitude();
            a.groundSquared=speed*speed;
            a.tas=s.tas;
            a.bankDegrees=s.bank;
            a.climb=QVRotate(~getQGps(),velocity()).y;
            const auto& g=autopilot().path;
            if (autopilot().active() && g.vertical!=AirbusAP::Vertical::Attitude)
            {
                const bool hold=g.vertical==AirbusAP::Vertical::Altitude;
                a.pathSpeed=hold ? 0. : g.speedReference;
                a.pathBound=hold ? 6. : std::abs(g.speed);
            }
            const auto command=_at.update(dt,a,&params==&AirbusFBW::a380,thrustOptions);
            if (fcu.syncSpeed && autothrust().active())
                fcu.targets.set(fcu.targets.speed(),autothrust().selected*(fcu.targets.mach?1000.:1.));
            fcu.syncSpeed=false;
            if (_at.state().active()) applyPower(float(command));
        }
    }
    s.vls=vls;
    if (ForceMeasurement::trace && s.loadMeasured && forceSample().clean) {
        auto& probe=FeedbackShadow::current;
        const auto& sample=forceSample();
        const auto legacy=(force/s.mass+gravityVector).y/ForceMeasurement::g0;
        for (auto mode:{ForceMeasurement::Feedback::Legacy,ForceMeasurement::Feedback::LeafMean,
                       ForceMeasurement::Feedback::Sensor}) {
            auto copy=_fbw;
            auto state=s;
            state.nz=sample.normal(mode,legacy);
            const auto out=copy.update(dt,pilot,state,params,_fbwSettings,_calibrationFlareParameters,guidance);
            probe.pitch[mode==ForceMeasurement::Feedback::Legacy ? 0 :
                        mode==ForceMeasurement::Feedback::LeafMean ? 1 : 2]=out.pitch;
        }
        probe.valid=true;
    }
    auto activeSettings=_fbwSettings;
    if (_manualTrimOverride) activeSettings.automaticTrim=false;
    if (feedbackMode()!=ForceMeasurement::Feedback::LeafMean)
        activeSettings.study=AirbusFBW::RecoveryStudy::Original;
    const auto command=_fbw.update(dt,pilot,s,params,activeSettings,_calibrationFlareParameters,guidance);
    setControlledElevator(surfaces,static_cast<float>(command.pitch));
    setControlledAilerons(surfaces,static_cast<float>(command.roll));
    hydraulics().setDeflection(surfaces.rudder,static_cast<float>(command.yaw),0);
    setSpoilerRollInputRange(params.aileronTravel);
    if (_fbwSettings.automaticTrim)
        updateAutomaticTrim(dt,surfaces,!selected || selected==this);
}

void TrackerAirbusRigidBody::setControlledAilerons(const FlightControlSurfaces& surfaces,float target)
{
    hydraulics().setDeflection(surfaces.aileronL,target,0);
    hydraulics().setDeflection(surfaces.aileronR,-target,0);
}

double TrackerAirbusRigidBody::sampleFlightControlClearance(double dt)
{
    const auto& s=_fbwMeasurements;
    double clearance=-1;
    if (!s.wow && s.gearOut)
    {
        const auto position=getGPSLocation();
        const double height=position._height;
        const double threshold=_trimClearanceEstablished ? 15. : 25.;
        if (_trimSurfaceAltitude)
            clearance=height-*_trimSurfaceAltitude;
        _trimClearanceSampleIn-=dt;
        // Carry the sampled surface datum between queries. Refresh near the
        // hysteresis boundary so a changing surface does not delay inhibition.
        const auto& flare=flightControlParameters().flare;
        const bool nearFlare=_fbwSettings.flare &&
            (std::abs(clearance-flare.entryMetres)<=2. || std::abs(clearance-flare.cueMetres)<=2.);
        if (_trimClearanceSampleIn<=0 || std::abs(clearance-threshold)<=2. || nearFlare)
        {
            HeightData terrain;
            if (_flightWorld->getHeightFromPosition(position,terrain) && std::isfinite(terrain.Height()))
            {
                clearance=terrain.Height();
                _trimSurfaceAltitude=height-clearance;
            }
            else
            {
                clearance=-1;
                _trimSurfaceAltitude.reset();
            }
            _trimClearanceSampleIn=.1;
        }
        _trimClearanceEstablished=std::isfinite(clearance) && clearance>=threshold;
    }
    else
    {
        _trimClearanceEstablished=false;
        _trimSurfaceAltitude.reset();
        _trimClearanceSampleIn=0;
    }
    return clearance;
}

void TrackerAirbusRigidBody::updateAutomaticTrim(double dt,const FlightControlSurfaces& surfaces,bool selected)
{
    using Status=AirbusAutoTrim::Status;
    const auto& s=_fbwMeasurements;
    const auto& fast=_fbw.diagnostics();
    AirbusAutoTrim::Input input{surfaces.elevatorL->getDeflection(),surfaces.elevatorR->getDeflection(),
        s.stabiliser,surfaces.stabiliserR->getDeflection()};
    input.protectNoseUp=_fbwSettings.alpha && s.alphaEnvelope &&
        (fast.alphaWeight>0 || s.alpha>=s.alphaProt-.5);
    if (_manualTrimOverride)
        input.inhibit=Status::Manual;
    else if (s.wow || (s.gearOut && !_trimClearanceEstablished) || fast.phase==AirbusFBW::Phase::Transition)
        input.inhibit=Status::Ground;
    else if (fast.flare.holdTrim)
        input.inhibit=Status::Flare;
    else if (!selected || !s.valid || !s.loadMeasured || fast.phase!=AirbusFBW::Phase::Flight ||
             s.qbar<1800 || (_fbwSettings.alpha && !s.alphaEnvelope))
        input.inhibit=Status::AirData;
    else if (fast.pitchPriority==AirbusFBW::Load || fast.pitchPriority==AirbusFBW::Pitch ||
             s.nz<.35 || s.nz>1.8)
        input.inhibit=Status::Protection;
    else if (fast.energyEligible && _fbwSettings.handover && feedbackMode()==ForceMeasurement::Feedback::LeafMean &&
             AirbusFBW::coordinateTrim(_fbwSettings.study,fast.unload,s.pitchRate))
        input.inhibit=Status::Manoeuvre;
    else if (std::abs(s.pitchRate)>3 || std::abs(s.rollRate)>8 || std::abs(s.bank)>35)
        input.inhibit=Status::Manoeuvre;

    const auto delta=_autoTrim.update(dt,input,automaticTrimParameters());
    _autoTrim.setClearance(s.flareClearance);
    if (delta)
    {
        const auto& trim=_autoTrim.diagnostics();
        setAutomaticStabiliser(surfaces,static_cast<float>(trim.targetL),static_cast<float>(trim.targetR));
        _automaticStabiliserPending=true;
    }
    else
        suspendAutomaticTrim();
}
