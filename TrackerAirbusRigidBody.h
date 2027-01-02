#pragma once

#include "JSONRigidBody.h"
#include "TrackerAircraftExterior.h"
#include "AeroControlSurface.h"
#include "AirbusSpoilerController.h"
#include "AirbusFCU.h"
#include "AirbusAutothrust.h"
#include "TurbofanDynamics.h"
#include "AirbusAutomaticPitchTrim.h"

struct LandingGearState;
class AeroForceGenerator;
class IWeather;

class TrackerAirbusRigidBody : public JSONRigidBody
{
public:
    enum class AeroStudy { Original, WingMinusTwo, FlapProjection, Combined };
    AeroStudy aeroStudy() const { return _aeroStudy; }
    virtual void selectAeroStudy(AeroStudy study) { _aeroStudy=study; }
private:
    AeroStudy _aeroStudy=AeroStudy::Original;
public:
    TrackerAircraftExterior& exterior() { return _exterior; }
    virtual AircraftExteriorPose exteriorPose() = 0;
    virtual bool toggleLandingGear() = 0;
    virtual LandingGearState landingGearState() = 0;
    void airSpoilerToggle(bool left) override;
    void toggleSpoilers(AirbusSpoilers::Mode mode);
    std::size_t spoilerCount() const { return _spoilerCount; }
    double spoilerAngle(std::size_t group) const;
    double spoilerTarget(std::size_t group);
    void setSpoilerRequest(std::size_t group,double fraction);
    const AirbusSpoilers::Parameters& spoilerModel() const { return _spoilerModel; }
    AirbusSpoilers::Controller& spoilerController() { return _spoilerController; }
    void setSpoilerSchedulingActive(bool active) { _spoilerSchedulingActive=active; }
    void onInitialise(WorldSystem* world) override;
    void onBeforeUpdate(double dt) override;
    void reset() override;
    void setPower(float value) final;
    void moveThrottleLever(float value);
    AirbusAT::Options thrustOptions;
    void selectAutothrust(bool mach,std::optional<double> value={});
    void disconnectAutothrust() { _at.disconnect("Pilot disconnect"); }
    void resetAutothrust() { _at={}; }
    const AirbusAT::Diagnostic& autothrust() const { return _at.state(); }
    const AirbusAT::Sample& thrustSample() const { return _atSample; }
    virtual TurbofanDynamics::State thrustEngine(int index) const = 0;
    int engineCountAT() const { return _type==TrackerAircraftExterior::Type::A380 ? 4 : 2; }
    void requestAutopilot()
    {
        if (getState()!=STATE::PLAYBACK) _autopilot.request(normalFlightControl());
    }
    void disconnectAutopilot(const char* reason)
    {
        if (autopilot().requested()) { _autopilot.disconnect(reason,true); fcu.disable(); }
    }
    AirbusFCU::Panel fcu;
    void setDirector(bool enabled);
    const AirbusAP::Diagnostic& cue() const { return autopilot().requested() ? autopilot() : fcu.director.diagnostics(); }
    void selectGuidance(AirbusAP::Lateral mode,double angle=0);
    void selectGuidance(AirbusAP::Vertical mode,double speed=0,std::optional<double> altitude={});
    void resetAutopilot() { _autopilot.reset(); }
    const AirbusAP::Diagnostic& autopilot() const { return _autopilot.diagnostics(); }
    const AirbusFBW::Settings& flightControlSettings() const { return _fbwSettings; }
    void setFlightControlSettings(const AirbusFBW::Settings& settings);
    void readFlightControlPreferences();
    void saveFlightControlPreferences() const;
    void setFlightControlPilot(const AirbusFBW::Pilot& pilot) { _fbwPilot=pilot; }
    const AirbusFBW::Pilot& flightControlPilot() const { return _fbwPilot; }
    const AirbusFBW::Diagnostic& flightControlDiagnostic() const { return _fbw.diagnostics(); }
    ForceMeasurement::Feedback feedbackMode() const {
        return ForceMeasurement::trace ? ForceMeasurement::comparison : _feedback;
    }
    void selectFeedback(ForceMeasurement::Feedback mode) {
        _feedback=mode;
        _observeSources=mode!=ForceMeasurement::Feedback::Legacy;
        _lastInput=forceSample().step;
    }
private:
    ForceMeasurement::Feedback _feedback=ForceMeasurement::Feedback::Legacy;
    std::uint64_t _lastInput=0;
public:
    const AirbusFBW::State& flightControlMeasurements() const { return _fbwMeasurements; }
    const AirbusFBW::Parameters& flightControlParameters() const;
    const AirbusAutoTrim::Parameters& automaticTrimParameters() const;
    const AirbusAutoTrim::Diagnostic& automaticTrimDiagnostic() const { return _autoTrim.diagnostics(); }
    std::array<float,2> stabiliserDeflections();

protected:
    TrackerAirbusRigidBody(std::string name, TrackerAircraftExterior::Type type);
    void initialiseSpoilers(AeroForceGenerator& left,AeroForceGenerator& right,
                            const std::array<AeroControlSurface*,4>& existing={});
    void resetSpoilers();
    void updateSpoilerScheduling(double dt,IWeather* weather,bool conf3,bool full);
    void setSpoilerRollInputRange(double degrees) { _spoilerRollInputRange=degrees; }
    virtual AirbusSpoilers::MainContact spoilerMainContact() = 0;
    virtual bool mainGearOnGround() = 0;
    struct FlightControlSurfaces
    {
        AeroControlSurface *elevatorL,*elevatorR,*aileronL,*aileronR,*rudder,*stabiliser,*stabiliserR;
    };
    struct FlightControlConfiguration
    {
        int lever, detent;
        double flap, slat;
        bool noseLoaded;
    };
    virtual FlightControlSurfaces controlledSurfaces() = 0;
    virtual FlightControlConfiguration controlConfiguration() = 0;
    virtual void setControlledElevator(const FlightControlSurfaces&,float target);
    virtual void prepareRollAllocation(const FlightControlSurfaces&,AirbusFBW::State&) {}
    virtual void setControlledAilerons(const FlightControlSurfaces&,float target);
    virtual void setAutomaticStabiliser(const FlightControlSurfaces&,float left,float right);
    void manualPitchTrimRequested();
    bool normalFlightControl() const { return _fbwSettings.law==AirbusFBW::Law::Normal; }
    void playbackStateChanged() override;

private:
    friend struct FlightCalibrationAccess;
    virtual void applyPower(float value)=0;
    AirbusAT::Controller _at;
    AirbusAT::Sample _atSample;
    std::optional<float> _manualLever;
    AirbusAP::Controller _autopilot;
    void resetFlightControl();
    double sampleFlightControlClearance(double dt);
    void updateAutomaticTrim(double dt,const FlightControlSurfaces&,bool selected);
    void suspendAutomaticTrim();
    void initialiseGeometry() override;
    void releaseGraphics() override { _exterior.release(); }
    Matrix3x3F physicalInertia() const override;
    std::optional<BoundingBox> renderBounds() const override;
    void renderMesh(Renderer* renderer, unsigned int shadowMapCount) override;

    WorldSystem* _flightWorld=nullptr;
    AirbusFBW::Settings _fbwSettings;
    AirbusFBW::Computer _fbw;
    AirbusFBW::Pilot _fbwPilot;
    AirbusFBW::State _fbwMeasurements;
    const AirbusFlare::Parameters* _calibrationFlareParameters=nullptr;
    AirbusAutoTrim::Computer _autoTrim;
    bool _manualTrimOverride=false;
    bool _automaticStabiliserPending=false;
    bool _trimClearanceEstablished=false;
    std::optional<double> _trimSurfaceAltitude;
    double _trimClearanceSampleIn=0;
    TrackerAircraftExterior::Type _type;
    TrackerAircraftExterior _exterior;
    AirbusSpoilers::Parameters _spoilerModel;
    AirbusSpoilers::Controller _spoilerController;
    bool _spoilerSchedulingActive=true;
    double _spoilerRollInputRange=25;
    std::size_t _spoilerCount=0;
    std::array<AeroControlSurface*,AirbusSpoilers::maximumGroups> _spoilerControls{};
    std::array<std::unique_ptr<AeroControlSurface>,AirbusSpoilers::maximumGroups> _ownedSpoilerControls{};
};
