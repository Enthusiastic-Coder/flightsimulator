#pragma once

#include "JSONRigidBody.h"
#include "TrackerAircraftExterior.h"
#include "AeroControlSurface.h"
#include "AirbusSpoilerController.h"

struct LandingGearState;
class AeroForceGenerator;
class IWeather;

class TrackerAirbusRigidBody : public JSONRigidBody
{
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

protected:
    TrackerAirbusRigidBody(std::string name, TrackerAircraftExterior::Type type);
    void initialiseSpoilers(AeroForceGenerator& left,AeroForceGenerator& right,
                            const std::array<AeroControlSurface*,4>& existing={});
    void resetSpoilers();
    void updateSpoilerScheduling(double dt,IWeather* weather,bool conf3,bool full);
    void setSpoilerRollInputRange(double degrees) { _spoilerRollInputRange=degrees; }
    virtual AirbusSpoilers::MainContact spoilerMainContact() = 0;
    virtual bool mainGearOnGround() = 0;

private:
    friend struct FlightCalibrationAccess;
    void playbackStateChanged() override { resetSpoilers(); }
    void initialiseGeometry() override;
    void releaseGraphics() override { _exterior.release(); }
    Matrix3x3F physicalInertia() const override;
    std::optional<BoundingBox> renderBounds() const override;
    void renderMesh(Renderer* renderer, unsigned int shadowMapCount) override;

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
