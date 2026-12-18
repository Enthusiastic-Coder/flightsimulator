#pragma once

#include "JSONRigidBody.h"
#include "TrackerAircraftExterior.h"

struct LandingGearState;

class TrackerAirbusRigidBody : public JSONRigidBody
{
public:
    TrackerAircraftExterior& exterior() { return _exterior; }
    virtual AircraftExteriorPose exteriorPose() = 0;
    virtual bool toggleLandingGear() = 0;
    virtual LandingGearState landingGearState() = 0;

protected:
    TrackerAirbusRigidBody(std::string name, TrackerAircraftExterior::Type type);

private:
    void initialiseGeometry() override;
    void releaseGraphics() override { _exterior.release(); }
    Matrix3x3F physicalInertia() const override;
    std::optional<BoundingBox> renderBounds() const override;
    void renderMesh(Renderer* renderer, unsigned int shadowMapCount) override;

    TrackerAircraftExterior::Type _type;
    TrackerAircraftExterior _exterior;
};
