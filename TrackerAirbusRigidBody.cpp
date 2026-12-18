#include "stdafx.h"
#include "TrackerAirbusRigidBody.h"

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
    : JSONRigidBody(std::move(name)), _type(type), _exterior(type)
{
}

void TrackerAirbusRigidBody::initialiseGeometry()
{
    setCG(massProperties(_type).cg.toDouble());
    setInertiaMatrix(physicalInertia().toDouble());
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
