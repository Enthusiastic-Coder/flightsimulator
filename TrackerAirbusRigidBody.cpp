#include "stdafx.h"
#include "TrackerAirbusRigidBody.h"
#include "AeroForceGenerator.h"
#include "AeroSectionElementForceGenerator.h"
#include "AeroSectionSubElementForceGenerator.h"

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
      _spoilerModel(type==TrackerAircraftExterior::Type::A380 ? AirbusSpoilers::a380Parameters : AirbusSpoilers::a320Parameters)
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
    const std::size_t first=mode==Mode::Right ? _spoilerCount/2 : 0;
    const std::size_t end=mode==Mode::Left ? _spoilerCount/2 : _spoilerCount;
    const double target=mode==Mode::Speedbrake ? .5 : 1;
    bool already=true;
    for (std::size_t i=first;i<end;++i)
        already=already && spoilerTarget(i)==target*_spoilerModel.limitDeg;
    if (!already && mode==Mode::GroundDump && !mainGearOnGround())
        return;
    for (std::size_t i=first;i<end;++i)
        setSpoilerRequest(i,already ? 0 : target);
}

void TrackerAirbusRigidBody::resetSpoilers()
{
    for (std::size_t i=0;i<_spoilerCount;++i)
    {
        hydraulics().setDeflection(_spoilerControls[i],0,0);
        _spoilerControls[i]->setDeflection(0);
    }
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
