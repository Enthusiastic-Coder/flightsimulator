#include "AerodynamicDiagnostics.h"
#include "GSRigidBody.h"

namespace
{
void addWrench(DiagnosticWrench& total, const DiagnosticWrench& increment)
{
    total.force += increment.force;
    total.moment += increment.moment;
}

void addPosition(DiagnosticComponent& component, const Vector3D& point, double weight)
{
    component.positionSum += point * weight;
    component.positionWeight += weight;
}
}

DiagnosticWrench AerodynamicCapture::worldWrench(const GSRigidBody& body)
{
    if (body.isLocalFrame())
        return {body.toNonLocalFrame(body.getForce()), body.toNonLocalFrame(body.getTorque())};
    return {body.getForce(), body.getTorque()};
}

void AerodynamicCapture::finishGenerator(DiagnosticWrench delta, const Vector3D& point)
{
    auto& c = snapshot.components[static_cast<std::size_t>(_group)];
    delta = delta - _gear;
    addWrench(c.wrench, delta);
    if (_engine >= 0 && _engine < static_cast<int>(snapshot.calibrationEngineWrenches.size()))
        addWrench(snapshot.calibrationEngineWrenches[_engine], delta);
    if (c.area == 0.0 && _group != ForceGroup::Other)
        addPosition(c, point, delta.force.Magnitude());
}

void AerodynamicCapture::addGearDrag(DiagnosticWrench delta, const Vector3D& point, int station)
{
    addWrench(_gear, delta);
    if (station >= 0 && station < static_cast<int>(snapshot.gearLegWrenches.size()))
        addWrench(snapshot.gearLegWrenches[station], delta);
    auto& c = snapshot.components[static_cast<std::size_t>(ForceGroup::GearDrag)];
    addWrench(c.wrench, delta);
    c.drag += delta.force.Magnitude();
    addPosition(c, point, delta.force.Magnitude());
}

void AerodynamicCapture::addPanel(const GSRigidBody& body, const Vector3D& point, const Vector3D& intrinsic,
                                 const Vector3D& wake, double area, double aoa, double lift, double drag,
                                 double projectedArea, double dynamicPressureArea, const Vector3D& dragDirection,
                                 double profileDrag, double inducedDrag, double controlDrag)
{
    auto& c = snapshot.components[static_cast<std::size_t>(_group)];
    c.intrinsicMoment += body.toNonLocalFrame(intrinsic);
    c.area += area;
    ++c.panels;
    c.projectedArea += projectedArea;
    c.dynamicPressureArea += dynamicPressureArea;
    c.profileDragForce += dragDirection * profileDrag;
    c.inducedDragForce += dragDirection * inducedDrag;
    c.controlDragForce += dragDirection * controlDrag;
    c.aoaSum += aoa * area;
    c.wakeSum += wake * area;
    c.lift += lift;
    c.drag += drag;
    addPosition(c, point, area);
}

void AerodynamicCapture::resolveComponents(const GSRigidBody& body)
{
    const auto total = worldWrench(body);
    _beforeIntegration = {body.toLocalFrame(total.force), body.toLocalFrame(total.moment)};
    snapshot.beforeIntegration = _beforeIntegration;
    _componentSum = {};
    for (auto& engine : snapshot.calibrationEngineWrenches)
        engine = {body.toLocalFrame(engine.force), body.toLocalFrame(engine.moment)};
    for (auto& gear : snapshot.gearLegWrenches)
        gear = {body.toLocalFrame(gear.force), body.toLocalFrame(gear.moment)};
    for (auto& c : snapshot.components)
    {
        c.wrench.force = body.toLocalFrame(c.wrench.force);
        c.wrench.moment = body.toLocalFrame(c.wrench.moment);
        c.intrinsicMoment = body.toLocalFrame(c.intrinsicMoment);
        addWrench(_componentSum, c.wrench);
    }
}

void AerodynamicCapture::finishStep(const GSRigidBody& body)
{
    if (body.isLocalFrame())
        snapshot.total = {body.getForce(), body.getTorque()};
    else
        snapshot.total = {body.toLocalFrame(body.getForce()), body.toLocalFrame(body.getTorque())};
    snapshot.residual = snapshot.total - _componentSum;
    snapshot.integrationAdjustment = snapshot.total - _beforeIntegration;
}
