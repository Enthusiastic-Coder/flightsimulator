#pragma once

#include "AeroFlow.h"
#include "TrackerAircraftExterior.h"

#include <QString>
#include <memory>
#include <optional>

class JSONRigidBody;

namespace AeroFlow
{
struct TunnelResult
{
    std::shared_ptr<const Frame> frame;
    AircraftExteriorPose exterior;
    QString issue;
};

class Tunnel
{
public:
    Tunnel();
    ~Tunnel();
    QString solveCondition(Condition&);
    TunnelResult evaluate(const Condition&);
    std::vector<double> diagnosticTrajectory(const Condition&,unsigned visualLayers);
private:
    struct State;
    std::unique_ptr<State> _state;
};

std::optional<Condition> conditionFromAircraft(JSONRigidBody&);
std::shared_ptr<const Frame> ambientFrame(const JSONRigidBody&,const Weather&);
}
