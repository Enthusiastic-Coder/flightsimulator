#pragma once

#include "A320EngineModel.h"
#include "AeroFlow.h"

#include <array>
#include <cstddef>
#include <optional>
#include <vector>
#include <jibbs/vector/vector3.h>

enum class ForceGroup : std::size_t
{
    LeftWing, RightWing, LeftTail, RightTail, Fin, LeftEngine, RightEngine,
    GearDrag, Ground, Other, Gravity, Parasite, Count
};

inline constexpr std::array<const char*, static_cast<std::size_t>(ForceGroup::Count)> forceGroupNames{
    "Left wing", "Right wing", "Left tail", "Right tail", "Fin", "Left engine", "Right engine",
    "Gear drag", "Ground / suspension", "Other", "Gravity", "Residual parasite drag"
};

struct DiagnosticWrench
{
    Vector3D force, moment;
    DiagnosticWrench operator-(const DiagnosticWrench& rhs) const
    {
        return {force - rhs.force, moment - rhs.moment};
    }
};

struct DiagnosticComponent
{
    DiagnosticWrench wrench;
    Vector3D intrinsicMoment, positionSum, wakeSum;
    Vector3D profileDragForce, inducedDragForce, controlDragForce;
    double positionWeight = 0, area = 0, aoaSum = 0, lift = 0, drag = 0;
    double projectedArea = 0, dynamicPressureArea = 0;
    std::size_t panels = 0;
};

struct AerodynamicSnapshot
{
    std::array<DiagnosticComponent, forceGroupNames.size()> components{};
    std::array<DiagnosticWrench, 4> calibrationEngineWrenches{};
    std::array<DiagnosticWrench, 5> gearLegWrenches{}; // Nose, left/right wing, left/right body. A320 uses the first three.
    double calibrationAileron = 0, calibrationRudder = 0;
    DiagnosticWrench total, residual, integrationAdjustment, beforeIntegration;
    double simulationSeconds = 0, altitude = 0, density = 0, dynamicPressure = 0;
    std::optional<double> nativeRecordingSeconds;
    double ias = 0, tas = 0, groundSpeed = 0, mach = 0, aoa = 0, sideslip = 0, mass = 0;
    double flightPathDeg = 0, verticalSpeedMps = 0;
    Vector3D attitudeDeg;
    std::optional<double> flap, slat;
    double elevatorLeft = 0, elevatorRight = 0, trimLeft = 0, trimRight = 0;
    double elevatorCommand = 0;
    std::array<A320EngineState, 2> engines;
    double gearExtension = 0;
    int flapLever = 0, flapConfiguration = 0, gearCommandedDown = 0;
    Vector3D cg, rates;
};

class GSRigidBody;
class AeroControlSurface;
class AeroSectionSubElementForceGenerator;

struct SectionAerodynamicSample
{
    const AeroSectionSubElementForceGenerator* panel;
    ForceGroup group;
    Vector3D flow, wake, force, intrinsic, armMoment;
    double aoa, mach, pressure, legacyPrandtlGlauert;
    double rawCl, rawCd, rawCm, cl, cd, cm;
    double lift, profileDrag, inducedDrag, controlDrag;
    double unspoiledCl,unspoiledInducedDrag,spoilerPressureDrag;
};

class AerodynamicCapture
{
public:
    void begin() { snapshot = {}; sections.clear(); }
    void select(ForceGroup group, int engine = -1) { _group = group; _engine = engine; _gear = {}; }
    static DiagnosticWrench worldWrench(const GSRigidBody& body);
    void finishGenerator(DiagnosticWrench delta, const Vector3D& point);
    void addPanel(const GSRigidBody& body, const Vector3D& point, const Vector3D& intrinsic,
                  const Vector3D& wake, double area, double aoa, double lift, double drag,
                  double projectedArea, double dynamicPressureArea, const Vector3D& dragDirection,
                  double profileDrag, double inducedDrag, double controlDrag);
    void addGearDrag(DiagnosticWrench delta, const Vector3D& point, int station);
    void resolveComponents(const GSRigidBody& body);
    void finishStep(const GSRigidBody& body);
    AerodynamicSnapshot snapshot;
    bool collectSections = false;
    bool collectFlow = false;
    AeroFlow::Frame flow;
    std::array<const AeroControlSurface*,6> flowControls{};
    std::vector<SectionAerodynamicSample> sections;
    ForceGroup group() const { return _group; }

private:
    ForceGroup _group = ForceGroup::Other;
    int _engine = -1;
    DiagnosticWrench _gear, _componentSum, _beforeIntegration;
};
