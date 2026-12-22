#pragma once

#include "AerodynamicDiagnostics.h"

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

enum class A320TrimCase { Cruise, Approach };
inline constexpr double a320DefaultApproachIasKnots = 160.0;
inline constexpr int a320DefaultApproachConfiguration = 4; // CONF 3
inline constexpr double a320MinApproachIasKnots = 105.0;
inline constexpr double a320MaxApproachIasKnots = 200.0;

struct A320TrimCondition
{
    double massKg = 42800;
    double altitudeM = 0, mach = 0, iasKnots = 0, tasMps = 0, flightPathDeg = 0;
    bool gearDown = false;
    int configuration = 0;
    double flapDeg = 0, slatDeg = 0;
};

struct A320TrimPoint
{
    double aoaDeg = 0, trimDeg = 0, throttlePercent = 0, elevatorDeg = 0, pitchDeg = 0;
    double alongN = 0, normalN = 0, pitchNm = 0;
    double liftN = 0, dragN = 0, thrustN = 0;
    std::array<double, 2> engineCommandedN1{}, engineN1{}, engineN2{}, engineThrustN{}, engineAvailableThrustN{};
    std::array<double, 2> wingPitchNm{}, tailPitchNm{}, enginePitchNm{};
};

struct A320TrimDerivative
{
    const char* label;
    const char* units;
    const char* input;
    double minusOffset, plusOffset; // Relative to the solution; one may be zero at a limit.
    std::optional<double> value;
};

struct A320TrimAudit
{
    AerodynamicSnapshot loads;
    std::array<double, 2> wingGeometryPlanformM2{};
};

struct A320TrimAttempt
{
    std::optional<A320TrimPoint> point;
    std::optional<A320TrimAudit> audit;
    std::optional<std::array<A320TrimDerivative, 7>> derivatives;
    int iterations = 0, starts = 0;
    bool converged = false, saturated = false;
};

struct A320SweepSample
{
    double aoaDeg = 0;
    std::optional<A320TrimPoint> point;
    double qPa = 0, wingLiftN = 0, wingDragN = 0;
    double profileDragN = 0, inducedDragN = 0, controlDragN = 0;
    double aerodynamicPitchNm = 0;
};

struct A320SweepPeak
{
    double cl, aoaDeg, aerodynamicPitchNm;
};

struct A320AerodynamicSweep
{
    A320TrimCase speedCase;
    A320TrimCondition condition;
    std::vector<A320SweepSample> samples;
    std::optional<A320SweepPeak> peak;
};

double a320EstimatedStallIas(const A320AerodynamicSweep& sweep, double massKg);

struct A320ApproachSample
{
    int configuration;
    double iasKnots;
    std::optional<A320TrimPoint> point;
    bool converged;
};

struct A320TrimResult
{
    A320TrimCase test;
    A320TrimCondition condition;
    double approachIasKnots = a320DefaultApproachIasKnots;
    A320TrimAttempt neutral, sustained;
    std::vector<A320AerodynamicSweep> sweeps;
    std::vector<A320ApproachSample> approaches;
    bool nearOrBeyondStall = false;
    unsigned rejectedLimiterEvaluations = 0;
    double maxLimiterAdjustmentNm = 0;
    std::string error;
};

class A320TrimAircraft;
class QString;
enum class A320DynamicCase;
enum class A320Disturbance;
struct A320DynamicResult;

class A320TrimSolver
{
public:
    // Loads an independent A320 and empty world. Construct on the caller thread;
    // one subsequent solve can run on a worker without touching the live scene.
    A320TrimSolver();
    ~A320TrimSolver();
    A320TrimResult solve(A320TrimCase test, double massKg, double approachIasKnots = a320DefaultApproachIasKnots,
                         int approachConfiguration = a320DefaultApproachConfiguration);
    A320TrimResult solveApproachAt(double massKg, double iasKnots, double altitudeM, double flightPathDeg);
    A320DynamicResult runDynamics(A320DynamicCase test, A320Disturbance disturbance,
                                  const QString& directory, bool recordReplay);

private:
    std::unique_ptr<A320TrimAircraft> _aircraft;
};
