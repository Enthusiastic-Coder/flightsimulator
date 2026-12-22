#pragma once

#include <array>
#include <memory>
#include <optional>
#include <string>

enum class A320TrimCase { Cruise, Approach };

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
    std::array<double, 2> engineN1{}, engineN2{}, engineThrustN{};
    std::array<double, 2> wingPitchNm{}, tailPitchNm{}, enginePitchNm{};
};

struct A320TrimAttempt
{
    std::optional<A320TrimPoint> point;
    int iterations = 0, starts = 0;
    bool converged = false, saturated = false;
};

struct A320TrimDerivative
{
    const char* label;
    const char* units;
    const char* input;
    double minusOffset, plusOffset; // Relative to the solution; one may be zero at a limit.
    std::optional<double> value;
};

struct A320TrimResult
{
    A320TrimCase test;
    A320TrimCondition condition;
    A320TrimAttempt neutral, sustained;
    std::array<A320TrimDerivative, 7> derivatives{};
    bool nearOrBeyondStall = false;
    std::string error;
};

class A320TrimAircraft;

class A320TrimSolver
{
public:
    // Loads an independent A320 and empty world. Construct on the caller thread;
    // one subsequent solve can run on a worker without touching the live scene.
    A320TrimSolver();
    ~A320TrimSolver();
    A320TrimResult solve(A320TrimCase test, double massKg);

private:
    std::unique_ptr<A320TrimAircraft> _aircraft;
};
