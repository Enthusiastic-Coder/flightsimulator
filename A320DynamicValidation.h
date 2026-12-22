#pragma once

#include "A320TrimSolver.h"
#include <QString>

class FlightRecorder;
class JSONRigidBody;

enum class A320DynamicCase { Cruise62500, Approach62500, Approach42800 };
enum class A320Disturbance { None, PositiveAoA, NegativeAoA, ElevatorPulse, PitchRate, Airspeed, Roll, RudderPulse };

struct A320DynamicResult
{
    QString error, summary, csvPath, replayPath;
};

struct A320DynamicSample
{
    double seconds;
    AerodynamicSnapshot state;
};

const char* a320DynamicCaseName(A320DynamicCase test);
const char* a320DisturbanceName(A320Disturbance disturbance);
void advanceIsolatedFlightStep(JSONRigidBody& aircraft, double dt);
QString summariseCalibrationDynamics(const A320TrimCondition& condition, const A320TrimPoint& trim,
    const std::vector<A320DynamicSample>& samples, double duration);

A320DynamicResult exportA320Dynamics(const A320TrimCondition& condition, const A320TrimPoint& equilibrium,
    A320DynamicCase test, A320Disturbance disturbance, const QString& directory, const QString& timestamp,
    const std::vector<A320DynamicSample>& samples, double duration, const QString& stopReason, FlightRecorder* replay);
