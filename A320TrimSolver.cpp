#include "stdafx.h"
#include "A320TrimSolver.h"
#include "A320HighLiftReference.h"
#include "AirProperties.h"
#include "BA320RigidBody.h"
#include "WorldSystem.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <utility>
#include <vector>

namespace
{
constexpr double knot = 0.514444;
constexpr double foot = 0.3048;
constexpr double gravity = 9.80665;
constexpr double referenceArmM = 4.0; // Numerical moment scaling only.
constexpr double forceToleranceN = 25.0;
constexpr double momentToleranceNm = 100.0;
constexpr double radians = 0.017453292519943295;
using Triple = std::array<double, 3>;
constexpr Triple lower{-8.0, -10.0, 0.0};
constexpr Triple upper{23.0, 10.0, 100.0};
constexpr Triple derivativeStep{0.05, 0.05, 0.20}; // deg, deg, throttle percentage points

const DiagnosticComponent& component(const AerodynamicSnapshot& sample, ForceGroup group)
{
    return sample.components[static_cast<std::size_t>(group)];
}

bool finite(const Vector3D& vector)
{
    return std::isfinite(vector.x) && std::isfinite(vector.y) && std::isfinite(vector.z);
}
}

class A320TrimAircraft final : public BAAirbus320JSONRigidBody
{
public:
    A320TrimAircraft() : BAAirbus320JSONRigidBody("BAA320:A320_Trim")
    {
        if (!controlGeometryReady())
            return;
        // Dispatch through the public simulator interface to set the A320 CG and inertia.
        static_cast<JSONRigidBody&>(*this).initialiseGeometry();
        onInitialise(&_environment);
        _ready = true;
    }

    bool ready() const { return _ready; }

    std::optional<A320TrimPoint> evaluate(const A320TrimCondition& c, const Triple& vars, double elevator, double rate = 0)
    {
        const auto [alpha, trim, throttle] = vars;
        const double pitch = alpha + c.flightPathDeg;
        const GPSLocation position(51.464951, -0.434115, c.altitudeM);
        setWorldFrame();
        setForce({});
        setTorque({});
        setMass(c.massKg);
        setPosition(position);
        // A positive quaternion rotation about body X raises the -Z nose.
        setOrientation(position.makeQOrientation() * MathSupport<double>::MakeQ(pitch, 0, 0));
        const double gamma = c.flightPathDeg * radians;
        setVelocity(QVRotate(getQGps(), Vector3D(0, c.tasMps * std::sin(gamma), -c.tasMps * std::cos(gamma))));
        setAngularVelocity(rate, 0, 0);
        GSRigidBody::update(0.0); // Refresh air-relative body-velocity and gravity caches at the prescribed pose.

        _landingGear.reset();
        if (!c.gearDown && !_landingGear.toggle(*this))
            return std::nullopt;
        _landingGear.update(AircraftLandingGear::travelSeconds);
        _highLift = {c.configuration == 0 ? 0 : 3, c.configuration,
            static_cast<float>(c.flapDeg), static_cast<float>(c.slatDeg), 1};
        updateHighLift(0.0);

        _elevatorCommand = static_cast<float>(elevator);
        for (auto* tail : {&_left_tail_wing, &_right_tail_wing})
        {
            tail->controlSurface0()->setDeflection(static_cast<float>(trim));
            tail->element(0)->controlSurfaceN(0)->setDeflection(_elevatorCommand);
        }

        _left_engine.reset();
        _right_engine.reset();
        setPower(static_cast<float>(throttle));
        for (auto* engine : {&_left_engine, &_right_engine})
        {
            engine->setFlightIdle(true);
            // The existing exponential spool model reaches its equilibrium
            // at this frozen operating point to double-precision accuracy.
            static_cast<GSForceGenerator&>(*engine).onApplyForce(this, 120.0);
        }

        requestAerodynamicSnapshot();
        onBeforeUpdate(0.0);
        // The normal solver clears the preparatory engine loads, then evaluates
        // its ordered force groups once. Zero dt keeps position and rates fixed.
        onUpdate(0.0);
        const auto sample = consumeAerodynamicSnapshot();
        if (!sample || !finite(sample->total.force) || !finite(sample->total.moment)
            || !finite(sample->integrationAdjustment.moment)
            || sample->integrationAdjustment.moment.Magnitude() > 1.0
            || !std::isfinite(sample->aoa) || !std::isfinite(sample->sideslip)
            || std::abs(sample->aoa - alpha) > 1e-4 || std::abs(sample->sideslip) > 1e-4)
            return std::nullopt;

        const Vector3D along(0, -std::sin(alpha * radians), -std::cos(alpha * radians));
        const Vector3D normal(0, std::cos(alpha * radians), -std::sin(alpha * radians));
        Vector3D aerodynamic;
        for (const auto group : {ForceGroup::LeftWing, ForceGroup::RightWing, ForceGroup::LeftTail,
                                  ForceGroup::RightTail, ForceGroup::Fin, ForceGroup::GearDrag})
            aerodynamic += component(*sample, group).wrench.force;

        A320TrimPoint result;
        result.aoaDeg = alpha;
        result.trimDeg = trim;
        result.throttlePercent = throttle;
        result.elevatorDeg = elevator;
        result.pitchDeg = pitch;
        result.alongN = sample->total.force * along;
        result.normalN = sample->total.force * normal;
        result.pitchNm = sample->total.moment.x;
        result.liftN = aerodynamic * normal;
        result.dragN = -(aerodynamic * along);
        const auto pitchMoment = [&](ForceGroup group) { return component(*sample, group).wrench.moment.x; };
        result.wingPitchNm = {pitchMoment(ForceGroup::LeftWing), pitchMoment(ForceGroup::RightWing)};
        result.tailPitchNm = {pitchMoment(ForceGroup::LeftTail), pitchMoment(ForceGroup::RightTail)};
        result.enginePitchNm = {pitchMoment(ForceGroup::LeftEngine), pitchMoment(ForceGroup::RightEngine)};
        for (int i = 0; i < 2; ++i)
        {
            result.engineN1[i] = sample->engines[i].n1;
            result.engineN2[i] = sample->engines[i].n2;
            result.engineThrustN[i] = sample->engines[i].thrustNewtons;
            result.thrustN += result.engineThrustN[i];
        }
        return result;
    }

private:
    bool controlGeometryReady()
    {
        return _left_wing.size() > 1 && _right_wing.size() > 1
            && _left_tail_wing.size() && _right_tail_wing.size()
            && _left_wing.element(0)->controlSurfaceCount() >= 2 && _right_wing.element(0)->controlSurfaceCount() >= 2
            && _left_wing.element(1)->controlSurfaceCount() && _right_wing.element(1)->controlSurfaceCount()
            && _left_tail_wing.element(0)->controlSurfaceCount() && _right_tail_wing.element(0)->controlSurfaceCount()
            && _left_tail_wing.controlSurface0() && _right_tail_wing.controlSurface0();
    }

    WorldSystem _environment;
    bool _ready = false;
};

namespace
{
Triple residual(const A320TrimPoint& point, double weight)
{
    return {point.alongN / weight, point.normalN / weight, point.pitchNm / (weight * referenceArmM)};
}

double squared(const Triple& x)
{
    return x[0]*x[0] + x[1]*x[1] + x[2]*x[2];
}

bool converged(const A320TrimPoint& point)
{
    return std::abs(point.alongN) <= forceToleranceN && std::abs(point.normalN) <= forceToleranceN
        && std::abs(point.pitchNm) <= momentToleranceNm;
}

Triple coordinates(const A320TrimPoint& point)
{
    return {point.aoaDeg, point.trimDeg, point.throttlePercent};
}

Triple unitBox(const Triple& x)
{
    Triple unit{};
    for (int i = 0; i < 3; ++i)
        unit[i] = (x[i] - lower[i]) / (upper[i] - lower[i]);
    return unit;
}

Triple physical(const Triple& unit)
{
    Triple x{};
    for (int i = 0; i < 3; ++i)
        x[i] = lower[i] + std::clamp(unit[i], 0.0, 1.0) * (upper[i] - lower[i]);
    return x;
}

std::optional<Triple> linearSolve(std::array<Triple, 3> matrix, Triple rhs)
{
    for (int column = 0; column < 3; ++column)
    {
        int pivot = column;
        for (int row = column + 1; row < 3; ++row)
            if (std::abs(matrix[row][column]) > std::abs(matrix[pivot][column]))
                pivot = row;
        if (!std::isfinite(matrix[pivot][column]) || std::abs(matrix[pivot][column]) < 1e-14)
            return std::nullopt;
        std::swap(matrix[column], matrix[pivot]);
        std::swap(rhs[column], rhs[pivot]);
        for (int row = column + 1; row < 3; ++row)
        {
            const double multiple = matrix[row][column] / matrix[column][column];
            for (int j = column; j < 3; ++j)
                matrix[row][j] -= multiple * matrix[column][j];
            rhs[row] -= multiple * rhs[column];
        }
    }
    Triple x{};
    for (int i = 2; i >= 0; --i)
    {
        for (int j = i + 1; j < 3; ++j)
            rhs[i] -= matrix[i][j] * x[j];
        x[i] = rhs[i] / matrix[i][i];
    }
    return x;
}

bool saturated(const A320TrimPoint& point)
{
    const auto x = coordinates(point);
    for (int i = 0; i < 3; ++i)
        if (x[i] - lower[i] < 0.01 || upper[i] - x[i] < 0.01)
            return true;
    return std::abs(point.elevatorDeg) >= 35.0;
}

A320TrimAttempt findRoot(A320TrimAircraft& aircraft, const A320TrimCondition& condition, double elevator,
                        const std::vector<Triple>& starts)
{
    A320TrimAttempt best;
    const double weight = condition.massKg * gravity;
    double bestScore = std::numeric_limits<double>::infinity();
    for (const auto& start : starts)
    {
        ++best.starts;
        auto unit = unitBox(start);
        auto point = aircraft.evaluate(condition, physical(unit), elevator);
        double damping = 1e-5;
        for (int iteration = 0; point && iteration <= 36; ++iteration)
        {
            const auto r = residual(*point, weight);
            const auto score = squared(r);
            if (score < bestScore)
            {
                bestScore = score;
                best.point = point;
                best.saturated = saturated(*point);
            }
            if (converged(*point))
            {
                best.point = point;
                best.converged = true;
                best.saturated = saturated(*point);
                return best;
            }
            if (iteration == 36)
                break;
            ++best.iterations;
            std::array<Triple, 3> jacobian{};
            bool valid = true;
            for (int j = 0; j < 3; ++j)
            {
                auto lo = unit, hi = unit;
                const double h = derivativeStep[j] / (upper[j] - lower[j]);
                lo[j] = std::max(0.0, unit[j] - h);
                hi[j] = std::min(1.0, unit[j] + h);
                const auto a = aircraft.evaluate(condition, physical(lo), elevator);
                const auto b = aircraft.evaluate(condition, physical(hi), elevator);
                if (!a || !b)
                {
                    valid = false;
                    break;
                }
                const auto ra = residual(*a, weight), rb = residual(*b, weight);
                for (int i = 0; i < 3; ++i)
                    jacobian[i][j] = (rb[i] - ra[i]) / (hi[j] - lo[j]);
            }
            if (!valid)
                break;

            bool accepted = false;
            for (int trial = 0; trial < 8; ++trial, damping *= 10.0)
            {
                std::array<Triple, 3> normalMatrix{};
                Triple rhs{};
                for (int i = 0; i < 3; ++i)
                {
                    for (int k = 0; k < 3; ++k)
                    {
                        rhs[i] -= jacobian[k][i] * r[k];
                        for (int j = 0; j < 3; ++j)
                            normalMatrix[i][j] += jacobian[k][i] * jacobian[k][j];
                    }
                    normalMatrix[i][i] += damping;
                }
                const auto step = linearSolve(normalMatrix, rhs);
                if (!step)
                    continue;
                auto candidate = unit;
                for (int i = 0; i < 3; ++i)
                    candidate[i] = std::clamp(unit[i] + std::clamp((*step)[i], -0.35, 0.35), 0.0, 1.0);
                const auto next = aircraft.evaluate(condition, physical(candidate), elevator);
                if (next && squared(residual(*next, weight)) < score - 1e-14)
                {
                    unit = candidate;
                    point = next;
                    damping = std::max(1e-10, damping * 0.2);
                    accepted = true;
                    break;
                }
            }
            if (!accepted)
                break;
        }
    }
    return best;
}

void stability(A320TrimAircraft& aircraft, A320TrimResult& result, const A320TrimPoint& trim)
{
    const auto x = coordinates(trim);
    const auto& condition = result.condition;
    const auto evaluate = [&](const Triple& vars, double elevator, double pitchRate = 0) {
        return aircraft.evaluate(condition, vars, elevator, pitchRate);
    };
    const auto finish = [](A320TrimDerivative& row, const auto& a, const auto& b, auto value) {
        if (a && b && row.plusOffset > row.minusOffset)
            row.value = (value(*b) - value(*a)) / (row.plusOffset - row.minusOffset);
    };
    const auto pitch = [](const A320TrimPoint& point) { return point.pitchNm; };
    const auto perturb = [&](int index, double step) {
        auto lo = x, hi = x;
        lo[index] = std::max(lower[index], x[index] - step);
        hi[index] = std::min(upper[index], x[index] + step);
        return std::pair{lo, hi};
    };
    const auto [aoaLo, aoaHi] = perturb(0, 0.1);
    const auto lo = evaluate(aoaLo, trim.elevatorDeg), hi = evaluate(aoaHi, trim.elevatorDeg);
    auto& d = result.derivatives;
    d[0] = {"Pitch moment vs AoA", "N m/deg", "deg AoA", aoaLo[0]-x[0], aoaHi[0]-x[0], {}};
    finish(d[0], lo, hi, pitch);
    d[1] = {"Pitch moment vs pitch rate", "N m/(rad/s)", "rad/s pitch rate", -0.01, 0.01, {}};
    finish(d[1], evaluate(x, trim.elevatorDeg, -0.01), evaluate(x, trim.elevatorDeg, 0.01), pitch);
    const double elevatorLo = std::max(-35.0, trim.elevatorDeg - 0.2);
    const double elevatorHi = std::min(35.0, trim.elevatorDeg + 0.2);
    d[2] = {"Pitch moment vs elevator", "N m/deg", "deg elevator", elevatorLo-trim.elevatorDeg, elevatorHi-trim.elevatorDeg, {}};
    finish(d[2], evaluate(x, elevatorLo), evaluate(x, elevatorHi), pitch);
    const auto [trimLo, trimHi] = perturb(1, 0.1);
    d[3] = {"Pitch moment vs stabiliser", "N m/deg", "deg stabiliser", trimLo[1]-x[1], trimHi[1]-x[1], {}};
    finish(d[3], evaluate(trimLo, trim.elevatorDeg), evaluate(trimHi, trim.elevatorDeg), pitch);
    const auto [throttleLo, throttleHi] = perturb(2, 0.2);
    const auto thrustLo = evaluate(throttleLo, trim.elevatorDeg), thrustHi = evaluate(throttleHi, trim.elevatorDeg);
    d[4] = {"Pitch moment vs thrust", "N m/N", "N total thrust", 0, 0, {}};
    if (thrustLo && thrustHi)
    {
        d[4].minusOffset = thrustLo->thrustN - trim.thrustN;
        d[4].plusOffset = thrustHi->thrustN - trim.thrustN;
        if (d[4].plusOffset - d[4].minusOffset > 0.01)
            finish(d[4], thrustLo, thrustHi, pitch);
    }
    d[5] = {"Lift vs AoA", "N/deg", "deg AoA", aoaLo[0]-x[0], aoaHi[0]-x[0], {}};
    finish(d[5], lo, hi, [](const A320TrimPoint& point) { return point.liftN; });
    auto slower = condition, faster = condition;
    slower.tasMps -= 1.0;
    faster.tasMps += 1.0;
    d[6] = {"Drag vs true airspeed", "N/(m/s)", "m/s TAS", -1, 1, {}};
    finish(d[6], aircraft.evaluate(slower, x, trim.elevatorDeg), aircraft.evaluate(faster, x, trim.elevatorDeg),
           [](const A320TrimPoint& point) { return point.dragN; });
}
}

A320TrimSolver::A320TrimSolver()
{
    for (const auto* asset : {"Models/BAA320/BAAirbusA320.body", "Models/BAA320/a320.afl",
                              "Models/BAA320/NACA 0009 (symmetrical).afl"})
        if (!std::ifstream(asset))
            return;
    _aircraft = std::make_unique<A320TrimAircraft>();
}

A320TrimSolver::~A320TrimSolver() = default;

A320TrimResult A320TrimSolver::solve(A320TrimCase test, double massKg)
{
    A320TrimResult result{};
    result.test = test;
    auto& c = result.condition;
    c.massKg = massKg;
    if (test == A320TrimCase::Cruise)
    {
        c.altitudeM = 38000 * foot;
        c.mach = 0.78;
        c.tasMps = c.mach * AirProperties::SpeedOfSound(c.altitudeM, 0);
        c.iasKnots = AirProperties::Airspeed(c.tasMps / knot, c.altitudeM, 0);
    }
    else
    {
        c.altitudeM = 1000 * foot;
        c.iasKnots = 160;
        c.tasMps = AirProperties::TAS(c.iasKnots, c.altitudeM, 0) * knot;
        c.mach = c.tasMps / AirProperties::SpeedOfSound(c.altitudeM, 0);
        c.flightPathDeg = -3;
        c.gearDown = true;
        c.configuration = 4; // CONF 3 in the simulator's high-lift table.
        c.flapDeg = 20;
        c.slatDeg = 22;
    }

    if (!_aircraft || !_aircraft->ready())
    {
        result.error = "A320 force geometry or aerofoil tables are unavailable.";
        return result;
    }
    if (!std::isfinite(massKg) || massKg <= 0)
    {
        result.error = "Test mass must be positive and finite.";
        return result;
    }

    const std::vector<Triple> starts{{2, 0, 40}, {6, 2, 25}, {0, -3, 65}, {10, -6, 75}, {-4, 6, 20}, {15, 0, 90}};
    result.neutral = findRoot(*_aircraft, c, 0.0, starts);
    if (!result.neutral.converged && result.neutral.point)
    {
        const std::vector<Triple> fallback{coordinates(*result.neutral.point), starts[1], starts[3]};
        const double weight = massKg * gravity;
        for (double elevator : {2., -2., 5., -5., 10., -10., 20., -20., 35., -35.})
        {
            const auto attempt = findRoot(*_aircraft, c, elevator, fallback);
            const int iterations = result.sustained.iterations + attempt.iterations;
            const int count = result.sustained.starts + attempt.starts;
            if (attempt.converged || (attempt.point && (!result.sustained.point ||
                squared(residual(*attempt.point, weight)) < squared(residual(*result.sustained.point, weight)))))
                result.sustained = attempt;
            result.sustained.iterations = iterations;
            result.sustained.starts = count;
            if (result.sustained.converged)
                break;
        }
    }
    const auto& solution = result.neutral.converged ? result.neutral : result.sustained;
    if (solution.converged)
    {
        stability(*_aircraft, result, *solution.point);
        const double referenceStall = A320HighLiftReference::configurations[c.configuration].stallDeg;
        result.nearOrBeyondStall = solution.point->aoaDeg >= referenceStall - 1.0
            || (result.derivatives[5].value && *result.derivatives[5].value <= 0);
    }
    else if (!result.neutral.point)
        result.error = "No valid force samples. Check geometry, pose and torque-limiter intervention.";
    return result;
}
