#pragma once

#include <algorithm>
#include <cmath>

namespace AircraftWheel
{
// HeightData::Height includes a legacy clearance bias. Calibrated wheels
// resolve contact against the measured surface, while legacy users retain it.
constexpr double legacyHeightBias = 0.15;

struct Parameters
{
    double inertia = 0; // kg m? per simulated wheel group
    double friction = 0.72;
    double rollingResistance = 0.012;
    double brakeForcePerDesignLoad = 0; // brake torque divided by radius and design load
    double casterLimit = 0; // degrees
    bool antiSkid = false;
    bool compliantTravelStop = false;
};

struct Contact
{
    double compression = 0, compressionRate = 0, normal = 0;
    double speed = 0, lateralSpeed = 0, slip = 0;
    double longitudinal = 0, lateral = 0, omega = 0;
    double brakeRequest = 0, brakeTorque = 0, brakePressure = 1;
    double surfaceFriction = 0;
    double spring = 0, damper = 0, bumpStop = 0;
};

struct LoadTerms
{
    double spring=0, damper=0, bumpStop=0;
    double normal() const { return std::max(0.,spring+damper+bumpStop); }
};

inline LoadTerms compliantLoad(double compression,double stroke,double rate,double stiffness,double damping)
{
    if (!(compression>0. && stroke>0.) || !std::isfinite(compression) || !std::isfinite(rate))
        return {};
    const double bump=std::max(0.,compression-.8*stroke);
    return {stiffness*compression,damping*rate*std::min(1.,compression/.012),
            3.*stiffness*bump*bump/stroke};
}

inline double normalLoad(double compression, double stroke, double rate,
                         double stiffness, double damping, double designLoad)
{
    if (compression <= 0)
        return 0;
    const double bump = std::max(0.0, compression - 0.8 * stroke);
    const double damperEngagement = std::min(1.0, compression / 0.012);
    return std::clamp(stiffness * (compression + 3 * bump * bump / stroke) +
                      damping * rate * damperEngagement, 0.0, 6 * designLoad);
}

inline double longitudinalGrip(double slip)
{
    // The peak is near 0.14 slip, with a lower sliding plateau.
    const double magnitude = std::abs(slip);
    const double grip = magnitude <= 0.14
        ? std::sin(1.5707963267948966 * magnitude / 0.14)
        : 0.68 + 0.32 * std::exp(-std::pow((magnitude - 0.14) / 0.32, 2));
    return std::copysign(grip, slip);
}

inline void resolveTyre(Contact& c, const Parameters& p, double dt, double radius,
                        double designLoad, bool enableAntiSkid)
{
    c.longitudinal = c.lateral = c.brakeTorque = 0;
    const int steps = std::max(1, static_cast<int>(std::ceil(dt * 240)));
    const double step = dt / steps;
    const double capacity = c.normal * c.surfaceFriction;
    const double speedScale = std::max(2.0, std::abs(c.speed));
    for (int i = 0; i < steps; ++i)
    {
        const double wheelSpeed = c.omega * radius;
        c.slip = (wheelSpeed - c.speed) / std::max(speedScale, std::abs(wheelSpeed));
        const bool releasing = p.antiSkid && enableAntiSkid && capacity > 0 &&
            std::abs(c.speed) > 6 && c.brakeRequest > 0 &&
            -std::copysign(1.0, c.speed) * c.slip > (c.brakePressure < 0.98 ? 0.13 : 0.20);
        c.brakePressure = p.antiSkid && enableAntiSkid && c.brakeRequest > 0
            ? std::clamp(c.brakePressure + step * (releasing ? -12.0 : 2.0), 0.0, 1.0)
            : 1.0;
        // Brake and rolling-resistance torques cannot reverse the wheel.
        const double brake = capacity > 0 ? c.brakeRequest * c.brakePressure *
            p.brakeForcePerDesignLoad * designLoad * radius : 0;
        const double rolling = p.rollingResistance * c.normal * radius;
        const double haltTorque = std::abs(c.omega) * p.inertia / step;
        const double appliedBrake = std::min(brake, haltTorque);
        c.omega -= std::copysign(std::min(rolling + brake, haltTorque) * step / p.inertia, c.omega);
        const double slipSpeed = c.omega * radius - c.speed;
        const double slip = slipSpeed / std::max(speedScale, std::abs(c.omega * radius));
        double fx = capacity * longitudinalGrip(slip);
        double fy = -capacity * std::tanh(5 * c.lateralSpeed / speedScale);
        const double combined = std::hypot(fx, fy);
        if (combined > capacity)
        {
            fx *= capacity / combined;
            fy *= capacity / combined;
        }
        // Bound the reaction impulse to the no-slip wheel speed. Near zero
        // speed the available brake torque can also hold a stationary wheel.
        const double remainingBrake = c.omega == 0 ? brake - appliedBrake : 0;
        const double gripLimit = (p.inertia * std::abs(slipSpeed) / (radius * step) +
                                  remainingBrake) / radius;
        fx = std::clamp(fx, -gripLimit, gripLimit);
        const double holdingTorque = std::min(remainingBrake, std::abs(fx) * radius);
        c.omega -= (fx * radius - std::copysign(holdingTorque, fx)) * step / p.inertia;
        c.longitudinal += fx / steps;
        c.lateral += fy / steps;
        c.brakeTorque += (appliedBrake + holdingTorque) / steps;
    }
}
}
