#pragma once

#include <jibbs/vector/vector3.h>
#include <algorithm>
#include <cmath>
#include <limits>

namespace AerodynamicPanelMath
{
inline Vector3F quadNormal(const Vector3F (&vertices)[4])
{
    const auto diagonal02 = vertices[2].toDouble() - vertices[0].toDouble();
    const auto diagonal13 = vertices[3].toDouble() - vertices[1].toDouble();
    // The diagonal cross product is twice the oriented area vector. It is
    // also the sum of the area vectors of either triangulation.
    const auto areaVector = diagonal02 ^ diagonal13;
    const double area = areaVector.Magnitude();
    const double scale = std::max(diagonal02 * diagonal02, diagonal13 * diagonal13);
    if (!std::isfinite(area) || !(area > 64 * std::numeric_limits<double>::epsilon() * scale))
        return {};
    return (areaVector / area).toFloat();
}

inline double incrementalControlDrag(double dynamicPressure, double area, double deflectionDegrees)
{
    if (!(dynamicPressure > 0 && area > 0) || !std::isfinite(deflectionDegrees))
        return 0;
    // Model the incremental bluff drag of the deflected control. The area
    // projected by the hinge angle contributes one sin(delta) factor and
    // projecting the normal force onto the parent chord contributes another.
    // Keep the legacy 0.2 scale as an engineering estimate. Limit the angle
    // to 90 degrees so excess travel cannot reduce the penalty.
    constexpr double radiansPerDegree = 0.017453292519943295;
    const double projection = std::sin(std::min(90.0, std::abs(deflectionDegrees)) * radiansPerDegree);
    return 0.2 * dynamicPressure * area * projection * projection;
}
}
