#pragma once

#include "A320TrimSolver.h"
#include <functional>

using TrimCoordinates = std::array<double, 3>;
struct TrimSearchBounds
{
    TrimCoordinates lower, upper, step;
    double forceToleranceN=25;
    double momentToleranceNm=100;
};
using TrimEvaluation = std::function<std::optional<A320TrimPoint>(const TrimCoordinates&)>;

A320TrimAttempt solveLongitudinalTrim(const TrimEvaluation& evaluate, double massKg,
    const TrimSearchBounds& bounds, const std::vector<TrimCoordinates>& starts);
