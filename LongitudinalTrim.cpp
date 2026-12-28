#include "LongitudinalTrim.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
using Triple = TrimCoordinates;
constexpr double gravity = 9.80665;
constexpr double referenceArmM = 4.0;

Triple residual(const A320TrimPoint& point, double weight)
{
    return {point.alongN / weight, point.normalN / weight, point.pitchNm / (weight * referenceArmM)};
}

double squared(const Triple& x)
{
    return x[0]*x[0] + x[1]*x[1] + x[2]*x[2];
}

bool converged(const A320TrimPoint& point,const TrimSearchBounds& bounds)
{
    return std::abs(point.alongN)<=bounds.forceToleranceN && std::abs(point.normalN)<=bounds.forceToleranceN
        && std::abs(point.pitchNm)<=bounds.momentToleranceNm;
}

Triple unitBox(const Triple& x, const Triple& lower, const Triple& upper)
{
    Triple unit{};
    for (int i = 0; i < 3; ++i)
        unit[i] = (x[i] - lower[i]) / (upper[i] - lower[i]);
    return unit;
}

Triple physical(const Triple& unit, const Triple& lower, const Triple& upper)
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

}

A320TrimAttempt solveLongitudinalTrim(const TrimEvaluation& evaluate, double massKg,
    const TrimSearchBounds& bounds, const std::vector<Triple>& starts)
{
    A320TrimAttempt best;
    const double weight = massKg * gravity;
    const auto& lower=bounds.lower;
    const auto& upper=bounds.upper;
    const auto& derivativeStep=bounds.step;
    const auto saturated = [&](const A320TrimPoint& point) {
        const Triple x{point.aoaDeg, point.trimDeg, point.throttlePercent};
        for (int i = 0; i < 3; ++i)
            if (x[i] - lower[i] < 0.01 || upper[i] - x[i] < 0.01)
                return true;
        return std::abs(point.elevatorDeg) >= 35.0;
    };
    double bestScore = std::numeric_limits<double>::infinity();
    for (const auto& start : starts)
    {
        ++best.starts;
        auto unit = unitBox(start, lower, upper);
        auto point = evaluate(physical(unit, lower, upper));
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
            if (converged(*point,bounds))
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
                const auto a = evaluate(physical(lo, lower, upper));
                const auto b = evaluate(physical(hi, lower, upper));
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
                const auto next = evaluate(physical(candidate, lower, upper));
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
